#include "demo.hpp"
#include "entity.hpp"
#include "geometry.hpp"
#include "mass_properties.hpp"
#include "primitive.hpp"
#include <GLFW/glfw3.h>
#include <memory>

bool Demo::init() {
  if (!init_glfw())
    return false;

  if (!init_glad())
    return false;

  init_callbacks();
  debug.init();
  init_scene();
  gui.init(window, glsl_version);

  return window != nullptr;
}

void Demo::run() {
  while (!glfwWindowShouldClose(window)) {
    debug.new_frame();

    // update step
    curr_frame = static_cast<float>(glfwGetTime());
    dt = curr_frame - prev_frame;
    prev_frame = curr_frame;

    // poll i/o events
    glfwPollEvents();
    process_inputs();

    // update physics
    update();

    // render scene
    render();
    debug.render(view, projection, glm::mat4(1.0f));

    // imgui stuff
    gui.new_frame();
    gui.update();
    gui.render();

    glfwSwapBuffers(window);
  }
}

bool Demo::init_glfw() {
  // initialize and configure glfw
  // ------------------------------
  glfwInit();
  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
  glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

#ifdef __APPLE__
  glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
#endif

  // glfw window creation
  // --------------------
  window =
      glfwCreateWindow(window_width, window_height, "Gravitas", NULL, NULL);
  if (window == nullptr) {
    std::cout << "Failed to create GLFW window" << std::endl;
    glfwTerminate();
    return false;
  }

  glfwMakeContextCurrent(window); // make opengl context current immediately
  glfwSwapInterval(1);            // VSYNC enabled; 0 uncaps FPS
  glfwSetWindowUserPointer(window, this);
  glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_CAPTURED);

  // actual sizes - the WM/scale factor may not honour the requested size
  glfwGetWindowSize(window, &window_width, &window_height);
  glfwGetFramebufferSize(window, &fb_width, &fb_height);
  return true;
}

bool Demo::init_glad() {
  // load all opengl function pointers
  // ---------------------------------
  if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress)) {
    std::cout << "Failed to initialize GLAD" << std::endl;
    return false;
  }

  // configure global opengl state
  // -----------------------------
  glViewport(0, 0, fb_width, fb_height);
  glEnable(GL_DEPTH_TEST);
  glDepthFunc(GL_LESS);
  glEnable(GL_STENCIL_TEST);
  glStencilFunc(GL_NOTEQUAL, 1, 0xFF);
  glStencilOp(GL_KEEP, GL_KEEP, GL_REPLACE); // pass/fail stencil test
  return true;
}

void Demo::init_callbacks() {
  // GLFW is a C API - callbacks must be plain function pointers

  glfwSetFramebufferSizeCallback(window,
                                 [](GLFWwindow *w, int width, int height) {
                                   cast(w)->on_frame_buf(width, height);
                                 });
  glfwSetWindowSizeCallback(window, [](GLFWwindow *w, int width, int height) {
    cast(w)->on_window_size(width, height);
  });
  glfwSetScrollCallback(window, [](GLFWwindow *w, double x, double y) {
    cast(w)->on_scroll(x, y);
  });

  // WARNING: key presses lagging demo for some reason
  /*
  glfwSetKeyCallback(
      window, [](GLFWwindow *w, int key, int scancode, int action, int mods) {
        cast(w)->on_key(key, scancode, action, mods);
      });
  */

  glfwSetMouseButtonCallback(
      window, [](GLFWwindow *w, int button, int action, int mods) {
        cast(w)->on_mouse_press(button, action, mods);
      });
  glfwSetCursorPosCallback(window, [](GLFWwindow *w, double x, double y) {
    cast(w)->on_mouse_move(x, y);
  });
}

void Demo::init_scene() {
  // Compile Shaders
  default_shader.init("lightObject.vert", "lightObject.frag");
  lighting_shader.init("lightSource.vert", "lightSource.frag");
  picking_shader.init("pickingColor.vert", "pickingColor.frag");
  outline_shader.init("stencilOutline.vert", "stencilOutline.frag");

  // Load Models
  auto suzanne_model = std::make_shared<Model>("suzanne.glb");
  auto ramp_model = std::make_shared<Model>("ramp45.glb");

  Entity light =
      make_entity(std::make_unique<Polyhedron>(), 20.0f, {0.0f, 50.0f, 0.0f});
  light.make_static();

  Entity cube =
      make_entity(std::make_unique<Polyhedron>(), 20.0f, {0.0f, 0.0f, 0.0f});

  Entity sphere =
      make_entity(std::make_unique<Sphere>(), 20.0f, {0.0f, 0.0f, 0.0f});

  Entity frustum =
      make_entity(std::make_unique<Frustum>(), 20.0f, {0.0f, 0.0f, 0.0f});

  Entity capsule =
      make_entity(std::make_unique<Capsule>(), 20.0f, {-2.0f, 2.0f, 0.0f});

  auto suzanne_prim = std::make_unique<Polyhedron>(hull::load_or_build(
      suzanne_model->get_vertex_data(),
      suzanne_model->directory + "/" + suzanne_model->file_name,
      std::string(RESOURCE_DIR) + "/cache"));
  render_cache.set_model(suzanne_prim.get(), suzanne_model);
  Entity suzanne =
      make_entity(std::move(suzanne_prim), 20.0f, {0.0f, 5.0f, 0.0f});

  auto ramp_prim = std::make_unique<Polyhedron>(
      hull::load_or_build(ramp_model->get_vertex_data(),
                          ramp_model->directory + "/" + ramp_model->file_name,
                          std::string(RESOURCE_DIR) + "/cache"));
  ramp_prim->scale({20.0f, 10.0f, 10.0f});
  render_cache.set_model(ramp_prim.get(), ramp_model);
  Entity ramp = make_entity(std::move(ramp_prim), 20.0f, {0.0f, -40.0f, 0.0f});
  ramp.color = color_palette[5];
  ramp.make_static();

  Entity dumbbell =
      make_entity(Geometry::make_dumbbell(), 20.0f, {1.0f, 1.0f, 1.0f});

  Entity table = make_entity(Geometry::make_table(), 20.0f, {1.0f, 1.0f, 1.0f});

  scene.add_entity(std::move(light));
  scene.add_entity(std::move(ramp));

  for (size_t i = 0; i < 5000; i++) {
    Entity ci = make_entity(std::make_unique<Sphere>(), 20.0f,
                            {5.0f, -30.0f + ((2.0f * i) + 0.2f), 0.0f});
    ci.color = color_palette[i % 10];
    scene.add_entity(std::move(ci));
  }

  /*
  sphere.color = color_palette[0];
  frustum.color = color_palette[1];
  suzanne.color = color_palette[2];
  capsule.color = color_palette[3];
  dumbbell.color = color_palette[4];
  table.color = color_palette[5];
  scene.add_entity(std::move(cube));
  scene.add_entity(std::move(sphere));
  scene.add_entity(std::move(frustum));
  scene.add_entity(std::move(capsule));
  scene.add_entity(std::move(suzanne));
  scene.add_entity(std::move(dumbbell));
  scene.add_entity(std::move(table));
  */

  add_bounds(50.0f, 30.0f);

  scene.set_debugger(&debug);
  gui.set_physics_engine(&scene);
}

void Demo::process_inputs() {
  if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS) {
    glfwSetWindowShouldClose(window, true);
  }

  // rightMouseButton enables WASD movement
  if (right_mouse_btn.is_down) {
    if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS)
      camera.process_keyboard(FORWARD, dt);
    if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS)
      camera.process_keyboard(BACKWARD, dt);
    if (glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS)
      camera.process_keyboard(LEFT, dt);
    if (glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS)
      camera.process_keyboard(RIGHT, dt);
  }
  if (glfwGetKey(window, GLFW_KEY_SPACE) == GLFW_PRESS) {
    bool shift = glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS;
    camera.process_keyboard(shift ? DOWN : UP, dt);
  }
}

// UPDATE
// ...............................................................................................................................
void Demo::update() {
  // aspect from the framebuffer (what's actually rasterised); skip while
  // minimised - GLFW reports a 0x0 framebuffer and 0/0 would poison it
  if (fb_width > 0 && fb_height > 0) {
    projection =
        glm::perspective(glm::radians(camera.zoom),
                         (float)fb_width / (float)fb_height, 0.01f, 500.0f);
  }
  view = camera.get_view_matrix();

  // update picking/dragging
  if (left_mouse_btn.is_down) {

    // IDLE -> TRANSLATE/ROTATE: pick only on the press, so sweeping the
    // cursor onto a body with the button already held doesn't grab it
    if (select_state == Select::IDLE && pick_pending) {
      const Ray ray =
          screen_to_world_ray(left_mouse_btn.x, left_mouse_btn.y, window_width,
                              window_height, projection, view);
      size_t idx;
      RayHit query;
      if (scene.raycast(ray, idx, query)) {
        start_select(idx, query);
      }
    }
    pick_pending = false;

    if (select_state != Select::IDLE) {

      // TRANSLATE <-> ROTATE follows Ctrl, polled every frame so the mode can
      // never disagree with the key's actual state
      bool ctrl = glfwGetKey(window, GLFW_KEY_LEFT_CONTROL) == GLFW_PRESS ||
                  glfwGetKey(window, GLFW_KEY_RIGHT_CONTROL) == GLFW_PRESS;
      set_select_state(ctrl ? Select::ROTATE : Select::TRANSLATE);

      Entity &held = scene.entities[select_entity];

      if (select_state == Select::ROTATE) {
        // one physics step per frame, so a frame of mouse motion spans
        // fixed_dt of sim time
        held.rotate(camera.right_vector, camera.up_vector,
                    left_mouse_btn.x_offset, left_mouse_btn.y_offset, fixed_dt);
      } else {
        // built after set_select_state - leaving ROTATE re-syncs cursor coords
        const Ray ray =
            screen_to_world_ray(left_mouse_btn.x, left_mouse_btn.y,
                                window_width, window_height, projection, view);

        // plane changed (Q/W/E) or just left Rotate - pass the plane through
        // the current select point and re-anchor, so the body doesn't snap
        if (reanchor) {
          drag_plane.point = old_position;
        }

        RayHit query;
        if (ray_plane_intersect(ray, drag_plane, query)) {
          if (reanchor) {
            old_position = query.hit_point;
            reanchor = false;
          }

          glm::vec3 displacement = query.hit_point - old_position;
          held.drag(displacement, fixed_dt);
          old_position = query.hit_point;
        }
      }
    }

    // offsets accumulate across mouse events within a frame - consume them
    // every frame so they never build up while translating
    left_mouse_btn.x_offset = 0.0f;
    left_mouse_btn.y_offset = 0.0f;
  }

  // use fixed timesteps for consistency
  // float physicsDT = std::clamp(deltaTime, 1.0f / 300.0f, 1.0f / 60.0f);
  // update physics
  if (!gui.pause_scene()) {
    scene.step(fixed_dt);
  }
}

// RENDER
// ...............................................................................................................................
void Demo::render() {
  // framebuffer stuff
  glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);

  // default stencil/depth state - outline pass overrides it
  auto reset_gl_state = [] {
    glStencilFunc(GL_ALWAYS, 0, 0xFF);
    glStencilMask(0xFF);
    glStencilOp(GL_KEEP, GL_KEEP, GL_REPLACE);
    glEnable(GL_DEPTH_TEST);
  };

  auto draw_lit = [&](Entity &entity, const glm::mat4 &model_matrix) {
    default_shader.use();

    // vert uniforms - "model" is set per child by draw_entity
    default_shader.set_mat4("projection", projection);
    default_shader.set_mat4("view", view);

    // frag uniforms
    default_shader.set_vec3("objectColor", entity.color);
    default_shader.set_vec3("lightColor", 1.0f, 1.0f, 1.0f);
    default_shader.set_vec3("lightPos",
                            scene.entities[0].body->get_centre_of_mass());
    default_shader.set_vec3("viewPos", camera.position);

    draw_entity(render_cache, entity, default_shader, model_matrix, "model");
  };

  reset_gl_state();
  for (int i = 0; i < scene.entities.size(); ++i) {

    Entity &entity = scene.entities[i];
    if (!entity.is_visible) {
      continue;
    }
    glm::mat4 model_matrix = entity.body->get_dynamic_xfrm().get_matrix();

    if (i == select_entity) {
      // first pass - render object normally & write to stencil buffer
      glStencilFunc(GL_ALWAYS, 1, 0xFF);
      draw_lit(entity, model_matrix);

      // second pass - render scaled up object & disable stencil writing
      glStencilFunc(GL_NOTEQUAL, 1, 0xFF);
      glStencilMask(0x00);
      glStencilOp(GL_KEEP, GL_KEEP, GL_KEEP);
      glDisable(GL_DEPTH_TEST);

      // body xfrm is unscaled & its origin is the COM - scaling in model
      // space grows the outline about the COM
      glm::mat4 outline_matrix =
          model_matrix * glm::scale(glm::mat4(1.0f), glm::vec3(1.1f));

      outline_shader.use();
      outline_shader.set_mat4("projection", projection);
      outline_shader.set_mat4("view", view);
      draw_entity(render_cache, entity, outline_shader, outline_matrix);

      reset_gl_state();

    } else if (i == 0) {
      // light source
      lighting_shader.use();
      draw_entity(render_cache, entity, lighting_shader,
                  projection * view * model_matrix, "gWVP");

    } else {
      draw_lit(entity, model_matrix);
    }
  }

  // draw bounds last?
  draw_bounds();
}

// SELECT STATE MACHINE
// ...............................................................................................................................
void Demo::start_select(size_t idx, const RayHit &hit) {
  select_entity = static_cast<int>(idx);
  Entity &held = scene.entities[idx];

  // the only place real mass is saved - called from Idle only, so the body is
  // guaranteed dynamic here and temp can never capture make_static() props
  temp = held.body->properties;

  // body is treated as static but still interacts with other bodies
  held.make_static();
  held.is_static = false;
  held.is_dragging = true;

  CLOGI("PICKED RIGID BODY %d", held.id);

  // record initial select point + define drag plane
  old_position = hit.hit_point;
  drag_plane.normal = -camera.front_vector;
  drag_plane.point = hit.hit_point;
  reanchor = false;

  select_state = Select::TRANSLATE;
  apply_cursor_mode();
}

void Demo::set_select_state(Select mode) {
  if (select_state == Select::IDLE || mode == select_state) {
    return;
  }

  // rotate() never moves the select point, so old_position is stale on exit
  if (select_state == Select::ROTATE) {
    reanchor = true;
  }

  select_state = mode;
  scene.entities[select_entity].is_rotating = (mode == Select::ROTATE);
  apply_cursor_mode();
}

void Demo::end_select() {
  if (select_state == Select::IDLE) {
    return;
  }

  Entity &held = scene.entities[select_entity];
  held.is_dragging = false;
  held.is_rotating = false;
  held.is_static = false;

  // restore mass props only - the lin/ang velocity built up by
  // drag()/rotate() is kept on purpose so the body is "thrown"
  held.body->properties = temp;

  select_state = Select::IDLE;
  select_entity = -1;
  reanchor = false;
}

// single owner of the cursor mode - derived from button + select state
void Demo::apply_cursor_mode() {
  int mode = GLFW_CURSOR_NORMAL;
  if (right_mouse_btn.is_down || select_state == Select::ROTATE) {
    mode = GLFW_CURSOR_DISABLED; // camera look / rotate: unbounded motion
  } else if (left_mouse_btn.is_down) {
    mode = GLFW_CURSOR_CAPTURED; // picking/dragging: keep cursor in window
  }

  int prev_mode = glfwGetInputMode(window, GLFW_CURSOR);
  if (mode == prev_mode) {
    return;
  }
  glfwSetInputMode(window, GLFW_CURSOR, mode);

  // leaving DISABLED warps the cursor back to where it was before - resync so
  // the next move event and drag ray don't see a jump
  double cx, cy;
  glfwGetCursorPos(window, &cx, &cy);
  prev_x = left_mouse_btn.x = static_cast<float>(cx);
  prev_y = left_mouse_btn.y = static_cast<float>(cy);

  if (prev_mode == GLFW_CURSOR_DISABLED && select_state != Select::IDLE) {
    reanchor = true;
  }
}

// framebuffer pixels - drives viewport + projection aspect
void Demo::on_frame_buf(int width, int height) {
  fb_width = width;
  fb_height = height;
  glViewport(0, 0, width, height);
}
// screen coords - same space as cursor positions, drives picking rays
void Demo::on_window_size(int width, int height) {
  window_width = width;
  window_height = height;
}
void Demo::on_scroll(double x_offset, double y_offset) {
  camera.process_mouse_scroll(static_cast<float>(y_offset));
}
void Demo::on_key(int key, int scancode, int action, int mods) {
  static int active_key = -1;

  // handle press & release actions
  if (action == GLFW_PRESS) {

    // nothing currently active, claim key
    if (active_key == -1) {
      if (key == GLFW_KEY_Q || key == GLFW_KEY_W || key == GLFW_KEY_E ||
          key == GLFW_KEY_1 || key == GLFW_KEY_2 || key == GLFW_KEY_3 ||
          key == GLFW_KEY_4)
        active_key = key;
    }
    // ignore additional presses while another key is active
  } else if (action == GLFW_RELEASE) {

    // If the released key is currently active key, clear it
    if (key == active_key)
      active_key = -1;
  }

  // drag plane may change below - re-anchor so a held body doesn't snap.
  // (key handling never touches selection or cursor mode - see select state
  // machine; rotation is Ctrl + left-drag, polled in update())
  if (select_state != Select::IDLE) {
    reanchor = true;
  }

  // specific key actions
  switch (active_key) {
  case GLFW_KEY_Q:
    // drag_plane.normal = camera.up_vector;
    drag_plane.normal = glm::vec3(0.0f, 1.0f, 0.0f); // XZ-plane
    break;

  case GLFW_KEY_W:
    drag_plane.normal = camera.right_vector;
    // drag_plane.normal = glm::vec3(1.0f, 0.0f, 0.0f); // YZ-plane
    break;

  case GLFW_KEY_E:
    drag_plane.normal = camera.front_vector;
    // drag_plane.normal = glm::vec3(0.0f, 0.0f, 1.0f); // XY-plane
    break;

  case GLFW_KEY_1:
    camera.reset(glm::vec3(0.0f, 0.0f, 20.0f), glm::vec3(0.0f, 0.0f, -1.0f),
                 glm::vec3(0.0f, 1.0f, 0.0f), -90.0f, 0.0f);
    break;

  case GLFW_KEY_2:
    camera.reset(glm::vec3(20.0f, 0.0f, 0.0f), glm::vec3(-1.0f, 0.0f, 0.0f),
                 glm::vec3(0.0f, 1.0f, 0.0f), -180.0f, 0.0f);
    break;

  case GLFW_KEY_3:
    camera.reset(glm::vec3(0.0f, 0.0f, -20.0f), glm::vec3(0.0f, 0.0f, 1.0f),
                 glm::vec3(0.0f, 1.0f, 0.0f), -270.0f, 0.0f);
    break;

  case GLFW_KEY_4:
    camera.reset(glm::vec3(0.0f, 20.0f, 0.0f), glm::vec3(0.0f, -1.0f, 0.0f),
                 glm::vec3(0.0f, 0.0f, -1.0f), -90.0f, -90.0f);
    break;

  default:
    drag_plane.normal = -camera.front_vector;
    break;
  }
}

void Demo::on_mouse_move(double x, double y) {
  float curr_x = static_cast<float>(x);
  float curr_y = static_cast<float>(y);

  if (right_mouse_btn.is_down) {

    // process initial mouse input
    if (first_mouse) {

      prev_x = curr_x;
      prev_y = curr_y;
      first_mouse = false;
    }

    float x_offset = curr_x - prev_x;
    float y_offset = prev_y - curr_y; // y-axis goes from bottom to top
    camera.process_mouse_movement(x_offset, y_offset);
  }

  if (left_mouse_btn.is_down) {

    left_mouse_btn.x = curr_x;
    left_mouse_btn.y = curr_y;
    // accumulate - several move events can arrive per frame; update()
    // consumes and resets these once per frame
    left_mouse_btn.x_offset += curr_x - prev_x;
    left_mouse_btn.y_offset += prev_y - curr_y;
  }

  prev_x = curr_x;
  prev_y = curr_y;
}

void Demo::on_mouse_press(int button, int action, int mods) {
  // retrieve cursor coords.
  double cursor_x, cursor_y;
  glfwGetCursorPos(window, &cursor_x, &cursor_y);

  float x = static_cast<float>(cursor_x);
  float y = static_cast<float>(cursor_y);

  // leftMouseButton controls picking/dragging movement
  if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_PRESS) {

    left_mouse_btn.is_down = true;
    left_mouse_btn.x = x;
    left_mouse_btn.y = y;
    left_mouse_btn.x_offset = 0.0f;
    left_mouse_btn.y_offset = 0.0f;

    // raycast happens in update() once projection/view are current
    pick_pending = true;
    apply_cursor_mode();
  }

  // rightMouseButton controls camera/wasd movement
  else if (button == GLFW_MOUSE_BUTTON_RIGHT && action == GLFW_PRESS) {

    right_mouse_btn.is_down = true;
    first_mouse = true;
    apply_cursor_mode();
  }

  // handle release
  else if (action == GLFW_RELEASE) {

    if (button == GLFW_MOUSE_BUTTON_LEFT) {
      left_mouse_btn.is_down = false;
      pick_pending = false;
      end_select(); // any state -> Idle
    }

    else if (button == GLFW_MOUSE_BUTTON_RIGHT) {
      right_mouse_btn.is_down = false;
    }

    apply_cursor_mode();
  }
}

void Demo::add_bounds(float half_extent, float thickness) {
  bounds_size = half_extent;
  bound_faces.clear();

  const glm::vec3 axes[] = {
      {0.0f, 1.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
  for (int i = 0; i < 6; i++) {
    // points into the sandbox
    const glm::vec3 normal = (i < 3) ? axes[i % 3] : -axes[i % 3];
    if (normal.y == -1.0) {
      continue;
    }

    const glm::vec3 along = glm::abs(normal);
    const glm::vec3 half_extents =
        along * (0.5f * thickness) + (1.0f - along) * (half_extent + thickness);

    // unit cube spans [-1, 1]
    auto slab = std::make_shared<Polyhedron>();
    slab->scale(half_extents);
    auto geom = std::make_unique<Geometry>();
    geom->add_child(slab);

    // static - density only feeds mass properties that make_static discards
    glm::vec3 com_offset;
    MassProperties props = geom->finalize(1.0f, com_offset);
    const glm::vec3 centre = -normal * (half_extent + 0.5f * thickness);

    Entity wall(std::make_unique<RigidBody>(props, 1.0f, centre),
                std::move(geom));
    wall.make_static();
    wall.is_visible = false;
    scene.add_entity(std::move(wall));

    bound_faces.emplace_back(normal, -normal * half_extent);
  }
}

void Demo::draw_bounds() {
  for (const Plane &face : bound_faces) {
    // fill the floor only - the walls are border + grid
    const float fill_alpha = (face.normal.y > 0.5f) ? 0.1f : 0.0f;
    debug.draw_plane(face, bounds_size, glm::vec4(1, 1, 1, 1),
                     glm::vec4(1, 1, 1, fill_alpha));
  }
}

int main() {
  Demo gravitas;
  if (!gravitas.init())
    return -1;
  gravitas.run();
  return 0;
}
