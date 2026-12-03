#pragma once

#include <glad/glad.h>

#include <GLFW/glfw3.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

// Rendering
#include "camera.hpp"
#include "model.hpp"
#include "render.hpp"
#include "shader.hpp"

// Debugging
#include "debug.hpp"
#include "gui.hpp"

// Physics
#include "entity.hpp"
#include "physics_engine.hpp"
#include "rigid_body.hpp"

#include "plane.hpp"
#include "ray.hpp"

class Demo {
public:
  Demo(unsigned int width = 800, unsigned int height = 800)
      : window_width(static_cast<int>(width)),
        window_height(static_cast<int>(height)), fb_width(window_width),
        fb_height(window_height) {

    prev_x = width / 2.0f;
    prev_y = height / 2.0f;
  }
  ~Demo() {
    gui.shutdown();
    glfwTerminate();
  }

  bool init();
  void run();

private:
  // window & context
  GLFWwindow *window = nullptr;
  const char *glsl_version = "#version 330 core";
  int window_width, window_height;
  int fb_width, fb_height;

  // timing
  float fixed_dt = 1.0f / 60.0f; // 60 steps per second
  float dt = 0.0f;
  float curr_frame = 0.0f;
  float prev_frame = 0.0f;

  // camera & input
  Camera camera{glm::vec3(0.0f, -25.0f, 50.0f)}; // initial camera pos.
  bool first_mouse = true;                       // initial mouse jittering
  float prev_x, prev_y;                          // previous mouse pos.

  // temp props
  MassProperties temp;

  // mouse picking/dragging
  struct MouseState {
    bool is_down = false;
    float x, y, x_offset, y_offset;
  } left_mouse_btn, right_mouse_btn;

  // grab state machine - left press on a body enters Translate, holding Ctrl
  // switches to Rotate, left release returns to Idle
  enum class Select { IDLE, TRANSLATE, ROTATE };
  Select select_state = Select::IDLE;
  int select_entity = -1;    // valid iff select_state != Select::IDLE
  bool pick_pending = false; // raycast once on the frame after a left press
  bool reanchor = false; // drag plane/anchor must be rebuilt before dragging
  Plane drag_plane;
  glm::vec3 old_position; // last grab point on drag_plane

  // inner faces of the sandbox slabs - render only, collision goes through the
  // slab entities themselves
  std::vector<Plane> bound_faces;
  float bounds_size = 0.0f;

  // Physics
  PhysicsEngine scene;
  Gui gui;
  DemoDebug debug;
  ModelCache render_cache;

  // shaders
  Shader picking_shader;
  Shader outline_shader;
  Shader lighting_shader;
  Shader default_shader;

  // Spectral-10 color palette (OpenGL color range 0.0 - 1.0)
  // https://loading.io/color/feature/Spectral-10/
  glm::vec4 color_palette[10] = {
      {glm::vec3(158, 1, 66) / 255.0f, 1.0f},
      {glm::vec3(213, 62, 79) / 255.0f, 1.0f},
      {glm::vec3(244, 109, 67) / 255.0f, 1.0f},
      {glm::vec3(253, 174, 97) / 255.0f, 1.0f},
      {glm::vec3(254, 224, 139) / 255.0f, 1.0f},
      {glm::vec3(230, 245, 152) / 255.0f, 1.0f},
      {glm::vec3(171, 221, 164) / 255.0f, 1.0f},
      {glm::vec3(102, 194, 165) / 255.0f, 1.0f},
      {glm::vec3(50, 136, 189) / 255.0f, 1.0f},
      {glm::vec3(94, 79, 162) / 255.0f, 1.0f},
  };

  // camera transformations
  glm::mat4 projection{1.0f}; // update() may skip it while minimised
  glm::mat4 view{1.0f};

  // initialization
  bool init_glfw();
  bool init_glad();
  void init_callbacks();
  void init_scene();

  // main loop
  void process_inputs();
  void update();
  void render();

  // sandbox walls as 6 static, invisible box slabs with inner faces at
  // +-half_extent
  void add_bounds(float half_extent = 50.0f, float thickness = 10.0f);
  void draw_bounds();

  // grab state machine
  void start_select(size_t idx, const RayHit &hit);
  void set_select_state(Select mode);
  void end_select();
  void apply_cursor_mode();

  // recover the Demo bound to a window via glfwSetWindowUserPointer
  static Demo *cast(GLFWwindow *w) {
    return static_cast<Demo *>(glfwGetWindowUserPointer(w));
  }

  // callback handlers - routed from GLFW by lambdas in init_callbacks()
  void on_frame_buf(int width, int height);
  void on_window_size(int width, int height);
  void on_scroll(double xoffset, double yoffset);
  void on_key(int key, int scancode, int action, int mods);
  void on_mouse_move(double xpos, double ypos);
  void on_mouse_press(int button, int action, int mods);
};
