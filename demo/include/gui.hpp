#pragma once

#include <glad/glad.h>

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#include "debug.hpp"
#include "physics_engine.hpp"
#include "rigid_body.hpp"
#include "shader.hpp"

class Gui {
private:
  PhysicsEngine *scene = nullptr;
  bool pause = true;
  bool vsync = true; // match glfwSwapInterval() in Demo::init

public:
  void init(GLFWwindow *window, const char *glsl_version) {
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO &io = ImGui::GetIO();
    // io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;

    // platform-specific bindings
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init(glsl_version);

    // dark mode
    ImGui::StyleColorsDark();
  }

  void new_frame() {
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();
  }

  void render() {
    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
  }

  void demo_menu(PhysicsEngine *scene = nullptr) {}

  // menu for selecting and editing rigid body properties
  void drop_down_menu(PhysicsEngine *scene = nullptr) {}

  void set_physics_engine(PhysicsEngine *scene = nullptr) {
    this->scene = scene;
  }

  bool pause_scene() { return pause; }

  virtual void update() {

    ImGui::Begin("Scene Editor"); // Create a window called "Hello, world!" and
                                  // append into it.

    ImGui::Text("Application average %.3f ms/frame (%.1f FPS)",
                1000.0f / ImGui::GetIO().Framerate, ImGui::GetIO().Framerate);

    if (scene != nullptr) {
      ImGui::Text("Broadphase Collision Pairs: %ld",
                  scene->potential_collisions.size());
      ImGui::Text("Narrowphase Contact Manifolds: %ld", scene->contacts.size());

      const auto &t = scene->timings;
      ImGui::Text("Step %.3f ms", t.total);
      ImGui::Text("  integrate   %.3f ms", t.integrate);
      ImGui::Text("  broadphase  %.3f ms", t.broadphase);
      ImGui::Text("  narrowphase %.3f ms", t.narrowphase);
      ImGui::Text("  warmstart   %.3f ms", t.warmstart);
      ImGui::Text("  solver      %.3f ms", t.solver);
      ImGui::Text("  cache write %.3f ms", t.cache_update);
      ImGui::Text("  positions   %.3f ms", t.positions);

      ImGui::Checkbox("Multithreading", &scene->enable_multithreading);
      // frame counter is pinned to the refresh rate while vsync is on
      if (ImGui::Checkbox("VSync", &vsync)) {
        glfwSwapInterval(vsync ? 1 : 0);
      }

      ImGui::Checkbox("Warmstart", &scene->enable_warm_start);
      ImGui::Checkbox("Impulse Accumulation", &scene->enable_impulse_accum);
      ImGui::Checkbox("Position Correction", &scene->enable_pos_correction);
      ImGui::SliderInt("Velocity Iterations",
                       &scene->solver.velocity_iterations, 1, 30);
      ImGui::SliderInt("Position Iterations",
                       &scene->solver.position_iterations, 0, 30);
      ImGui::Checkbox("Pause/Resume Scene", &pause);

      drop_down_menu(scene);
    }

    ImGui::End();
  }

  void shutdown() {
    // Cleanup
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
  }
};
