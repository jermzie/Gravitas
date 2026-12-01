#pragma once
#include <glad/glad.h>

#include <GLFW/glfw3.h>
#include <glm/glm.hpp>

#include <cstddef>

#include "render_debug.hpp"
#include "shader.hpp"

// OpenGL backend for debugger - uploads & draws the buffered geometry

class DemoDebug : public RenderDebug {
private:
  unsigned int vao, vbo;
  Shader debug_shader;

public:
  void init() {
    glGenVertexArrays(1, &vao);
    glGenBuffers(1, &vbo);

    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);

    // Position attribute
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(DebugVertex),
                          (void *)0);

    // Color attribute
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(DebugVertex),
                          (void *)offsetof(DebugVertex, color));

    glBindVertexArray(0);

    debug_shader.init("debug.vert", "debug.frag");
  }

  // Draws every layer in enum order (BACKGROUND -> WORLD -> OVERLAY).
  // Call after the scene pass so depth-tested layers are occluded by entities.
  void render(const glm::mat4 &view, const glm::mat4 &projection,
              const glm::mat4 &model) {

    // per-frame state - shared by all layers
    debug_shader.use();
    debug_shader.set_mat4("view", view);
    debug_shader.set_mat4("projection", projection);
    debug_shader.set_mat4("model", model);

    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glLineWidth(2.0f);
    glPointSize(5.0f);

    // debug geometry never writes depth - translucent fills can't hide
    // anything drawn after them
    glDepthMask(GL_FALSE);
    glDepthFunc(GL_LEQUAL);

    for (size_t i = 0; i < NUM_LAYERS; i++) {
      const DebugLayer &layer = layers[i];

      if (layer.lines.empty() && layer.points.empty() &&
          layer.triangles.empty()) {
        continue; // Nothing to draw
      }

      // per-layer state
      switch (static_cast<Layer>(i)) {
      case BACKGROUND:
        glEnable(GL_DEPTH_TEST);
        debug_shader.set_float("depth_bias", 0.0f);
        break;
      case WORLD:
        glEnable(GL_DEPTH_TEST);
        debug_shader.set_float("depth_bias", WORLD_DEPTH_BIAS);
        break;
      case OVERLAY:
      default:
        glDisable(GL_DEPTH_TEST);
        debug_shader.set_float("depth_bias", 0.0f);
        break;
      }

      // fills first so they never tint this layer's lines/points
      upload_and_draw(layer.triangles, GL_TRIANGLES);
      upload_and_draw(layer.lines, GL_LINES);
      upload_and_draw(layer.points, GL_POINTS);
    }

    // restore scene defaults (see Demo::init)
    glBindVertexArray(0);
    glDisable(GL_BLEND);
    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LESS);
    glEnable(GL_DEPTH_TEST);
  }

private:
  // NDC depth offset for WORLD lines - raise if AABB edges flicker on box faces
  static constexpr float WORLD_DEPTH_BIAS = 1e-4f;

  size_t vbo_capacity = 0; // in vertices

  // expects vao/vbo bound - reallocates only when the buffer has to grow
  void upload_and_draw(const std::vector<DebugVertex> &verts, GLenum mode) {
    if (verts.empty()) {
      return;
    }

    if (verts.size() > vbo_capacity) {
      vbo_capacity = verts.size() * 2;
      glBufferData(GL_ARRAY_BUFFER, vbo_capacity * sizeof(DebugVertex), nullptr,
                   GL_DYNAMIC_DRAW);
    }

    glBufferSubData(GL_ARRAY_BUFFER, 0, verts.size() * sizeof(DebugVertex),
                    verts.data());
    glDrawArrays(mode, 0, static_cast<GLsizei>(verts.size()));
  }
};
