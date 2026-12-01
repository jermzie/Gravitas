#pragma once

#include <glm/glm.hpp>

#include <vector>

/*
  Renderer-agnostic triangle mesh. Plain CPU data - renderer uploads it however
  it likes (refer to demo/include/render.hpp for the OpenGL backend).
 */

struct RenderVertex {
  glm::vec3 position;
  glm::vec3 normal;
  glm::vec2 uv;
};

struct RenderMesh {
  std::vector<RenderVertex> vertices;
  std::vector<unsigned int> indices; // triangle list
};
