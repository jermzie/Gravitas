#pragma once

#include <glm/glm.hpp>

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "debug.hpp"
#include "entity.hpp"
#include "mesh.hpp"
#include "model.hpp"
#include "primitive.hpp"
#include "render_mesh.hpp"
#include "shader.hpp"

/*
  Maps physic engine primitives to render models.
  - procedurally-defined primitives lazily re-uploads primitive's RenderMesh
  - primitives built from imported files upload Model file directly
 */

class ModelCache {
private:
  struct Upload {
    std::weak_ptr<const RenderMesh> source; // detects address reuse
    std::shared_ptr<Model> model;
  };

  std::unordered_map<const Primitive *, std::shared_ptr<Model>> overrides;
  std::unordered_map<const RenderMesh *, Upload> uploads;

  static std::shared_ptr<Model> upload(const RenderMesh &mesh) {
    std::vector<Vertex> vertices(mesh.vertices.size());
    for (size_t i = 0; i < vertices.size(); ++i) {
      vertices[i] = Vertex{};
      vertices[i].position = mesh.vertices[i].position;
      vertices[i].normal = mesh.vertices[i].normal;
      vertices[i].texture_coordinates = mesh.vertices[i].uv;
    }
    return std::make_shared<Model>(Model({Mesh(vertices, mesh.indices)}));
  }

public:
  // draw `prim` with `model` instead of its RenderMesh
  void set_model(const Primitive *prim, std::shared_ptr<Model> model) {
    overrides[prim] = std::move(model);
  }

  // null if the primitive has neither an override nor a surface
  Model *get(const Primitive &prim) {
    if (auto it = overrides.find(&prim); it != overrides.end()) {
      return it->second.get();
    }

    const auto &surface = prim.get_base_surface();
    if (!surface) {
      return nullptr;
    }

    Upload &entry = uploads[surface.get()];
    if (!entry.model || entry.source.expired()) {
      entry.source = surface;
      entry.model = upload(*surface);
    }
    return entry.model.get();
  }
};

// draws each child at (parent * child local_xfrm), uploaded to `uniform` -
// for a gWVP-style shader, pass projection * view * body matrix as parent
inline void draw_entity(ModelCache &cache, const Entity &entity, Shader &shader,
                        const glm::mat4 &parent,
                        const std::string &uniform = "model",
                        DemoDebug *debug = nullptr) {

  // base surface is untransformed - place it in the geometry frame, then the
  // parent (body) frame, same chain the raycast inverts
  for (const auto &child : entity.geom->get_children()) {

    if (debug) {
      debug->draw_aabb(transform_arvo(child->geom_aabb(), parent),
                       glm::vec4(1.0f, 0.5f, 0.0f, 1.0f));
    }

    if (Model *model = cache.get(*child)) {
      shader.set_mat4(uniform, parent * child->get_local_xfrm().get_matrix());
      model->draw(shader);
    }
  }
}
