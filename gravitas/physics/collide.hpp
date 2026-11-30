#pragma once

#include <cstddef>
#include <cstdint>
#include <glm/glm.hpp>

#include "contacts.hpp"
#include "primitive.hpp"
#include "transform.hpp"

/*
  @brief Collision pair functions between two child primitives.
  - CollideFn expects ordering: type(a) <= type(b)
  - Narrowphase::collide reads primitive type and swaps automatically
  */

namespace col {

struct CollideProperties {
  const Primitive *prim; // owned by the entity's Geometry parent object
  const Transform *xfrm; // RigidBody dynamic_xfrm object
  size_t entity_id;
  size_t child_idx; // within Geometry parent's `children` vector
};

using CollideFn = bool (*)(Manifold &, const CollideProperties &,
                           const CollideProperties &);

// Packs two `entity_id` into a single uint64 (upper | lower).
inline uint64_t pack_id(uint32_t upper, uint32_t lower) {
  return (static_cast<uint64_t>(upper) << 32) | static_cast<uint64_t>(lower);
}

// one-point manifold - normal B -> A, quadric contacts carry no topology id
inline void create_quadric_contact(Manifold &m, const CollideProperties &a,
                                   const CollideProperties &b,
                                   glm::vec3 position, glm::vec3 normal,
                                   float depth) {
  Contact &c = m.contacts[0];
  c.position = position;
  c.normal = normal;
  c.penetration = depth;
  c.entity_id = pack_id(static_cast<uint32_t>(a.entity_id),
                        static_cast<uint32_t>(b.entity_id));
  c.feature_id = 0; // no topology - warm start matches on a_pos_local
  c.local_proximity =
      glm::vec4(a.xfrm->get_inverse_matrix() * glm::vec4(position, 1.0f));

  m.normal = normal;
  m.size = 1;
}

// sphere child resolved to world-space
struct CollideSphere {
  glm::vec3 centre;
  float radius;
};

// collide_quadric.cpp - collision table guarantees prim is a Sphere
CollideSphere sphere_cast(const CollideProperties &s);

bool poly2(Manifold &m, const CollideProperties &a, const CollideProperties &b);
bool poly_sphere(Manifold &m, const CollideProperties &a,
                 const CollideProperties &b);
bool sphere2(Manifold &m, const CollideProperties &a,
             const CollideProperties &b);

// TODO:
bool frustum2(Manifold &m, const CollideProperties &a,
              const CollideProperties &b);
bool poly_frustum(Manifold &m, const CollideProperties &a,
                  const CollideProperties &b);
bool sphere_frustum(Manifold &m, const CollideProperties &a,
                    const CollideProperties &b);
bool capsule2(Manifold &m, const CollideProperties &a,
              const CollideProperties &b);
bool poly_capsule(Manifold &m, const CollideProperties &a,
                  const CollideProperties &b);
bool sphere_capsule(Manifold &m, const CollideProperties &a,
                    const CollideProperties &b);

} // namespace col
