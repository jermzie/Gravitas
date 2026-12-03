#pragma once

#include "collide.hpp"

using col::CollideProperties;
using col::pack_id;

/*
Box2D Lite-style feature pair - store the polygon edges entering/leaving
clip vertex.

Every edge of the clipped incident polygon either is an incident-face half-edge
(inc) or runs along a reference-face side plane (ref), so exactly one of
in_ref/in_inc and one of out_ref/out_inc is set.

ref/inc indices name edges on whichever body holds the reference face, so the
key also records which one that was - otherwise a reference flip A <-> B
reuses the same key for a different point (identical meshes share
numbering) and the cache warmstarts it with the wrong impulse.
*/
struct FeaturePair {
  // 15-bit indices - bit 63 of the key is the ref-on-B flag
  static constexpr uint16_t NO_EDGE = 0x7FFF;
  static constexpr uint64_t REF_IS_B_FLAG = 1ull << 63;

  uint16_t in_ref = NO_EDGE;
  uint16_t out_ref = NO_EDGE;
  uint16_t in_inc = NO_EDGE;
  uint16_t out_inc = NO_EDGE;

  // in_ref == out_ref never happens for a real vertex, so the upper 32 bits
  // are never zero - face keys can't collide with edge-contact keys (< 2^32)
  uint64_t key(bool ref_is_b) const {
    return (ref_is_b ? REF_IS_B_FLAG : 0ull) |
           (static_cast<uint64_t>(in_ref) << 48) |
           (static_cast<uint64_t>(out_ref) << 32) |
           (static_cast<uint64_t>(in_inc) << 16) |
           static_cast<uint64_t>(out_inc);
  }
};

struct ClipVertex {
  glm::vec3 pos_world;
  FeaturePair fp;
};

inline uint16_t get_edge_id(size_t half_edge) {
  assert(half_edge < FeaturePair::NO_EDGE);
  return static_cast<uint16_t>(half_edge);
}

struct CollideFace {
  float separation = 0.0f;
  size_t face = 0;

  CollideFace() = default;
  CollideFace(float separation, size_t index)
      : separation(separation), face(index) {}
};

struct CollideEdge {
  float separation = 0.0f;
  std::pair<size_t, size_t> edges = {0, 0};
  glm::vec3 axis = glm::vec3(0.0f); // B's geometry-space, pointing A -> B

  CollideEdge() = default;
  CollideEdge(float separation, std::pair<size_t, size_t> indices,
              glm::vec3 axis)
      : separation(separation), edges(indices), axis(axis) {}
};

struct ContactFace {
  const CollideProperties *ref, *inc;
  size_t ref_face;
};

constexpr float EPSILON = 1e-6f;

// SAT axis bias: an axis must beat the preferred one by this margin before it
// is chosen, so float noise between near-equal axes (e.g. parallel edges of a
// yawed stacked box) can't flip the contact type or reference face every frame.
constexpr float FACE_BIAS_REL = 0.02f; // fraction of penetration depth
constexpr float FACE_BIAS_ABS =
    0.0025f; // metres (~half the solver's 5 mm slop)

inline float bias_tolerance(float separation) {
  return FACE_BIAS_REL * std::abs(separation) + FACE_BIAS_ABS;
}

namespace sat {

CollideFace poly2_face_normals(const CollideProperties &a,
                               const CollideProperties &b,
                               const glm::mat4 &a2b_xfrm);
CollideEdge poly2_edge_cross(const CollideProperties &a,
                             const CollideProperties &b,
                             const glm::mat4 &a2b_xfrm);

Manifold create_face_contact(const CollideProperties &a,
                             const CollideProperties &b, const CollideFace &fa,
                             const CollideFace &fb);
Manifold create_edge_contact(const CollideProperties &a,
                             const CollideProperties &b,
                             const CollideEdge &eab);

bool is_minkowski_face(const glm::vec3 &a, const glm::vec3 &b,
                       const glm::vec3 &c, const glm::vec3 &d);
glm::vec3 find_support_point(glm::vec3 axis, const HalfEdgeMesh &mesh);

size_t find_incident_face(const glm::vec3 &ref_norm_world,
                          const CollideProperties &inc);
ContactFace bias_reference_face(const CollideProperties &a,
                                const CollideProperties &b,
                                const CollideFace &fa, const CollideFace &fb);

void clip_against_reference_face(std::vector<ClipVertex> &polygon,
                                 const HalfEdgeMesh &ref_mesh,
                                 const glm::mat4 &ref_transform,
                                 const HalfEdgeMesh::Face &ref_face,
                                 const Plane &ref_plane);
std::vector<ClipVertex>
clip_polygon_against_plane(const std::vector<ClipVertex> &polygon,
                           const Plane &plane, uint16_t clip_id);

std::vector<Contact> reduce_manifold(std::vector<Contact> contacts,
                                     glm::vec3 ref_norm);
float get_signed_triangle_area(const glm::vec3 &a, const glm::vec3 &b,
                               const glm::vec3 &c, const glm::vec3 &normal);

} // namespace sat

namespace helper {

glm::vec3 closest_point_on_segment(const glm::vec3 &p, const glm::vec3 &q,
                                   const glm::vec3 &x);
glm::vec3 closest_point_on_face(const HalfEdgeMesh &mesh,
                                const HalfEdgeMesh::Face &face,
                                const glm::vec3 &x);

} // namespace helper

// dispatch table guarantees prim is a Polyhedron
inline const HalfEdgeMesh &body_mesh(const CollideProperties &s) {
  return static_cast<const Polyhedron *>(s.prim)->get_geom_mesh();
}
