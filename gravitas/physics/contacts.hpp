#pragma once

#include "rigid_body.hpp"
#include <cstdint>
#include <glm/glm.hpp>
#include <memory>
#include <unordered_map>
#include <vector>

struct Contact {
  glm::vec3 position = glm::vec3(0.0f);
  glm::vec3 normal = glm::vec3(0.0f);

  // contact point in the local space of the pair routine's first argument
  // (body A, or B if the pair was swapped) — warm start proximity key
  glm::vec3 local_proximity = glm::vec3(0.0f);

  float penetration = 0.0f;
  float normal_impulse = 0.0f;
  float tangent_impulse[2] = {};

  // collision key
  uint64_t entity_id = 0;  // entity pair key: pack_id(A.id, B.id)
  uint32_t child_id = 0;   // primitive pair key: (child(A) << 16) | child(B))
  uint64_t feature_id = 0; // FeaturePair key / edge pair; 0 for quadrics

  Contact() = default;
};

struct Manifold {
  RigidBody *a;
  RigidBody *b;

  glm::vec3 normal = glm::vec3(0.0f);
  Contact contacts[4] = {}; // only need 4 contacts MAX
  size_t size = 0;
};

struct ImpulseCache {
  uint64_t entity_id;  // entity pair key - ContactCache sort key
  uint32_t child_id;   // primitive pair key
  uint64_t feature_id; // topological key for exact feature matching
  float norm_impulse;
  float tangent_impulse[2];
  glm::vec3 local_proximity; // local-space distance fallback for quadrics
};

// Stores accumulated contact impulses from the previous frame, keyed by
// entity_id. Only contacts with the same child_id are candidates. Matching
// priority: (1) exact feature_id, (2) proximity on local_proximity.
//
// Flat buffer sorted by entity_id: clear() keeps capacity, so there are no
// per-frame allocations once the contact count has peaked.
class ContactCache {
  std::vector<ImpulseCache> entries;

  // Proximity threshold used only when exact vertex_id match fails.
  static constexpr float MATCH_THRESHOLD_SQ = 0.04f; // (0.2 m)^2

public:
  void warm_start(std::vector<Manifold> &manifolds);
  void update(const std::vector<Manifold> &manifolds);
};
