#include "contacts.hpp"

#include <algorithm>

namespace sort {
bool by_key(const ImpulseCache &a, const ImpulseCache &b) {
  return a.entity_id < b.entity_id;
}
bool key_less(const ImpulseCache &e, uint64_t key) { return e.entity_id < key; }
} // namespace sort

void ContactCache::warm_start(std::vector<Manifold> &manifolds) {
  if (entries.empty()) {
    return;
  }

  // [first, last) is the cached group for `key` - contacts in a manifold share
  // an entity pair, so the binary search usually runs once per manifold
  uint64_t key = 0;
  auto first = entries.cend(), last = entries.cend();
  bool have_group = false;

  for (auto &m : manifolds) {
    for (size_t i = 0; i < m.size; i++) {
      Contact &c = m.contacts[i];

      // check for existing contact using entity_id of A & B
      if (!have_group || c.entity_id != key) {
        key = c.entity_id;
        have_group = true;
        first = std::lower_bound(entries.cbegin(), entries.cend(), key,
                                 sort::key_less);
        last = first;
        while (last != entries.cend() && last->entity_id == key) {
          ++last;
        }
      }
      if (first == last) {
        continue;
      }

      const ImpulseCache *match = nullptr;

      // 1. Exact topological match
      for (auto it = first; it != last; ++it) {
        if (it->child_id == c.child_id && it->feature_id == c.feature_id) {
          match = &*it;
          break;
        }
      }

      // 2. Proximity fallback - for quadrics with no features
      if (!match) {
        float best_dist_sq = MATCH_THRESHOLD_SQ;
        for (auto it = first; it != last; ++it) {
          if (it->child_id != c.child_id) {
            continue;
          }
          glm::vec3 d = c.local_proximity - it->local_proximity;
          float dist_sq = glm::dot(d, d);
          if (dist_sq < best_dist_sq) {
            best_dist_sq = dist_sq;
            match = &*it;
          }
        }
      }

      if (match) {
        c.normal_impulse = match->norm_impulse;
        c.tangent_impulse[0] = match->tangent_impulse[0];
        c.tangent_impulse[1] = match->tangent_impulse[1];
      }
    }
  }
}

void ContactCache::update(const std::vector<Manifold> &manifolds) {
  entries.clear();
  for (const auto &m : manifolds) {
    for (size_t i = 0; i < m.size; i++) {
      const Contact &c = m.contacts[i];
      if (c.normal_impulse == 0.0f) {
        continue;
      }

      entries.push_back(ImpulseCache{
          c.entity_id,
          c.child_id,
          c.feature_id,
          c.normal_impulse,
          {c.tangent_impulse[0], c.tangent_impulse[1]},
          c.local_proximity,
      });
    }
  }

  // only grouping by key matters - (child_id, feature_id) is unique within a
  // pair, so order inside a group is irrelevant. std::sort, not stable_sort:
  // the latter allocates a temp buffer every call
  if (!std::is_sorted(entries.begin(), entries.end(), sort::by_key)) {
    std::sort(entries.begin(), entries.end(), sort::by_key);
  }
}
