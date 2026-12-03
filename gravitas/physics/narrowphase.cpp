#include "narrowphase.hpp"
#include "aabb.hpp"
#include "contacts.hpp"
#include "render_debug.hpp"
#include <atomic>
#include <utility>

using col::CollideFn;
using col::CollideProperties;

// collide_fn(b, a) - flip output so manifold normal points B -> A (consistency)
static void flip_manifold(Manifold &m) {
  m.normal = -m.normal;
  for (size_t i = 0; i < m.size; i++) {
    Contact &c = m.contacts[i];
    c.normal = -c.normal;
  }
}

const CollideFn Narrowphase::collide_matrix[PRIM_COUNT][PRIM_COUNT] = {
    // POLYHEDRON
    {col::poly2, col::poly_sphere, col::poly_frustum, col::poly_capsule},
    // SPHERE
    {nullptr, col::sphere2, col::sphere_frustum, col::sphere_capsule},
    // FRUSTUM
    {nullptr, nullptr, col::frustum2, nullptr},
    // CAPSULE
    {nullptr, nullptr, nullptr, col::capsule2},
};

bool Narrowphase::collide(std::vector<Manifold> &out, const Entity &a,
                          const Entity &b) {

  // neither entity can move - contacts are useless
  if (a.is_static && b.is_static) {
    return false;
  }

  const Transform &a_xfrm = a.body->get_dynamic_xfrm();
  const Transform &b_xfrm = b.body->get_dynamic_xfrm();
  const auto &ca = a.geom->get_children();
  const auto &cb = b.geom->get_children();

  std::vector<std::pair<CollideProperties, CollideProperties>> primitive_pairs;
  for (size_t i = 0; i < ca.size(); i++) {
    for (size_t j = 0; j < cb.size(); j++) {
      // query colliding pairs between all child primitives

      AABB a_world = transform_arvo(ca[i]->geom_aabb(), a_xfrm.get_matrix());
      AABB b_world = transform_arvo(cb[j]->geom_aabb(), b_xfrm.get_matrix());
      if (aabb_intersect(a_world, b_world)) {
        // cheap AABB test

        CollideProperties a_prim = {ca[i].get(), &a_xfrm, a.id, i};
        CollideProperties b_prim = {cb[j].get(), &b_xfrm, b.id, j};
        primitive_pairs.push_back({a_prim, b_prim});
      }
    }
  }

  // out might hold manifolds from earlier pairs - only draw this call's
  const size_t first_new = out.size();

  bool collides = false;
  for (const auto &[pa, pb] : primitive_pairs) {
    PrimitiveType a_type = pa.prim->get_type();
    PrimitiveType b_type = pb.prim->get_type();

    // get collision function pointer
    const bool swap = a_type > b_type;
    CollideFn collide_fn =
        swap ? collide_matrix[b_type][a_type] : collide_matrix[a_type][b_type];

    // invalid function pointer
    if (!collide_fn) {
      static std::atomic_bool warned = false;
      if (!warned) {
        CLOGW("Narrowphase: unsupported primitive pair (%d, %d) - skipping",
              a_type, b_type);
        warned = true;
      }
      continue;
    }

    // expensive collision test
    Manifold m;
    bool hit = swap ? collide_fn(m, pb, pa) : collide_fn(m, pa, pb);
    if (hit) {
      if (swap) {
        // enforce normal points B -> A
        flip_manifold(m);
      }

      // warm start key - keeps child pairs of the same two entities apart
      const uint32_t child_id =
          (static_cast<uint32_t>(pa.child_idx & 0xFFFF) << 16) |
          static_cast<uint32_t>(pb.child_idx & 0xFFFF);
      for (size_t i = 0; i < m.size; i++) {
        m.contacts[i].child_id = child_id;
      }
      m.a = a.body.get();
      m.b = b.body.get();
      out.push_back(m);
      collides = true;
    }
  }

  if (debug) {
    // draw contact points
    for (size_t k = first_new; k < out.size(); k++) {
      for (size_t i = 0; i < out[k].size; i++) {
        debug->draw_vertex(out[k].contacts[i].position,
                           glm::vec4(1.0f, 0.9f, 0.0f, 1.0f),
                           RenderDebug::OVERLAY);
      }
    }
  }

  return collides;
}
