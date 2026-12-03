#include "physics_engine.hpp"
#include "entity.hpp"
#include "narrowphase.hpp"

/*
Physics Loop
1. Integration - update dynamics
2. Broadphase - query potential collisions
3. Narrowphase - collision detection & contact generation
4. Solver - resolve constraints
5. Position Correction
*/
void PhysicsEngine::step(float dt) {
  using clock = std::chrono::high_resolution_clock;

  // 1. Integration
  // --------------
  auto t0 = clock::now();
  for (const auto &e : entities) {
    if (!e.is_static && !e.is_dragging && !e.is_rotating) {
      e.body->integrate_velocities(dt);

      // Reset here so bodies that lose contact this frame don't carry stale
      // pseudo velocity from the previous frame into integrate_positions.
      e.body->psuedo_lin_velocity = glm::vec3(0.0f);
      e.body->psuedo_ang_velocity = glm::vec3(0.0f);
    }
  }

  // 2. Broadphase
  // -------------
  auto t1 = clock::now();

  auto get_aabb = [&](int id) {
    return entities[id2idx_map.at(id)].get_aabb();
  };
  potential_collisions = bvh.update(get_aabb);

  // 3. Narrowphase
  // --------------
  auto t2 = clock::now();

  auto get_entity = [&](int id) -> Entity & {
    return entities[id2idx_map.at(id)];
  };

  // rebuild contacts every frame
  contacts.clear();

  if (enable_multithreading) {
    // One output slot per pair so workers never share a vector, and merging
    // in pair order keeps contacts identical to the serial path.
    pair_contacts.resize(potential_collisions.size());

    tm.submit_batch_blocking(potential_collisions.size(), [&](size_t i) {
      auto [id_a, id_b] = potential_collisions[i];
      pair_contacts[i].clear();
      sat.collide(pair_contacts[i], get_entity(id_a), get_entity(id_b));
    });

    for (const auto &out : pair_contacts) {
      contacts.insert(contacts.end(), out.begin(), out.end());
    }
  } else {
    for (auto [id_a, id_b] : potential_collisions) {
      sat.collide(contacts, get_entity(id_a), get_entity(id_b));
    }
  }

  auto t3 = clock::now();

  // 3a. Warmstart - match current frame contacts to previous
  if (enable_warm_start) {
    cache.warm_start(contacts);
  }

  auto t4 = clock::now();

  // 4. Solver - solve velocity constraints
  solver.build_constraints(contacts);
  solver.solve_constraints(dt);

  if (enable_impulse_accum) {
    solver.write_back(contacts);
  }

  auto t5 = clock::now();

  if (enable_warm_start) {
    cache.update(contacts);
  }

  auto t6 = clock::now();

  // 5. Correct positional errors (sequential impulse doesn't care)
  // held bodies are positioned kinematically by drag()/rotate() - their
  // velocity is only carried for the solver and for throw-on-release
  for (const auto &e : entities) {
    if (!e.is_static && !e.is_dragging) {
      e.body->integrate_positions(dt, enable_pos_correction);
    }
  }

  auto t7 = clock::now();

  auto smooth = [](float &avg, clock::time_point from, clock::time_point to) {
    const float ms =
        std::chrono::duration<float, std::milli>(to - from).count();
    avg = 0.9f * avg + 0.1f * ms;
  };
  smooth(timings.integrate, t0, t1);
  smooth(timings.broadphase, t1, t2);
  smooth(timings.narrowphase, t2, t3);
  smooth(timings.warmstart, t3, t4);
  smooth(timings.solver, t4, t5);
  smooth(timings.cache_update, t5, t6);
  smooth(timings.positions, t6, t7);
  smooth(timings.total, t0, t7);
}

bool PhysicsEngine::raycast(const Ray &ray, size_t &idx, RayHit &hit) {

  // callback fnc
  auto on_leaf = [&](int id, float t_max) {
    const Entity &entity = entities[id2idx_map.at(id)];
    // static bodies (sandbox slabs) aren't pickable - let rays pass through
    if (entity.is_static) {
      return RayHit{};
    }
    return entity.raycast(ray, t_max);
  };

  int id;
  if (!bvh.raycast(ray, on_leaf, id, hit)) {
    return false;
  }
  idx = id2idx_map.at(id);
  return true;
}

void PhysicsEngine::add_entity(Entity &&entity) {
  int id = next_id++;
  int idx = entities.size();
  id2idx_map[id] = idx;

  entity.id = id;
  entities.push_back(std::move(entity));
  bvh.insert(entities.back().get_aabb(), id);

  CLOGI("ADDED ENTITY - ID: %d", id);
}

// Swap and pop to avoid shifting elements
void PhysicsEngine::remove_entity(int id) {
  int idx = id2idx_map[id];
  int last_idx = entities.size() - 1;

  if (idx != last_idx) {

    std::swap(entities[idx], entities[last_idx]); // Swap with last body
    id2idx_map[entities[idx].id] = idx; // Update swapped body's index in map
  }

  entities.pop_back();
  id2idx_map.erase(id);
  bvh.remove(id);
}

void PhysicsEngine::remove_all_entities() { entities.clear(); }
