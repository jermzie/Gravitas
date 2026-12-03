#pragma once

#include <chrono>
#include <glm/glm.hpp>

#include <algorithm>

#include "aabb.hpp"
#include "broadphase.hpp"
#include "config.hpp"
#include "constraint_solver.hpp"
#include "entity.hpp"
#include "narrowphase.hpp"
#include "plane.hpp"
#include "render_debug.hpp"
#include "rigid_body.hpp"
#include "thread_manager.hpp"

class PhysicsEngine {
private:
  RenderDebug *debug = nullptr;
  Narrowphase sat;
  Broadphase bvh;
  ContactCache cache;
  ThreadManager tm;

  int next_id = 0;
  std::unordered_map<int, int> id2idx_map;

  // per-pair narrowphase output for the multithreaded path - kept as a member
  // so the inner vectors' capacity is reused across frames
  std::vector<std::vector<Manifold>> pair_contacts;

public:
  // per-phase cost of step() in ms, EMA-smoothed so the GUI is readable
  struct Timing {
    float integrate = 0.0f;
    float broadphase = 0.0f;
    float narrowphase = 0.0f;
    float warmstart = 0.0f;
    float solver = 0.0f;
    float cache_update = 0.0f;
    float positions = 0.0f;
    float total = 0.0f;
  } timings;

  // public so the GUI can tune iteration counts live
  ConstraintSolver solver;

  bool enable_multithreading = true;
  bool enable_warm_start = true;
  bool enable_impulse_accum = true;
  bool enable_pos_correction = true;

  PhysicsEngine() {
    tm.init();
    entities.reserve(256);
  }
  void set_debugger(RenderDebug *debug) { this->debug = debug; }

  std::vector<Entity> entities;
  std::vector<std::pair<int, int>> potential_collisions;
  std::vector<Manifold> contacts;

  void step(float dt);

  // world-space closest-hit ray query - idx is the hit entity's index into
  // `entities` (not its id)
  bool raycast(const Ray &ray, size_t &idx, RayHit &hit);
  void add_entity(Entity &&entity);
  void remove_entity(int id);
  void remove_all_entities();
};
