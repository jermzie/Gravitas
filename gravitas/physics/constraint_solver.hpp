#pragma once

#include <algorithm>
#include <vector>

#include "contacts.hpp"
#include "rigid_body.hpp"

#define GLM_ENABLE_EXPERIMENTAL
#include <glm/gtx/matrix_cross_product.hpp> // glm::matrixCross3()
#include <glm/gtx/norm.hpp>                 // glm::length2()

typedef enum {
  CONTACT,
  FRICTION,
  DISTANCE,
  HINGE,
  PRISMATIC,
  BALL_SOCKET,
} ConstraintType;

template <int n> class Constraint {
public:
  struct Jacobian {
    glm::vec3 va = glm::vec3(0.0f);
    glm::vec3 wa = glm::vec3(0.0f);
    glm::vec3 vb = glm::vec3(0.0f);
    glm::vec3 wb = glm::vec3(0.0f);
  };

  // M^-1 * J^T per row - orientation is fixed for the whole solve
  // (integrate_positions runs afterwards), so the world inverse inertia is
  // folded in once at construction instead of on every impulse
  struct MassTerms {
    glm::vec3 ma_v = glm::vec3(0.0f);
    glm::vec3 ma_w = glm::vec3(0.0f);
    glm::vec3 mb_v = glm::vec3(0.0f);
    glm::vec3 mb_w = glm::vec3(0.0f);
  };

  RigidBody *a = nullptr;
  RigidBody *b = nullptr; // If b is nullptr; collision with infinite-mass body

  // Oneshot solving n constraints
  Jacobian jacobian[n]; // n x 12 matrix (depends on dof)
  MassTerms mass_terms[n];
  float effective_mass[n];
  float impulse_accum[n] = {};
  float psuedo_impulse_accum[n] = {}; // for positional correction
  float impulse_min[n] = {};          // for clamping impulses
  float impulse_max[n] = {};
  float initial_closing_velocity;

  float slop_penetration = 0.005f; // 5 mm
  float slop_restitution = 0.5f;   // 0.5 m/s

  Constraint() {
    for (int i = 0; i < n; i++) {
      impulse_accum[i] = 0.0f;
      impulse_min[i] = -1e10f;
      impulse_max[i] = 1e10f;
    }
  }

  /**
   * @brief J * V_1
   * @return float
   */
  float compute_inital_velocity_error(int row) {
    const Jacobian &j = jacobian[row];

    float jv =
        glm::dot(j.va, a->lin_velocity) + glm::dot(j.wa, a->ang_velocity);

    if (b != nullptr) {
      jv += glm::dot(j.vb, b->lin_velocity) + glm::dot(j.wb, b->ang_velocity);
    }

    return jv;
  }

  float compute_psuedo_velocity_error(int row) {
    const Jacobian &j = jacobian[row];

    float jv = glm::dot(j.va, a->psuedo_lin_velocity) +
               glm::dot(j.wa, a->psuedo_ang_velocity);

    if (b != nullptr) {
      jv += glm::dot(j.vb, b->psuedo_lin_velocity) +
            glm::dot(j.wb, b->psuedo_ang_velocity);
    }
    return jv;
  }

  // must run after compute_jacobian() and before any effective mass / impulse
  void compute_mass_terms() {
    const glm::mat3 aii = a->get_world_inv_inertia();
    const float a_inv_mass = a->properties.inv_mass;

    glm::mat3 bii(0.0f);
    float b_inv_mass = 0.0f;
    if (b != nullptr) {
      bii = b->get_world_inv_inertia();
      b_inv_mass = b->properties.inv_mass;
    }

    for (int i = 0; i < n; i++) {
      const Jacobian &j = jacobian[i];
      MassTerms &m = mass_terms[i];
      m.ma_v = a_inv_mass * j.va;
      m.ma_w = aii * j.wa;
      m.mb_v = b_inv_mass * j.vb;
      m.mb_w = bii * j.wb;
    }
  }

  float compute_effective_mass(int row) {
    const Jacobian &j = jacobian[row];
    const MassTerms &m = mass_terms[row];

    float k = glm::dot(j.va, m.ma_v) + glm::dot(j.wa, m.ma_w);

    if (b != nullptr) {
      k += glm::dot(j.vb, m.mb_v) + glm::dot(j.wb, m.mb_w);
    }
    // both bodies static - no impulse instead of inf
    if (k <= 1e-6f) {
      return 0.0f;
    }
    return 1.0f / k;
  }

  void apply_impulse_mag(int row, float lambda) {
    const MassTerms &m = mass_terms[row];

    a->lin_velocity += m.ma_v * lambda;
    a->ang_velocity += m.ma_w * lambda;

    if (b != nullptr) {
      b->lin_velocity += m.mb_v * lambda;
      b->ang_velocity += m.mb_w * lambda;
    }
  }

  void apply_psuedo_impulse_mag(int row, float psuedo_lambda) {
    const MassTerms &m = mass_terms[row];

    a->psuedo_lin_velocity += m.ma_v * psuedo_lambda;
    a->psuedo_ang_velocity += m.ma_w * psuedo_lambda;

    if (b != nullptr) {
      b->psuedo_lin_velocity += m.mb_v * psuedo_lambda;
      b->psuedo_ang_velocity += m.mb_w * psuedo_lambda;
    }
  }

  virtual void compute_jacobian() = 0;
  virtual void update_constraint(double dt) {};
  virtual bool is_inequality_constraint() const = 0;
  virtual int get_degree() const = 0;
};

class ContactConstraint : public Constraint<1> {
public:
  float penetration = 0.0f;
  float test_lambda = 0.0f;
  float test_restitution = 0.0f;
  float test_baumgarte = 0.0f;

  glm::vec3 normal = glm::vec3(0.0f);
  glm::vec3 ra = glm::vec3(0.0f);
  glm::vec3 rb = glm::vec3(0.0f);

  ContactConstraint(RigidBody *a, RigidBody *b, Contact cp) {
    this->a = a;
    this->b = b;

    normal = cp.normal;
    penetration = cp.penetration;
    ra = cp.position - a->get_centre_of_mass();
    rb = (b != nullptr) ? cp.position - b->get_centre_of_mass()
                        : glm::vec3(0.0f);

    compute_jacobian();
    compute_mass_terms();

    impulse_accum[0] = 0.0f;
    impulse_min[0] = 0.0f;
    impulse_max[0] = 1e10f;
    effective_mass[0] = compute_effective_mass(0);

    /* Relative velicity between bodies
     *
     * Negative relative velocity means bodies are penetrating.
     * Positive relative velocity means bodies are separating.
     */
    glm::vec3 rel_velocity = -a->lin_velocity - glm::cross(a->ang_velocity, ra);
    if (b != nullptr) {
      rel_velocity += b->lin_velocity + glm::cross(b->ang_velocity, rb);
    }
    initial_closing_velocity = glm::dot(rel_velocity, normal);
  }

  inline bool is_inequality_constraint() const override { return true; }
  inline int get_degree() const override { return 1; }

  float compute_baumgarte_term(float dt) {
    float beta;
    if (b != nullptr) {
      beta = 0.5 * (a->baumgarte_factor + b->baumgarte_factor);
    } else {
      beta = a->baumgarte_factor;
    }

    // Allow slight overlap to avoid constantly apply impulses at rest
    float slop = std::max(penetration - slop_penetration, 0.0f);
    return -(beta / dt) * slop;
  }

  float compute_restitution_term(void) {
    float restitution;
    if (b != nullptr) {
      restitution = 0.5 * (a->restitution_coeff + b->restitution_coeff);
    } else {
      restitution = a->restitution_coeff;
    }

    float slop = std::max(initial_closing_velocity - slop_restitution, 0.0f);
    return -restitution * slop;
  }

  void resolve_impulse() {
    float jv = compute_inital_velocity_error(0);
    float bias = compute_restitution_term();
    test_restitution = bias;

    float lambda = effective_mass[0] * (-(jv + bias));

    // Clamp accumulated impulse
    float old_lambda = impulse_accum[0];
    impulse_accum[0] = std::max(impulse_accum[0] + lambda, 0.0f);

    // Apply accumulated impulse delta
    lambda = impulse_accum[0] - old_lambda;
    test_lambda = lambda;
    apply_impulse_mag(0, lambda);
  }

  void resolve_psuedo_impulse(float dt) {
    float jv = compute_psuedo_velocity_error(0);
    float bias = compute_baumgarte_term(dt);
    test_baumgarte = bias;

    float lambda = effective_mass[0] * (-(jv + bias));

    // Clamp accumulated impulse
    float old_lambda = psuedo_impulse_accum[0];
    psuedo_impulse_accum[0] = std::max(psuedo_impulse_accum[0] + lambda, 0.0f);

    // Apply accumulated impulse delta
    lambda = psuedo_impulse_accum[0] - old_lambda;
    apply_psuedo_impulse_mag(0, lambda);
  }

private:
  void compute_jacobian() override {
    jacobian[0].va = normal;
    jacobian[0].wa = glm::cross(ra, normal);
    jacobian[0].vb = -normal;
    jacobian[0].wb = -glm::cross(rb, normal);
  }
};

class FrictionConstraint : public Constraint<2> {
public:
  ContactConstraint *contact_normal = nullptr;

  // contact tangent vectors? need to compute from contact normal
  glm::vec3 u = glm::vec3(0.0f);
  glm::vec3 w = glm::vec3(0.0f);

  glm::vec3 normal = glm::vec3(0.0f);
  glm::vec3 ra = glm::vec3(0.0f);
  glm::vec3 rb = glm::vec3(0.0f);

  FrictionConstraint(RigidBody *a, RigidBody *b, const glm::vec3 &normal,
                     const glm::vec3 &ra, const glm::vec3 &rb,
                     ContactConstraint *contact) {

    this->a = a;
    this->b = b;
    this->contact_normal = contact;

    this->normal = normal;
    this->ra = ra;
    this->rb = rb;

    glm::vec3 vel_a = a->lin_velocity + glm::cross(a->ang_velocity, ra);
    glm::vec3 vel_b = (b != nullptr)
                          ? b->lin_velocity + glm::cross(b->ang_velocity, rb)
                          : glm::vec3(0.f);
    glm::vec3 rel_velocity = vel_b - vel_a;

    compute_orthonormal_basis(normal);
    compute_jacobian();
    compute_mass_terms();

    for (int i = 0; i < 2; i++) {
      impulse_accum[i] = 0.f;
      impulse_min[i] = -1e10f; // updated each iteration
      impulse_max[i] = 1e10f;
      effective_mass[i] = compute_effective_mass(i);
    }
  }

  /**
   * @brief Friction force is dependent on normal force. Use current normal
   * impulse to clmap friction impulses
   */
  void update_friction_clamping() {
    if (contact_normal == nullptr) {
      return;
    }

    float friction;
    if (b != nullptr) {
      friction = 0.5 * (a->friction_coeff + b->friction_coeff);
    } else {
      // FIXME: PLACEHOLDER FRICTION COEFF FOR GROUND PLANE
      friction = a->friction_coeff;
    }
    float clamp_friction = friction * contact_normal->impulse_accum[0];

    // clamp friction impluses
    for (int i = 0; i < 2; i++) {
      impulse_min[i] = -clamp_friction;
      impulse_max[i] = clamp_friction;
    }
  }

  void resolve_impulse() {

    for (int row = 0; row < 2; row++) {
      float jv = compute_inital_velocity_error(row);
      float lambda = effective_mass[row] * -jv;

      // Clamp accumulated impulse
      float old_lambda = impulse_accum[row];
      impulse_accum[row] = std::clamp(impulse_accum[row] + lambda,
                                      impulse_min[row], impulse_max[row]);

      // Apply accumulated impulse delta
      lambda = impulse_accum[row] - old_lambda;
      apply_impulse_mag(row, lambda);
    }
  }

  inline bool is_inequality_constraint() const override { return true; }
  inline int get_degree() const override { return 2; }

private:
  // Erin Catto (https://box2d.org/posts/2014/02/computing-a-basis/)
  void compute_orthonormal_basis(glm::vec3 normal) {

    // Suppose normal has equal components and is a unit vector
    // normal = {s, s, s}
    // x^2 + y^2 + z^2 = 1 (unit vector definition)
    // => 3s^2 = 1
    // => s = sqrt(1/3) = 0.57735f
    // => at least one of |x|,|y|,|z| MUST be >= 057735f

    if (std::abs(normal.x) >= 0.57735f) {
      u = glm::vec3(normal.y, -normal.x, 0.0f);
    } else {
      u = glm::vec3(0.0f, normal.z, -normal.y);
    }

    u = glm::normalize(u);
    w = glm::normalize(glm::cross(normal, u));
  }

  void compute_jacobian() override {

    // Row 0 along u
    jacobian[0].va = u;
    jacobian[0].wa = glm::cross(ra, u);
    jacobian[0].vb = -u;
    jacobian[0].wb = -glm::cross(rb, u);

    // Row 1 along w
    jacobian[1].va = w;
    jacobian[1].wa = glm::cross(ra, w);
    jacobian[1].vb = -w;
    jacobian[1].wb = -glm::cross(rb, w);
  }
};

class ConstraintSolver {

private:
  std::vector<ContactConstraint> contact_constraints;
  std::vector<FrictionConstraint> friction_constraints;

public:
  // warm starting converges fast - Box2D v2 defaults to 8 / 3
  int velocity_iterations = 8;
  int position_iterations = 3;

  // build graphs
  void build_constraint_islands(const std::vector<Manifold> &contacts);

  // builds one contact + friction constraint per manifold point and applies
  // the cached impulses (ContactCache::warm_start) as the warm start
  void build_constraints(const std::vector<Manifold> &contacts);

  // Flushes final accumulated impulses back into each contact so ContactCache
  // can store them for the next frame's warm start.
  void write_back(std::vector<Manifold> &manifolds);

  // velocity pass (impulses) then position pass (pseudo impulses) - pseudo
  // velocities must be zeroed by the caller before each step
  void solve_constraints(float dt);
};

// reference animations:
// https://create.roblox.com/docs/physics/mechanical-constraints
class DistanceConstraint : public Constraint<1> {
public:
  float length;
  glm::vec3 offset_a, offset_b;
  glm::vec3 pa, pb, ra, rb, normal;

  // a maintains `length` distance away from b
  DistanceConstraint(RigidBody *a, RigidBody *b, float length, glm::vec3 ra,
                     glm::vec3 rb) {

    ra = ra;
    rb = rb;
    pa = a->get_centre_of_mass() + ra;
    pb = b->get_centre_of_mass() + rb;

    glm::vec3 d = pb - pa;
    glm::vec3 normal = d / glm::dot(d, d);
  }

private:
  void compute_jacobian() override {
    jacobian[0].va = -normal;
    jacobian[0].wa = -glm::cross(ra, normal);
    jacobian[0].vb = normal;
    jacobian[0].wb = glm::cross(rb, normal);
  }
};

/*
// removes 3 translational & 2 rotational DOF (only rotates about one axis)
class HingeConstraint : public Constraint<5> {

private:
  void compute_jacobian() override {
    const glm::vec3 e[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int i = 0; i < 3; i++) {
      jacobian[i].va = -e[i];
      jacobian[i].wa = glm::cross(e[i], ra);
      jacobian[i].vb = e[i];
      jacobian[i].wb = -glm::cross(e[i], rb);
    }

    const glm::vec3 axis_rows[2] = {glm::cross(t1, hb), glm::cross(t2, hb)};
    for (int k = 0; k < 2; k++) {
      Jacobian &j = jacobian[3 + k];
      j.va = glm::vec3(0.0f);
      j.wa = axis_rows[k];
      j.vb = glm::vec3(0.0f);
      j.wb = -axis_rows[k];
    }
  }
};
*/

class BallSocketConstraint : public Constraint<1> {};
class PrismaticConstraint : public Constraint<1> {};
class CylindricalConstraint : public Constraint<1> {};
