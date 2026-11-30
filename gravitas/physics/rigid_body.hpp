#pragma once

#include <glm/ext/matrix_transform.hpp>
#include <glm/ext/quaternion_trigonometric.hpp>
#include <glm/fwd.hpp>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <memory>

#define GLM_ENABLE_EXPERIMENTAL
#include <glm/gtx/matrix_cross_product.hpp>
#include <glm/gtx/orthonormalize.hpp>
#include <glm/gtx/scalar_multiplication.hpp>
#include <glm/gtx/string_cast.hpp>

#include <vector>

#include "mass_properties.hpp"
#include "transform.hpp"

// TODO: add different combinations of friction coeffs
typedef enum {
  STEEL,
  RUBBER,
  WOOD,
  GLASS,
  ICE,
  MAT_COUNT,
} Materials;

class RigidBody {
private:
  glm::vec3 force_net = glm::vec3(0.0f);
  glm::vec3 torque_net = glm::vec3(0.0f);

public:
  float density;

  void update_dynamic_xfrm() {
    dynamic_xfrm.set_position(position);
    dynamic_xfrm.set_orientation(orientation);
  }

  Transform dynamic_xfrm;
  MassProperties properties;

  glm::vec3 position;
  glm::quat orientation;
  glm::vec3 lin_velocity = glm::vec3(0.0f);
  glm::vec3 ang_velocity = glm::vec3(0.0f);

  // solver properties
  glm::vec3 psuedo_lin_velocity = glm::vec3(0.0f);
  glm::vec3 psuedo_ang_velocity = glm::vec3(0.0f);
  float baumgarte_factor = 0.22f; // how-fast-positional-errors-get-corrected
  float restitution_coeff = 0.0f; // bounciness
  float friction_coeff = 0.6f;    // friction

  // mass properties are expected in geometry (COM-centered) space - refer to
  // Geometry::finalize()
  RigidBody(MassProperties properties, float density, glm::vec3 position,
            glm::quat orientation = glm::quat(1, 0, 0, 0));

  // infinite mass - solver impulses leave the body untouched
  void make_static() {
    properties.inv_mass = 0.0f;
    properties.inv_inertia_tensor = glm::mat3(0.0f);
    lin_velocity = ang_velocity = glm::vec3(0.0f);
    psuedo_lin_velocity = psuedo_ang_velocity = glm::vec3(0.0f);
  }

  void integrate_velocities(float dt);
  void integrate_positions(float dt, bool pos_correct);

  glm::mat3 get_world_inv_inertia() const {
    glm::mat3 R = glm::mat3_cast(orientation);
    return R * properties.inv_inertia_tensor * glm::transpose(R);
  }

  glm::vec3 get_centre_of_mass() const { return position; }
  const Transform &get_dynamic_xfrm() const { return dynamic_xfrm; }
};
