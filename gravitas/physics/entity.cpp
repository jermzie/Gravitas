#include "entity.hpp"
#include "geometry.hpp"
#include "transform.hpp"
#include <glm/geometric.hpp>
#include <glm/gtx/norm.hpp>

namespace {
// throw-on-release tuning: EMA weight of the newest per-frame sample, and speed
// caps so a hard flick can't tunnel through the sandbox slabs (no CCD)
constexpr float k_throw_smooth = 0.4f;
constexpr float k_max_throw_lin = 50.0f; // m/s
constexpr float k_max_throw_ang = 20.0f; // rad/s

glm::vec3 clamp_length(const glm::vec3 &v, float max_len) {
  float len2 = glm::length2(v);
  if (len2 > max_len * max_len) {
    return v * (max_len / std::sqrt(len2));
  }
  return v;
}

// mouse samples are sparse (some frames see 0 motion, the next a jump), so
// smooth into the body's velocity instead of using a single noisy frame
glm::vec3 smooth_velocity(const glm::vec3 &prev, const glm::vec3 &sample,
                          float max_len) {
  return clamp_length(glm::mix(prev, sample, k_throw_smooth), max_len);
}
} // namespace

void Entity::make_static() {
  is_static = true;
  body->make_static();
}

// Kinematic drag - position is set directly, but the velocity it implies is
// written to the body so it carries on after release (and pushes others)
void Entity::drag(glm::vec3 delta, float dt) {

  body->position += delta;
  body->lin_velocity =
      smooth_velocity(body->lin_velocity, delta / dt, k_max_throw_lin);
  body->ang_velocity = glm::vec3(0.0f);

  // update xfrm matrix
  body->update_dynamic_xfrm();
  is_dragging = true;
}

void Entity::rotate(const glm::vec3 &x_axis, const glm::vec3 &y_axis,
                    float x_offset, float y_offset, float dt) {

  // scale mouse offset
  x_offset *= 0.1f;
  y_offset *= 0.1f;

  // movement along y-axis rotates about x-axis and vice versa
  glm::quat rot_x = glm::angleAxis(-y_offset, x_axis);
  glm::quat rot_y = glm::angleAxis(x_offset, y_axis);
  glm::quat rotation = rot_y * rot_x;

  body->orientation = rotation * body->orientation;
  body->orientation = glm::normalize(body->orientation);

  // per-frame delta quat -> angular velocity (axis * angle / dt)
  // shortest arc: q and -q are the same rotation
  if (rotation.w < 0.0f) {
    rotation = -rotation;
  }
  glm::vec3 omega(0.0f);
  float angle = glm::angle(rotation);
  if (angle > 1e-6f) {
    omega = glm::axis(rotation) * (angle / dt);
  }
  body->ang_velocity =
      smooth_velocity(body->ang_velocity, omega, k_max_throw_ang);
  body->lin_velocity = glm::vec3(0.0f);

  // update xfrm matrix
  body->update_dynamic_xfrm();
  is_rotating = true;
}

RayHit Entity::raycast(const Ray &world, float t_max) const {
  const Transform &xfrm = body->dynamic_xfrm;

  // world-space -> geometry-space
  RayHit query = geom->raycast(ray_inv_xfrm(xfrm, world), t_max);

  if (query.is_hit) {

    // convert query back to world-space
    query.hit_point = world.origin + world.direction * query.hit_dist;
    query.surface_norm =
        glm::normalize(xfrm.get_normal_matrix() * query.surface_norm);
  }

  return query;
}
