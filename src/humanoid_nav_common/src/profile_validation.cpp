#include "humanoid_nav_common/profile_validation.hpp"

#include <cmath>

namespace humanoid_nav_guard {
namespace {
void checkPositive(std::vector<std::string>& errors, const char* name, double v) {
  if (!std::isfinite(v) || v <= 0.0) {
    errors.push_back(std::string(name) + " must be finite and > 0");
  }
}
}  // namespace

std::vector<std::string> validateProfile(const HumanoidProfile& p) {
  std::vector<std::string> errors;
  checkPositive(errors, "footprint_radius", p.footprint_radius);
  checkPositive(errors, "body_height", p.body_height);
  checkPositive(errors, "max_vx_forward", p.max_vx_forward);
  checkPositive(errors, "max_vx_backward", p.max_vx_backward);
  checkPositive(errors, "max_vy", p.max_vy);
  checkPositive(errors, "max_wz", p.max_wz);
  checkPositive(errors, "max_accel", p.max_accel);
  checkPositive(errors, "max_ang_accel", p.max_ang_accel);
  checkPositive(errors, "planning_horizon", p.planning_horizon);
  checkPositive(errors, "goal_tolerance", p.goal_tolerance);
  checkPositive(errors, "goal_heading_tolerance", p.goal_heading_tolerance);
  checkPositive(errors, "lookahead_distance", p.lookahead_distance);
  checkPositive(errors, "lookahead_time", p.lookahead_time);
  checkPositive(errors, "min_lookahead", p.min_lookahead);
  checkPositive(errors, "max_lookahead", p.max_lookahead);
  checkPositive(errors, "max_lateral_accel", p.max_lateral_accel);
  checkPositive(errors, "k_linear", p.k_linear);
  checkPositive(errors, "k_angular", p.k_angular);
  checkPositive(errors, "path_timeout", p.path_timeout);
  checkPositive(errors, "odom_timeout", p.odom_timeout);
  checkPositive(errors, "max_first_point_distance", p.max_first_point_distance);
  checkPositive(errors, "max_point_distance", p.max_point_distance);
  checkPositive(errors, "max_segment_jump", p.max_segment_jump);
  checkPositive(errors, "max_path_length_factor", p.max_path_length_factor);
  checkPositive(errors, "max_curvature", p.max_curvature);

  if (!std::isfinite(p.slow_heading) || !std::isfinite(p.stop_heading) ||
      p.slow_heading < 0.0 || p.slow_heading >= p.stop_heading ||
      p.stop_heading > 3.141592653589793) {
    errors.push_back("require 0 <= slow_heading < stop_heading <= pi");
  }
  if (p.max_point_distance < p.planning_horizon) {
    errors.push_back("max_point_distance should be >= planning_horizon");
  }
  if (p.lookahead_distance > p.planning_horizon) {
    errors.push_back("lookahead_distance should be <= planning_horizon");
  }
  if (p.min_lookahead > p.max_lookahead) {
    errors.push_back("require min_lookahead <= max_lookahead");
  }
  if (p.lookahead_distance < p.footprint_radius) {
    errors.push_back("lookahead_distance should be >= footprint_radius");
  }
  if (p.max_lookahead > p.planning_horizon) {
    errors.push_back("max_lookahead should be <= planning_horizon");
  }
  return errors;
}

}  // namespace humanoid_nav_guard
