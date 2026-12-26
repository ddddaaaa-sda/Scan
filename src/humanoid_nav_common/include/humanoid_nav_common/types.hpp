#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

namespace humanoid_nav_guard {

struct Pose2D {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;  // rad, CCW positive
};

struct PathPoint {
  double x = 0.0;
  double y = 0.0;
  // Seconds from trajectory start, if the planner provides timing.
  std::optional<double> time_from_start;
};

struct Command {
  double vx = 0.0;  // m/s, forward positive
  double vy = 0.0;  // m/s, left positive
  double wz = 0.0;  // rad/s, CCW positive
};

// Humanoid-specific limits. Defaults are conservative placeholders for a
// walking humanoid and MUST be replaced with measured values for the
// actual robot before any real-machine use.
struct HumanoidProfile {
  double footprint_radius = 0.35;   // m, incl. sway margin
  double body_height = 1.6;         // m, for obstacle height filtering upstream

  // Asymmetric velocity limits: humanoids walk forward faster than they
  // strafe or step backward.
  double max_vx_forward = 0.4;      // m/s
  double max_vx_backward = 0.15;    // m/s (magnitude)
  double max_vy = 0.2;              // m/s (magnitude, lateral)
  double max_wz = 0.4;              // rad/s (magnitude)

  double max_accel = 0.4;           // m/s^2
  double max_ang_accel = 0.8;       // rad/s^2

  double planning_horizon = 3.0;    // m
  double goal_tolerance = 0.25;     // m
  double goal_heading_tolerance = 0.15;  // rad, final heading alignment
  double lookahead_distance = 0.6;  // m, nominal along-path arc length
  // Velocity-scaled lookahead (RPP-style): L = clamp(v*lookahead_time,
  // min_lookahead, max_lookahead). lookahead_distance stays the nominal
  // value used for approach-to-goal scaling.
  double lookahead_time = 1.5;      // s
  double min_lookahead = 0.3;       // m
  double max_lookahead = 0.9;       // m
  // Curvature regulation: cap speed so lateral accel v^2*|kappa| stays
  // below this bound in curves.
  double max_lateral_accel = 0.25;  // m/s^2

  double k_linear = 1.2;            // 1/s, P gain for vx/vy
  double k_angular = 0.9;           // 1/s, P gain for wz
  double slow_heading = 0.7;        // rad, start slowing / exit turn-in-place
  double stop_heading = 1.2;        // rad, enter turn-in-place

  double path_timeout = 2.0;        // s
  double odom_timeout = 2.0;        // s

  // Trajectory guard thresholds.
  double max_first_point_distance = 1.0;   // m from robot to path[0]
  double max_point_distance = 5.0;         // m from robot to any path point
  double max_segment_jump = 1.0;           // m between adjacent points
  double max_path_length_factor = 3.0;     // total length <= factor * horizon
  double max_curvature = 2.5;              // 1/m
};

enum class Status {
  kOk,
  kNoPath,
  kNoOdom,
  kPathTimeout,
  kOdomTimeout,
  kGoalReached,
  kInvalidInput,
  kInvalidProfile,
  kTrajectoryRejected,
  kTurningInPlace,
  kAligningHeading,
};

inline bool isFinite(const Pose2D& p) {
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.yaw);
}
inline bool isFinite(const PathPoint& p) {
  return std::isfinite(p.x) && std::isfinite(p.y) &&
         (!p.time_from_start.has_value() || std::isfinite(*p.time_from_start));
}
inline bool isFinite(const Command& c) {
  return std::isfinite(c.vx) && std::isfinite(c.vy) && std::isfinite(c.wz);
}

inline double clampValue(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

// Clamp a command to the asymmetric humanoid limits. Non-finite input
// becomes zero (fail-safe) rather than a saturated command.
inline Command clampCommand(const Command& c, const HumanoidProfile& p) {
  if (!isFinite(c)) return Command{};
  Command out;
  out.vx = clampValue(c.vx, -p.max_vx_backward, p.max_vx_forward);
  out.vy = clampValue(c.vy, -p.max_vy, p.max_vy);
  out.wz = clampValue(c.wz, -p.max_wz, p.max_wz);
  return out;
}

inline double normalizeAngle(double a) {
  return std::atan2(std::sin(a), std::cos(a));
}

}  // namespace humanoid_nav_guard
