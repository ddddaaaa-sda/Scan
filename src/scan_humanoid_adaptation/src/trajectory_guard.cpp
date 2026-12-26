#include "scan_humanoid_adaptation/trajectory_guard.hpp"

#include <algorithm>
#include <cmath>

#include "humanoid_nav_common/profile_validation.hpp"

namespace humanoid_nav_guard {
namespace {
double dist(double ax, double ay, double bx, double by) {
  return std::hypot(ax - bx, ay - by);
}
GuardResult reject(const std::string& reason, std::size_t idx) {
  GuardResult r;
  r.ok = false;
  r.status = Status::kTrajectoryRejected;
  r.reason = reason;
  r.bad_index = idx;
  return r;
}
}  // namespace

GuardResult TrajectoryGuard::check(const std::vector<PathPoint>& path,
                                   const Pose2D& robot_pose) const {
  if (!validateProfile(profile_).empty()) {
    GuardResult r = reject("invalid humanoid profile", 0);
    r.status = Status::kInvalidProfile;
    return r;
  }
  if (!isFinite(robot_pose)) return reject("robot pose is non-finite", 0);
  if (path.size() < 2) return reject("path has fewer than 2 points", 0);

  for (std::size_t i = 0; i < path.size(); ++i) {
    if (!isFinite(path[i])) return reject("path point is NaN/Inf", i);
    if (i > 0 && path[i].time_from_start && path[i - 1].time_from_start &&
        *path[i].time_from_start < *path[i - 1].time_from_start) {
      return reject("path timing is not monotonic", i);
    }
  }

  // Planning-line-flying-away protection: the trajectory must start near
  // the robot and stay within a plausible radius. A localization jump
  // typically shows up as a first point far away or points tens of
  // metres out.
  const double first_dist =
      dist(path[0].x, path[0].y, robot_pose.x, robot_pose.y);
  if (first_dist > profile_.max_first_point_distance) {
    return reject("first path point too far from robot (localization jump?)", 0);
  }
  for (std::size_t i = 0; i < path.size(); ++i) {
    if (dist(path[i].x, path[i].y, robot_pose.x, robot_pose.y) >
        profile_.max_point_distance) {
      return reject("path point beyond max distance from robot", i);
    }
  }

  GuardResult result;
  result.ok = true;
  result.status = Status::kOk;
  result.reason = "ok";

  double prev_heading = 0.0;
  bool have_prev_heading = false;
  double prev_vx = 0.0, prev_vy = 0.0, prev_dt = 0.0;
  bool have_prev_vel = false;

  for (std::size_t i = 1; i < path.size(); ++i) {
    const double dx = path[i].x - path[i - 1].x;
    const double dy = path[i].y - path[i - 1].y;
    const double seg = std::hypot(dx, dy);
    if (seg > profile_.max_segment_jump) {
      return reject("adjacent path points jump too far", i);
    }
    result.total_length += seg;

    if (seg > 1e-9) {
      const double heading = std::atan2(dy, dx);
      if (have_prev_heading) {
        const double dheading = std::abs(normalizeAngle(heading - prev_heading));
        // Curvature approx: heading change per metre travelled.
        const double curvature = dheading / seg;
        result.max_curvature = std::max(result.max_curvature, curvature);
      }
      prev_heading = heading;
      have_prev_heading = true;
    }

    if (path[i].time_from_start && path[i - 1].time_from_start) {
      const double dt = *path[i].time_from_start - *path[i - 1].time_from_start;
      if (dt > 1e-6) {
        const double vx = dx / dt;
        const double vy = dy / dt;
        result.max_speed = std::max(result.max_speed, std::hypot(vx, vy));
        if (have_prev_vel) {
          const double avg_dt = 0.5 * (dt + prev_dt);
          const double accel =
              std::hypot(vx - prev_vx, vy - prev_vy) / avg_dt;
          result.max_accel = std::max(result.max_accel, accel);
        }
        prev_vx = vx;
        prev_vy = vy;
        prev_dt = dt;
        have_prev_vel = true;
      }
    }
  }

  if (result.total_length >
      profile_.max_path_length_factor * profile_.planning_horizon) {
    return reject("total path length implausibly exceeds planning horizon",
                  path.size() - 1);
  }
  if (result.max_curvature > profile_.max_curvature) {
    GuardResult r = reject("path curvature exceeds humanoid limit", 0);
    r.total_length = result.total_length;
    r.max_curvature = result.max_curvature;
    return r;
  }

  // Dynamic feasibility: suggest a time-stretch factor instead of a hard
  // reject, so the adapter can slow the trajectory down.
  double scale = 1.0;
  if (result.max_speed > profile_.max_vx_forward) {
    scale = std::max(scale, result.max_speed / profile_.max_vx_forward);
  }
  if (result.max_accel > profile_.max_accel) {
    scale = std::max(scale, std::sqrt(result.max_accel / profile_.max_accel));
  }
  result.time_scale = scale;
  if (scale > 1.0) {
    result.reason = "dynamics exceed humanoid limits; apply time scaling";
  }
  return result;
}

}  // namespace humanoid_nav_guard
