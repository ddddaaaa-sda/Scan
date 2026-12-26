#include "path_to_cmdvel/follower_core.hpp"

#include <algorithm>
#include <cmath>

namespace humanoid_nav_guard {
namespace {
double dist2(double ax, double ay, double bx, double by) {
  const double dx = ax - bx, dy = ay - by;
  return dx * dx + dy * dy;
}
}  // namespace

bool FollowerCore::setPath(const std::vector<PathPoint>& path, double now) {
  if (path.empty()) return false;
  for (const auto& p : path) {
    if (!isFinite(p)) return false;
  }
  path_ = path;
  path_time_ = now;
  progress_index_ = 0;
  goal_latched_ = false;
  turning_in_place_ = false;
  return true;
}

bool FollowerCore::setOdom(const Pose2D& pose, double now) {
  if (!isFinite(pose)) return false;
  odom_ = pose;
  odom_time_ = now;
  return true;
}

void FollowerCore::reset() {
  path_.clear();
  path_time_.reset();
  odom_.reset();
  odom_time_.reset();
  last_step_time_.reset();
  progress_index_ = 0;
  prev_cmd_ = Command{};
  goal_latched_ = false;
  turning_in_place_ = false;
}

FollowerOutput FollowerCore::step(double now) {
  FollowerOutput out;
  const double dt = last_step_time_ ? (now - *last_step_time_) : 0.05;
  last_step_time_ = now;

  auto stop = [&](Status s) {
    out.cmd = Command{};
    out.status = s;
    prev_cmd_ = Command{};  // safety stop bypasses acceleration limiting
    return out;
  };

  if (!path_time_) return stop(Status::kNoPath);
  if (now - *path_time_ > profile_.path_timeout) {
    return stop(Status::kPathTimeout);
  }
  if (!odom_ || !odom_time_) return stop(Status::kNoOdom);
  if (now - *odom_time_ > profile_.odom_timeout) {
    return stop(Status::kOdomTimeout);
  }
  if (!isFinite(*odom_)) return stop(Status::kInvalidInput);

  const Pose2D& pose = *odom_;
  const PathPoint& goal = path_.back();
  out.distance_to_goal = std::sqrt(dist2(goal.x, goal.y, pose.x, pose.y));

  if (goal_latched_ || out.distance_to_goal <= profile_.goal_tolerance) {
    goal_latched_ = true;
    out.target_index = path_.size() - 1;
    return stop(Status::kGoalReached);
  }

  // Monotonic progress: only advance while the next point is closer.
  // This prevents shortcutting across a U-shaped path whose return leg
  // passes near the robot.
  while (progress_index_ + 1 < path_.size() &&
         dist2(path_[progress_index_ + 1].x, path_[progress_index_ + 1].y,
               pose.x, pose.y) <
             dist2(path_[progress_index_].x, path_[progress_index_].y, pose.x,
                   pose.y)) {
    ++progress_index_;
  }

  // Velocity-scaled lookahead (RPP-style): look further at speed to
  // avoid oscillation, closer when slow to avoid corner cutting.
  const double current_speed = std::hypot(prev_cmd_.vx, prev_cmd_.vy);
  const double lookahead = clampValue(current_speed * profile_.lookahead_time,
                                      profile_.min_lookahead,
                                      profile_.max_lookahead);
  out.lookahead_used = lookahead;

  // Arc-length lookahead with segment interpolation.
  double remaining = lookahead;
  double target_x = goal.x, target_y = goal.y;
  std::size_t target_index = path_.size() - 1;
  for (std::size_t i = progress_index_; i + 1 < path_.size(); ++i) {
    const double seg = std::sqrt(dist2(path_[i + 1].x, path_[i + 1].y,
                                       path_[i].x, path_[i].y));
    if (seg >= remaining && seg > 1e-9) {
      const double t = remaining / seg;
      target_x = path_[i].x + t * (path_[i + 1].x - path_[i].x);
      target_y = path_[i].y + t * (path_[i + 1].y - path_[i].y);
      target_index = i + 1;
      remaining = 0.0;
      break;
    }
    remaining -= seg;
  }
  out.target_index = target_index;

  // Target in body frame.
  const double dx = target_x - pose.x;
  const double dy = target_y - pose.y;
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  const double x_body = c * dx + s * dy;
  const double y_body = -s * dx + c * dy;
  const double heading = std::atan2(y_body, x_body);
  out.heading_error = heading;

  // Turn-in-place with hysteresis.
  if (std::abs(heading) > profile_.stop_heading) turning_in_place_ = true;
  if (turning_in_place_ && std::abs(heading) < profile_.slow_heading) {
    turning_in_place_ = false;
  }

  Command cmd;
  if (turning_in_place_) {
    cmd.wz = profile_.k_angular * heading;
    out.status = Status::kTurningInPlace;
  } else {
    double speed_scale = 1.0;
    if (std::abs(heading) > profile_.slow_heading) {
      speed_scale = std::max(0.0, std::cos(heading));
    }
    // Slow down when approaching the goal.
    const double approach =
        std::min(1.0, out.distance_to_goal / profile_.lookahead_distance);
    cmd.vx = profile_.k_linear * x_body * speed_scale * approach;
    cmd.vy = 0.5 * profile_.k_linear * y_body * speed_scale * approach;
    cmd.wz = profile_.k_angular * heading;
    // Curvature regulation: pure-pursuit curvature to the lookahead
    // point kappa = 2*y/(x^2+y^2); cap translational speed so the
    // lateral acceleration v^2*|kappa| stays within the humanoid
    // bound instead of taking curves at full speed.
    const double denom = x_body * x_body + y_body * y_body;
    if (denom > 1e-9) {
      out.curvature = 2.0 * y_body / denom;
      const double speed = std::hypot(cmd.vx, cmd.vy);
      const double cap = std::sqrt(profile_.max_lateral_accel /
                                   std::max(std::abs(out.curvature), 1e-9));
      if (speed > cap && speed > 1e-9) {
        cmd.vx *= cap / speed;
        cmd.vy *= cap / speed;
      }
    }
    out.status = Status::kOk;
  }
  cmd = clampCommand(cmd, profile_);

  // Acceleration (slope) limiting.
  if (dt > 0.0) {
    const double dv = profile_.max_accel * dt;
    const double dw = profile_.max_ang_accel * dt;
    cmd.vx = prev_cmd_.vx + clampValue(cmd.vx - prev_cmd_.vx, -dv, dv);
    cmd.vy = prev_cmd_.vy + clampValue(cmd.vy - prev_cmd_.vy, -dv, dv);
    cmd.wz = prev_cmd_.wz + clampValue(cmd.wz - prev_cmd_.wz, -dw, dw);
  } else {
    cmd = prev_cmd_;
  }
  prev_cmd_ = cmd;
  out.cmd = cmd;
  return out;
}

}  // namespace humanoid_nav_guard
