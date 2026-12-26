#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include "humanoid_nav_common/types.hpp"

namespace humanoid_nav_guard {

struct FollowerOutput {
  Command cmd;
  Status status = Status::kNoPath;
  std::size_t target_index = 0;
  double heading_error = 0.0;     // rad
  double distance_to_goal = 0.0;  // m
  double lookahead_used = 0.0;    // m, velocity-scaled lookahead applied
  double curvature = 0.0;         // 1/m, pure-pursuit curvature to target
};

// Pure C++ path follower (no ROS). Time is injected by the caller in
// seconds (any monotonic clock). Design references: Nav2 Regulated Pure
// Pursuit (lookahead + rotate-to-heading) and velocity_smoother
// (acceleration limiting), reimplemented in simplified form.
class FollowerCore {
 public:
  explicit FollowerCore(HumanoidProfile profile) : profile_(profile) {}

  // Returns false and keeps the previous path if the new one is invalid.
  bool setPath(const std::vector<PathPoint>& path, double now);
  bool setOdom(const Pose2D& pose, double now);
  // Guard time-stretch factor (>=1): commands are scaled down by it so
  // a trajectory whose timing exceeds humanoid dynamics is executed
  // slower instead of rejected outright.
  void setTimeScale(double time_scale);
  FollowerOutput step(double now);
  void reset();

 private:
  HumanoidProfile profile_;
  std::vector<PathPoint> path_;
  std::optional<double> path_time_;
  std::optional<Pose2D> odom_;
  std::optional<double> odom_time_;
  std::optional<double> last_step_time_;
  std::size_t progress_index_ = 0;
  Command prev_cmd_;
  bool goal_latched_ = false;
  bool turning_in_place_ = false;
  double time_scale_ = 1.0;
};

}  // namespace humanoid_nav_guard
