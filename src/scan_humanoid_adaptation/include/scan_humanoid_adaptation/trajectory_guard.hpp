#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "humanoid_nav_common/types.hpp"

namespace humanoid_nav_guard {

struct GuardResult {
  // ok=false: hard reject, do not execute.
  // ok=true with time_scale>1: geometry is fine but dynamics exceed humanoid
  // limits; stretch trajectory timing by time_scale before executing.
  bool ok = false;
  Status status = Status::kTrajectoryRejected;
  std::string reason;
  double time_scale = 1.0;
  double total_length = 0.0;
  double max_speed = 0.0;       // m/s, only if points carry timing
  double max_accel = 0.0;       // m/s^2, only if points carry timing
  double max_yaw_rate = 0.0;    // rad/s, only if points carry timing
  double max_curvature = 0.0;   // 1/m
  std::size_t bad_index = 0;    // first offending point, when applicable
};

// Feasibility check layer between SCAN-Planner-Pure-ROS2 output and the
// follower. The planner was designed around quadruped dynamics; this guard
// rejects trajectories that are geometrically implausible (e.g. a planning
// line flying far away after a localization jump) or dynamically infeasible
// for a humanoid, instead of letting the follower chase them.
class TrajectoryGuard {
 public:
  explicit TrajectoryGuard(HumanoidProfile profile) : profile_(profile) {}

  GuardResult check(const std::vector<PathPoint>& path,
                    const Pose2D& robot_pose) const;

 private:
  HumanoidProfile profile_;
};

}  // namespace humanoid_nav_guard
