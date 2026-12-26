#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "humanoid_nav_common/types.hpp"

namespace humanoid_nav_guard {

enum class SupervisorState { kNormal, kDegraded, kFaultLatched };

enum class IssueCode {
  kTopicTimeout,        // odom/path/cmd not fresh
  kSpinningNoProgress,  // sustained rotation command, pose not progressing
};

struct Issue {
  IssueCode code;
  std::string subject;  // topic name, or "base" for motion checks
  std::string message;
  bool fault = false;  // true: latch FAULT; false: DEGRADED only
};

struct Diagnostic {
  SupervisorState state = SupervisorState::kNormal;
  std::vector<Issue> issues;
};

struct SupervisorConfig {
  double odom_timeout = 0.5;
  double path_timeout = 1.0;
  double cmd_timeout = 0.5;
  bool monitor_odom = true;
  bool monitor_path = true;
  bool monitor_cmd = true;

  // Spinning / stuck detection.
  double spin_wz_threshold = 0.15;       // rad/s
  double spin_angle_threshold = 12.566;  // rad of commanded rotation (~2 turns)
  double spin_min_progress = 0.1;        // m of pose displacement that resets it
};

// Safety supervisor core logic (no ROS). The ROS 2 adapter feeds it topic
// arrivals, commands and poses; it reports structured diagnostics.
// FAULT latches until resetFaults() is called by an operator.
class SafetySupervisor {
 public:
  explicit SafetySupervisor(SupervisorConfig config, double start_time = 0.0)
      : config_(config), start_time_(start_time) {}

  void updateTopic(const std::string& name, double now);  // "odom"/"path"/"cmd"
  void updateMotion(const Command& cmd, const Pose2D& pose, double now);

  Diagnostic evaluate(double now);
  void resetFaults(double now);

 private:
  SupervisorConfig config_;
  double start_time_;
  std::map<std::string, double> topic_last_;
  std::optional<Command> last_cmd_;
  std::optional<double> last_motion_time_;
  std::optional<Pose2D> spin_anchor_pose_;
  double spin_accumulated_angle_ = 0.0;
  bool spin_fault_ = false;
  bool fault_latched_ = false;
};

}  // namespace humanoid_nav_guard
