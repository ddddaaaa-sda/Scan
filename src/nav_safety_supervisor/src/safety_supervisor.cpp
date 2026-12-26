#include "nav_safety_supervisor/safety_supervisor.hpp"

#include <cmath>

namespace humanoid_nav_guard {

void SafetySupervisor::updateTopic(const std::string& name, double now) {
  topic_last_[name] = now;
}

void SafetySupervisor::updateMotion(const Command& cmd, const Pose2D& pose,
                                    double now) {
  last_cmd_ = cmd;
  if (last_motion_time_ && isFinite(cmd) && isFinite(pose)) {
    const double dt = now - *last_motion_time_;
    if (dt > 0.0 && std::abs(cmd.wz) > config_.spin_wz_threshold) {
      if (!spin_anchor_pose_) spin_anchor_pose_ = pose;
      const double progress = std::hypot(pose.x - spin_anchor_pose_->x,
                                         pose.y - spin_anchor_pose_->y);
      if (progress > config_.spin_min_progress) {
        spin_anchor_pose_ = pose;
        spin_accumulated_angle_ = 0.0;
      } else {
        spin_accumulated_angle_ += std::abs(cmd.wz) * dt;
        if (spin_accumulated_angle_ > config_.spin_angle_threshold) {
          spin_fault_ = true;
        }
      }
    } else if (std::abs(cmd.wz) <= config_.spin_wz_threshold) {
      spin_anchor_pose_ = pose;
      spin_accumulated_angle_ = 0.0;
    }
  }
  last_motion_time_ = now;
}

Diagnostic SafetySupervisor::evaluate(double now) {
  Diagnostic diag;

  auto check_topic = [&](const char* name, bool monitor, double timeout,
                         bool fault) {
    if (!monitor) return;
    auto it = topic_last_.find(name);
    const double last = (it == topic_last_.end()) ? start_time_ : it->second;
    if (now - last > timeout) {
      diag.issues.push_back(Issue{IssueCode::kTopicTimeout, name,
                                  std::string(name) + " topic not fresh",
                                  fault});
    }
  };
  check_topic("odom", config_.monitor_odom, config_.odom_timeout, true);
  check_topic("path", config_.monitor_path, config_.path_timeout, false);
  check_topic("cmd", config_.monitor_cmd, config_.cmd_timeout, false);

  if (spin_fault_) {
    diag.issues.push_back(Issue{
        IssueCode::kSpinningNoProgress, "base",
        "sustained rotation command without pose progress (stuck/spinning)",
        true});
  }

  bool any_fault = false;
  for (const auto& issue : diag.issues) any_fault = any_fault || issue.fault;
  if (any_fault) fault_latched_ = true;

  if (fault_latched_) {
    diag.state = SupervisorState::kFaultLatched;
  } else if (!diag.issues.empty()) {
    diag.state = SupervisorState::kDegraded;
  } else {
    diag.state = SupervisorState::kNormal;
  }
  return diag;
}

void SafetySupervisor::resetFaults(double /*now*/) {
  fault_latched_ = false;
  spin_fault_ = false;
  spin_accumulated_angle_ = 0.0;
  spin_anchor_pose_.reset();
}

}  // namespace humanoid_nav_guard
