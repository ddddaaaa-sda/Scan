// path_to_cmdvel node: SCAN trajectory -> guard -> follower -> supervisor -> /cmd_vel.
//
// Data flow:
//   trajectory topic (nav_msgs/Path, default /visual_local_trajectory)
//     -> TrajectoryGuard (reject implausible / infeasible trajectories)
//     -> FollowerCore (path -> velocity command)
//   odom topic (nav_msgs/Odometry, default /scan/Odometry)
//     -> robot pose for guard + follower + supervisor
//   SafetySupervisor (topic watchdog + spinning detection, fault latch)
//     -> on FAULT, override the command with zero velocity
//   outputs: /cmd_vel (geometry_msgs/Twist), status (std_msgs/String)
//
// Status uses std_msgs/String (plain "state=... follower=... issues=...")
// instead of diagnostic_msgs: no extra dependency and trivially readable
// with `ros2 topic echo`; switch to diagnostic_msgs if an aggregator is
// introduced later.
//
// NOTE: written against the ROS 2 Humble rclcpp API. This package is built
// in CI (ros:humble container); see repository README for verification status.
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "path_to_cmdvel/follower_core.hpp"
#include "humanoid_nav_common/profile_validation.hpp"
#include "nav_safety_supervisor/safety_supervisor.hpp"
#include "scan_humanoid_adaptation/trajectory_guard.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace hng = humanoid_nav_guard;

namespace {

const char* statusName(hng::Status s) {
  switch (s) {
    case hng::Status::kOk: return "ok";
    case hng::Status::kNoPath: return "no_path";
    case hng::Status::kNoOdom: return "no_odom";
    case hng::Status::kPathTimeout: return "path_timeout";
    case hng::Status::kOdomTimeout: return "odom_timeout";
    case hng::Status::kGoalReached: return "goal_reached";
    case hng::Status::kInvalidInput: return "invalid_input";
    case hng::Status::kInvalidProfile: return "invalid_profile";
    case hng::Status::kTrajectoryRejected: return "trajectory_rejected";
    case hng::Status::kTurningInPlace: return "turning_in_place";
    case hng::Status::kAligningHeading: return "aligning_heading";
  }
  return "unknown";
}

const char* supervisorStateName(hng::SupervisorState s) {
  switch (s) {
    case hng::SupervisorState::kNormal: return "normal";
    case hng::SupervisorState::kDegraded: return "degraded";
    case hng::SupervisorState::kFaultLatched: return "fault_latched";
  }
  return "unknown";
}

double yawFromQuaternion(double x, double y, double z, double w) {
  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  return std::atan2(siny_cosp, cosy_cosp);
}

}  // namespace

class PathToCmdvelNode : public rclcpp::Node {
 public:
  PathToCmdvelNode() : Node("path_to_cmdvel_node") {
    trajectory_topic_ =
        declare_parameter<std::string>("trajectory_topic", "/visual_local_trajectory");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/scan/Odometry");
    cmd_vel_topic_ = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    status_topic_ =
        declare_parameter<std::string>("status_topic", "/nav_guard/status");
    planning_frame_ =
        declare_parameter<std::string>("planning_frame", "scan_map");
    // TF2: trajectory/odom arriving in another frame are transformed
    // into planning_frame instead of dropped. Lookup failure drops the
    // message (fail-safe: never guess coordinates).
    use_tf_ = declare_parameter<bool>("use_tf", true);
    tf_timeout_sec_ = declare_parameter<double>("tf_timeout_sec", 0.1);
    const double control_rate_hz =
        declare_parameter<double>("control_rate_hz", 20.0);
    if (!(control_rate_hz > 0.0)) {
      throw std::runtime_error("control_rate_hz must be > 0");
    }

    const hng::HumanoidProfile profile = loadProfile();
    const std::vector<std::string> errors = hng::validateProfile(profile);
    if (!errors.empty()) {
      for (const std::string& e : errors) {
        RCLCPP_FATAL(get_logger(), "invalid profile: %s", e.c_str());
      }
      throw std::runtime_error("invalid HumanoidProfile parameters");
    }
    if (use_tf_) {
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    }
    guard_ = std::make_unique<hng::TrajectoryGuard>(profile);
    follower_ = std::make_unique<hng::FollowerCore>(profile);

    hng::SupervisorConfig sup_cfg;
    sup_cfg.odom_timeout =
        declare_parameter<double>("supervisor.odom_timeout", 0.5);
    sup_cfg.path_timeout =
        declare_parameter<double>("supervisor.path_timeout", 1.0);
    sup_cfg.cmd_timeout =
        declare_parameter<double>("supervisor.cmd_timeout", 0.5);
    sup_cfg.spin_wz_threshold =
        declare_parameter<double>("supervisor.spin_wz_threshold", 0.15);
    sup_cfg.spin_angle_threshold =
        declare_parameter<double>("supervisor.spin_angle_threshold", 6.283);
    sup_cfg.spin_min_progress =
        declare_parameter<double>("supervisor.spin_min_progress", 0.1);
    supervisor_ =
        std::make_unique<hng::SafetySupervisor>(sup_cfg, nowSeconds());

    const auto sensor_qos = rclcpp::QoS(10).best_effort();
    path_sub_ = create_subscription<nav_msgs::msg::Path>(
        trajectory_topic_, sensor_qos,
        [this](const nav_msgs::msg::Path::SharedPtr msg) { onPath(msg); });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, sensor_qos,
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) { onOdom(msg); });
    reset_sub_ = create_subscription<std_msgs::msg::Bool>(
        "~/reset_faults", rclcpp::QoS(1),
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          if (msg->data) {
            supervisor_->resetFaults(nowSeconds());
            RCLCPP_WARN(get_logger(), "supervisor faults reset by operator");
          }
        });

    // Depth 1 + best effort: only the newest velocity command matters, and
    // this matches the QoS of the follower this node replaces.
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(
        cmd_vel_topic_, rclcpp::QoS(1).best_effort());
    status_pub_ =
        create_publisher<std_msgs::msg::String>(status_topic_, rclcpp::QoS(1));

    const auto period = std::chrono::duration<double>(1.0 / control_rate_hz);
    timer_ = create_wall_timer(period, [this]() { onTimer(); });

    RCLCPP_INFO(get_logger(),
                "path_to_cmdvel_node up: trajectory=%s odom=%s cmd_vel=%s frame=%s",
                trajectory_topic_.c_str(), odom_topic_.c_str(),
                cmd_vel_topic_.c_str(), planning_frame_.c_str());
  }

 private:
  double nowSeconds() const { return now().seconds(); }

  hng::HumanoidProfile loadProfile() {
    hng::HumanoidProfile p;
    auto get = [this](const char* name, double fallback) {
      return declare_parameter<double>(std::string("profile.") + name, fallback);
    };
    p.footprint_radius = get("footprint_radius", p.footprint_radius);
    p.body_height = get("body_height", p.body_height);
    p.max_vx_forward = get("max_vx_forward", p.max_vx_forward);
    p.max_vx_backward = get("max_vx_backward", p.max_vx_backward);
    p.max_vy = get("max_vy", p.max_vy);
    p.max_wz = get("max_wz", p.max_wz);
    p.max_accel = get("max_accel", p.max_accel);
    p.max_ang_accel = get("max_ang_accel", p.max_ang_accel);
    p.planning_horizon = get("planning_horizon", p.planning_horizon);
    p.goal_tolerance = get("goal_tolerance", p.goal_tolerance);
    p.goal_heading_tolerance =
        get("goal_heading_tolerance", p.goal_heading_tolerance);
    p.lookahead_distance = get("lookahead_distance", p.lookahead_distance);
    p.lookahead_time = get("lookahead_time", p.lookahead_time);
    p.min_lookahead = get("min_lookahead", p.min_lookahead);
    p.max_lookahead = get("max_lookahead", p.max_lookahead);
    p.max_lateral_accel = get("max_lateral_accel", p.max_lateral_accel);
    p.k_linear = get("k_linear", p.k_linear);
    p.k_angular = get("k_angular", p.k_angular);
    p.slow_heading = get("slow_heading", p.slow_heading);
    p.stop_heading = get("stop_heading", p.stop_heading);
    p.path_timeout = get("path_timeout", p.path_timeout);
    p.odom_timeout = get("odom_timeout", p.odom_timeout);
    p.max_first_point_distance =
        get("max_first_point_distance", p.max_first_point_distance);
    p.max_point_distance = get("max_point_distance", p.max_point_distance);
    p.max_segment_jump = get("max_segment_jump", p.max_segment_jump);
    p.max_path_length_factor =
        get("max_path_length_factor", p.max_path_length_factor);
    p.max_curvature = get("max_curvature", p.max_curvature);
    return p;
  }

  // Resolve transform planning_frame <- frame_id. Returns true with
  // identity when no transform is needed (same/empty frame, or TF
  // disabled and frames match); false when the message must drop.
  bool lookupToPlanning(const std::string& frame_id,
                        const rclcpp::Time& stamp, const char* what,
                        geometry_msgs::msg::TransformStamped& out) {
    out = geometry_msgs::msg::TransformStamped{};
    out.transform.rotation.w = 1.0;
    if (planning_frame_.empty() || frame_id.empty() ||
        frame_id == planning_frame_) {
      return true;
    }
    if (!use_tf_ || !tf_buffer_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "%s frame '%s' != planning_frame '%s' and TF "
                           "disabled, dropping",
                           what, frame_id.c_str(), planning_frame_.c_str());
      return false;
    }
    try {
      out = tf_buffer_->lookupTransform(
          planning_frame_, frame_id, stamp,
          rclcpp::Duration::from_seconds(tf_timeout_sec_));
      return true;
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "%s TF %s->%s failed: %s, dropping", what,
                           frame_id.c_str(), planning_frame_.c_str(), e.what());
      return false;
    }
  }

  static hng::Pose2D applyTransform(
      const geometry_msgs::msg::TransformStamped& tf, const hng::Pose2D& p) {
    const auto& q = tf.transform.rotation;
    const double yaw = yawFromQuaternion(q.x, q.y, q.z, q.w);
    const double c = std::cos(yaw), s = std::sin(yaw);
    hng::Pose2D out;
    out.x = c * p.x - s * p.y + tf.transform.translation.x;
    out.y = s * p.x + c * p.y + tf.transform.translation.y;
    out.yaw = hng::normalizeAngle(p.yaw + yaw);
    return out;
  }

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    geometry_msgs::msg::TransformStamped tf;
    if (!lookupToPlanning(msg->header.frame_id,
                          rclcpp::Time(msg->header.stamp), "odom", tf)) {
      return;
    }
    hng::Pose2D raw;
    raw.x = msg->pose.pose.position.x;
    raw.y = msg->pose.pose.position.y;
    const auto& q = msg->pose.pose.orientation;
    raw.yaw = yawFromQuaternion(q.x, q.y, q.z, q.w);
    const hng::Pose2D pose = applyTransform(tf, raw);
    if (!hng::isFinite(pose)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "non-finite odom pose, dropping");
      return;
    }
    pose_ = pose;
    const double t = nowSeconds();
    follower_->setOdom(pose, t);
    supervisor_->updateTopic("odom", t);
  }

  void onPath(const nav_msgs::msg::Path::SharedPtr msg) {
    geometry_msgs::msg::TransformStamped tf;
    if (!lookupToPlanning(msg->header.frame_id,
                          rclcpp::Time(msg->header.stamp), "trajectory", tf)) {
      return;
    }
    if (!pose_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "trajectory received before any odom, dropping");
      return;
    }
    std::vector<hng::PathPoint> path;
    path.reserve(msg->poses.size());
    for (const auto& stamped : msg->poses) {
      hng::Pose2D raw;
      raw.x = stamped.pose.position.x;
      raw.y = stamped.pose.position.y;
      const hng::Pose2D p = applyTransform(tf, raw);
      hng::PathPoint point;
      point.x = p.x;
      point.y = p.y;
      path.push_back(point);
    }
    const hng::GuardResult result = guard_->check(path, *pose_);
    if (!result.ok) {
      last_guard_reason_ = result.reason;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "trajectory rejected: %s", result.reason.c_str());
      return;
    }
    follower_->setTimeScale(result.time_scale);
    if (result.time_scale > 1.0) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "trajectory dynamics exceed humanoid limits, executing at "
          "time_scale=%.2f",
          result.time_scale);
    }
    last_guard_reason_.clear();
    const double t = nowSeconds();
    if (follower_->setPath(path, t)) {
      supervisor_->updateTopic("path", t);
    }
  }

  void onTimer() {
    const double t = nowSeconds();
    const hng::FollowerOutput out = follower_->step(t);
    hng::Command cmd = out.cmd;

    if (pose_) {
      supervisor_->updateMotion(cmd, *pose_, t);
    }
    const hng::Diagnostic diag = supervisor_->evaluate(t);
    if (diag.state == hng::SupervisorState::kFaultLatched) {
      cmd = hng::Command{};  // fault override: zero velocity
    }

    geometry_msgs::msg::Twist twist;
    twist.linear.x = cmd.vx;
    twist.linear.y = cmd.vy;
    twist.angular.z = cmd.wz;
    cmd_pub_->publish(twist);
    supervisor_->updateTopic("cmd", t);

    std_msgs::msg::String status;
    status.data = std::string("state=") + supervisorStateName(diag.state) +
                  " follower=" + statusName(out.status);
    if (!last_guard_reason_.empty()) {
      status.data += " guard_reject=\"" + last_guard_reason_ + "\"";
    }
    for (const hng::Issue& issue : diag.issues) {
      status.data += " issue[" + issue.subject + "]=\"" + issue.message + "\"";
    }
    status_pub_->publish(status);
  }

  std::string trajectory_topic_;
  std::string odom_topic_;
  std::string cmd_vel_topic_;
  std::string status_topic_;
  std::string planning_frame_;
  bool use_tf_ = true;
  double tf_timeout_sec_ = 0.1;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::string last_guard_reason_;

  std::unique_ptr<hng::TrajectoryGuard> guard_;
  std::unique_ptr<hng::FollowerCore> follower_;
  std::unique_ptr<hng::SafetySupervisor> supervisor_;
  std::optional<hng::Pose2D> pose_;

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr reset_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<PathToCmdvelNode>());
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("path_to_cmdvel_node"), "startup failed: %s",
                 e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
