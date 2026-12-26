// Synthetic scenario demo (no robot, no recorded data).
// Three scenarios replayed against the core library with clear logs:
//   1. planning line flying far away  -> trajectory guard rejects it
//   2. phantom-obstacle spinning      -> supervisor latches a fault
//   3. normal arrival                 -> follower reaches the goal
#include <cmath>
#include <cstdio>
#include <vector>

#include "path_to_cmdvel/follower_core.hpp"
#include "nav_safety_supervisor/safety_supervisor.hpp"
#include "scan_humanoid_adaptation/trajectory_guard.hpp"

using namespace humanoid_nav_guard;

static std::vector<PathPoint> straightPath(double x0, double x1, double step) {
  std::vector<PathPoint> path;
  for (double x = x0; x <= x1 + 1e-9; x += step) path.push_back({x, 0.0, {}});
  return path;
}

int main() {
  const HumanoidProfile profile;
  TrajectoryGuard guard(profile);
  int failures = 0;

  std::printf("== Scenario 1: planning line flying far away ==\n");
  {
    auto path = straightPath(10.0, 12.0, 0.5);  // robot at origin
    auto r = guard.check(path, Pose2D{0, 0, 0});
    std::printf("guard ok=%d reason=\"%s\"\n", r.ok ? 1 : 0, r.reason.c_str());
    std::printf("expected: rejected, robot does not chase the line\n");
    if (r.ok) ++failures;
  }

  std::printf("\n== Scenario 2: phantom-obstacle spinning in place ==\n");
  {
    SupervisorConfig cfg;
    cfg.monitor_odom = cfg.monitor_path = cfg.monitor_cmd = false;
    SafetySupervisor sup(cfg, 0.0);
    Diagnostic d;
    for (int i = 0; i <= 400; ++i) {
      sup.updateMotion(Command{0.0, 0.0, 0.4}, Pose2D{0, 0, 0}, i * 0.1);
      d = sup.evaluate(i * 0.1);
      if (d.state == SupervisorState::kFaultLatched) {
        std::printf("fault latched at t=%.1f s: %s\n", i * 0.1,
                    d.issues.empty() ? "" : d.issues[0].message.c_str());
        break;
      }
    }
    std::printf("expected: FAULT_LATCHED, adapter overrides zero velocity\n");
    if (d.state != SupervisorState::kFaultLatched) ++failures;
  }

  std::printf("\n== Scenario 3: normal arrival ==\n");
  {
    FollowerCore follower(profile);
    Pose2D pose{0, 0, 0};
    auto path = straightPath(0.0, 1.5, 0.1);
    bool reached = false;
    double t = 0.0;
    for (int i = 0; i < 600 && !reached; ++i) {
      t = i * 0.05;
      follower.setPath(path, t);
      follower.setOdom(pose, t);
      auto out = follower.step(t);
      if (out.status == Status::kGoalReached) {
        reached = true;
        break;
      }
      pose.x += (out.cmd.vx * std::cos(pose.yaw) -
                 out.cmd.vy * std::sin(pose.yaw)) * 0.05;
      pose.y += (out.cmd.vx * std::sin(pose.yaw) +
                 out.cmd.vy * std::cos(pose.yaw)) * 0.05;
      pose.yaw = normalizeAngle(pose.yaw + out.cmd.wz * 0.05);
    }
    std::printf("reached=%d at t=%.2f s, final pose=(%.2f, %.2f)\n",
                reached ? 1 : 0, t, pose.x, pose.y);
    if (!reached) ++failures;
  }

  std::printf("\ndemo failures=%d\n", failures);
  return failures == 0 ? 0 : 1;
}
