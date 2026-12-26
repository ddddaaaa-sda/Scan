// Lightweight self-contained tests (no gtest download).
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

#include "path_to_cmdvel/follower_core.hpp"
#include "humanoid_nav_common/profile_validation.hpp"
#include "nav_safety_supervisor/safety_supervisor.hpp"
#include "scan_humanoid_adaptation/trajectory_guard.hpp"

using namespace humanoid_nav_guard;

static int g_checks = 0;
static int g_failures = 0;

#define CHECK(cond)                                                     \
  do {                                                                  \
    ++g_checks;                                                         \
    if (!(cond)) {                                                      \
      ++g_failures;                                                     \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
    }                                                                   \
  } while (0)

#define CHECK_NEAR(a, b, eps) CHECK(std::abs((a) - (b)) <= (eps))

static bool hasIssue(const Diagnostic& d, IssueCode code,
                     const std::string& subject) {
  for (const auto& i : d.issues) {
    if (i.code == code && i.subject == subject) return true;
  }
  return false;
}

static std::vector<PathPoint> straightPath(double x0, double x1, double step) {
  std::vector<PathPoint> path;
  for (double x = x0; x <= x1 + 1e-9; x += step) path.push_back({x, 0.0, {}});
  return path;
}

int main() {
  const HumanoidProfile profile;
  TrajectoryGuard guard(profile);

  // 1. Normal straight path: guard ok, follower drives forward.
  {
    auto path = straightPath(0.0, 2.0, 0.2);
    auto r = guard.check(path, Pose2D{0, 0, 0});
    CHECK(r.ok);
    CHECK_NEAR(r.time_scale, 1.0, 1e-9);

    FollowerCore follower(profile);
    CHECK(follower.setPath(path, 0.0));
    CHECK(follower.setOdom(Pose2D{0, 0, 0}, 0.0));
    auto out = follower.step(0.0);
    out = follower.step(0.05);
    CHECK(out.status == Status::kOk);
    CHECK(out.cmd.vx > 0.0);
    CHECK_NEAR(out.cmd.vy, 0.0, 1e-6);
    CHECK_NEAR(out.cmd.wz, 0.0, 1e-6);
  }

  // 2. NaN path rejected by guard and follower.
  {
    std::vector<PathPoint> path = {{0, 0, {}}, {std::numeric_limits<double>::quiet_NaN(), 0, {}}};
    CHECK(!guard.check(path, Pose2D{0, 0, 0}).ok);
    FollowerCore follower(profile);
    CHECK(!follower.setPath(path, 0.0));
    CHECK(follower.step(0.0).status == Status::kNoPath);
  }

  // 3. Planning line flying far away (localization jump) rejected.
  {
    auto path = straightPath(10.0, 12.0, 0.5);
    auto r = guard.check(path, Pose2D{0, 0, 0});
    CHECK(!r.ok);
    auto path2 = straightPath(0.0, 20.0, 0.5);
    CHECK(!guard.check(path2, Pose2D{0, 0, 0}).ok);
  }

  // 4. Adjacent-point jump rejected.
  {
    std::vector<PathPoint> path = {{0, 0, {}}, {0.1, 0, {}}, {2.0, 0, {}}};
    CHECK(!guard.check(path, Pose2D{0, 0, 0}).ok);
  }

  // 5. Overspeed trajectory: accepted with time scaling suggestion.
  {
    std::vector<PathPoint> path;
    for (int i = 0; i <= 10; ++i) {
      path.push_back({0.2 * i, 0.0, 0.1 * i});  // 2 m/s, limit is 0.4
    }
    auto r = guard.check(path, Pose2D{0, 0, 0});
    CHECK(r.ok);
    CHECK(r.time_scale >= 4.9);
    CHECK_NEAR(r.max_speed, 2.0, 1e-6);
  }

  // 6. Target behind: turn in place, no forward velocity.
  {
    auto path = straightPath(-2.0, 0.0, 0.2);  // goal behind robot at origin
    // Reverse so path starts near robot and ends behind.
    std::vector<PathPoint> rev(path.rbegin(), path.rend());
    FollowerCore follower(profile);
    CHECK(follower.setPath(rev, 0.0));
    CHECK(follower.setOdom(Pose2D{0, 0, 0}, 0.0));
    auto out = follower.step(0.0);
    out = follower.step(0.05);
    out = follower.step(0.10);
    CHECK(out.status == Status::kTurningInPlace);
    CHECK_NEAR(out.cmd.vx, 0.0, 1e-9);
    CHECK(std::abs(out.cmd.wz) > 0.0);
  }

  // 7. U-shaped path: monotonic progress must not shortcut to return leg.
  {
    std::vector<PathPoint> path = {{0, 0, {}}, {1, 0, {}}, {1, 0.3, {}},
                                   {0, 0.3, {}}, {-1, 0.3, {}}};
    FollowerCore follower(profile);
    CHECK(follower.setPath(path, 0.0));
    // Robot sits on the return leg, but progress starts at the beginning.
    CHECK(follower.setOdom(Pose2D{0, 0.3, 0}, 0.0));
    auto out = follower.step(0.0);
    CHECK(out.target_index <= 1);
  }

  // 8. Timeout: stale path/odom stops the robot.
  {
    FollowerCore follower(profile);
    CHECK(follower.setPath(straightPath(0.0, 2.0, 0.2), 0.0));
    CHECK(follower.setOdom(Pose2D{0, 0, 0}, 0.0));
    CHECK(follower.step(0.0).cmd.vx >= 0.0);
    auto out = follower.step(10.0);
    CHECK(out.status == Status::kPathTimeout);
    CHECK_NEAR(out.cmd.vx, 0.0, 1e-9);
    CHECK_NEAR(out.cmd.wz, 0.0, 1e-9);
  }

  // 9. Goal latch: stays reached until a new path arrives.
  {
    FollowerCore follower(profile);
    CHECK(follower.setPath(straightPath(0.0, 0.2, 0.1), 0.0));
    CHECK(follower.setOdom(Pose2D{0, 0, 0}, 0.0));
    CHECK(follower.step(0.0).status == Status::kGoalReached);
    CHECK(follower.setOdom(Pose2D{-1, 0, 0}, 0.1));  // drifted away
    auto out = follower.step(0.1);
    CHECK(out.status == Status::kGoalReached);
    CHECK_NEAR(out.cmd.vx, 0.0, 1e-9);
  }

  // 10. Asymmetric clamp: backward/lateral limits differ from forward.
  {
    Command c = clampCommand(Command{-1.0, 1.0, 1.0}, profile);
    CHECK_NEAR(c.vx, -profile.max_vx_backward, 1e-9);
    CHECK_NEAR(c.vy, profile.max_vy, 1e-9);
    CHECK_NEAR(c.wz, profile.max_wz, 1e-9);
    Command nan_cmd = clampCommand(
        Command{std::numeric_limits<double>::quiet_NaN(), 0, 0}, profile);
    CHECK_NEAR(nan_cmd.vx, 0.0, 1e-9);
  }

  // 11. Invalid profile: multiple explicit errors.
  {
    HumanoidProfile bad = profile;
    bad.max_vx_forward = -1.0;
    bad.slow_heading = 1.5;
    bad.stop_heading = 1.2;
    bad.planning_horizon = 0.0;
    auto errors = validateProfile(bad);
    CHECK(errors.size() >= 3);
    CHECK(validateProfile(profile).empty());
  }

  // Supervisor tests: topic monitoring off unless stated.
  SupervisorConfig cfg;
  cfg.monitor_odom = cfg.monitor_path = cfg.monitor_cmd = false;

  // 12. Spinning without progress (phantom-obstacle stuck rotation).
  {
    SafetySupervisor sup(cfg, 0.0);
    for (int i = 0; i <= 400; ++i) {
      sup.updateMotion(Command{0.0, 0.0, 0.4}, Pose2D{0, 0, 0}, i * 0.1);
    }
    auto d = sup.evaluate(40.0);
    CHECK(hasIssue(d, IssueCode::kSpinningNoProgress, "base"));
    CHECK(d.state == SupervisorState::kFaultLatched);
  }

  // 13. Topic watchdog: odom timeout is a fault, path timeout degraded.
  {
    SupervisorConfig cfg2;
    SafetySupervisor sup(cfg2, 0.0);
    sup.updateTopic("odom", 0.0);
    sup.updateTopic("path", 0.0);
    sup.updateTopic("cmd", 0.0);
    CHECK(sup.evaluate(0.1).state == SupervisorState::kNormal);
    sup.updateTopic("odom", 0.8);
    sup.updateTopic("cmd", 0.8);
    auto d = sup.evaluate(0.8);  // path stale > 1.0? no: 0.8 < 1.0
    CHECK(d.state == SupervisorState::kNormal);
    sup.updateTopic("odom", 1.2);
    sup.updateTopic("cmd", 1.2);
    d = sup.evaluate(1.2);  // path stale 1.2 > 1.0, degraded only
    CHECK(hasIssue(d, IssueCode::kTopicTimeout, "path"));
    CHECK(d.state == SupervisorState::kDegraded);
  }


  // 14. Synthetic scenario: normal arrival under kinematic integration.
  {
    FollowerCore follower(profile);
    Pose2D pose{0, 0, 0};
    auto path = straightPath(0.0, 1.5, 0.1);
    CHECK(guard.check(path, pose).ok);
    bool reached = false;
    for (int i = 0; i < 600 && !reached; ++i) {
      const double t = i * 0.05;
      follower.setPath(path, t);
      follower.setOdom(pose, t);
      auto out = follower.step(t);
      if (out.status == Status::kGoalReached) { reached = true; break; }
      pose.x += (out.cmd.vx * std::cos(pose.yaw) - out.cmd.vy * std::sin(pose.yaw)) * 0.05;
      pose.y += (out.cmd.vx * std::sin(pose.yaw) + out.cmd.vy * std::cos(pose.yaw)) * 0.05;
      pose.yaw = normalizeAngle(pose.yaw + out.cmd.wz * 0.05);
    }
    CHECK(reached);
    CHECK(std::hypot(1.5 - pose.x, pose.y) <= profile.goal_tolerance + 1e-6);
  }

  // 15. Synthetic scenario: odom watchdog fault latches, manual reset clears.
  {
    SupervisorConfig cfg3;
    SafetySupervisor sup(cfg3, 0.0);
    sup.updateTopic("odom", 0.0);
    sup.updateTopic("path", 0.0);
    sup.updateTopic("cmd", 0.0);
    sup.updateTopic("path", 1.0);
    sup.updateTopic("cmd", 1.0);
    auto d = sup.evaluate(1.0);  // odom stale 1.0 > 0.5: fault
    CHECK(hasIssue(d, IssueCode::kTopicTimeout, "odom"));
    CHECK(d.state == SupervisorState::kFaultLatched);
    sup.updateTopic("odom", 1.1);
    sup.updateTopic("path", 1.1);
    sup.updateTopic("cmd", 1.1);
    CHECK(sup.evaluate(1.1).state == SupervisorState::kFaultLatched);
    sup.resetFaults(1.1);
    CHECK(sup.evaluate(1.1).state == SupervisorState::kNormal);
  }

  // 16. Velocity-scaled lookahead: at rest uses min, at speed grows.
  {
    HumanoidProfile pv = profile;
    pv.lookahead_time = 3.0;  // make scaling visible at low P-gain speed
    FollowerCore follower(pv);
    auto path = straightPath(0.0, 5.0, 0.1);
    follower.setPath(path, 0.0);
    follower.setOdom(Pose2D{0, 0, 0}, 0.0);
    auto out0 = follower.step(0.0);
    CHECK(std::abs(out0.lookahead_used - profile.min_lookahead) < 1e-9);
    // Drive several steps so prev_cmd speed builds up.
    FollowerOutput out1;
    for (int i = 1; i <= 40; ++i) {
      follower.setPath(path, i * 0.05);
      follower.setOdom(Pose2D{0, 0, 0}, i * 0.05);
      out1 = follower.step(i * 0.05);
    }
    CHECK(out1.lookahead_used > profile.min_lookahead);
    CHECK(out1.lookahead_used <= profile.max_lookahead + 1e-9);
  }

  // 17. Curvature regulation caps speed in a sharp curve.
  {
    HumanoidProfile p2 = profile;
    p2.max_lateral_accel = 0.05;  // tight bound -> visible cap
    FollowerCore follower(p2);
    // Path bending left: points along a quarter circle radius 0.5 m.
    std::vector<PathPoint> curve;
    for (int i = 0; i <= 20; ++i) {
      const double a = i * 0.05;  // rad
      PathPoint pt; pt.x = 0.5 * std::sin(a); pt.y = 0.5 * (1 - std::cos(a)); curve.push_back(pt);
    }
    FollowerOutput out;
    for (int i = 0; i <= 40; ++i) {
      follower.setPath(curve, i * 0.05);
      follower.setOdom(Pose2D{0, 0, 0}, i * 0.05);
      out = follower.step(i * 0.05);
    }
    const double speed = std::hypot(out.cmd.vx, out.cmd.vy);
    CHECK(std::abs(out.curvature) > 0.1);
    // After accel limiting settles, lateral accel within bound + slack.
    CHECK(speed * speed * std::abs(out.curvature) <=
          p2.max_lateral_accel + 0.02);
  }

  // 18. Invalid lookahead profile rejected.
  {
    HumanoidProfile bad = profile;
    bad.min_lookahead = 1.0;
    bad.max_lookahead = 0.5;
    CHECK(!validateProfile(bad).empty());
  }

  // 19. Routine replan (same goal) must not reset progress/latch.
  {
    FollowerCore follower(profile);
    auto path = straightPath(0.0, 2.0, 0.1);
    follower.setPath(path, 0.0);
    follower.setOdom(Pose2D{1.0, 0, 0}, 0.0);
    auto o1 = follower.step(0.0);
    CHECK(o1.target_index > 5);  // progress advanced past midpoint
    follower.setPath(path, 0.05);  // replan, same goal
    follower.setOdom(Pose2D{1.0, 0, 0}, 0.05);
    auto o2 = follower.step(0.05);
    CHECK(o2.target_index >= o1.target_index);
    // New goal far away resets.
    auto path2 = straightPath(0.0, 5.0, 0.1);
    follower.setPath(path2, 0.1);
    follower.setOdom(Pose2D{0.0, 0, 0}, 0.1);
    auto o3 = follower.step(0.1);
    CHECK(o3.target_index < o1.target_index);
  }

  // 20. Closed-loop straight run must not crawl at the end:
  // 2 m path reaches goal tolerance well under the old ~13 s.
  {
    FollowerCore follower(profile);
    auto path = straightPath(0.0, 2.0, 0.1);
    Pose2D pose{0, 0, 0};
    double t = 0.0;
    bool reached = false;
    for (int i = 0; i < 200; ++i) {
      t = i * 0.05;
      follower.setPath(path, t);
      follower.setOdom(pose, t);
      auto out = follower.step(t);
      if (out.status == Status::kGoalReached) { reached = true; break; }
      pose.x += out.cmd.vx * 0.05;
      pose.y += out.cmd.vy * 0.05;
      pose.yaw = normalizeAngle(pose.yaw + out.cmd.wz * 0.05);
    }
    CHECK(reached);
    CHECK(t < 10.0);
  }

  // 21. Time scale divides commands.
  {
    FollowerCore a(profile), b(profile);
    auto path = straightPath(0.0, 5.0, 0.1);
    a.setPath(path, 0.0); a.setOdom(Pose2D{0,0,0}, 0.0);
    b.setPath(path, 0.0); b.setOdom(Pose2D{0,0,0}, 0.0);
    b.setTimeScale(2.0);
    FollowerOutput oa, ob;
    for (int i = 0; i < 40; ++i) {
      a.setPath(path, i*0.05); a.setOdom(Pose2D{0,0,0}, i*0.05); oa = a.step(i*0.05);
      b.setPath(path, i*0.05); b.setOdom(Pose2D{0,0,0}, i*0.05); ob = b.step(i*0.05);
    }
    CHECK(ob.cmd.vx < oa.cmd.vx * 0.75);
    CHECK(ob.cmd.vx > 0.0);
  }

  // 22. Final heading alignment before goal latch.
  {
    FollowerCore follower(profile);
    auto path = straightPath(0.0, 1.0, 0.1);  // goal heading = +x
    follower.setPath(path, 0.0);
    follower.setOdom(Pose2D{0.9, 0, 1.57}, 0.0);  // at goal, facing +y
    auto o1 = follower.step(0.0);
    CHECK(o1.status == Status::kAligningHeading);
    CHECK(o1.cmd.wz < 0.0);  // turn clockwise toward +x
    follower.setOdom(Pose2D{0.9, 0, 0.05}, 0.05);
    auto o2 = follower.step(0.05);
    CHECK(o2.status == Status::kGoalReached);
  }

  std::printf("checks=%d failures=%d\n", g_checks, g_failures);

  // Simple local timing (this machine only, NOT NX measurement).
  {
    FollowerCore follower(profile);
    auto path = straightPath(0.0, 100.0, 0.1);
    follower.setPath(path, 0.0);
    follower.setOdom(Pose2D{0, 0, 0}, 0.0);
    const int kIters = 100000;
    auto t0 = std::chrono::steady_clock::now();
    double sink = 0.0;
    for (int i = 0; i < kIters; ++i) {
      const double now = i * 0.05;
      if (i % 10 == 0) {
        follower.setPath(path, now);
        follower.setOdom(Pose2D{0, 0, 0}, now);
      }
      sink += follower.step(now).cmd.vx;
    }
    auto t1 = std::chrono::steady_clock::now();
    const double us =
        std::chrono::duration<double, std::micro>(t1 - t0).count() / kIters;
    std::printf("follower step: %.3f us/step (local x86, not NX; sink=%f)\n",
                us, sink);
  }

  return g_failures == 0 ? 0 : 1;
}
