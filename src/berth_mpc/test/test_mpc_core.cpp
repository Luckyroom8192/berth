#include "berth_mpc/kinematic_mpc.hpp"

#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <vector>

namespace {

using berth::mpc::Control;
using berth::mpc::KinematicMpc;
using berth::mpc::MpcConfig;
using berth::mpc::Pose2D;
using berth::mpc::RefPoint;
using berth::mpc::wrapAngle;

Pose2D stepUnicycle(const Pose2D& p, const Control& u, double dt) {
  return {
      p.x + u.v * std::cos(p.yaw) * dt,
      p.y + u.v * std::sin(p.yaw) * dt,
      wrapAngle(p.yaw + u.omega * dt),
  };
}

TEST(KinematicMpcTest, TracksStraightLineWithLateralOffset) {
  const MpcConfig cfg;
  const KinematicMpc mpc(cfg);
  Pose2D pose{0.0, 0.25, 0.0};
  Control prev{0.20, 0.0};

  for (int step = 0; step < 100; ++step) {
    std::vector<RefPoint> ref;
    for (int k = 0; k <= cfg.horizon; ++k) {
      ref.push_back({pose.x + k * 0.20 * cfg.dt, 0.0, 0.0, 0.20, 0.0});
    }
    const auto res = mpc.solve(pose, prev, ref, false);
    ASSERT_TRUE(res.solved);
    pose = stepUnicycle(pose, res.cmd, cfg.dt);
    prev = res.cmd;
  }

  EXPECT_LT(std::abs(pose.y), 0.02);
  EXPECT_LT(std::abs(pose.yaw), 0.05);
}

TEST(KinematicMpcTest, EnforcesVelocityAndAccelerationLimits) {
  const MpcConfig cfg;
  const KinematicMpc mpc(cfg);
  Pose2D pose{0.0, 0.0, 0.0};
  Control prev{0.0, 0.0};
  const double tol = 1e-3;

  for (int step = 0; step < 20; ++step) {
    std::vector<RefPoint> ref;
    for (int k = 0; k <= cfg.horizon; ++k) {
      ref.push_back({pose.x + 1.0 + k * 0.5 * cfg.dt, 0.0, 0.0, 0.5, 0.0});
    }
    const auto res = mpc.solve(pose, prev, ref, false);
    ASSERT_TRUE(res.solved);
    EXPECT_GE(res.cmd.v, cfg.v_min - tol);
    EXPECT_LE(res.cmd.v, cfg.v_max + tol);
    EXPECT_LE(std::abs(res.cmd.omega), cfg.omega_max + tol);
    EXPECT_LE(std::abs(res.cmd.v - prev.v), cfg.max_accel * cfg.dt + tol);
    EXPECT_LE(std::abs(res.cmd.omega - prev.omega), cfg.max_alpha * cfg.dt + tol);
    pose = stepUnicycle(pose, res.cmd, cfg.dt);
    prev = res.cmd;
  }
}

TEST(KinematicMpcTest, HandlesCruiseToDockSpeedTransition) {
  const MpcConfig cfg;
  const KinematicMpc mpc(cfg);
  const Pose2D pose{-0.6, 0.0, 0.0};
  const Control cruise_cmd{cfg.v_max, 0.0};  // 0.26 > dock_v_max (0.12)

  std::vector<RefPoint> ref;
  for (int k = 0; k <= cfg.horizon; ++k) {
    ref.push_back({pose.x + k * cfg.dock_v_max * cfg.dt, 0.0, 0.0, cfg.dock_v_max, 0.0});
  }

  const auto res = mpc.solve(pose, cruise_cmd, ref, true);
  ASSERT_TRUE(res.solved);
  EXPECT_NEAR(res.cmd.v, cfg.v_max - cfg.max_accel * cfg.dt, 1e-3);
}

TEST(KinematicMpcTest, DockingRespectsOvershootBound) {
  const MpcConfig cfg;
  const KinematicMpc mpc(cfg);
  const Pose2D dock{0.0, 0.0, 0.0};
  Pose2D pose{-0.60, 0.03, 0.05};
  Control prev{0.10, 0.0};

  double max_x = pose.x;
  bool docked = false;
  for (int step = 0; step < 100; ++step) {
    const double s = std::clamp(pose.x, -1.0, 0.0);
    std::vector<RefPoint> ref;
    for (int k = 0; k <= cfg.horizon; ++k) {
      const double xk = std::min(0.0, s + k * cfg.dock_v_max * cfg.dt);
      const double xn = std::min(0.0, s + (k + 1) * cfg.dock_v_max * cfg.dt);
      ref.push_back({xk, 0.0, 0.0, (xn - xk) / cfg.dt, 0.0});
    }
    const auto res = mpc.solve(pose, prev, ref, true);
    ASSERT_TRUE(res.solved);
    pose = stepUnicycle(pose, res.cmd, cfg.dt);
    prev = res.cmd;
    max_x = std::max(max_x, pose.x);
    if (mpc.isDockReached(pose, dock)) {
      docked = true;
      break;
    }
  }

  EXPECT_TRUE(docked);
  EXPECT_LE(max_x, cfg.dock_max_overshoot + 1e-3);
}

TEST(KinematicMpcTest, DockToleranceIsAsymmetric) {
  const KinematicMpc mpc;
  const Pose2D dock{0.0, 0.0, 0.0};
  EXPECT_TRUE(mpc.isDockReached({-0.04, 0.0, 0.0}, dock));
  EXPECT_TRUE(mpc.isDockReached({0.015, 0.0, 0.0}, dock));
  EXPECT_FALSE(mpc.isDockReached({0.03, 0.0, 0.0}, dock));
  EXPECT_FALSE(mpc.isDockReached({-0.06, 0.0, 0.0}, dock));
}

TEST(KinematicMpcTest, RejectsShortReference) {
  const KinematicMpc mpc;
  const auto res = mpc.solve({}, {}, {}, false);
  EXPECT_FALSE(res.solved);
  EXPECT_DOUBLE_EQ(res.cmd.v, 0.0);
  EXPECT_DOUBLE_EQ(res.cmd.omega, 0.0);
}

}  // namespace