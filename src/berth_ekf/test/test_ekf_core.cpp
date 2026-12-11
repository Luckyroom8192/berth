#include "berth_ekf/ekf_2d.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <numbers>

using berth::ekf::Ekf2D;
using berth::ekf::Mat5;
using berth::ekf::Vec5;
using berth::ekf::wrapAngle;

TEST(Ekf2DTest, PredictCircularArc) {
  Ekf2D ekf;
  const double v = 1.0;
  const double omega = std::numbers::pi / 4.0;
  Vec5 x0;
  x0 << 0.0, 0.0, 0.0, v, omega;
  ekf.reset(x0, Mat5::Identity() * 0.01);

  for (int i = 0; i < 200; ++i) {
    ekf.predict(0.01);
  }

  const double r = v / omega;
  EXPECT_NEAR(ekf.state()(0), r, 1e-2);
  EXPECT_NEAR(ekf.state()(1), r, 1e-2);
  EXPECT_NEAR(ekf.state()(2), std::numbers::pi / 2.0, 1e-6);
}

TEST(Ekf2DTest, PoseUpdateConverges) {
  Ekf2D ekf;
  Vec5 x0;
  x0 << 1.25, 1.80, 0.15, 0.0, 0.0;
  ekf.reset(x0, Mat5::Identity() * 0.5);

  const Eigen::Matrix3d R = Eigen::Vector3d(0.04, 0.04, 0.02).asDiagonal();
  for (int i = 0; i < 30; ++i) {
    ASSERT_TRUE(ekf.updatePose(1.0, 2.0, 0.0, R));
  }

  EXPECT_NEAR(ekf.state()(0), 1.0, 0.02);
  EXPECT_NEAR(ekf.state()(1), 2.0, 0.02);
  EXPECT_NEAR(ekf.state()(2), 0.0, 0.02);
  EXPECT_EQ(ekf.rejectedPoses(), 0U);
}

TEST(Ekf2DTest, MahalanobisGateRejectsSpike) {
  Ekf2D ekf;
  Vec5 x0;
  x0 << 3.0, 4.0, 0.2, 0.0, 0.0;
  ekf.reset(x0, Mat5::Identity() * 0.01);

  const Eigen::Matrix3d R = Eigen::Vector3d(0.02, 0.02, 0.01).asDiagonal();
  EXPECT_FALSE(ekf.updatePose(5.0, 4.0, 0.2, R));  // 2.0 m jump
  EXPECT_TRUE(ekf.state().isApprox(x0, 1e-12));
  EXPECT_EQ(ekf.rejectedPoses(), 1U);

  EXPECT_TRUE(ekf.updatePose(3.05, 3.97, 0.21, R));
}

TEST(Ekf2DTest, HeadingWrapsAcrossPi) {
  Ekf2D ekf;
  Vec5 x0;
  x0 << 0.0, 0.0, std::numbers::pi - 0.03, 0.0, 0.0;
  ekf.reset(x0, Mat5::Identity() * 0.01);

  const Eigen::Matrix3d R = Eigen::Vector3d(0.01, 0.01, 0.01).asDiagonal();
  ASSERT_TRUE(ekf.updatePose(0.0, 0.0, -std::numbers::pi + 0.03, R));
  EXPECT_LT(std::abs(wrapAngle(ekf.state()(2) - std::numbers::pi)), 0.01);
}

TEST(Ekf2DTest, FusesOdomAndImu) {
  Ekf2D ekf;
  ekf.reset(Vec5::Zero(), Mat5::Identity() * 0.5);

  const Eigen::Matrix2d r_odom = Eigen::Vector2d(0.01, 0.25).asDiagonal();
  ekf.updateWheelOdom(0.6, 0.4, r_odom);
  ekf.updateImuYawRate(0.1, 0.005);

  EXPECT_NEAR(ekf.state()(3), 0.6, 0.02);
  EXPECT_NEAR(ekf.state()(4), 0.1, 0.02);
}