#pragma once

#include <Eigen/Dense>
#include <cmath>
#include <cstdint>
#include <numbers>

namespace berth::ekf {

using Vec5 = Eigen::Matrix<double, 5, 1>;
using Mat5 = Eigen::Matrix<double, 5, 5>;

inline double wrapAngle(double rad) {
  return std::remainder(rad, 2.0 * std::numbers::pi);
}

class Ekf2D {
 public:
  explicit Ekf2D(double pose_gate_sq = 11.345);  // chi^2(df=3, p=0.99)

  void reset(const Vec5& x0, const Mat5& P0);
  void predict(double dt);

  void updateWheelOdom(double v, double omega, const Eigen::Matrix2d& R);
  void updateImuYawRate(double omega, double variance);
  bool updatePose(double x, double y, double yaw, const Eigen::Matrix3d& R);

  const Vec5& state() const { return x_; }
  const Mat5& covariance() const { return P_; }
  std::uint64_t rejectedPoses() const { return rejected_poses_; }

 private:
  double pose_gate_sq_;
  Vec5 q_diag_;
  Vec5 x_ = Vec5::Zero();
  Mat5 P_ = Mat5::Identity();
  std::uint64_t rejected_poses_ = 0;
};

}  // namespace berth::ekf