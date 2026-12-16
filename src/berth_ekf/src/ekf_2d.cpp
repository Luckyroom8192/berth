#include "berth_ekf/ekf_2d.hpp"

#include <cmath>

namespace berth::ekf {

Ekf2D::Ekf2D(double pose_gate_sq) : pose_gate_sq_(pose_gate_sq) {
  q_diag_ << 4e-2, 4e-2, 5e-3, 5e-2, 5e-2;
}

void Ekf2D::reset(const Vec5& x0, const Mat5& P0) {
  x_ = x0;
  x_(2) = wrapAngle(x_(2));
  P_ = P0;
  rejected_poses_ = 0;
}

void Ekf2D::predict(double dt) {
  if (dt <= 0.0) {
    return;
  }

  const double yaw = x_(2);
  const double v = x_(3);
  const double omega = x_(4);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);

  // Euler state propagation
  x_(0) += v * c * dt;
  x_(1) += v * s * dt;
  x_(2) = wrapAngle(yaw + omega * dt);

  // Motion model Jacobian
  Mat5 F = Mat5::Identity();
  F(0, 2) = -v * s * dt;
  F(0, 3) = c * dt;
  F(1, 2) = v * c * dt;
  F(1, 3) = s * dt;
  F(2, 4) = dt;

  const Mat5 Q = (q_diag_ * dt).asDiagonal();
  P_ = F * P_ * F.transpose() + Q;
}

void Ekf2D::updateWheelOdom(double v, double omega, const Eigen::Matrix2d& R) {
  Eigen::Matrix<double, 2, 5> H = Eigen::Matrix<double, 2, 5>::Zero();
  H(0, 3) = 1.0;
  H(1, 4) = 1.0;

  const Eigen::Vector2d z(v, omega);
  const Eigen::Vector2d y = z - H * x_;
  const Eigen::Matrix2d S = H * P_ * H.transpose() + R;
  const Eigen::Matrix<double, 5, 2> K = P_ * H.transpose() * S.inverse();

  x_ += K * y;
  P_ = (Mat5::Identity() - K * H) * P_;
}

void Ekf2D::updateImuYawRate(double omega, double variance) {
  Eigen::Matrix<double, 1, 5> H = Eigen::Matrix<double, 1, 5>::Zero();
  H(0, 4) = 1.0;

  const double y = omega - x_(4);
  const double S = P_(4, 4) + variance;
  const Vec5 K = P_.col(4) / S;

  x_ += K * y;
  P_ = (Mat5::Identity() - K * H) * P_;
}

bool Ekf2D::updatePose(double x, double y, double yaw, const Eigen::Matrix3d& R) {
  Eigen::Matrix<double, 3, 5> H = Eigen::Matrix<double, 3, 5>::Zero();
  H(0, 0) = 1.0;
  H(1, 1) = 1.0;
  H(2, 2) = 1.0;

  const Eigen::Vector3d z(x, y, yaw);
  Eigen::Vector3d innov = z - H * x_;
  innov(2) = wrapAngle(innov(2));

  const Eigen::Matrix3d S = H * P_ * H.transpose() + R;
  const Eigen::Matrix3d S_inv = S.inverse();

  // Reject outliers via squared Mahalanobis distance
  const double d2 = innov.dot(S_inv * innov);
  if (d2 > pose_gate_sq_) {
    ++rejected_poses_;
    return false;
  }

  const Eigen::Matrix<double, 5, 3> K = P_ * H.transpose() * S_inv;
  x_ += K * innov;
  x_(2) = wrapAngle(x_(2));
  P_ = (Mat5::Identity() - K * H) * P_;
  return true;
}

}  // namespace berth::ekf