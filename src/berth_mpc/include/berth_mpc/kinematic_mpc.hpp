#pragma once

#include <Eigen/Core>
#include <cmath>
#include <numbers>
#include <vector>

namespace berth::mpc {

struct Pose2D {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

struct RefPoint {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  double v = 0.0;
  double omega = 0.0;
};

struct Control {
  double v = 0.0;
  double omega = 0.0;
};

struct SolveResult {
  bool solved = false;
  Control cmd{};
};

struct MpcConfig {
  int horizon = 15;
  double dt = 0.1;

  // TurtleBot3 Waffle limits
  double v_min = 0.0;
  double v_max = 0.26;
  double omega_max = 1.82;
  double max_accel = 0.5;
  double max_alpha = 2.5;

  // Precision-docking overrides (asymmetric longitudinal window)
  double dock_v_min = -0.05;
  double dock_v_max = 0.12;
  double dock_max_overshoot = 0.02;
  double dock_max_undershoot = 0.05;
  double dock_lateral_tol = 0.03;
  double dock_yaw_tol = 0.05;

  // Tracking cost weights
  double q_x = 10.0;
  double q_y = 40.0;
  double q_yaw = 3.0;
  double dock_q_x = 30.0;
  double dock_q_y = 60.0;
  double dock_q_yaw = 15.0;
  double terminal_scale = 5.0;
  double r_v = 1.0;
  double r_omega = 0.2;
};

inline double wrapAngle(double rad) {
  return std::remainder(rad, 2.0 * std::numbers::pi);
}

inline Eigen::Vector3d toLocalError(const Pose2D& current, const Pose2D& ref) {
  const double dx = current.x - ref.x;
  const double dy = current.y - ref.y;
  const double c = std::cos(ref.yaw);
  const double s = std::sin(ref.yaw);
  return {c * dx + s * dy, -s * dx + c * dy, wrapAngle(current.yaw - ref.yaw)};
}

class KinematicMpc {
 public:
  explicit KinematicMpc(const MpcConfig& config = MpcConfig{});

  SolveResult solve(
      const Pose2D& current,
      const Control& prev_cmd,
      const std::vector<RefPoint>& ref,
      bool docking) const;

  bool isDockReached(const Pose2D& current, const Pose2D& dock) const;
  const MpcConfig& config() const { return cfg_; }

 private:
  MpcConfig cfg_;
};

}  // namespace berth::mpc