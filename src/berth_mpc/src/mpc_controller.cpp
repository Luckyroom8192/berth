#include "berth_mpc/mpc_controller.hpp"

#include <pluginlib/class_list_macros.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace berth::mpc {

namespace {

template <typename T>
T getParam(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
    const std::string& name,
    const T& fallback) {
  if (!node->has_parameter(name)) {
    node->declare_parameter<T>(name, fallback);
  }
  return node->get_parameter(name).get_value<T>();
}

double extractYaw(const geometry_msgs::msg::Quaternion& q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

Control rampToward(const Control& prev, const Control& target, const MpcConfig& cfg) {
  const double dv = cfg.max_accel * cfg.dt;
  const double dw = cfg.max_alpha * cfg.dt;
  return {
      std::clamp(target.v, prev.v - dv, prev.v + dv),
      std::clamp(target.omega, prev.omega - dw, prev.omega + dw),
  };
}

std::vector<RefPoint> buildRefHorizon(
    const nav_msgs::msg::Path& plan,
    const Pose2D& current,
    int horizon,
    double dt,
    double v_target,
    double omega_max,
    double stop_backoff = 0.0) {
  const auto& poses = plan.poses;
  const std::size_t n = poses.size();

  std::size_t closest = 0;
  double best_d2 = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < n; ++i) {
    const double dx = poses[i].pose.position.x - current.x;
    const double dy = poses[i].pose.position.y - current.y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2 = d2;
      closest = i;
    }
  }

  std::vector<double> arc(n, 0.0);
  for (std::size_t i = 1; i < n; ++i) {
    const double dx = poses[i].pose.position.x - poses[i - 1].pose.position.x;
    const double dy = poses[i].pose.position.y - poses[i - 1].pose.position.y;
    arc[i] = arc[i - 1] + std::hypot(dx, dy);
  }

  double s0 = arc[closest];
  if (closest + 1 < n) {
    const double sx = poses[closest + 1].pose.position.x - poses[closest].pose.position.x;
    const double sy = poses[closest + 1].pose.position.y - poses[closest].pose.position.y;
    const double len = std::hypot(sx, sy);
    if (len > 1e-6) {
      const double rx = current.x - poses[closest].pose.position.x;
      const double ry = current.y - poses[closest].pose.position.y;
      s0 += std::clamp((rx * sx + ry * sy) / len, 0.0, len);
    }
  }
  const double s_end = std::max(0.0, arc.back() - stop_backoff);
  auto sampleXY = [&](double s) -> std::pair<double, double> {
    s = std::min(s, s_end);
    if (s >= arc.back() || n == 1) {
      return {poses.back().pose.position.x, poses.back().pose.position.y};
    }
    const auto it = std::upper_bound(arc.begin(), arc.end(), s);
    const std::size_t hi = static_cast<std::size_t>(it - arc.begin());
    const std::size_t lo = hi - 1;
    const double span = arc[hi] - arc[lo];
    const double t = (span > 1e-6) ? (s - arc[lo]) / span : 0.0;
    return {
        poses[lo].pose.position.x + t * (poses[hi].pose.position.x - poses[lo].pose.position.x),
        poses[lo].pose.position.y + t * (poses[hi].pose.position.y - poses[lo].pose.position.y),
    };
  };

  const double goal_yaw = extractYaw(poses.back().pose.orientation);
  std::vector<RefPoint> ref(static_cast<std::size_t>(horizon + 1));
  for (int k = 0; k <= horizon; ++k) {
    const auto [x, y] = sampleXY(s0 + k * v_target * dt);
    ref[k].x = x;
    ref[k].y = y;
  }

  for (int k = 0; k < horizon; ++k) {
    const double dx = ref[k + 1].x - ref[k].x;
    const double dy = ref[k + 1].y - ref[k].y;
    const double dist = std::hypot(dx, dy);
    if (dist > 1e-4) {
      ref[k].yaw = std::atan2(dy, dx);
      ref[k].v = dist / dt;
    } else {
      ref[k].yaw = goal_yaw;
      ref[k].v = 0.0;
    }
  }
  ref[horizon].yaw = (ref[horizon - 1].v > 1e-4) ? ref[horizon - 1].yaw : goal_yaw;
  ref[horizon].v = ref[horizon - 1].v;

  for (int k = 0; k < horizon; ++k) {
    ref[k].omega = std::clamp(wrapAngle(ref[k + 1].yaw - ref[k].yaw) / dt,
                              -omega_max, omega_max);
  }
  return ref;
}

}  // namespace

void MpcController::configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) {
  auto node = parent.lock();
  tf_buffer_ = std::move(tf);
  clock_ = node->get_clock();
  logger_ = node->get_logger();

  MpcConfig cfg;
  cfg.horizon = getParam<int>(node, name + ".horizon", cfg.horizon);
  cfg.dt = getParam<double>(node, name + ".dt", cfg.dt);
  cfg.v_max = getParam<double>(node, name + ".v_max", cfg.v_max);
  cfg.omega_max = getParam<double>(node, name + ".omega_max", cfg.omega_max);
  cfg.max_accel = getParam<double>(node, name + ".max_accel", cfg.max_accel);
  cfg.max_alpha = getParam<double>(node, name + ".max_alpha", cfg.max_alpha);
  cfg.dock_v_max = getParam<double>(node, name + ".dock_v_max", cfg.dock_v_max);
  cfg.dock_max_overshoot = getParam<double>(node, name + ".dock_max_overshoot", cfg.dock_max_overshoot);
  cfg.dock_max_undershoot = getParam<double>(node, name + ".dock_max_undershoot", cfg.dock_max_undershoot);
  dock_trigger_dist_ = getParam<double>(node, name + ".dock_trigger_dist", 0.8);

  speed_limit_v_ = cfg.v_max;
  mpc_ = KinematicMpc(cfg);
  docking_pub_ = node->create_publisher<std_msgs::msg::Bool>("/berth_mpc/docking", 10);
}

void MpcController::cleanup() {
  docking_pub_.reset();
  global_plan_.poses.clear();
}

void MpcController::activate() {
  docking_pub_->on_activate();
  prev_cmd_ = {};
  docking_ = false;
  has_goal_ = false;
}

void MpcController::deactivate() {
  docking_pub_->on_deactivate();
  prev_cmd_ = {};
  docking_ = false;
  has_goal_ = false;
}

void MpcController::setPlan(const nav_msgs::msg::Path& path) {
  if (!path.poses.empty()) {
    const auto& gp = path.poses.back().pose;
    const Pose2D new_goal{gp.position.x, gp.position.y, extractYaw(gp.orientation)};
    if (!has_goal_ || std::hypot(new_goal.x - last_goal_.x, new_goal.y - last_goal_.y) > 0.15) {
      docking_ = false;
      prev_cmd_ = {};
      last_goal_ = new_goal;
      has_goal_ = true;
    }
  }
  global_plan_ = path;
}

void MpcController::setSpeedLimit(const double& speed_limit, const bool& percentage) {
  const double v_max = mpc_.config().v_max;
  if (speed_limit <= 0.0) {
    speed_limit_v_ = v_max;
  } else {
    speed_limit_v_ = percentage ? v_max * (speed_limit / 100.0) : std::min(speed_limit, v_max);
  }
}

geometry_msgs::msg::TwistStamped MpcController::computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped& pose,
    const geometry_msgs::msg::Twist&,
    nav2_core::GoalChecker*) {
  geometry_msgs::msg::TwistStamped out;
  out.header = pose.header;

  if (global_plan_.poses.empty()) {
    prev_cmd_ = {};
    return out;
  }

  geometry_msgs::msg::PoseStamped pose_in_plan = pose;
  if (pose.header.frame_id != global_plan_.header.frame_id) {
    try {
      pose_in_plan = tf_buffer_->transform(
          pose, global_plan_.header.frame_id, tf2::durationFromSec(0.1));
    } catch (const tf2::TransformException& ex) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000, "TF lookup failed: %s", ex.what());
      prev_cmd_ = rampToward(prev_cmd_, {}, mpc_.config());
      out.twist.linear.x = prev_cmd_.v;
      out.twist.angular.z = prev_cmd_.omega;
      return out;
    }
  }

  const auto& cfg = mpc_.config();
  const Pose2D current{
      pose_in_plan.pose.position.x,
      pose_in_plan.pose.position.y,
      extractYaw(pose_in_plan.pose.orientation),
  };
  const auto& goal_msg = global_plan_.poses.back().pose;
  const Pose2D goal{
      goal_msg.position.x,
      goal_msg.position.y,
      extractYaw(goal_msg.orientation),
  };
  const double dist_to_goal = std::hypot(goal.x - current.x, goal.y - current.y);

  const bool was_docking = docking_;
  if (!docking_ && dist_to_goal <= dock_trigger_dist_) {
    docking_ = true;
  } else if (docking_ && dist_to_goal > dock_trigger_dist_ + 0.25) {
    docking_ = false;
  }
  if (docking_ != was_docking) {
    RCLCPP_INFO(logger_, "%s precision-docking mode (dist=%.2f m)",
                docking_ ? "Entering" : "Exiting", dist_to_goal);
  }

  std_msgs::msg::Bool dock_msg;
  dock_msg.data = docking_;
  docking_pub_->publish(dock_msg);

  const Eigen::Vector3d e_goal = toLocalError(current, goal);
  const bool in_dock_xy =
      e_goal(0) >= -cfg.dock_max_undershoot &&
      e_goal(0) <= cfg.dock_max_overshoot &&
      std::abs(e_goal(1)) <= cfg.dock_lateral_tol;

  Control cmd{};
  if (docking_ && in_dock_xy) {
    if (std::abs(e_goal(2)) > cfg.dock_yaw_tol) {
      const double target_w = std::clamp(-2.0 * e_goal(2), -cfg.omega_max, cfg.omega_max);
      cmd = rampToward(prev_cmd_, {0.0, target_w}, cfg);
    }
  } else {
    double v_target = std::min(cfg.v_max, speed_limit_v_);
    if (docking_) {
      const double scale = std::clamp(dist_to_goal / 0.25, 0.0, 1.0);
      v_target = std::max(0.03, cfg.dock_v_max * scale);
    }
    const double backoff =
        docking_ ? std::max(0.0, 0.5 * (cfg.dock_max_undershoot - cfg.dock_max_overshoot)) : 0.0;
    const auto ref = buildRefHorizon(
        global_plan_, current, cfg.horizon, cfg.dt, v_target, cfg.omega_max, backoff);
    const std::size_t look_idx = static_cast<std::size_t>(std::min(5, cfg.horizon));
    const double tdx = ref[look_idx].x - ref[0].x;
    const double tdy = ref[look_idx].y - ref[0].y;
    const double path_yaw = (std::hypot(tdx, tdy) > 0.03) ? std::atan2(tdy, tdx) : ref[0].yaw;
    const double heading_err = wrapAngle(path_yaw - current.yaw);

    if (ref[0].v > 1e-4 && std::abs(heading_err) > 0.7 && dist_to_goal > 0.15) {
      const double target_w = std::clamp(2.0 * heading_err, -cfg.omega_max, cfg.omega_max);
      cmd = rampToward(prev_cmd_, {0.0, target_w}, cfg);
    } else if (const auto res = mpc_.solve(current, prev_cmd_, ref, docking_); res.solved) {
      cmd = res.cmd;
    } else {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 500, "MPC infeasible; braking to stop");
      cmd = rampToward(prev_cmd_, {}, cfg);
    }
  }

  prev_cmd_ = cmd;
  out.twist.linear.x = cmd.v;
  out.twist.angular.z = cmd.omega;
  return out;
}

}  // namespace berth::mpc

PLUGINLIB_EXPORT_CLASS(berth::mpc::MpcController, nav2_core::Controller)
