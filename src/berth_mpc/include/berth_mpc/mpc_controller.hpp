#pragma once

#include "berth_mpc/kinematic_mpc.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_core/controller.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2_ros/buffer.h>

#include <memory>
#include <string>

namespace berth::mpc {

class MpcController : public nav2_core::Controller {
 public:
  MpcController() = default;
  ~MpcController() override = default;

  void configure(
      const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
      std::string name,
      std::shared_ptr<tf2_ros::Buffer> tf,
      std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  void setPlan(const nav_msgs::msg::Path& path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
      const geometry_msgs::msg::PoseStamped& pose,
      const geometry_msgs::msg::Twist& velocity,
      nav2_core::GoalChecker* goal_checker) override;

  void setSpeedLimit(const double& speed_limit, const bool& percentage) override;

 private:
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("berth_mpc")};
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr docking_pub_;

  KinematicMpc mpc_;
  nav_msgs::msg::Path global_plan_;
  Control prev_cmd_{};
  double dock_trigger_dist_ = 0.8;
  double speed_limit_v_ = 0.26;
  bool docking_ = false;
  Pose2D last_goal_{};
  bool has_goal_ = false;
};

}  // namespace berth::mpc