#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/condition_node.h>
#include <berth_msgs/msg/fault_code.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <chrono>

#include <cstdint>
#include <string>

namespace berth::bt {

class CovarianceOk : public BT::ConditionNode {
 public:
  CovarianceOk(const std::string& name, const BT::NodeConfig& conf)
      : BT::ConditionNode(name, conf) {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    const std::string topic = getInput<std::string>("topic").value_or("/ekf/odom");

    callback_group_ = node_->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(callback_group_, node_->get_node_base_interface());

    rclcpp::SubscriptionOptions opts;
    opts.callback_group = callback_group_;
    sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        topic, rclcpp::QoS(1),
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          pos_trace_ = msg->pose.covariance[0] + msg->pose.covariance[7];
          yaw_var_ = msg->pose.covariance[35];
          has_msg_ = true;
        },
        opts);
  }

  static BT::PortsList providedPorts() {
    return {
        BT::InputPort<std::string>("topic", "/ekf/odom", "Odometry topic to monitor"),
        BT::InputPort<double>("max_pos_trace", 0.5, "Max var(x) + var(y) in m^2"),
        BT::InputPort<double>("max_yaw_var", 0.25, "Max var(yaw) in rad^2"),
        BT::InputPort<bool>("require_msg", false, "Fail if no message received yet"),
    };
  }

  BT::NodeStatus tick() override {
    executor_.spin_all(std::chrono::milliseconds(20));
    if (!has_msg_) {
      const bool require_msg = getInput<bool>("require_msg").value_or(false);
      return require_msg ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
    }
    const double max_pos = getInput<double>("max_pos_trace").value_or(0.5);
    const double max_yaw = getInput<double>("max_yaw_var").value_or(0.25);
    return (pos_trace_ <= max_pos && yaw_var_ <= max_yaw)
               ? BT::NodeStatus::SUCCESS
               : BT::NodeStatus::FAILURE;
  }

 private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
  double pos_trace_ = 0.0;
  double yaw_var_ = 0.0;
  bool has_msg_ = false;
};

class HaltRobot : public BT::SyncActionNode {
 public:
  HaltRobot(const std::string& name, const BT::NodeConfig& conf)
      : BT::SyncActionNode(name, conf) {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    const std::string topic = getInput<std::string>("topic").value_or("/cmd_vel");
    pub_ = node_->create_publisher<geometry_msgs::msg::Twist>(topic, 10);
  }

  static BT::PortsList providedPorts() {
    return {BT::InputPort<std::string>("topic", "/cmd_vel", "Velocity topic to zero")};
  }

  BT::NodeStatus tick() override {
    pub_->publish(geometry_msgs::msg::Twist{});
    return BT::NodeStatus::SUCCESS;
  }

 private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
};

class EmitFault : public BT::SyncActionNode {
 public:
  EmitFault(const std::string& name, const BT::NodeConfig& conf)
      : BT::SyncActionNode(name, conf) {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    pub_ = node_->create_publisher<berth_msgs::msg::FaultCode>("/berth/faults", 10);
  }

  static BT::PortsList providedPorts() {
    return {
        BT::InputPort<int>("code", 0, "berth_msgs/FaultCode constant"),
        BT::InputPort<std::string>("message", "", "Fault description"),
    };
  }

  BT::NodeStatus tick() override {
    berth_msgs::msg::FaultCode msg;
    msg.stamp = node_->now();
    msg.code = static_cast<std::uint8_t>(getInput<int>("code").value_or(0));
    msg.message = getInput<std::string>("message").value_or("");
    pub_->publish(msg);
    RCLCPP_WARN(node_->get_logger(), "[FAULT %u] %s", msg.code, msg.message.c_str());
    return BT::NodeStatus::SUCCESS;
  }

 private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<berth_msgs::msg::FaultCode>::SharedPtr pub_;
};

}  // namespace berth::bt

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<berth::bt::CovarianceOk>("CovarianceOk");
  factory.registerNodeType<berth::bt::HaltRobot>("HaltRobot");
  factory.registerNodeType<berth::bt::EmitFault>("EmitFault");
}