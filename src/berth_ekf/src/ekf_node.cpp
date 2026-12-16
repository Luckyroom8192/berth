#include "berth_ekf/ekf_2d.hpp"

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/u_int64.hpp>

#include <cmath>

namespace {

using berth::ekf::Ekf2D;
using berth::ekf::Mat5;
using berth::ekf::Vec5;

double extractYaw(const geometry_msgs::msg::Quaternion& q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double validVar(double value, double fallback) {
  return value > 0.0 ? value : fallback;
}

class EkfNode : public rclcpp::Node {
 public:
  EkfNode()
      : Node("berth_ekf_node"),
        ekf_(declare_parameter<double>("pose_gate_sq", 11.345)) {
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/ekf/odom", 10);
    rejected_pub_ = create_publisher<std_msgs::msg::UInt64>("/ekf/rejected_poses", 10);

    init_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", 10,
        [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
          onInitialPose(*msg);
        });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 50,
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          onOdom(*msg);
        });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "/imu", 50,
        [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
          onImu(*msg);
        });
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/pose_meas", 20,
        [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
          onPoseMeas(*msg);
        });
  }

 private:
  rclcpp::Time resolveStamp(const builtin_interfaces::msg::Time& stamp) {
    if (stamp.sec == 0 && stamp.nanosec == 0) {
      return now();
    }
    return rclcpp::Time(stamp, get_clock()->get_clock_type());
  }

  bool predictTo(const rclcpp::Time& stamp, bool allow_lag = false) {
    if (!initialized_) {
      return false;
    }
    const double dt = (stamp - last_stamp_).seconds();
    if (dt < 0.0) {
      return allow_lag && (-dt <= 0.25);
    }
    ekf_.predict(dt);
    last_stamp_ = stamp;
    return true;
  }

  void onInitialPose(const geometry_msgs::msg::PoseWithCovarianceStamped& msg) {
    Vec5 x0 = Vec5::Zero();
    x0(0) = msg.pose.pose.position.x;
    x0(1) = msg.pose.pose.position.y;
    x0(2) = extractYaw(msg.pose.pose.orientation);

    const auto& c = msg.pose.covariance;
    Mat5 P0 = Mat5::Zero();
    P0(0, 0) = validVar(c[0], 0.1);
    P0(1, 1) = validVar(c[7], 0.1);
    P0(2, 2) = validVar(c[35], 0.1);
    P0(3, 3) = 0.1;
    P0(4, 4) = 0.1;

    ekf_.reset(x0, P0);
    last_stamp_ = resolveStamp(msg.header.stamp);
    initialized_ = true;
    publishState(last_stamp_);
    RCLCPP_INFO(get_logger(), "EKF reset to (%.2f, %.2f, %.2f)", x0(0), x0(1), x0(2));
  }

  void onOdom(const nav_msgs::msg::Odometry& msg) {
    const auto stamp = resolveStamp(msg.header.stamp);
    if (!predictTo(stamp)) {
      return;
    }
    const auto& c = msg.twist.covariance;
    Eigen::Matrix2d R = Eigen::Matrix2d::Zero();
    R(0, 0) = validVar(c[0], 0.02);
    R(1, 1) = validVar(c[35], 0.05);

    ekf_.updateWheelOdom(msg.twist.twist.linear.x, msg.twist.twist.angular.z, R);
    publishState(stamp);
  }

  void onImu(const sensor_msgs::msg::Imu& msg) {
    const auto stamp = resolveStamp(msg.header.stamp);
    if (!predictTo(stamp)) {
      return;
    }
    const double var = validVar(msg.angular_velocity_covariance[8], 0.01);
    ekf_.updateImuYawRate(msg.angular_velocity.z, var);
    publishState(stamp);
  }

  void onPoseMeas(const geometry_msgs::msg::PoseWithCovarianceStamped& msg) {
    const auto stamp = resolveStamp(msg.header.stamp);
    if (!predictTo(stamp, true)) {
      return;
    }
    const auto& c = msg.pose.covariance;
    Eigen::Matrix3d R = Eigen::Matrix3d::Zero();
    R(0, 0) = validVar(c[0], 0.05);
    R(1, 1) = validVar(c[7], 0.05);
    R(2, 2) = validVar(c[35], 0.02);

    const double x = msg.pose.pose.position.x;
    const double y = msg.pose.pose.position.y;
    const double yaw = extractYaw(msg.pose.pose.orientation);

    if (!ekf_.updatePose(x, y, yaw, R)) {
      RCLCPP_WARN(get_logger(), "Rejected outlier pose (%.2f, %.2f) [total=%lu]",
                  x, y, ekf_.rejectedPoses());
    }
    publishState(last_stamp_);
  }

  void publishState(const rclcpp::Time& stamp) {
    const Vec5& x = ekf_.state();
    const Mat5& P = ekf_.covariance();

    nav_msgs::msg::Odometry out;
    out.header.stamp = stamp;
    out.header.frame_id = "map";
    out.child_frame_id = "base_footprint";

    out.pose.pose.position.x = x(0);
    out.pose.pose.position.y = x(1);
    out.pose.pose.orientation.z = std::sin(0.5 * x(2));
    out.pose.pose.orientation.w = std::cos(0.5 * x(2));

    out.pose.covariance[0] = P(0, 0);
    out.pose.covariance[1] = P(0, 1);
    out.pose.covariance[5] = P(0, 2);
    out.pose.covariance[6] = P(1, 0);
    out.pose.covariance[7] = P(1, 1);
    out.pose.covariance[11] = P(1, 2);
    out.pose.covariance[30] = P(2, 0);
    out.pose.covariance[31] = P(2, 1);
    out.pose.covariance[35] = P(2, 2);

    out.twist.twist.linear.x = x(3);
    out.twist.twist.angular.z = x(4);
    out.twist.covariance[0] = P(3, 3);
    out.twist.covariance[5] = P(3, 4);
    out.twist.covariance[30] = P(4, 3);
    out.twist.covariance[35] = P(4, 4);

    odom_pub_->publish(out);

    std_msgs::msg::UInt64 count_msg;
    count_msg.data = ekf_.rejectedPoses();
    rejected_pub_->publish(count_msg);
  }

  Ekf2D ekf_;
  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};
  bool initialized_ = false;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr rejected_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EkfNode>());
  rclcpp::shutdown();
  return 0;
}