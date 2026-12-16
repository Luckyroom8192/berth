#!/usr/bin/env python3
"""Inject wheel slip, IMU yaw-rate drift, and periodic pose spikes in Gazebo."""
import math
import random

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster


def wrap_angle(rad: float) -> float:
    return math.remainder(rad, 2.0 * math.pi)


def yaw_from_q(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def set_yaw(q, yaw: float) -> None:
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(0.5 * yaw)
    q.w = math.cos(0.5 * yaw)


class SensorFaultNode(Node):
    def __init__(self) -> None:
        super().__init__("sensor_fault_node")
        sx = float(self.declare_parameter("start_x", 2.0).value)
        sy = float(self.declare_parameter("start_y", 6.0).value)
        syaw = float(self.declare_parameter("start_yaw", 0.0).value)

        self.pose_source = str(self.declare_parameter("pose_source", "amcl").value)
        self.wheel_slip = float(self.declare_parameter("wheel_slip", 0.0).value)
        self.imu_bias = float(self.declare_parameter("imu_bias", 0.0).value)
        self.pose_rate = float(self.declare_parameter("pose_rate", 5.0).value)
        self.pose_noise_xy = float(self.declare_parameter("pose_noise_xy", 0.015).value)
        self.pose_noise_yaw = float(self.declare_parameter("pose_noise_yaw", 0.01).value)
        self.spike_every = float(self.declare_parameter("spike_every", 0.0).value)
        self.spike_dist = float(self.declare_parameter("spike_dist", 1.5).value)
        self.rng = random.Random(int(self.declare_parameter("seed", 7).value))

        self.odom_x, self.odom_y, self.odom_yaw = 0.0, 0.0, 0.0
        self.raw_x, self.raw_y, self.raw_yaw = sx, sy, syaw
        self.ekf_pose = (sx, sy, syaw)
        self.last_odom_ns = None
        self.last_tf_ns = -1
        self.last_pose_sec = -1e9
        self.next_spike_sec = None

        self.tf_br = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 20)
        self.raw_map_pub = self.create_publisher(Odometry, "/odom_raw_map", 20)
        self.imu_pub = self.create_publisher(Imu, "/imu", 20)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/pose_meas", 10)

        self.create_subscription(Odometry, "/gz/odom", self._on_odom, 50)
        self.create_subscription(Imu, "/gz/imu", self._on_imu, 50)
        self.create_subscription(Odometry, "/ground_truth/odom", self._on_gt, 50)
        self.create_subscription(Odometry, "/ekf/odom", self._on_ekf, 20)

        amcl_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl, amcl_qos)

    def _on_ekf(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self.ekf_pose = (p.x, p.y, yaw_from_q(msg.pose.pose.orientation))

    def _make_odom(self, stamp, frame: str, x: float, y: float, yaw: float, v: float, w: float) -> Odometry:
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = frame
        msg.child_frame_id = "base_footprint"
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        set_yaw(msg.pose.pose.orientation, yaw)
        msg.twist.twist.linear.x = v
        msg.twist.twist.angular.z = w
        return msg

    def _maybe_inject_spike(self, t_sec: float, px: float) -> float:
        if self.spike_every <= 0.0:
            return px
        if self.next_spike_sec is None:
            self.next_spike_sec = t_sec + self.spike_every
        elif t_sec >= self.next_spike_sec:
            px += self.spike_dist
            self.next_spike_sec += self.spike_every
        return px

    def _on_odom(self, msg: Odometry) -> None:
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        v_meas = msg.twist.twist.linear.x * (1.0 + self.wheel_slip)
        w_odom = msg.twist.twist.angular.z
        w_drifted = w_odom + self.imu_bias

        if self.last_odom_ns is not None:
            dt = (stamp_ns - self.last_odom_ns) * 1e-9
            if 0.0 < dt < 0.5:
                self.odom_x += v_meas * math.cos(self.odom_yaw) * dt
                self.odom_y += v_meas * math.sin(self.odom_yaw) * dt
                self.odom_yaw = wrap_angle(self.odom_yaw + w_odom * dt)

                self.raw_x += v_meas * math.cos(self.raw_yaw) * dt
                self.raw_y += v_meas * math.sin(self.raw_yaw) * dt
                self.raw_yaw = wrap_angle(self.raw_yaw + w_drifted * dt)
        self.last_odom_ns = stamp_ns

        self.odom_pub.publish(
            self._make_odom(stamp, "odom", self.odom_x, self.odom_y, self.odom_yaw, v_meas, w_odom)
        )
        self.raw_map_pub.publish(
            self._make_odom(stamp, "map", self.raw_x, self.raw_y, self.raw_yaw, v_meas, w_drifted)
        )

        if stamp_ns <= self.last_tf_ns:
            return
        self.last_tf_ns = stamp_ns

        # REP-105 split: T(map->odom) = T_ekf(map->base) * inv(T_odom(odom->base))
        ex, ey, eyaw = self.ekf_pose
        mo_yaw = wrap_angle(eyaw - self.odom_yaw)
        c, s = math.cos(mo_yaw), math.sin(mo_yaw)
        mo_x = ex - (self.odom_x * c - self.odom_y * s)
        mo_y = ey - (self.odom_x * s + self.odom_y * c)

        t_mo = TransformStamped()
        t_mo.header.stamp = stamp
        t_mo.header.frame_id = "map"
        t_mo.child_frame_id = "odom"
        t_mo.transform.translation.x = mo_x
        t_mo.transform.translation.y = mo_y
        set_yaw(t_mo.transform.rotation, mo_yaw)

        t_ob = TransformStamped()
        t_ob.header.stamp = stamp
        t_ob.header.frame_id = "odom"
        t_ob.child_frame_id = "base_footprint"
        t_ob.transform.translation.x = self.odom_x
        t_ob.transform.translation.y = self.odom_y
        set_yaw(t_ob.transform.rotation, self.odom_yaw)

        self.tf_br.sendTransform([t_mo, t_ob])

    def _on_imu(self, msg: Imu) -> None:
        out = Imu()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = "imu_link"
        out.angular_velocity.x = msg.angular_velocity.x
        out.angular_velocity.y = msg.angular_velocity.y
        out.angular_velocity.z = msg.angular_velocity.z + self.imu_bias
        out.angular_velocity_covariance[8] = 0.01
        self.imu_pub.publish(out)

    def _on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        if self.pose_source != "amcl":
            return
        stamp = msg.header.stamp
        t_sec = stamp.sec + stamp.nanosec * 1e-9

        out = PoseWithCovarianceStamped()
        out.header = msg.header
        out.header.frame_id = "map"
        out.pose = msg.pose
        out.pose.pose.position.x = self._maybe_inject_spike(t_sec, out.pose.pose.position.x)
        # Floor covariance slightly so AMCL particle collapse cannot starve the Mahalanobis gate
        out.pose.covariance[0] = max(out.pose.covariance[0], 0.005)
        out.pose.covariance[7] = max(out.pose.covariance[7], 0.005)
        out.pose.covariance[35] = max(out.pose.covariance[35], 0.003)
        self.pose_pub.publish(out)

    def _on_gt(self, msg: Odometry) -> None:
        if self.pose_source != "synthetic" or self.pose_rate <= 0.0:
            return
        stamp = msg.header.stamp
        t_sec = stamp.sec + stamp.nanosec * 1e-9
        if t_sec - self.last_pose_sec < 1.0 / self.pose_rate:
            return
        self.last_pose_sec = t_sec

        p = msg.pose.pose.position
        px = self._maybe_inject_spike(t_sec, p.x + self.rng.gauss(0.0, self.pose_noise_xy))
        py = p.y + self.rng.gauss(0.0, self.pose_noise_xy)
        pyaw = wrap_angle(yaw_from_q(msg.pose.pose.orientation) + self.rng.gauss(0.0, self.pose_noise_yaw))

        out = PoseWithCovarianceStamped()
        out.header.stamp = stamp
        out.header.frame_id = "map"
        out.pose.pose.position.x = px
        out.pose.pose.position.y = py
        set_yaw(out.pose.pose.orientation, pyaw)
        out.pose.covariance[0] = 0.005
        out.pose.covariance[7] = 0.005
        out.pose.covariance[35] = 0.003
        self.pose_pub.publish(out)


def main() -> None:
    rclpy.init()
    node = SensorFaultNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()