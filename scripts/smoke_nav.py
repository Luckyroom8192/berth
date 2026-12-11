#!/usr/bin/env python3
"""Minimal headless A -> B navigation verification against nav2_loopback_sim."""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def make_pose(stamp, x: float, y: float, yaw: float) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.header.stamp = stamp
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def main() -> int:
    rclpy.init()
    nav = BasicNavigator()
    tf_buffer = Buffer()
    TransformListener(tf_buffer, nav)

    deadline = time.monotonic() + 20.0
    while (
        nav.get_clock().now().nanoseconds == 0
        or nav.count_subscribers("/initialpose") == 0
    ):
        if time.monotonic() > deadline:
            print("FAIL: timed out waiting for /clock or /initialpose subscriber")
            return 1
        rclpy.spin_once(nav, timeout_sec=0.1)

    nav.setInitialPose(make_pose(nav.get_clock().now().to_msg(), 2.0, 6.0, 0.0))
    nav.waitUntilNav2Active(localizer="map_server")

    goal_x, goal_y = 8.5, 6.0
    t0 = time.monotonic()
    nav.goToPose(make_pose(nav.get_clock().now().to_msg(), goal_x, goal_y, 0.0))

    last_log = 0.0
    while not nav.isTaskComplete():
        rclpy.spin_once(nav, timeout_sec=0.1)
        elapsed = time.monotonic() - t0
        if elapsed - last_log >= 5.0:
            fb = nav.getFeedback()
            if fb is not None:
                print(f"[{elapsed:5.1f}s] distance_remaining={fb.distance_remaining:.2f} m")
            last_log = elapsed
        if elapsed > 90.0:
            nav.cancelTask()
            print("FAIL: navigation timed out after 90s")
            return 1

    result = nav.getResult()
    elapsed = time.monotonic() - t0
    rclpy.spin_once(nav, timeout_sec=0.1)

    try:
        tf = tf_buffer.lookup_transform(
            "map", "base_footprint", Time(), timeout=Duration(seconds=1.0)
        )
        rx = tf.transform.translation.x
        ry = tf.transform.translation.y
        err = math.hypot(rx - goal_x, ry - goal_y)
        print(f"RESULT={result.name} elapsed={elapsed:.1f}s map=({rx:.2f}, {ry:.2f}) err={err:.3f} m")
    except TransformException as exc:
        print(f"RESULT={result.name} elapsed={elapsed:.1f}s (TF lookup failed: {exc})")
        result = TaskResult.FAILED

    nav.destroyNode()
    rclpy.shutdown()
    return 0 if result == TaskResult.SUCCEEDED else 1


if __name__ == "__main__":
    sys.exit(main())
