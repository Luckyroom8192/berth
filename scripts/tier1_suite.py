#!/usr/bin/env python3
"""Tier-1 headless regression suite (16 scenarios) for berth."""
import argparse
from dataclasses import dataclass
import math
import subprocess
import sys
import time
from typing import Callable, Optional

from berth_msgs.msg import FaultCode
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, UInt64
from tf2_ros import Buffer, TransformException, TransformListener
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState


def wrap_angle(rad: float) -> float:
    return math.remainder(rad, 2.0 * math.pi)


def yaw_from_q(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def make_pose(stamp, x: float, y: float, yaw: float) -> PoseStamped:
    p = PoseStamped()
    p.header.frame_id = "map"
    p.header.stamp = stamp
    p.pose.position.x = x
    p.pose.position.y = y
    p.pose.orientation.z = math.sin(0.5 * yaw)
    p.pose.orientation.w = math.cos(0.5 * yaw)
    return p


def make_pose_cov(x: float, y: float, yaw: float) -> PoseWithCovarianceStamped:
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = "map"
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.orientation.z = math.sin(0.5 * yaw)
    msg.pose.pose.orientation.w = math.cos(0.5 * yaw)
    return msg


def make_cov_odom(stamp, vx: float, vy: float, vyaw: float) -> Odometry:
    msg = Odometry()
    msg.header.stamp = stamp
    msg.header.frame_id = "map"
    msg.child_frame_id = "base_footprint"
    msg.pose.covariance[0] = vx
    msg.pose.covariance[7] = vy
    msg.pose.covariance[35] = vyaw
    return msg


def make_barrier_scan(stamp, robot_pose, obs_x: Optional[float], y_center: float) -> LaserScan:
    scan = LaserScan()
    scan.header.stamp = stamp
    scan.header.frame_id = "base_scan"
    scan.angle_min = -math.pi
    scan.angle_max = math.pi
    n = 180
    scan.angle_increment = (scan.angle_max - scan.angle_min) / n
    scan.range_min = 0.05
    scan.range_max = 6.0
    ranges = [scan.range_max - 0.1] * n

    if obs_x is not None:
        rx, ry, ryaw = robot_pose
        for i in range(11):
            py = y_center - 0.35 + i * 0.07
            dx, dy = obs_x - rx, py - ry
            rng = math.hypot(dx, dy)
            ang = wrap_angle(math.atan2(dy, dx) - ryaw)
            idx = int(round((ang - scan.angle_min) / scan.angle_increment)) % n
            if scan.range_min < rng < ranges[idx]:
                ranges[idx] = rng

    scan.ranges = ranges
    return scan


@dataclass
class NavScenario:
    name: str
    start: tuple[float, float, float]
    goal: tuple[float, float, float]
    timeout: float = 45.0
    max_err: float = 0.08
    check_dock: bool = False
    max_overshoot: float = 0.03
    cutin_x: Optional[float] = None
    cutin_duration: float = 0.0
    fault_cov: Optional[tuple[float, float, float]] = None
    recover_on_spin: bool = False


class Harness:
    def __init__(self):
        self.nav = BasicNavigator()
        self.tf_buffer = Buffer()
        TransformListener(self.tf_buffer, self.nav)

        self.faults: list[int] = []
        self.dock_entered = False

        self.ekf_pub = self.nav.create_publisher(Odometry, "/ekf/odom", 10)
        self.scan_pub = self.nav.create_publisher(LaserScan, "/cutin_scan", 10)
        self.nav.create_subscription(FaultCode, "/berth/faults", self._on_fault, 20)
        self.nav.create_subscription(Bool, "/berth_mpc/docking", self._on_dock, 10)

    def _on_fault(self, msg: FaultCode):
        self.faults.append(int(msg.code))

    def _on_dock(self, msg: Bool):
        if msg.data:
            self.dock_entered = True

    def now_msg(self):
        return self.nav.get_clock().now().to_msg()

    def spin_for(self, seconds: float):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.nav, timeout_sec=0.05)

    def robot_pose(self) -> Optional[tuple[float, float, float]]:
        try:
            tf = self.tf_buffer.lookup_transform(
                "map", "base_footprint", Time(), timeout=Duration(seconds=0.2)
            )
            t = tf.transform.translation
            return (t.x, t.y, yaw_from_q(tf.transform.rotation))
        except TransformException:
            return None

    def _wait_active(self, node_name: str, timeout: float = 30.0):
        client = self.nav.create_client(GetState, f"/{node_name}/get_state")
        deadline = time.monotonic() + timeout
        last_state = "service unavailable"
        try:
            while time.monotonic() < deadline:
                if not client.service_is_ready():
                    rclpy.spin_once(self.nav, timeout_sec=0.2)
                    continue
                future = client.call_async(GetState.Request())
                req_end = min(deadline, time.monotonic() + 2.0)
                while not future.done() and time.monotonic() < req_end:
                    rclpy.spin_once(self.nav, timeout_sec=0.05)
                if future.done() and future.result() is not None:
                    st = future.result().current_state
                    last_state = st.label
                    if st.id == State.PRIMARY_STATE_ACTIVE:
                        return
                self.spin_for(0.25)
            raise RuntimeError(
                f"Timed out waiting for /{node_name} to activate (last state: {last_state})"
            )
        finally:
            self.nav.destroy_client(client)

    def wait_ready(self):
        deadline = time.monotonic() + 25.0
        while (
            self.nav.get_clock().now().nanoseconds == 0
            or self.nav.count_subscribers("/initialpose") == 0
        ):
            if time.monotonic() > deadline:
                raise RuntimeError("Timed out waiting for /clock or /initialpose")
            rclpy.spin_once(self.nav, timeout_sec=0.1)

        tf_deadline = time.monotonic() + 15.0
        while self.robot_pose() is None:
            if time.monotonic() > tf_deadline:
                raise RuntimeError("Timed out waiting for map -> base_footprint TF")
            self.ekf_pub.publish(make_cov_odom(self.now_msg(), 0.02, 0.02, 0.01))
            self.nav.setInitialPose(make_pose(self.now_msg(), 2.0, 3.0, 0.0))
            self.spin_for(0.5)

        for node_name in ("map_server", "controller_server", "planner_server", "bt_navigator"):
            self._wait_active(node_name, timeout=30.0)
        print("Nav2 active.", flush=True)

    def reset_to(self, start: tuple[float, float, float]):
        sx, sy, syaw = start
        self.ekf_pub.publish(make_cov_odom(self.now_msg(), 0.02, 0.02, 0.01))
        self.nav.setInitialPose(make_pose(self.now_msg(), sx, sy, syaw))
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self.nav, timeout_sec=0.05)
            p = self.robot_pose()
            if p and math.hypot(p[0] - sx, p[1] - sy) < 0.15 and abs(wrap_angle(p[2] - syaw)) < 0.15:
                break
        self.nav.clearAllCostmaps()
        self.ekf_pub.publish(make_cov_odom(self.now_msg(), 0.02, 0.02, 0.01))
        self.spin_for(0.2)

    def run_nav(self, sc: NavScenario) -> tuple[bool, str]:
        self.reset_to(sc.start)
        self.faults.clear()
        self.dock_entered = False

        gx, gy, gyaw = sc.goal
        t0 = time.monotonic()
        self.nav.goToPose(make_pose(self.now_msg(), gx, gy, gyaw))

        max_lon = -1e9
        last_pub = 0.0
        cutin_t0: Optional[float] = None
        cutin_cleared = False

        while not self.nav.isTaskComplete():
            rclpy.spin_once(self.nav, timeout_sec=0.05)
            now = time.monotonic()
            elapsed = now - t0
            pose = self.robot_pose()

            if pose is not None:
                lon = math.cos(gyaw) * (pose[0] - gx) + math.sin(gyaw) * (pose[1] - gy)
                max_lon = max(max_lon, lon)

            if now - last_pub >= 0.2:
                last_pub = now
                if sc.fault_cov and elapsed >= 1.5:
                    cov = (0.02, 0.02, 0.01) if (sc.recover_on_spin and 2 in self.faults) else sc.fault_cov
                    self.ekf_pub.publish(make_cov_odom(self.now_msg(), *cov))

                if sc.cutin_x is not None and pose is not None:
                    if cutin_t0 is None and pose[0] >= sc.start[0] + 0.35:
                        cutin_t0 = now
                    if cutin_t0 is not None:
                        if now - cutin_t0 <= sc.cutin_duration:
                            self.scan_pub.publish(make_barrier_scan(self.now_msg(), pose, sc.cutin_x, sc.goal[1]))
                        elif not cutin_cleared:
                            self.scan_pub.publish(make_barrier_scan(self.now_msg(), pose, None, sc.goal[1]))
                            cutin_cleared = True

            if elapsed > sc.timeout:
                self.nav.cancelTask()
                self.spin_for(0.3)
                return False, f"timeout>{sc.timeout:.0f}s faults={self.faults}"

        result = self.nav.getResult()
        elapsed = time.monotonic() - t0
        self.spin_for(0.3)
        pose = self.robot_pose()
        err = math.hypot(pose[0] - gx, pose[1] - gy) if pose else float("inf")
        if pose is not None:
            lon = math.cos(gyaw) * (pose[0] - gx) + math.sin(gyaw) * (pose[1] - gy)
            max_lon = max(max_lon, lon)

        if sc.fault_cov and not sc.recover_on_spin:
            ok = result == TaskResult.FAILED and self.faults == [1, 2, 1, 2, 4]
            return ok, f"{result.name} {elapsed:.1f}s faults={self.faults}"
        if sc.fault_cov and sc.recover_on_spin:
            ok = result == TaskResult.SUCCEEDED and 3 in self.faults and 4 not in self.faults
            return ok, f"{result.name} {elapsed:.1f}s err={err:.3f}m faults={self.faults}"
        if sc.check_dock:
            ok = result == TaskResult.SUCCEEDED and self.dock_entered and err <= sc.max_err and max_lon <= sc.max_overshoot
            return ok, f"{result.name} {elapsed:.1f}s err={err:.3f}m overshoot={max_lon:+.3f}m dock={self.dock_entered}"
        ok = result == TaskResult.SUCCEEDED and err <= sc.max_err
        return ok, f"{result.name} {elapsed:.1f}s err={err:.3f}m"

    def run_ekf_case(self, fn: Callable) -> tuple[bool, str]:
        proc = subprocess.Popen(
            [
                "ros2", "run", "berth_ekf", "ekf_node", "--ros-args",
                "-r", "/initialpose:=/ekf_t/init",
                "-r", "/pose_meas:=/ekf_t/pose",
                "-r", "/odom:=/ekf_t/odom",
                "-r", "/imu:=/ekf_t/imu",
                "-r", "/ekf/odom:=/ekf_t/out",
                "-r", "/ekf/rejected_poses:=/ekf_t/rej",
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        state = {"seq": 0, "x": 0.0, "y": 0.0, "yaw": 0.0, "rej": 0}
        init_pub = self.nav.create_publisher(PoseWithCovarianceStamped, "/ekf_t/init", 10)
        pose_pub = self.nav.create_publisher(PoseWithCovarianceStamped, "/ekf_t/pose", 10)
        out_sub = self.nav.create_subscription(
            Odometry, "/ekf_t/out",
            lambda m: state.update(
                seq=state["seq"] + 1,
                x=m.pose.pose.position.x,
                y=m.pose.pose.position.y,
                yaw=yaw_from_q(m.pose.pose.orientation),
            ),
            10,
        )
        rej_sub = self.nav.create_subscription(
            UInt64, "/ekf_t/rej", lambda m: state.update(rej=int(m.data)), 10
        )

        def send(pub, msg):
            prev = state["seq"]
            pub.publish(msg)
            deadline = time.monotonic() + 2.0
            while state["seq"] == prev and time.monotonic() < deadline:
                rclpy.spin_once(self.nav, timeout_sec=0.02)
            rclpy.spin_once(self.nav, timeout_sec=0.02)

        try:
            deadline = time.monotonic() + 5.0
            while (
                self.nav.count_subscribers("/ekf_t/init") == 0
                or self.nav.count_subscribers("/ekf_t/pose") == 0
            ):
                if time.monotonic() > deadline:
                    return False, "ekf_node failed to subscribe"
                rclpy.spin_once(self.nav, timeout_sec=0.05)
            return fn(send, init_pub, pose_pub, state)
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            self.nav.destroy_publisher(init_pub)
            self.nav.destroy_publisher(pose_pub)
            self.nav.destroy_subscription(out_sub)
            self.nav.destroy_subscription(rej_sub)

    def shutdown(self):
        self.nav.destroyNode()
        rclpy.shutdown()


NAV_SCENARIOS = [
    # Kinematic tracking (4)
    NavScenario("kin_straight", (2.0, 3.0, 0.0), (3.4, 3.0, 0.0)),
    NavScenario("kin_diagonal", (2.0, 3.0, 0.0), (3.2, 4.0, 0.6)),
    NavScenario("kin_heading_flip", (3.0, 3.0, 3.14), (4.2, 3.0, 0.0)),
    NavScenario("kin_pillar_avoid", (4.0, 6.0, 0.0), (6.6, 6.0, 0.0)),
    # Precision docking (4)
    NavScenario("dock_straight", (9.85, 6.0, 0.0), (10.7, 6.0, 0.0), check_dock=True),
    NavScenario("dock_lateral_left", (9.8, 6.25, 0.0), (10.7, 6.0, 0.0), check_dock=True),
    NavScenario("dock_lateral_right", (9.8, 5.75, 0.0), (10.7, 6.0, 0.0), check_dock=True),
    NavScenario("dock_angled", (9.8, 6.10, -0.25), (10.7, 6.0, 0.0), check_dock=True),
    # Cut-in obstacles (2)
    NavScenario("cutin_replan", (2.0, 9.0, 0.0), (4.2, 9.0, 0.0), cutin_x=3.1, cutin_duration=20.0),
    NavScenario("cutin_transient_clear", (2.0, 9.0, 0.0), (3.6, 9.0, 0.0), cutin_x=2.95, cutin_duration=2.5),
    # Watchdog & recovery (3)
    NavScenario("rec_pos_cov_abort", (2.0, 3.0, 0.0), (4.5, 3.0, 0.0), fault_cov=(2.0, 0.1, 0.05)),
    NavScenario("rec_yaw_cov_abort", (2.0, 3.0, 0.0), (4.5, 3.0, 0.0), fault_cov=(0.05, 0.05, 1.0)),
    NavScenario("rec_transient_cov_ok", (2.0, 3.0, 0.0), (3.8, 3.0, 0.0), fault_cov=(2.0, 0.1, 0.05), recover_on_spin=True),
]


def ekf_single_spike(send, init_pub, pose_pub, s):
    send(init_pub, make_pose_cov(2.0, 6.0, 0.0))
    send(pose_pub, make_pose_cov(2.08, 6.0, 0.0))
    send(pose_pub, make_pose_cov(4.08, 6.0, 0.0))
    ok = s["rej"] == 1 and abs(s["x"] - 2.05) < 0.1
    return ok, f"x={s['x']:.3f} rejected={s['rej']}"


def ekf_burst_spikes(send, init_pub, pose_pub, s):
    send(init_pub, make_pose_cov(2.0, 6.0, 0.0))
    for _ in range(5):
        send(pose_pub, make_pose_cov(5.0, 6.0, 0.0))
    ok = s["rej"] == 5 and abs(s["x"] - 2.0) < 0.05
    return ok, f"x={s['x']:.3f} rejected={s['rej']}"


def ekf_pi_wrap(send, init_pub, pose_pub, s):
    send(init_pub, make_pose_cov(2.0, 6.0, math.pi - 0.03))
    send(pose_pub, make_pose_cov(2.0, 6.0, -math.pi + 0.03))
    err = abs(wrap_angle(s["yaw"] - math.pi))
    ok = s["rej"] == 0 and err < 0.04
    return ok, f"yaw_err={err:.3f}rad rejected={s['rej']}"


EKF_SCENARIOS = [
    ("ekf_single_spike", ekf_single_spike),
    ("ekf_burst_spikes", ekf_burst_spikes),
    ("ekf_pi_wrap", ekf_pi_wrap),
]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--filter", default="", help="Run only scenarios containing this substring")
    args, _ = parser.parse_known_args()

    rclpy.init(args=sys.argv)
    h = Harness()
    t_suite = time.monotonic()
    passed = 0
    failed = 0

    try:
        nav_list = [s for s in NAV_SCENARIOS if args.filter in s.name]
        ekf_list = [(n, f) for n, f in EKF_SCENARIOS if args.filter in n]
        if nav_list:
            h.wait_ready()
        for sc in nav_list:
            ok, info = h.run_nav(sc)
            tag = "PASS" if ok else "FAIL"
            print(f"[{tag}] {sc.name:<24} {info}", flush=True)
            passed += ok
            failed += not ok
        for name, fn in ekf_list:
            ok, info = h.run_ekf_case(fn)
            tag = "PASS" if ok else "FAIL"
            print(f"[{tag}] {name:<24} {info}", flush=True)
            passed += ok
            failed += not ok
    finally:
        h.shutdown()

    total_s = time.monotonic() - t_suite
    print(f"\nSUMMARY: {passed}/{passed + failed} passed in {total_s:.1f}s")
    return 0 if failed == 0 and passed > 0 else 1


if __name__ == "__main__":
    sys.exit(main())