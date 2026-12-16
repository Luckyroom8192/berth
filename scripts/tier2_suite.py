#!/usr/bin/env python3
"""Tier-2 headless Gazebo Harmonic suite (6 scenarios) with failed-run MCAP dumps."""
import argparse
from dataclasses import dataclass
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
from typing import Optional

BAG_DIR = Path("artifacts/bags")
LOG_DIR = Path("log")
CLEANUP_PATTERN = (
    "[g]z sim|[p]arameter_bridge|[s]ensor_fault_node|[e]kf_node|[m]ap_server|"
    "[c]ontroller_server|[p]lanner_server|[b]t_navigator|[b]ehavior_server|"
    "[s]moother_server|[r]oute_server|[v]elocity_smoother|[c]ollision_monitor|"
    "[w]aypoint_follower|[o]pennav_docking|[l]ifecycle_manager|[r]obot_state_publisher|[a]mcl"
)
BAG_TOPICS = [
    "/clock",
    "/tf",
    "/tf_static",
    "/map",
    "/scan",
    "/plan",
    "/cmd_vel",
    "/odom",
    "/odom_raw_map",
    "/imu",
    "/pose_meas",
    "/ekf/odom",
    "/ekf/rejected_poses",
    "/ground_truth/odom",
    "/berth_mpc/docking",
    "/berth/faults",
    "/amcl_pose"
]


@dataclass
class GzScenario:
    name: str
    start: tuple[float, float, float]
    goal: tuple[float, float, float]
    wheel_slip: float = 0.0
    imu_bias: float = 0.0
    spike_every: float = 0.0
    spike_dist: float = 1.5
    max_err: float = 0.15
    max_rmse: float = 0.16
    beat_raw: bool = False
    min_rejected: int = 0
    check_dock: bool = False
    max_overshoot: float = 0.05
    sim_timeout: float = 60.0


SCENARIOS = [
    GzScenario("gz_nominal_nav", (2.0, 3.0, 0.0), (3.8, 3.0, 0.0), max_rmse=0.08),
    GzScenario("gz_slip_15", (2.0, 3.0, 0.0), (3.8, 3.6, 0.0), wheel_slip=0.15, max_rmse=0.12, beat_raw=True),
    GzScenario("gz_slip_30", (2.0, 3.0, 0.0), (4.0, 3.0, 0.0), wheel_slip=0.30, max_rmse=0.16, beat_raw=True),
    GzScenario("gz_imu_drift", (2.0, 3.0, 0.0), (3.8, 3.5, 0.0), imu_bias=0.08, max_rmse=0.15, beat_raw=True),
    GzScenario(
        "gz_slip_drift_spikes",
        (2.0, 3.0, 0.0),
        (4.0, 3.0, 0.0),
        wheel_slip=0.25,
        imu_bias=0.06,
        spike_every=1.5,
        spike_dist=1.5,
        max_rmse=0.16,
        beat_raw=True,
        min_rejected=3,
    ),
    GzScenario(
        "gz_dock_under_slip",
        (9.8, 6.0, 0.0),
        (10.7, 6.0, 0.0),
        wheel_slip=0.20,
        max_err=0.12,
        max_rmse=0.14,
        check_dock=True,
        max_overshoot=0.05,
    ),
]


def stop_group(proc: Optional[subprocess.Popen], sig=signal.SIGINT, wait_s: float = 5.0) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), sig)
        proc.wait(timeout=wait_s)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            proc.wait(timeout=3.0)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            pass


def sweep_strays() -> None:
    subprocess.run(
        ["pkill", "-9", "-f", CLEANUP_PATTERN],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )


def run_worker(sc: GzScenario, keep_bags: bool, max_rmse_override: Optional[float]) -> int:
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState
    from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool, UInt64

    LOG_DIR.mkdir(parents=True, exist_ok=True)
    BAG_DIR.mkdir(parents=True, exist_ok=True)
    log_path = LOG_DIR / f"tier2_{sc.name}.log"
    bag_path = BAG_DIR / sc.name
    if bag_path.exists():
        shutil.rmtree(bag_path)

    sx, sy, syaw = sc.start
    gx, gy, gyaw = sc.goal
    sweep_strays()

    log_file = open(log_path, "w", encoding="utf-8")
    sim_proc = None
    bag_proc = None
    nav = None
    ok = False
    info = ""

    try:
        sim_proc = subprocess.Popen(
            [
                "ros2", "launch", "berth_bringup", "gazebo.launch.py",
                f"start_x:={sx}",
                f"start_y:={sy}",
                f"start_yaw:={syaw}",
                f"wheel_slip:={sc.wheel_slip}",
                f"imu_bias:={sc.imu_bias}",
                f"spike_every:={sc.spike_every}",
                f"spike_dist:={sc.spike_dist}",
            ],
            stdout=log_file,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

        rclpy.init(args=sys.argv)
        nav = BasicNavigator()

        state = {
            "gt": None,
            "ekf": None,
            "raw": None,
            "rejected": 0,
            "dock": False,
            "recording": False,
            "ekf_sq": [],
            "raw_sq": [],
            "max_lon": -1e9,
            "amcl_count": 0,
        }

        def on_gt(msg: Odometry) -> None:
            p = msg.pose.pose.position
            state["gt"] = (p.x, p.y)
            if not state["recording"]:
                return
            lon = math.cos(gyaw) * (p.x - gx) + math.sin(gyaw) * (p.y - gy)
            state["max_lon"] = max(state["max_lon"], lon)
            if state["ekf"] is not None:
                state["ekf_sq"].append((state["ekf"][0] - p.x) ** 2 + (state["ekf"][1] - p.y) ** 2)
            if state["raw"] is not None:
                state["raw_sq"].append((state["raw"][0] - p.x) ** 2 + (state["raw"][1] - p.y) ** 2)

        def on_ekf(msg: Odometry) -> None:
            p = msg.pose.pose.position
            state["ekf"] = (p.x, p.y)

        def on_raw(msg: Odometry) -> None:
            p = msg.pose.pose.position
            state["raw"] = (p.x, p.y)

        init_pub = nav.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        nav.create_subscription(Odometry, "/ground_truth/odom", on_gt, 20)
        nav.create_subscription(Odometry, "/ekf/odom", on_ekf, 20)
        nav.create_subscription(Odometry, "/odom_raw_map", on_raw, 20)
        nav.create_subscription(
            UInt64, "/ekf/rejected_poses", lambda m: state.__setitem__("rejected", int(m.data)), 10
        )
        nav.create_subscription(
            Bool, "/berth_mpc/docking", lambda m: state.__setitem__("dock", state["dock"] or bool(m.data)), 10
        )
        amcl_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        nav.create_subscription(
            PoseWithCovarianceStamped,
            "/amcl_pose",
            lambda _m: state.__setitem__("amcl_count", state["amcl_count"] + 1),
            amcl_qos,
        )

        def sim_sec() -> float:
            return nav.get_clock().now().nanoseconds * 1e-9

        deadline = time.monotonic() + 45.0
        while sim_sec() <= 0.0 or nav.count_subscribers("/initialpose") == 0 or state["gt"] is None:
            if time.monotonic() > deadline:
                raise RuntimeError("timed out waiting for Gazebo /clock, /ground_truth/odom, or ekf_node")
            rclpy.spin_once(nav, timeout_sec=0.1)

        init_deadline = time.monotonic() + 25.0
        while state["ekf"] is None:
            if time.monotonic() > init_deadline:
                raise RuntimeError("timed out waiting for /ekf/odom after /initialpose")
            msg = PoseWithCovarianceStamped()
            msg.header.stamp = nav.get_clock().now().to_msg()
            msg.header.frame_id = "map"
            msg.pose.pose.position.x = sx
            msg.pose.pose.position.y = sy
            msg.pose.pose.orientation.z = math.sin(0.5 * syaw)
            msg.pose.pose.orientation.w = math.cos(0.5 * syaw)
            msg.pose.covariance[0] = 0.01
            msg.pose.covariance[7] = 0.01
            msg.pose.covariance[35] = 0.005
            init_pub.publish(msg)
            end = time.monotonic() + 0.5
            while time.monotonic() < end and state["ekf"] is None:
                rclpy.spin_once(nav, timeout_sec=0.05)

        for node_name in ("map_server", "amcl", "controller_server", "planner_server", "bt_navigator"):
            client = nav.create_client(GetState, f"/{node_name}/get_state")
            node_deadline = time.monotonic() + 45.0
            last = "unavailable"
            try:
                while time.monotonic() < node_deadline:
                    if not client.service_is_ready():
                        rclpy.spin_once(nav, timeout_sec=0.2)
                        continue
                    fut = client.call_async(GetState.Request())
                    req_end = min(node_deadline, time.monotonic() + 2.0)
                    while not fut.done() and time.monotonic() < req_end:
                        rclpy.spin_once(nav, timeout_sec=0.05)
                    if fut.done() and fut.result() is not None:
                        st = fut.result().current_state
                        last = st.label
                        if st.id == State.PRIMARY_STATE_ACTIVE:
                            break
                    rclpy.spin_once(nav, timeout_sec=0.2)
                else:
                    raise RuntimeError(f"/{node_name} did not activate (last: {last})")
            finally:
                nav.destroy_client(client)

        bag_proc = subprocess.Popen(
            ["ros2", "bag", "record", "-s", "mcap", "-o", str(bag_path), *BAG_TOPICS],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
        warm_end = time.monotonic() + 1.0
        while time.monotonic() < warm_end:
            rclpy.spin_once(nav, timeout_sec=0.05)

        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp = nav.get_clock().now().to_msg()
        goal.pose.position.x = gx
        goal.pose.position.y = gy
        goal.pose.orientation.z = math.sin(0.5 * gyaw)
        goal.pose.orientation.w = math.cos(0.5 * gyaw)

        state["recording"] = True
        sim_t0 = sim_sec()
        wall_t0 = time.monotonic()
        nav.goToPose(goal)

        timed_out = False
        while not nav.isTaskComplete():
            rclpy.spin_once(nav, timeout_sec=0.05)
            if sim_sec() - sim_t0 > sc.sim_timeout or time.monotonic() - wall_t0 > 180.0:
                nav.cancelTask()
                timed_out = True
                break

        result = nav.getResult()
        sim_elapsed = sim_sec() - sim_t0
        tail_end = time.monotonic() + 0.5
        while time.monotonic() < tail_end:
            rclpy.spin_once(nav, timeout_sec=0.05)

        ekf_rmse = math.sqrt(sum(state["ekf_sq"]) / len(state["ekf_sq"])) if state["ekf_sq"] else float("inf")
        raw_rmse = math.sqrt(sum(state["raw_sq"]) / len(state["raw_sq"])) if state["raw_sq"] else float("inf")
        err = math.hypot(state["gt"][0] - gx, state["gt"][1] - gy) if state["gt"] else float("inf")
        rmse_limit = max_rmse_override if max_rmse_override is not None else sc.max_rmse

        ok = (
            not timed_out
            and result == TaskResult.SUCCEEDED
            and err <= sc.max_err
            and ekf_rmse <= rmse_limit
            and (not sc.beat_raw or ekf_rmse < raw_rmse)
            and state["rejected"] >= sc.min_rejected
            and (not sc.check_dock or (state["dock"] and state["max_lon"] <= sc.max_overshoot))
            and state["amcl_count"] > 0
        )
        info = (
            f"{'TIMEOUT' if timed_out else result.name} sim={sim_elapsed:.1f}s "
            f"gt_err={err:.3f}m ekf_rmse={ekf_rmse:.3f}m raw_rmse={raw_rmse:.3f}m "
            f"rej={state['rejected']} "
            f"amcl={state['amcl_count']}"
        )
        if sc.check_dock:
            info += f" overshoot={state['max_lon']:+.3f}m dock={state['dock']}"
    except Exception as exc:
        info = f"ERROR: {exc} (see {log_path})"
    finally:
        stop_group(bag_proc, sig=signal.SIGINT, wait_s=10.0)
        if nav is not None:
            nav.destroyNode()
        if rclpy.ok():
            rclpy.shutdown()
        stop_group(sim_proc, sig=signal.SIGINT, wait_s=5.0)
        sweep_strays()
        log_file.close()

    if ok and not keep_bags and bag_path.exists():
        shutil.rmtree(bag_path, ignore_errors=True)
    elif bag_path.exists():
        info += f" bag={bag_path}"

    print(f"[{'PASS' if ok else 'FAIL'}] {sc.name:<22} {info}", flush=True)
    return 0 if ok else 1


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--filter", default="", help="Run only scenarios containing this substring")
    parser.add_argument("--keep-bags", action="store_true", help="Keep MCAP bags even for passing runs")
    parser.add_argument("--max-rmse", type=float, default=None, help="Override EKF RMSE pass limit (m)")
    parser.add_argument("--worker", default="", help=argparse.SUPPRESS)
    args, _ = parser.parse_known_args()

    if args.worker:
        sc = next(s for s in SCENARIOS if s.name == args.worker)
        return run_worker(sc, args.keep_bags, args.max_rmse)

    selected = [s for s in SCENARIOS if args.filter in s.name]
    if not selected:
        print(f"No scenarios match '{args.filter}'")
        return 1

    t0 = time.monotonic()
    passed = 0
    for idx, sc in enumerate(selected):
        cmd = [sys.executable, __file__, "--worker", sc.name]
        if args.keep_bags:
            cmd.append("--keep-bags")
        if args.max_rmse is not None:
            cmd.extend(["--max-rmse", str(args.max_rmse)])
        cmd.extend(["--ros-args", "-p", "use_sim_time:=true"])
        env = os.environ.copy()
        env["ROS_DOMAIN_ID"] = str(50 + idx)
        rc = subprocess.run(cmd, env=env).returncode
        passed += rc == 0

    print(f"\nSUMMARY: {passed}/{len(selected)} passed in {time.monotonic() - t0:.1f}s")
    return 0 if passed == len(selected) else 1


if __name__ == "__main__":
    sys.exit(main())