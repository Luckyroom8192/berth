# berth

[![CI](https://github.com/<YOUR_USER>/<YOUR_REPO>/actions/workflows/ci.yml/badge.svg?branch=berth_ga)](https://github.com/<YOUR_USER>/<YOUR_REPO>/actions/workflows/ci.yml)

Differential-drive autonomy stack built in **C++20** on **ROS 2 Jazzy** and **Nav2**, pairing pure Eigen estimation and OSQP-based LTV-MPC control libraries with BehaviorTree.CPP v4 fault recovery and a two-tier headless simulation pipeline.

<!-- Replace with a recorded Lichtblick replay of artifacts/bags/gz_slip_drift_spikes -->
![Lichtblick replay under slip, IMU drift, and rejected pose jumps](https://github.com/Luckyroom8192/berth/blob/ga_berth/docs/gz_slip_drift_spikes.gif)

## Architecture

Core estimation and control math live in standalone C++20 libraries (`berth_ekf_core`, `berth_mpc_core`) with zero ROS 2 headers for fast unit testing, wrapped by thin ROS 2 nodes and plugins:

```text
/odom, /imu, /pose_meas ─► [ berth_ekf (ekf_node) ] ─► /ekf/odom + /ekf/rejected_poses
                                 │  (REP-105 TF)
                                 ▼
/ekf/odom ──────────────► [ berth_bt (CovarianceOk) ] ─► /berth/faults (FaultCode)
                                 │  (ReactiveSequence, 2x Spin+Wait retries)
                                 ▼
/plan, TF ──────────────► [ berth_mpc (MpcController) ] ─► /cmd_vel + /berth_mpc/docking
```

### Packages & Key Files

| Path | Description |
| :--- | :--- |
| `src/berth_ekf` | Pure C++20/Eigen 5D EKF (`[x, y, yaw, v, omega]`) fusing wheel twist, IMU yaw rate, and 3-DOF global pose updates with angle-wrapped innovations and squared Mahalanobis outlier gating (`pose_gate_sq = 11.345`, $\chi^2_{3,\,0.99}$), wrapped in `ekf_node`. **5 GTests.** |
| `src/berth_mpc` | Pure C++20/Eigen + OSQP linearized time-varying kinematic MPC (`horizon = 15`, `dt = 0.1 s`) enforcing diff-drive velocity/acceleration bounds with a softened slack variable on the longitudinal overshoot constraint at dock stop points. Exported as `berth_mpc/MpcController` (`nav2_core::Controller`) with hysteretic precision-docking mode (`<= 0.80 m` enter, `> 1.05 m` exit, reset on goal shift `> 0.15 m`), backoff centered inside `[-0.05, +0.02] m`, and a smoothed rotate-in-place guard. **6 GTests.** |
| `src/berth_msgs` | Custom `FaultCode.msg` (`OK=0`, `HIGH_COVARIANCE=1`, `RELOCALIZATION_STARTED=2`, `RELOCALIZATION_SUCCEEDED=3`, `RELOCALIZATION_FAILED=4`) published on `/berth/faults`. |
| `src/berth_bt` | BehaviorTree.CPP v4 plugin library (`berth_bt_nodes`: `CovarianceOk`, `HaltRobot`, `EmitFault`) and `nav_with_watchdog.xml` supervising navigation under a `ReactiveSequence` with two bounded spin-and-wait recovery attempts before aborting cleanly. |
| `src/berth_bringup` | Nav2 configuration, `loopback.launch.py`, `gazebo.launch.py`, `sensor_fault_node.py`, self-contained `waffle_gz.sdf`, and matched 12 × 12 m arena assets (`arena.pgm`, `arena.yaml`, `arena.sdf`). |
| `scripts/` | Docker wrappers (`dev.sh`, `gz.sh`), single-source map/world generator (`generate_map.py`), Tier-1 harness (`tier1_suite.py`, `run_tier1.sh`), Tier-2 Gazebo runner (`tier2_suite.py`), and Lichtblick launcher (`view_bag.sh`). |
| `config/` | Pre-configured `lichtblick_layout.json` for synchronized 3D scene, trajectory overlay, EKF variance/rejections, and `/berth/faults` replay. |
| `docker/` | Two-stage setup: `Dockerfile` (`berth:jazzy` dev image) and `Dockerfile.gazebo` (`berth:gazebo` headless Gazebo Harmonic layer using Mesa software EGL + MCAP storage). |

## Verification & Benchmarks

### Unit Tests & Tier-1 Loopback Regression (GitHub Actions CI)

Every push and pull request runs a `Release` build on `ros:jazzy-ros-base`, executes **11 GTests** (`test_ekf_core`: 5, `test_mpc_core`: 6), and runs **16 headless scenarios** in `nav2_loopback_sim` (4 kinematic, 4 precision docking, 2 dynamic cut-in barriers via `/cutin_scan`, 3 covariance watchdog/recovery sequences verifying `[1, 2, 1, 2, 4]` abort and `[1, 2, 3]` recovery, and 3 isolated live `ekf_node` gating checks).

* **Baseline result:** `16/16` passed in `264.2 s` with `0` infeasible QP solves.

### Tier-2 Headless Gazebo Harmonic Fault Injection

Six isolated physics runs (fresh process group and `ROS_DOMAIN_ID` per test) with injected wheel-odom slip scaling, constant IMU yaw-rate bias, and periodic `1.5 m` global pose jumps. Failed runs automatically keep their `.mcap` bag under `artifacts/bags/`.

| Scenario | Injected Disturbance | Sim Time | Ground-Truth Err | EKF RMSE | Raw Odom RMSE | RMSE Reduction | Rejected Spikes |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `gz_nominal_nav` | None | 10.4 s | 0.057 m | 0.009 m | 0.003 m | — | 0 |
| `gz_slip_15` | +15% wheel slip | 12.5 s | 0.061 m | 0.020 m | 0.201 m | 90.0% (~10×) | 0 |
| `gz_slip_30` | +30% wheel slip | 10.9 s | 0.088 m | 0.042 m | 0.381 m | 89.0% (~9×) | 0 |
| `gz_imu_drift` | 0.08 rad/s IMU yaw bias | 12.2 s | 0.040 m | 0.009 m | 0.720 m | 98.8% (~80×) | 0 |
| `gz_slip_drift_spikes` | +25% slip, 0.06 rad/s bias, 1.5 m jumps | 10.8 s | 0.096 m | 0.039 m | 0.672 m | 94.2% (~17×) | 9 |
| `gz_dock_under_slip` | +20% wheel slip (docking bay) | 6.6 s | 0.084 m | 0.018 m | 0.101 m | 82.2% (~5.6×) | 0 |

*Total runtime: `6/6` passed in `130.9 s`. In `gz_dock_under_slip`, peak longitudinal position relative to the dock line was `-0.081 m` (zero positive overshoot). In `gz_nominal_nav`, raw wheel odometry slightly trails below EKF RMSE because `/pose_meas` adds $\sigma = 0.015\text{ m}$ Gaussian noise to ground truth.*

## Quick Start

### 1. Build Docker Images

```bash
docker build -t berth:jazzy -f docker/Dockerfile .
docker build -t berth:gazebo -f docker/Dockerfile.gazebo .
```

### 2. Build Workspace & Run GTests + Tier-1 Suite

```bash
./scripts/dev.sh bash -ic '
  colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
  source install/setup.bash
  colcon test --packages-select berth_ekf berth_mpc --return-code-on-test-failure
  ./scripts/run_tier1.sh
'
```

Filter a subset of Tier-1 cases with `./scripts/run_tier1.sh --filter dock`.

### 3. Run Tier-2 Gazebo Suite

```bash
./scripts/gz.sh bash -ic '
  source install/setup.bash
  python3 scripts/tier2_suite.py --keep-bags
'
```

Omit `--keep-bags` to store `.mcap` bags only for failing runs. Force a sample failure bag with `--filter gz_slip_30 --max-rmse 0.001`.

### 4. Inspect MCAP Bags in Lichtblick

```bash
./scripts/view_bag.sh
```

Open `http://localhost:8080` (Chromium-based browser recommended if importing custom layouts manually; the script auto-mounts `config/lichtblick_layout.json` as the default layout) and drag-and-drop any `.mcap` file from `artifacts/bags/`.

## Regenerating Map & World

Both `src/berth_bringup/maps/arena.pgm` and `src/berth_bringup/worlds/arena.sdf` derive from a single `BOXES` definition so 2D occupancy walls and 3D Gazebo geometry stay aligned:

```bash
python3 scripts/generate_map.py
```

## Known Limitations

* **Synthetic global pose in Tier-2:** `/pose_meas` is a 5 Hz noisy stream generated from Gazebo ground truth with periodic `1.5 m` jumps (`sensor_fault_node.py`), not live AMCL or LiDAR scan-matching.
* **Slip modeling:** Wheel slip is injected by scaling measured wheel twist (`1 + wheel_slip`) rather than modifying dynamic tire-floor friction coefficients.
* **Solver allocation:** `KinematicMpc::solve()` rebuilds the OSQP workspace per 10 Hz tick rather than hot-starting and updating matrix values in place.
* **Kinematics & maps:** Targeted at differential-drive robots; scenario coordinates in `tier1_suite.py` and `tier2_suite.py` are specific to the 12 × 12 m arena.
