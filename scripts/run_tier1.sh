#!/usr/bin/env bash
set -eo pipefail

LOG_FILE="${BERTH_LAUNCH_LOG:-log/tier1_launch.log}"
PATTERN="[l]oopback_simulator|[p]lanner_server|[c]ontroller_server|[b]t_navigator|[m]ap_server|[b]ehavior_server|[s]moother_server|[r]oute_server|[v]elocity_smoother|[c]ollision_monitor|[w]aypoint_follower|[o]pennav_docking|[l]ifecycle_manager|[r]obot_state_publisher|[e]kf_node"
SIM_PID=""

cleanup() {
  if [[ -n "$SIM_PID" ]]; then
    kill -INT "$SIM_PID" 2>/dev/null || true
    sleep 2
  fi
  pkill -9 -f "$PATTERN" 2>/dev/null || true
}
trap cleanup EXIT

mkdir -p "$(dirname "$LOG_FILE")"
source /opt/ros/jazzy/setup.bash
source install/setup.bash

export TURTLEBOT3_MODEL=waffle
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"

pkill -9 -f "$PATTERN" 2>/dev/null || true
sleep 1

ros2 launch berth_bringup loopback.launch.py use_rviz:=false >"$LOG_FILE" 2>&1 &
SIM_PID=$!

set +e
python3 scripts/tier1_suite.py "$@" --ros-args -p use_sim_time:=true
STATUS=$?
set -e

INFEASIBLE=$(grep -c "MPC infeasible" "$LOG_FILE" || true)
echo "STATUS=$STATUS infeasible_count=$INFEASIBLE"

if [[ "$STATUS" -ne 0 ]]; then
  echo "=== tail $LOG_FILE ==="
  tail -n 50 "$LOG_FILE" || true
fi

exit "$STATUS"