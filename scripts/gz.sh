#!/usr/bin/env bash
set -euo pipefail

docker run --rm -it \
  --name berth_gz \
  --network host \
  --ipc host \
  -e LIBGL_ALWAYS_SOFTWARE=1 \
  -e TURTLEBOT3_MODEL=waffle \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -v "$(pwd)":/ws \
  -w /ws \
  berth:gazebo \
  "${@:-bash}"