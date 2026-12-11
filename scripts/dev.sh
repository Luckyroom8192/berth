#!/usr/bin/env bash
set -euo pipefail

xhost +local:docker >/dev/null 2>&1 || true

docker run --rm -it \
  --name berth_dev \
  --network host \
  --ipc host \
  -e DISPLAY="${DISPLAY:-:0}" \
  -e QT_X11_NO_MITSHM=1 \
  -e TURTLEBOT3_MODEL=waffle \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  --device /dev/dri:/dev/dri \
  -v "$(pwd)":/ws \
  -w /ws \
  berth:jazzy \
  "${@:-bash}"
