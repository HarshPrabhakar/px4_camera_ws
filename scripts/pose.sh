#!/bin/bash
set -e
source "$(dirname "$0")/env.sh"
if [[ " $* " != *" --truth "* ]]; then
    overlay="${PX4_ROS_WS:-$HOME/ros2_px4_ws}/install/local_setup.bash"
    if [[ -f "$overlay" ]]; then source "$overlay"; fi
fi
if [[ ${1:-} == agent ]]; then
    exec MicroXRCEAgent udp4 -p "${PX4_UXRCE_DDS_PORT:-8888}"
fi
exec /usr/bin/python3 -m px4_geolocation.pose_node "$@"
