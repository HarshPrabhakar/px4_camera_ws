#!/bin/bash
set -e
source "$(dirname "$0")/env.sh"
cd "$ws"
if ! /usr/bin/python3 -c 'import px4_geolocation.stack, px4_camera_interfaces.msg' ; then
    echo 'Build the workspace with ./scripts/build.sh first.' >&2
    exit 1
fi
exec ros2 launch "$ws/launch/geolocation.launch.py" "$@"
