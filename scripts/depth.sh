#!/bin/bash
set -e
source "$(dirname "$0")/camera_env.sh"
mkdir -p "$ws/build/stereo_mount"
exec 9>"$ws/build/stereo_mount/depth.lock"
flock -n 9 || { echo 'Depth bridge already running in this workspace.' >&2; exit 1; }
/usr/bin/python3 "$ws/scripts/stereo.py" start
exec /usr/bin/python3 -m px4_camera.depth
