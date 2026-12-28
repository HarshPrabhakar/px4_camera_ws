#!/bin/bash
set -e
source "$(dirname "$0")/env.sh"
/usr/bin/python3 "$ws/scripts/stereo.py" start
exec /usr/bin/python3 -m px4_camera.follow vehicle
