#!/bin/bash
set -e
source "$(dirname "$0")/env.sh"
if [[ ${1:-} != --help && ${1:-} != -h ]]; then
    /usr/bin/python3 "$ws/scripts/stereo.py" start
fi
exec /usr/bin/python3 -m px4_camera.hold_follow "$@"
