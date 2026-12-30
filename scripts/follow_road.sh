#!/bin/bash
set -e
if [[ ${1:-} == --check-controls ]]; then
    shift
    exec /usr/bin/python3 -s "$(dirname "$0")/../src/px4_camera/px4_camera/joystick.py" "$@"
fi
source "$(dirname "$0")/env.sh"
if [[ ${1:-} != --help && ${1:-} != -h ]]; then
    /usr/bin/python3 "$ws/scripts/stereo.py" start
fi
exec /usr/bin/python3 -m px4_camera.hold_follow "$@"
