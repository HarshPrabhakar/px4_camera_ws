#!/bin/bash
set -e
source "$(dirname "$0")/env.sh"
exec /usr/bin/python3 -m px4_camera.stereo_view --model-file "$ws/build/stereo_sitl/model.name"
