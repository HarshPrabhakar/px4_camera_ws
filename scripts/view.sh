#!/bin/bash
set -e
source "$(dirname "$0")/camera_env.sh"
exec ros2 run px4_camera viewer "$@"
