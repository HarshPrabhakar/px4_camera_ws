#!/bin/bash
set -e
cd "$(dirname "$0")/.."
export PYTHONNOUSERSITE=1
source /opt/ros/jazzy/setup.bash
/usr/bin/colcon build --symlink-install --packages-select px4_camera px4_geolocation
