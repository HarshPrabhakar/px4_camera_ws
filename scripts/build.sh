#!/bin/bash
set -e
cd "$(dirname "$0")/.."
export PYTHONNOUSERSITE=1
source /opt/ros/jazzy/setup.bash
/usr/bin/colcon build --symlink-install --packages-up-to px4_camera px4_geolocation --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
