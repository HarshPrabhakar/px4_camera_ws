#!/bin/bash
set -e
if pgrep -x px4 >/dev/null || gz topic -l | grep -q '/dynamic_pose/info'; then
  echo "PX4 or Gazebo is already active. Use scripts/view.sh or close the previous simulation first."
  exit 1
fi
cd "${PX4_DIR:-$HOME/src/PX4-Autopilot}"
export PX4_GZ_WORLD="${1:-baylands}"
exec make px4_sitl gz_x500_mono_cam
