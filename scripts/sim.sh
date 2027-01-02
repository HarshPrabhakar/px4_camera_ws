#!/bin/bash
set -e
px4_pids=$(ps -C px4 -o pid=,stat= | awk '$2 !~ /^Z/ {print $1}')
if [[ -n $px4_pids ]]; then
  echo "PX4 is running (PID ${px4_pids//$'\n'/, }). Use shutdown in its pxh> console before restarting." >&2
  exit 1
fi
if ! topics=$(gz topic -l); then
  echo "Gazebo discovery failed. Check gz topic -l before starting." >&2
  exit 1
fi
worlds=$(sed -n 's|^/world/\([^/]*\)/dynamic_pose/info$|\1|p' <<< "$topics")
if [[ -n $worlds ]]; then
  {
    echo "PX4 is stopped. Gazebo is still serving ${worlds//$'\n'/, }."
    echo "A server started with -s can run without a window. Local Gazebo processes:"
    pgrep -af '^gz sim( |$)' || echo "No local gz sim process found. Check GZ_PARTITION."
    echo "For a leftover server, verify its world and PID, then run kill -INT <PID>."
  } >&2
  exit 1
fi
cd "${PX4_DIR:-$HOME/src/PX4-Autopilot}"
if [[ ${1:-} == --check ]]; then
  echo "No PX4 process or active Gazebo world detected. Ready to start."
  exit 0
fi
export PX4_GZ_WORLD="${1:-baylands}"
exec make px4_sitl gz_x500_mono_cam
