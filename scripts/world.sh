#!/bin/bash
set -e
source "$(dirname "$0")/env.sh"
exec /usr/bin/python3 -m px4_geolocation.world_node \
    --rig "$ws/models/x500_mono_cam_d435/model.sdf" "$@"
