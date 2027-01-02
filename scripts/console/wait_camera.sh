#!/bin/bash
# The viewer discovers its source only once. Wait for Gazebo on cold starts.
set -e
echo "Waiting for the X500 camera (up to 180 seconds)…"
deadline=$((SECONDS + 180))
while (( SECONDS < deadline )); do
    if gz topic -l | grep -Fxq "${GZ_CAMERA_TOPIC:-/x500/front/image}" ||
       { [[ -z $GZ_CAMERA_TOPIC ]] && gz topic -l | grep -q '/model/x500_mono_cam_.*/image$'; }; then
        exec ./scripts/view.sh "$@"
    fi
    sleep 1
done
echo "Camera unavailable. Check gz topic -l and GZ_CAMERA_TOPIC."
exit 1
