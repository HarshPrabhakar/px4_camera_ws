#!/bin/bash
set -e
source "$(dirname "$0")/env.sh"
cd "$ws"
panel=0
truth=0
markers_only=0
for opt in "$@"; do
    case "$opt" in
        --panel) panel=1 ;;
        --truth) truth=1 ;;
        --markers-only) markers_only=1 ;;
        --help|-h) echo 'Usage: ./scripts/rviz.sh [--panel] [--truth] [--markers-only]'; exit 0 ;;
        *) echo "Unknown option $opt" >&2; exit 2 ;;
    esac
done
if [[ $markers_only == 0 && -z ${DISPLAY:-}${WAYLAND_DISPLAY:-} ]]; then
    echo 'No display. Use --markers-only or run from the graphical desktop.' >&2
    exit 1
fi
children=()
cleanup() {
    for pid in "${children[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
    wait || true
}
trap cleanup EXIT
trap 'exit 0' INT TERM
/usr/bin/python3 -m px4_geolocation.visualization_node --rig "$ws/models/x500_mono_cam_d435/model.sdf" &
bridge=$!
children+=("$bridge")
if ((truth)); then
    ./scripts/validate.sh --markers-only &
    children+=("$!")
fi
if ((panel)); then
    /usr/bin/python3 -m px4_geolocation.geo_panel &
    children+=("$!")
fi
if ((markers_only)); then
    wait "$bridge"
else
    rviz2 -d "$ws/config/localization.rviz" &
    viewer=$!
    children+=("$viewer")
    wait -n "$bridge" "$viewer"
fi
