#!/bin/bash
set -e
source "$(dirname "$0")/camera_env.sh"
model="$ws/.models/yolox_s.onnx"
sha=c5c2d13e59ae883e6af3b45daea64af4833a4951c92d116ec270d9ddbe998063
verify_model() {
    printf '%s  %s\n' "$sha" "$1" | sha256sum --check --status
}
if ! verify_model "$model" 2>/dev/null; then
    mkdir -p "$ws/.models"
    tmp=$(mktemp "$ws/.models/download.XXXXXX")
    trap 'rm -f "$tmp"' EXIT
    curl -fL --retry 2 -o "$tmp" https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_s.onnx
    verify_model "$tmp" || { echo "YOLOX model checksum mismatch" >&2; exit 1; }
    mv "$tmp" "$model"
    trap - EXIT
fi
exec /usr/bin/python3 -m px4_camera.detector "$model" "$@"
