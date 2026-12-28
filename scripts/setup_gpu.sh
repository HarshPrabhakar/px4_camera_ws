#!/bin/bash
# Prepare a private Vulkan runtime and model without touching system packages.
set -e
source "$(dirname "$0")/env.sh"
cd "$ws"
# The detector launcher downloads and checks the original ONNX file before parsing options.
./scripts/detect.sh --help >/dev/null
root="$ws/.models/gpu"
mkdir -p "$root"
if [ ! -x "$root/pnnx/pnnx" ] || [ ! -d "$root/ncnn" ]; then
    /usr/bin/python3 -m pip install --only-binary=:all: --no-deps --target "$root" \
        ncnn==1.0.20261020 pnnx==20261020
fi
cd "$root"
ln -sfn ../yolox_s.onnx yolo.onnx
./pnnx/pnnx yolo.onnx fp16=1 >convert.log 2>&1 || { tail -20 convert.log; exit 1; }
/usr/bin/python3 - <<'PY'
from pathlib import Path
from px4_camera.gpu import dynamic_graph

graph = dynamic_graph(Path('yolo.ncnn.param').read_text())
Path('native.param.tmp').write_text(graph)
Path('native.param.tmp').replace('native.param')
PY
cd "$ws"
/usr/bin/python3 - <<'PY'
from px4_camera.yolo import Yolo
import numpy as np
model = Yolo('.models/yolox_s.onnx', 'gpu')
model.detect(np.zeros((960, 1280, 3), dtype=np.uint8), .5)
print('Native 1280x960 GPU inference passed.')
PY
