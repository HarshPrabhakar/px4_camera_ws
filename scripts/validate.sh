#!/bin/bash
set -e
source "$(dirname "$0")/env.sh"
cd "$ws"
lib="$ws/build/accuracy_check/mesh.so"
mkdir -p "$(dirname "$lib")"
if [[ ! -f $lib || plugins/EvaluationMesh.cc -nt $lib ]]; then
    g++ -std=c++17 -shared -fPIC -O3 plugins/EvaluationMesh.cc -o "$lib.$$" $(pkg-config --cflags --libs gz-common5-graphics)
    mv "$lib.$$" "$lib"
fi
exec /usr/bin/python3 -m px4_geolocation.validation_node --mesh-lib "$lib" "$@"
