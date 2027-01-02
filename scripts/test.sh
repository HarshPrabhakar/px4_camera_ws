#!/bin/bash
set -e
cd "$(dirname "$0")/.."
source scripts/env.sh
# Test the working tree even if the installed package is stale.
export PYTHONPATH="$ws/src/px4_geolocation:$ws/src/px4_camera${PYTHONPATH:+:$PYTHONPATH}"
exec /usr/bin/python3 -m pytest -q src/px4_camera/test src/px4_geolocation/test scripts/console/test_telemetry.py "$@"
