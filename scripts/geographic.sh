#!/bin/bash
set -e
source "$(dirname "$0")/env.sh"
if ! /usr/bin/python3 -c 'import pyproj' 2>/dev/null; then
    echo 'Run ./scripts/setup_geographic.sh to provide PyProj.' >&2
    exit 1
fi
exec /usr/bin/python3 -m px4_geolocation.geographic_node "$@"
