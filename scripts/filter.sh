#!/bin/bash
set -e
source "$(dirname "$0")/env.sh"
exec /usr/bin/python3 -m px4_geolocation.filter_node "$@"
