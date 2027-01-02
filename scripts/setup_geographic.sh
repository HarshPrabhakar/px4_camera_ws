#!/bin/bash
set -e
source "$(dirname "$0")/env.sh"
if /usr/bin/python3 -c 'import pyproj; print("PyProj", pyproj.__version__)' 2>/dev/null; then
    exit 0
fi
dest="$ws/build/geographic_deps"
mkdir -p "$dest"
cd "$dest"
tmp=$(mktemp -d)
cd "$tmp"
apt-get download python3-pyproj
dpkg-deb -x python3-pyproj_*.deb "$dest"
cd "$ws"
source scripts/env.sh
/usr/bin/python3 -c 'import pyproj; print("Workspace PyProj", pyproj.__version__)'
