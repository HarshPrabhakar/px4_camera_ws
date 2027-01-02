#!/bin/bash
set -e
cd "$(dirname "$0")/.."
source scripts/env.sh
if [[ -n "$DISPLAY" ]]; then export GDK_BACKEND=x11; fi
exec /usr/bin/python3 scripts/console/app.py "$@"
