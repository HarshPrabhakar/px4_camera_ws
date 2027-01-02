export PYTHONNOUSERSITE=1
source /opt/ros/jazzy/setup.bash
ws=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
if [ -f "$ws/install/local_setup.bash" ]; then source "$ws/install/local_setup.bash"; fi
# Optional Ubuntu PyProj extraction for systems without python3-pyproj installed.
if [[ -d "$ws/build/geographic_deps/usr/lib/python3/dist-packages/pyproj" ]]; then
    export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$ws/build/geographic_deps/usr/lib/python3/dist-packages"
fi
