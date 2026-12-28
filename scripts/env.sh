export PYTHONNOUSERSITE=1
source /opt/ros/jazzy/setup.bash
ws=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
if [ -f "$ws/install/local_setup.bash" ]; then source "$ws/install/local_setup.bash"; fi
