# Sourced only by the two image publishers. Respect custom DDS settings.
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
if [[ ${PX4_CAMERA_SHM:-1} == 1 && ${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp} == rmw_fastrtps_cpp &&
      -z ${FASTRTPS_DEFAULT_PROFILES_FILE:-} && -z ${FASTDDS_DEFAULT_PROFILES_FILE:-} &&
      -z ${FASTDDS_BUILTIN_TRANSPORTS:-} && ! -e DEFAULT_FASTRTPS_PROFILES.xml &&
      ! -e DEFAULT_FASTDDS_PROFILES.xml ]]; then
    export FASTRTPS_DEFAULT_PROFILES_FILE="$ws/config/camera_fastdds.xml"
fi
