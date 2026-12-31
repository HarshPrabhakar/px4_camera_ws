# Exact RGB exposure in simulation time. Parent frame identifies the source.
std_msgs/Header header
# Body FLU (forward, left, up) in parent ENU.
geometry_msgs/Pose pose
geometry_msgs/Vector3 velocity_enu
bool velocity_valid
# Latest preceding PX4 global fix, independent of the local origin.
bool global_valid
float64 latitude_deg
float64 longitude_deg
float64 altitude_amsl_m
float64 global_age_s
# True only for an aligned PX4 estimate with valid local state and no filter faults.
bool estimator_healthy
float64 interpolation_gap_s
# Geographic reference of PX4 local zero, distinct from the current drone fix.
bool reference_valid
float64 reference_latitude_deg
float64 reference_longitude_deg
float64 reference_altitude_amsl_m
