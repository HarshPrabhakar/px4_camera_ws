# Original RGB exposure in simulation time. World coordinates in baylands_enu.
std_msgs/Header header
string status
# Oldest local input receipt to publication, not total camera latency.
float64 join_age_ms
# Valid only on completed observations, never on a fault or timeout.
DronePose pose
PersonObservation[] people
# Unique valid person in this exposure, or zero. No lock or flight authority.
uint64 single_candidate_id
