uint8 MEASURED=1
uint8 PREDICTED=2
uint8 LOST=3
uint64 track_id
string label
uint8 state
bool outlier_rejected
# In the parent world ENU frame. Lost tracks have NaN estimates.
geometry_msgs/Point position
# Row-major 3x3 in square metres.
float64[9] position_covariance
bool velocity_valid
geometry_msgs/Vector3 velocity
float64 speed_mps
# Horizontal direction of motion clockwise from north. NaN if unreliable.
bool heading_valid
float64 heading_deg
# Simulation time since last accepted position at this header stamp.
float64 measurement_age_ms
