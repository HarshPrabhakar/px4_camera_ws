CameraBox box
float64 u
float64 v
# Signed optical angles in radians, positive right and down.
float64 horizontal_rad
float64 vertical_rad
bool valid
uint32 inliers
# Optical XYZ in metres, Z is axial depth. NaN for an invalid measurement.
geometry_msgs/Point position
float64 range_m
float64 horizontal_m
