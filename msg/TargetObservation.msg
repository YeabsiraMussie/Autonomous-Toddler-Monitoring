# Acquisition stamp and original observation frame.
std_msgs/Header header
string target_id
float32 confidence
bool visible
bool synthetic
bool has_image_roi
sensor_msgs/RegionOfInterest image_roi
# Metric data requires a calibrated range source and resolved frame.
bool has_metric_position
geometry_msgs/PointStamped metric_position
float64 position_sigma_m
