std_msgs/Header header

string class_id
string class_label
string class_name
float32 confidence

# Compatibility field used by the current memory node. For semantic fusion
# observations this is the representative object point in the map frame.
geometry_msgs/Point position
geometry_msgs/Point position_map
float32 range
float32 bearing
float32 vertical_angle_min
float32 vertical_angle_max
float32 height_min
float32 height_max
bool is_dynamic

float32 covariance_x
float32 covariance_y
float32 covariance_height
float32[4] covariance_xy
