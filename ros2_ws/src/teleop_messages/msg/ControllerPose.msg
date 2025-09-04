# ControllerPose.msg
std_msgs/Header header

# Pose estimate in the same style as PoseStamped
geometry_msgs/Pose pose

# Reprojection error in pixels
float32 reprojection_error

# True if pose estimation succeeded, False if above threshold
bool success
