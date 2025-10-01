# standard header
std_msgs/Header header

# Faessler-specific profiling metrics
float32 mask_processing_ms
float32 contours_ms
float32 correspondences_vel_ms
float32 brute_force_correspondence_ms
float32 solve_pnp_ms
float32 total_update_ms
float32 reprojection_error

bool use_roi
bool use_vel
bool use_faessler_corr
bool pnp_success

uint32 contours_this_update
uint32 detections_this_update

float64 adaptive_threshold_value
