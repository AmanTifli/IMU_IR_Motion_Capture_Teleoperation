# Standard header for timestamp + frame_id
std_msgs/Header header

# Profiling metrics in milliseconds
float32 read_time_ms        # time to read video frame
float32 tracking_time_ms    # time spent in LED tracking
float32 total_time_ms       # read + tracking + any overhead

# Performance metrics
float32 effective_fps       # average FPS over last second

# Profiling faessler algorithm
teleop_messages/FaesslerProfiling faessler
