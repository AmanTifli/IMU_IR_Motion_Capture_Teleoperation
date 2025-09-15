#!/bin/bash
set -e
# Source ROS setup
source /opt/ros/$ROS_DISTRO/setup.bash
source /ros2_ws/install/setup.bash
exec "$@"
