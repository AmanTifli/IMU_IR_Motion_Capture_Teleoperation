#!/bin/bash
git pull
colcon build --packages-select motion_estimation --allow-overriding motion_estimation
colcon build --packages-select teleop_messages
colcon build --packages-select teleop_bringup
colcon build --packages-select rpi_teleop_nodes
