#!/bin/bash
git pull
colcon build --packages-up-to rpi_teleop_nodes --allow-overriding motion_estimation teleop_messages
colcon build --packages-select teleop_bringup --allow-overriding motion_estimation teleop_messages
