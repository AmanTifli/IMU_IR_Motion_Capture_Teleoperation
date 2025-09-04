#!/bin/bash
git pull
colcon build --packages-select rpi_teleop_nodes
