# Image debug

Since the node is run on a headless rpi5, a debug image is published once every second under the topic /rpi_led/debug_image/compressed

to view this on a PC on the same network, install ros2 image_view:

sudo apt install ros-$ROS_DISTRO-image-view
sudo apt install ros-$ROS_DISTRO-image-transport-plugins

then run

ros2 run image_view image_view --ros-args -r image:=/rpi_led/debug_image -p image_transport:=compressed
