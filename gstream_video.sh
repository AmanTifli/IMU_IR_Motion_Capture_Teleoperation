#!/bin/bash

# Usage: ./gstream_video.sh
# Streams raw H.264 video from the Pi camera over TCP to port 5000

gst-launch-1.0 \
    libcamerasrc ! \
    video/x-raw,format=YUY2,width=640,height=480,framerate=15/1 ! \
    videoconvert ! \
    video/x-raw,format=I420 ! \
    x264enc tune=zerolatency speed-preset=ultrafast bitrate=3000 key-int-max=10 intra-refresh=true bframes=0 byte-stream=true ! \
    tcpserversink host=0.0.0.0 port=5000
