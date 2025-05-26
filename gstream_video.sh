#!/bin/bash

# Check if two arguments are given
if [ "$#" -ne 2 ]; then
    echo "Usage: $0 <IP_ADDRESS> <PORT>"
    exit 1
fi

IP_ADDRESS=$1
PORT=$2

# Run the GStreamer pipeline
gst-launch-1.0 \
    libcamerasrc ! \
    video/x-raw,format=YUY2,width=640,height=480,framerate=15/1 ! \
    videoconvert ! \
    x264enc tune=zerolatency bitrate=1000 speed-preset=superfast key-int-max=30 intra-refresh=true ! \
    rtph264pay ! \
    udpsink host=$IP_ADDRESS port=$PORT


# Explanation of the pipeline:
# libcamerasrc                  : Captures video from the camera using libcamera.
# video/x-raw...               : Sets the raw video format:
#                                - format=YUY2: a YUV 4:2:2 color format
#                                - width=640, height=480: resolution
#                                - framerate=15/1: 15 frames per second
# videoconvert                 : Converts video format/colorspace to match encoder input requirements.
# x264enc...                   : Encodes the video stream using H.264:
#                                - tune=zerolatency: reduces latency for real-time streaming
#                                - bitrate=500: target bitrate in kbps
#                                - speed-preset=ultrafast: less compression, faster encoding
# rtph264pay                   : Packs H.264 stream into RTP packets for streaming over UDP.
# udpsink host=... port=...    : Sends the RTP packets to the specified IP and port via UDP.

