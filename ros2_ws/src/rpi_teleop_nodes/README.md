````markdown
# Raspberry Pi 5 Setup — Vision and Motion Estimation Nodes

This directory contains the ROS 2 nodes that run directly on the Raspberry Pi 5.  
These nodes handle **real-time video acquisition**, **infrared LED blob detection**, and **pose estimation** for the handheld controller.

---

## 🧩 Overview

The Raspberry Pi 5 acts as the primary perception unit of the teleoperation interface.  
It captures images from the Pi Camera using **libcamera**, streams them through **GStreamer**, and performs local preprocessing before transmitting pose data to the desktop ROS 2 environment.

Because this project runs **Ubuntu 24.04 (ARM64)** instead of Raspberry Pi OS, both **libcamera** and **rpicam-apps** must be built manually from source.

---

## ⚙️ Prerequisites

Ensure the system is up to date and that basic development tools are installed:
```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y build-essential git cmake meson ninja-build python3-pip
````

---

## 📷 1. Install and Build the Camera Stack

### 🧱 Build libcamera and rpicam-apps manually

Because Ubuntu does not ship the Raspberry Pi camera stack by default, follow the official Raspberry Pi documentation to build **libcamera** and **rpicam-apps** from source:

📖 **Official guide:**
➡️ [https://www.raspberrypi.com/documentation/computers/camera_software.html#build-libcamera-and-rpicam-apps](https://www.raspberrypi.com/documentation/computers/camera_software.html#build-libcamera-and-rpicam-apps)

### ⚠️ Important — Required Meson Flags

When configuring the build with Meson, ensure the following options are set:

#### **libcamera**

```bash
meson setup build --buildtype=release \
  -Dpipelines=rpi/vc4,rpi/pisp \
  -Dipas=rpi/vc4,rpi/pisp \
  -Dv4l2=true \
  -Dgstreamer=enabled \
  -Dtest=false \
  -Dlc-compliance=enabled \
  -Dcam=enabled \
  -Dqcam=enabled \
  -Ddocumentation=disabled \
  -Dpycamera=enabled
```

#### **rpicam-apps**

```bash
meson setup build \
  -Denable_libav=enabled \
  -Denable_drm=enabled \
  -Denable_egl=disabled \
  -Denable_qt=disabled \
  -Denable_opencv=enabled \
  -Denable_tflite=disabled \
  -Denable_hailo=disabled
```

These flags ensure full compatibility with the Pi 5 hardware and enable GStreamer, OpenCV, and V4L2 integration used in this project.

Once built, install both:

```bash
ninja -C build
sudo ninja -C build install
```

To verify that the camera stack is working:

```bash
libcamera-hello
rpicam-hello
```

---

## 🎥 2. Install GStreamer

GStreamer is used for high-performance streaming between the Pi and the desktop system.

Install the complete GStreamer package set:

```bash
sudo apt install -y gstreamer1.0-tools \
  gstreamer1.0-plugins-base \
  gstreamer1.0-plugins-good \
  gstreamer1.0-plugins-bad \
  gstreamer1.0-plugins-ugly \
  gstreamer1.0-libav \
  gstreamer1.0-gl \
  gstreamer1.0-x \
  libgstreamer1.0-dev \
  libgstreamer-plugins-base1.0-dev
```

Optional (for Pi camera GStreamer source):

```bash
sudo apt install -y gstreamer1.0-libcamera libcamera-apps
```

### Test the installation

```bash
gst-inspect-1.0 | head
gst-launch-1.0 libcamerasrc ! video/x-raw,width=640,height=480,framerate=30/1 ! videoconvert ! autovideosink
```

If a preview window opens, GStreamer and libcamera are working correctly.

---

## 🔧 3. Environment Setup

To ensure the system can find the manually built libraries, add the following to `~/.bashrc`:

```bash
export LD_LIBRARY_PATH=/usr/local/lib/aarch64-linux-gnu:$LD_LIBRARY_PATH
export PATH=/usr/local/bin:$PATH
```

Then reload:

```bash
source ~/.bashrc
```

---

## ✅ 4. Verification

Run a quick end-to-end test:

```bash
rpicam-vid -t 0 --inline --width 640 --height 480 --framerate 30 -o - | \
gst-launch-1.0 fdsrc ! h264parse ! avdec_h264 ! autovideosink
```

If video appears, the camera and GStreamer integration are configured correctly.

---

## 🧠 Notes

* The Raspberry Pi nodes assume a functioning `libcamera` pipeline and rely on GStreamer for efficient frame transport.
* Tested on **Ubuntu 24.04 (ARM64)** with **Raspberry Pi 5 8 GB**.
* The setup has been verified for real-time operation under variable lighting conditions typical of construction environments.

---

## 🪜 Next Steps

After completing setup:

1. Build and run the `motion_estimation` node.
2. Launch the full teleoperation pipeline from the desktop computer (`desktop_teleop_nodes`).

