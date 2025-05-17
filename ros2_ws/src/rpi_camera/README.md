## RPi Camera ROS 2 Node

This ROS 2 node captures images from the Raspberry Pi Camera using `libcamerasrc` via GStreamer and publishes them as `sensor_msgs/msg/Image`. It is built using OpenCV and tested specifically on:

- **Device:** Raspberry Pi 5  
- **OS:** Ubuntu 24.04 LTS  
- **ROS 2 Distribution:** Jazzy

### Prerequisites

#### 1. Build `libcamera` and `rpicam-apps` from Source

Follow the official Raspberry Pi documentation to build from source:  
📖 https://www.raspberrypi.com/documentation/computers/camera_software.html#build-libcamera-and-rpicam-apps

Use the following flags when building:

- For **libcamera**:  
  ```bash
  meson setup build -Dgstreamer=true
````

* For **rpicam-apps**:

  ```bash
  cmake .. -Denable_qt=1 -Denable_opencv=1
  ```

Make sure to run `ninja` and `sudo ninja install` or equivalent after setup.

#### 2. Set GStreamer Plugin Path

After building, you must export the GStreamer plugin path so that OpenCV can locate the `libcamerasrc` plugin. E.g:

```bash
export GST_PLUGIN_PATH=/home/toppi/libcamera/build/src/gstreamer/
```

💡 It is **recommended** to add this line to your `~/.bashrc` or `~/.zshrc` to persist the configuration:

```bash
echo 'export GST_PLUGIN_PATH=/home/toppi/libcamera/build/src/gstreamer/' >> ~/.bashrc
```

Then reload your shell:

```bash
source ~/.bashrc
```

### Running the Node

Once the environment is set up and your ROS 2 workspace is built, run:

```bash
ros2 run rpi_camera rpi_camera
```

The node will publish frames from the Raspberry Pi Camera to the `camera/image_raw` topic.
