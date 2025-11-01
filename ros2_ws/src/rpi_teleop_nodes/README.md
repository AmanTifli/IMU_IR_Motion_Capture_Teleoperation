# Raspberry Pi 5 Setup

The Raspberry Pi runs **Ubuntu 22.04 LTS (ARM)** with **ROS 2 Jazzy** installed.  
Before building or running any nodes, ensure that the RPi is properly configured to communicate with the desktop PC over a static IP network.

Note: On hand in, the Raspberry Pi 5 was configured with:
- username: toppi
- password: toppi123

### 1. Configure Static IP

Set a static IP address to ensure both devices are on the same subnet.  
Create or edit the following file on the Raspberry Pi:

```bash
sudo nano /etc/netplan/01-netcfg.yaml
````

Paste the following configuration (modify as needed for your network):

```yaml
network:
  version: 2
  wifis:
    wlan0:
      dhcp4: no
      addresses:
        - 192.168.178.50/24
      gateway4: 192.168.178.1
      nameservers:
        addresses:
          - 8.8.8.8
          - 8.8.4.4
      access-points:
        "Network Name":
          password: "Network Password"
```

Apply the new network configuration:

```bash
sudo netplan apply
```

Make sure you can ping the desktop PC from the Raspberry Pi before proceeding.

---

### 2. Hardware Setup

Two hardware setup guides are provided and **must be followed** before running the nodes:

* [`docs/CAMERA.md`](docs/CAMERA.md) – Setup instructions for the Pi camera module.
* [`docs/IMU.md`](docs/IMU.md) – Setup instructions for the IMU configuration and ROS interface.

These ensure the camera and IMU nodes operate correctly.

---

### 3. Build the RPi Workspace

Once the environment and hardware are configured, build the ROS 2 workspace:

**Prerequisites:**
```bash
cd ros2_ws
sudo apt install python3-rosdep python3-colcon-common-extensions python3-vcstool build-essential cmake git
sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

```bash
cd ~/ros2_ws
colcon build --packages-up-to rpi_teleop_nodes --allow-overriding motion_estimation teleop_messages
colcon build --packages-select teleop_bringup --allow-overriding motion_estimation teleop_messages
```

Then source the workspace:

```bash
source install/setup.bash
```

---

### 4. Install OpenCV

Run the following to install:
```bash
sudo apt update
sudo apt install python3-opencv libopencv-dev
```

### 5. Run the Raspberry Pi Teleoperation Nodes

Launch the complete tracking and IMU pipeline on the Raspberry Pi:

```bash
ros2 launch teleop_bringup rpi_teleop_nodes.launch.py
```

This will start the camera capture, LED detection, and IMU nodes.
All pose and motion data will then be streamed to the desktop system for further processing and robot control.

