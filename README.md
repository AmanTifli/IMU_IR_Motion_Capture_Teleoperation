# Real-Time Wearable IR-IMU Motion Capture for Semi-Autonomous Robotic Painting

This repository contains the complete ROS 2 workspace developed as part of the Master's Thesis:

> **Real-Time Wearable IR-IMU Motion Capture for Semi-Autonomous Robotic Painting**

by **Muhammad Aman Bin Ahmad Tifli**,  
Technische Universität München (TUM), 2025.

---

## Overview

This project explores the development of a **fully wearable teleoperation system** designed for intuitive robot control in **construction-site environments**. The system combines **infrared (IR) LED-based monocular pose estimation** with **inertial sensing (IMU)** to track the position and orientation of a handheld controller relative to a helmet-mounted camera.  

The aim is to enable **real-time, natural teleoperation** of a semi-autonomous painting robot without any external tracking infrastructure.  

Unlike conventional laboratory motion-capture systems, the proposed approach emphasizes:

- **Portability** – runs on a Raspberry Pi 5 with onboard camera and IMUs  
- **Ease of use** – no external calibration or setup required  
- **Robustness** – reliable under variable lighting and cluttered environments  
- **Practical deployment** – suitable for real-world construction sites  

---

## Thesis Context

The code in this repository forms the core software implementation of the thesis.  
Key goals addressed by this work include:

- Real-time **6-DoF pose estimation** of a handheld controller using a monocular IR camera  
- **Head-motion compensation** via helmet IMU fusion  
- **ROS 2 integration** for streaming compensated controller poses to a MoveIt Servo-based robot controller  
- **Evaluation** under simulated and experimental conditions for latency, stability, and usability  

---

## Repository Structure

The workspace follows the standard ROS 2 layout (`ros2_ws/src`).  
Below is a short summary of the key packages:

| Package | Description |
|----------|--------------|
| **motion_estimation** | Core IR-LED tracking and pose estimation node. Implements blob detection, correspondence search (extended algorithm from Faessler et al.), and pose optimization. |
| **teleop_messages** | Custom ROS 2 message definitions for teleoperation data exchange, debug information, and profiling. |
| **teleop_bringup** | Launch files and configuration for running the full desktop and raspberry pi teleoperation pipeline. |
| **rpi_teleop_nodes** |Nodes intended to run on the Raspberry Pi 5 (camera capture, LED detection, IMU acquisition, Control Button Input). |
| **desktop_teleop_nodes** | Nodes that run on the desktop computer to receive tracking data, apply head-motion compensation, and stream real-time control commands to the robot via MoveIt Servo |
| **iiwa_ros2** | Complete ROS 2 integration for the KUKA iiwa robot |

> **Note:**  
> The `iiwa_ros2` components are adapted from publicly available repositories and serve only as a base for robot description and control integration. They are not original contributions of this work.

---

## System Requirements

### Desktop
- **Ubuntu 24.04 LTS**  
- **ROS 2 Jazzy**  
- **CMake ≥ 3.10**  
- **colcon**, **rosdep**, **vcstool**  

### Raspberry Pi 5
- **Developed on 4GB RAM model**
- **Ubuntu 24.04 LTS**
- **ROS 2 Jazzy**
- **CMake ≥ 3.10**  
- **colcon rosdep vcstool**
- **Camera software: libacmera, rpicam-apps, gstreamer**

---

## Desktop Nodes Build and Run Instructions

### 1. Clone the repository

```bash
git clone <this-repo-url> .
```

### 2. Install dependencies
```bash
cd ros2_ws
sudo apt install python3-colcon-common-extensions python3-rosdep python3-vcstool
sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

### 3. Build and Run desktop nodes
```bash
colcon build --symlink-install --packages-skip rpi_teleop_nodes
source install/setup.bash

ros2 launch teleop_bringup desktop_teleop_nodes.launch.py
```
#### Troubleshooting:

**1. In case of an error:**
```bash
Failed to load library libsdformat_urdf_plugin.so:
libsdformat14.so.14: cannot open shared object file: No such file or directory
```

Also install:
```bash
sudo apt install ros-jazzy-sdformat-vendor ros-jazzy-sdformat-urdf
```

**2. In case the launch script gets stuck in `Waiting to receive robot state update`**

This is a known issue due to a strange race condition in the `servo_node` configuration provided by the `iiwa_ros2` project.
In the large majority of cases the launch script provided in `teleop_bringup` will work, but sometimes `servo_node` can lock up due to unclean shutdown in an earlier run.
The best solution in this case is either to ensure all `servo_node` processes are killed or restarting the desktop computer, and then relaunching `desktop_teleop_nodes.launch.py`

## Run GUI

#### 1. Install foxglove
```bash
sudo apt install ros-jazzy-foxglove-bridge
```

#### 2. Run foxglove bridge
```bash
cd ros2_ws
source install/setup.bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765
```

#### 3. Load layout

- **Go to https://foxglove.dev/**
- **Sign in (Only a free account is necessary)**
- **Choose: "Open Connection"**
- **Type websocket URL: ws://localhost:8765**
- **Import layout from teleop_ui/Thesis_Teleop.json**

## Raspberry Pi Nodes Build and Run Instructions

- Build and Run instructions in [`ros2_ws/src/rpi_teleop_nodes/README.md`](ros2_ws/src/rpi_teleop_nodes/README.md)

# For running the teleoperated painting simulation

- **Setup and build the nodes for the desktop computer and the nodes on the Raspberry Pi as previously described.**
- **Ensure both the desktop computer and the raspberry pi are on the same network and have IPs set within the same subnet.**
- **Run the desktop nodes** - On the desktop computer
```bash
ros2 launch teleop_bringup desktop_teleop_nodes.launch.py
```
- **Run the metrics_analysis_node** - On the desktop computer
```bash
ros2 run desktop_teleop_nodes metrics_analysis_node  --ros-args -p world_frame:=world
```
- **Run the Raspberry Pi nodes** - On the Raspberry Pi
```bash
ros2 launch teleop_bringup rpi_teleop_nodes.launch.py
```
- **Run the Foxglove GUI (optional, but helpful)** - On Dekstop Computer
- **Run the extra GUI buttons (optional, but helpful)** - On Desktop Computer
```bash
cd teleoperation-thesis
python3 paint_control_buttons_gui.py
```
- **Setup rviz2**
  - In rviz2:  ``Add -> rviz_default_plugins -> Marker``
  - Set topic to ``/marker/tool0_path``
- **Paint!**
