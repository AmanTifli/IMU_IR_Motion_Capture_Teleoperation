<!-- ros2 service call /servo_node/switch_command_type moveit_msgs/srv/ServoCommandType "{command_type: 1}" -->
# Real-Time Wearable IR-IMU Motion Capture for Semi-Autonomous Robotic Painting

This repository contains the complete ROS 2 workspace developed as part of the Master's Thesis:

> **Real-Time Wearable IR-IMU Motion Capture for Semi-Autonomous Robotic Painting**

by **Aman [Your Last Name]**,  
Technische Universität München (TUM), 2025.

---

## 📖 Overview

This project explores the development of a **fully wearable teleoperation system** designed for intuitive robot control in **construction-site environments**. The system combines **infrared (IR) LED-based monocular pose estimation** with **inertial sensing (IMU)** to track the position and orientation of a handheld controller relative to a helmet-mounted camera.  

The aim is to enable **real-time, natural teleoperation** of a semi-autonomous painting robot without any external tracking infrastructure.  

Unlike conventional laboratory motion-capture systems, the proposed approach emphasizes:

- **Portability** – runs on a Raspberry Pi 5 with onboard camera and IMUs  
- **Ease of use** – no external calibration or setup required  
- **Robustness** – reliable under variable lighting and cluttered environments  
- **Practical deployment** – suitable for real-world construction sites  

This implementation builds on and extends the algorithm from *Faessler et al., “A Monocular Pose Estimation System Based on Infrared LEDs,” ICRA 2014*, adapting it for wearable tracking and teleoperation in a new domain.

---

## 🧠 Thesis Context

The code in this repository forms the core software implementation of the thesis.  
Key goals addressed by this work include:

- Real-time **6-DoF pose estimation** of a handheld controller using a monocular IR camera  
- **Head-motion compensation** via helmet IMU fusion  
- **ROS 2 integration** for streaming compensated controller poses to a MoveIt Servo-based robot controller  
- **Evaluation** under simulated and experimental conditions for latency, stability, and usability  

---

## 🗂 Repository Structure

The workspace follows the standard ROS 2 layout (`ros2_ws/src`).  
Below is a short summary of the key packages:

| Package | Description |
|----------|--------------|
| **motion_estimation** | Core IR-LED tracking and pose estimation node. Implements blob detection, correspondence search (Faessler algorithm), and pose optimization. |
| **teleop_messages** | Custom ROS 2 message definitions for teleoperation data exchange (poses, velocities, IMU readings). |
| **teleop_bringup** | Launch files and configuration for running the full desktop teleoperation pipeline. |
| **iiwa_moveit2** | MoveIt 2 configuration and Servo setup for the KUKA iiwa robot used in experiments. |
| **iiwa_description** / **iiwa_description_moveit_config** | Robot description (URDF/Xacro) and MoveIt configuration files for visualization and motion planning. |
| **iiwa_bringup** | Launch files for initializing the iiwa hardware interface and controllers. |
| **iiwa_hardware** | Simulated hardware interface for the KUKA iiwa, adapted from open-source implementations. |
| **external_torque_sensor_broadcaster** | Publishes simulated or measured joint torque values. |
| **impedance_controller** | Example controller for compliant robot behavior. |
| **rpi_teleop_nodes** | Lightweight nodes intended to run on the Raspberry Pi 5 (camera capture, LED detection, IMU acquisition). Excluded from the default desktop build for performance reasons. |

> **Note:**  
> The `iiwa_ros2` components are adapted from publicly available repositories and serve only as a base for robot description and control integration. They are not original contributions of this work.

---

## 🧩 System Requirements

- **Ubuntu 24.04 LTS**  
- **ROS 2 Jazzy**  
- **CMake ≥ 3.10**  
- **colcon**, **rosdep**, **vcstool**  
- Tested with **Raspberry Pi 5** (tracking nodes) and **desktop PC** (MoveIt 2 Servo control)

---

## ⚙️ Build and Run Instructions

### 1. Clone the repository

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone <this-repo-url> .

sudo apt install python3-colcon-common-extensions python3-rosdep python3-vcstool
sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y

cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash

ros2 launch teleop_bringup desktop_teleop_nodes.launch.py
```
