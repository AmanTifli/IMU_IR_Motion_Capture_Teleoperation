# Desktop Teleop Nodes

## Overview

`desktop_teleop_nodes` is a ROS 2 package providing a set of nodes for teleoperation and analysis in a mixed-reality or camera-based robotic control environment.  
It includes components for **visual tracking**, **teleoperation control**, **data publishing**, **GUI feedback**, and **metrics analysis**.  

These nodes are designed to work together in a teleoperation system where a remote operator can control a robot while various modules handle vision-based tracking, coordinate transformations, and performance monitoring.

---

## Nodes

### 1. `aruco_pose_node`

**Purpose:**  
Detects **ArUco markers** from camera images to estimate their 3D pose and provide external reference tracking.  
Used for experiments and evaluation.

**Main features:**
- Reads image data from a connected camera (using OpenCV and `cv_bridge`).
- Detects marker poses in real time.
- Provides services to **start** and **stop** pose estimation.

**Services:**
- `std_srvs/srv/Trigger` - Start detection.  
- `std_srvs/srv/Trigger` - Stop detection.

---

### 2. `tf_sensor_publisher_node`

**Purpose:**  
Publishes **TF transforms** between sensor frames and the robot/world frame.  
It synchronizes incoming IMU and controller pose messages, computes orientation corrections, and broadcasts transforms for downstream processing.

**Subscribed topics:**
- `ControllerPoseMsg` - Pose of the teleoperation controller.  
- `sensor_msgs/msg/Imu` - IMU readings from onboard sensors (multiple subscriptions).  
- `ControllerPressedMsg` - Controller button inputs for enabling/disabling TF publishing.

**Publishes:**  
- TF frames using `tf2_ros`

**Notes:**  
No explicit publishers; main functionality is within `tf2_ros` broadcasting and state synchronization.

---

### 3. `teleop_control_node`

**Purpose:**  
Translates user inputs (e.g., from VR controller or joystick) into **velocity commands** for robot teleoperation.  
Acts as the interface between human operator input and robot motion control (e.g., MoveIt Servo).

**Publishes:**
- `geometry_msgs/msg/TwistStamped` - Robot velocity command for servo control.  
- `std_msgs/msg/UInt32` - System state or mode indicator.

**Subscribed topics:**
- `teleop_messages/msg/ControllerPressed` - Button inputs controlling robot movement or mode switching.

**Services:**
- Multiple `std_srvs/srv/Trigger` - For changing between different control modes

Switch to Painting mode
```bash
ros2 service call /teleopctl_paint std_srvs/srv/Trigger {}
```

Switch to Depth and Orientation mode:
```bash
ros2 service call /teleopctl_depth std_srvs/srv/Trigger {}
```

Switch to Unconstrained mode:
```bash
ros2 service call /teleopctl_free std_srvs/srv/Trigger {}
```

**Clients:**
- `moveit_msgs/srv/ServoCommandType` - Sends servo mode or control type commands to MoveIt.

**Other features:**
- Periodic updates (via timers).  
- Uses TF transforms for motion direction calculation.

---

### 4. `gui_data_node`

**Purpose:**  
Provides a bridge between backend robot control and the user interface.  
Converts internal servo or system status into simple GUI-readable signals.

**Subscribed topics:**
- `moveit_msgs/msg/ServoStatus` - Receives servo status messages from MoveIt Servo.

**Publishes:**
- `std_msgs/msg/Int8` - Simplified system status for GUI display (e.g., normal, warning, error).

**Notes:**  
Useful for lightweight monitoring or visual feedback in a dashboard or UI element.

---

### 5. `metrics_analysis_node`

**Purpose:**  
Analyzes performance metrics and motion profiles during teleoperation.  
Processes multiple input streams (poses, IMU data, controller states) to evaluate system latency, accuracy, and user behavior.
Heavily used for experiments and evaluation.

**Subscribed topics:**
- `FaesslerProfilingMsg` - Custom profiling data from Faessler LED-based tracking.  
- `LedPoseProfilingMsg` - LED marker pose data.  
- `ControllerPoseMsg` - Operator hand/controller pose.  
- `ControllerPressed` - Input event tracking.

**Publishes:**
- Numerous statistical topics (`std_msgs/Float32`, `UInt64`, etc.) for metrics such as:
  - Pose deviations  
  - Latency estimates  
  - Compensation metrics  
  - Pose stats and RPY (Roll-Pitch-Yaw) visualizations  
  - Visualization markers for RViz

**Services:**
- Several `std_srvs/srv/Trigger` services for starting, stopping, or resetting data collection.

**Notes:**  
This node serves as the system’s analytics engine, providing insight into teleoperation performance and assisting in debugging or calibration.

---

## Services Summary

| Node | Service | Type | Purpose |
|------|----------|------|----------|
| `aruco_pose_node` | start/stop detection | `std_srvs/srv/Trigger` | Enable or disable ArUco tracking |
| `teleop_control_node` | multiple | `std_srvs/srv/Trigger` | Manage teleop state or reset |
| `metrics_analysis_node` | multiple | `std_srvs/srv/Trigger` | Start/stop/reset metrics analysis |

---

## Dependencies

**ROS 2 Packages**
- `rclcpp`
- `sensor_msgs`
- `geometry_msgs`
- `std_msgs`
- `std_srvs`
- `moveit_msgs`
- `visualization_msgs`
- `tf2_ros`
- `cv_bridge`
- `OpenCV` (for ArUco detection)
- `Eigen` (for pose computations)
- Custom messages from `teleop_messages`

---

## Usage

Each node can be launched independently or combined in a teleoperation launch file.

Example (individual run):

```bash
ros2 run desktop_teleop_nodes aruco_pose_node
ros2 run desktop_teleop_nodes tf_sensor_publisher_node
ros2 run desktop_teleop_nodes teleop_control_node
ros2 run desktop_teleop_nodes gui_data_node
ros2 run desktop_teleop_nodes metrics_analysis_node
```
---
