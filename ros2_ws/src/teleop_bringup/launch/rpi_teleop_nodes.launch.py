# teleop_bringup.launch.py
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    namespace = DeclareLaunchArgument(
        "ns", default_value="",
        description="Optional ROS namespace for all nodes"
    )

    log_level = DeclareLaunchArgument(
        "log_level", default_value="info",
        description="Global ROS log level for all nodes: debug|info|warn|error|fatal"
    )

    ns_cfg = LaunchConfiguration("ns")
    log_level_cfg = LaunchConfiguration("log_level")
    common_ros_args = ['--ros-args', '--log-level', log_level_cfg]

    imu_node = Node(
        package="rpi_teleop_nodes",
        executable="olive_imu_node",
        name="olive_imu_node",
        namespace=ns_cfg,
        output="screen",
        respawn=True,
        arguments=common_ros_args,
    )

    led_node = Node(
        package="rpi_teleop_nodes",
        executable="rpi_led_node",
        name="rpi_led_node",
        namespace=ns_cfg,
        output="screen",
        respawn=True,
        arguments=common_ros_args,
    )

    button_node = Node(
        package="rpi_teleop_nodes",
        executable="teleop_button_node",
        name="teleop_button_node",
        namespace=ns_cfg,
        output="screen",
        respawn=True,
        parameters=[{
            "device_path": "/dev/input/by-id/usb-Logitech_Wireless_Receiver-event-mouse"
        }],
        arguments=common_ros_args,
    )

    return LaunchDescription([
        namespace,
        log_level,
        imu_node,
        led_node,
        button_node
    ])

