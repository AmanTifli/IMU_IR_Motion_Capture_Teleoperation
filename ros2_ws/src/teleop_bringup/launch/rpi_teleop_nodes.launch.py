# teleop_bringup.launch.py
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    led_tracker = DeclareLaunchArgument(
        "led_tracker", default_value="faessler",
        description="LED tracker backend for rpi_led_node"
    )
    namespace = DeclareLaunchArgument(
        "ns", default_value="",
        description="Optional ROS namespace for all nodes"
    )

    ns_cfg = LaunchConfiguration("ns")
    led_tracker_cfg = LaunchConfiguration("led_tracker")

    imu_node = Node(
        package="rpi_teleop_nodes",
        executable="olive_imu_node",
        name="olive_imu_node",
        namespace=ns_cfg,
        output="screen",
        respawn=True,
    )

    led_node = Node(
        package="rpi_teleop_nodes",
        executable="rpi_led_node",
        name="rpi_led_node",
        namespace=ns_cfg,
        output="screen",
        respawn=True,
        parameters=[{"led_tracker": led_tracker_cfg}],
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
    )

    return LaunchDescription([
        led_tracker,
        namespace,
        imu_node,
        led_node,
        button_node
    ])

