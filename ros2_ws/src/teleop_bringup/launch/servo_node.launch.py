import os
import launch
import launch_ros
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch_param_builder import ParameterBuilder
from moveit_configs_utils import MoveItConfigsBuilder
from launch.actions import DeclareLaunchArgument



def generate_launch_description():
    # Build MoveIt config (URDF, SRDF, kinematics, etc.)
    moveit_config = (
        MoveItConfigsBuilder("iiwa_description")
        .robot_description(
            file_path="config/iiwa.urdf.xacro",
            mappings={
                "base_frame_file": "base_frame.yaml",
                "description_package": "iiwa_description",
                "namespace": "/"
            },
        )
        .robot_description_semantic(
            file_path="config/iiwa.srdf.xacro",
            mappings={
                "name": "iiwa",
                "description_package": "iiwa_description",
            },
        )
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .joint_limits(file_path="config/hard_joint_limits.yaml")
        .planning_pipelines(
            pipelines=["ompl", "pilz_industrial_motion_planner", "stomp"]
        )
        .to_moveit_configs()
    )

    # Servo parameters
    servo_params = {
        "moveit_servo": ParameterBuilder("iiwa_description_moveit_config")
        .yaml("config/iiwa_moveit2_servo_config.yaml")
        .to_dict()
    }

    # Extra params
    acceleration_filter_update_period = {"update_period": 0.01}
    planning_group_name = {"planning_group_name": "iiwa_arm"}

    # Declare log level argument
    log_level_arg = DeclareLaunchArgument(
        "log_level",
        default_value="info",
        description="Logging level for servo_node (e.g. debug, info, warn, error, fatal)"
    )


    # Servo node only
    servo_node = launch_ros.actions.Node(
        package="moveit_servo",
        executable="servo_node",
        name="servo_node",
        output="screen",
        parameters=[
            servo_params,
            acceleration_filter_update_period,
            planning_group_name,
            # planning_scene_params,
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
        ],
        arguments=["--ros-args", "--log-level", LaunchConfiguration("log_level")],
    )

    return launch.LaunchDescription([servo_node])

