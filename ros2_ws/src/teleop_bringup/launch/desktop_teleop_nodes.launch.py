import os
import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch_param_builder import ParameterBuilder
from moveit_configs_utils import MoveItConfigsBuilder
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.actions import RegisterEventHandler, TimerAction, LogInfo

def generate_launch_description():
    moveit_config = (
        # NOTE: MoveItConfigsBuilder looks for files in the package robot_name + "_moveit_config"
        # So in this case the files are looked for in iiwa_description_moveit_config
        MoveItConfigsBuilder("iiwa_description")
        .robot_description(file_path="config/iiwa.urdf.xacro",
            mappings={
                "base_frame_file": "base_frame.yaml",
                "description_package": "iiwa_description",
                "namespace": "/"
            },
        )
        .robot_description_semantic(file_path="config/iiwa.srdf.xacro",
            mappings={
                "name": "iiwa",
                "description_package": "iiwa_description",
            },
        )
        .robot_description_kinematics(file_path="config/kinematics.yaml")  # "config/bio_ik_kinematics.yaml"
        .planning_scene_monitor(
            publish_robot_description=True, publish_robot_description_semantic=True
        )
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .joint_limits(file_path="config/hard_joint_limits.yaml")
        .planning_pipelines(
            pipelines=["ompl", "pilz_industrial_motion_planner", "stomp"]
        )
        .to_moveit_configs()
    )


    # RViz config
    rviz_config_file = os.path.join(
        get_package_share_directory("iiwa_description"),
        "rviz",
        "iiwa.rviz"
    )
    rviz_node = launch_ros.actions.Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
        ],
    )

    ros2_controllers_path = os.path.join(
        get_package_share_directory("iiwa_description_moveit_config"),
        "config",
        "ros2_controllers.yaml",
    )
    ros2_control_node = launch_ros.actions.Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[ros2_controllers_path],
        remappings=[
            ("/controller_manager/robot_description", "/robot_description"),
        ],
        output="screen",
    )

    # Standalone Servo node
    servo_params = {
        "moveit_servo": ParameterBuilder("iiwa_description_moveit_config")
        .yaml("config/iiwa_moveit2_servo_config.yaml")
        .to_dict()
    }
    acceleration_filter_update_period = {"update_period": 0.01}
    planning_group_name = {"planning_group_name": "iiwa_arm"}
    servo_node = launch_ros.actions.Node(
        package="moveit_servo",
        executable="servo_node",
        name="servo_node",
        parameters=[
            servo_params,
            acceleration_filter_update_period,
            planning_group_name,
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
        ],
        output="screen",
    )

    joint_state_broadcaster_spawner = launch_ros.actions.Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager',
                   ["/", 'controller_manager']],
    )

    # Delay joint_state_broadcaster until after servo_node waits
    #
    # This was the single most EVIL and WEIRD timing issue
    # that caused me days of delayed work.
    # I had to dig deep into the MoveIt2 source code
    # to finally uncover this problem. It is not documented anywhere.
    #
    # The amount of panic, wasted hours, and sleepless nights this caused
    # cannot be overstated.
    #
    # IMPORTANT: servo_node MUST reach "Waiting to receive robot state update..."
    # before joint_state_broadcaster is spawned
    delayed_joint_state_broadcaster = RegisterEventHandler(
        OnProcessStart(
            target_action=servo_node,
            on_start=[
                TimerAction(
                    period=10.0,
                    actions=[joint_state_broadcaster_spawner],
                )
            ],
        )
    )

    iiwa_arm_controller_spawner = launch_ros.actions.Node(
        package='controller_manager',
        executable='spawner',
        arguments=['iiwa_arm_controller', '--controller-manager', ['/', 'controller_manager']],
    )

    robot_state_publisher_node = launch_ros.actions.Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[moveit_config.robot_description],
    )

    tf_sensor_publisher_node = launch_ros.actions.Node(
        package="desktop_teleop_nodes",
        executable="tf_sensor_publisher_node",
        name="tf_sensor_publisher_node",
        output="screen",
        parameters=[{
            "world_frame": "world"   # set to robot's world
        }],
    )

    tf_sensors_after_rsb = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=robot_state_publisher_node,
            on_start=[tf_sensor_publisher_node],
        )
    )

    teleop_control_node = launch_ros.actions.Node(
        package="desktop_teleop_nodes",
        executable="teleop_control_node",
        name="teleop_control_node",
        output="screen",
        parameters=[{
            "world_frame": "world"
        }],
    )

    # Start teleop_control_node after joint_state_broadcaster_spawner exits.
    # Important since this calls the set switch command mode service!
    teleopctrl_after_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[teleop_control_node],
        )
    )

    # Log after teleop_control_node starts
    log_after_teleop_start = RegisterEventHandler(
        OnProcessStart(
            target_action=teleop_control_node,
            on_start=[
                LogInfo(msg="############################# All teleoperation systems ready! ############################# ")
            ],
        )
    )

    gui_data_node = launch_ros.actions.Node(
        package="desktop_teleop_nodes",
        executable="gui_data_node",
        name="gui_data_node",
        output="screen",
    )

    return launch.LaunchDescription([
        rviz_node,
        ros2_control_node,
        delayed_joint_state_broadcaster,
        iiwa_arm_controller_spawner,
        servo_node,
        robot_state_publisher_node,
        tf_sensors_after_rsb,
        teleopctrl_after_jsb,
        log_after_teleop_start,
        gui_data_node
    ])

