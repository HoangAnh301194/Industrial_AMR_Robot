#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import IncludeLaunchDescription
from launch.actions import TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PythonExpression
from launch.substitutions import PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    declare_headless = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Run Gazebo Sim in headless server-only mode (-s) if true",
    )
    declare_lite = DeclareLaunchArgument("lite", default_value="false", description="Primitive warehouse and lightweight robot visuals")
    lite = LaunchConfiguration("lite")
    declare_multi_robot = DeclareLaunchArgument(
        "multi_robot",
        default_value="false",
        description="Spawn second robot amr_2 in addition to amr_1 if true",
    )
    multi_robot = LaunchConfiguration("multi_robot")
    declare_four_robots = DeclareLaunchArgument(
        "four_robots",
        default_value="false",
        description="Spawn four robots amr_1..amr_4 at warehouse corners if true",
    )
    four_robots = LaunchConfiguration("four_robots")
    spawn_two_or_more = PythonExpression(
        ["'true' if ('", multi_robot, "'.lower() == 'true' or '", four_robots, "'.lower() == 'true') else 'false'"]
    )
    package_name = "factory_delivery_amr_gazebo"
    description_package_name = "factory_delivery_amr_description"

    package_share = get_package_share_directory(
        package_name
    )

    description_share = get_package_share_directory(
        description_package_name
    )

    ros_gz_sim_share = get_package_share_directory(
        "ros_gz_sim"
    )

    # ========================================================================
    # RESOURCE PATHS FOR GAZEBO SIM / FORTRESS
    # Ensures Gazebo resolves model:// and package:// meshes accurately
    # ========================================================================

    models_dir = os.path.join(package_share, "models")
    parent_share_dir = os.path.dirname(package_share)

    set_ign_resource_path = AppendEnvironmentVariable(
        name="IGN_GAZEBO_RESOURCE_PATH",
        value=f"{models_dir}:{parent_share_dir}",
    )
    set_gz_resource_path = AppendEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=f"{models_dir}:{parent_share_dir}",
    )
    set_sdf_path = AppendEnvironmentVariable(
        name="SDF_PATH",
        value=f"{models_dir}:{parent_share_dir}",
    )


    # ========================================================================
    # FILE PATHS
    # ========================================================================

    xacro_file = PathJoinSubstitution([
        description_share,
        "urdf",
        PythonExpression(["'factory_delivery_amr_lite.urdf.xacro' if '", lite, "'.lower() == 'true' else 'factory_delivery_amr.urdf.xacro'"]),
    ])

    world_file = PathJoinSubstitution([
        package_share,
        "worlds",
        PythonExpression(["'factory_world_lite.sdf' if '", lite, "'.lower() == 'true' else 'factory_world.sdf'"]),
    ])

    bridge_file = PathJoinSubstitution([
        package_share,
        "config",
        PythonExpression(["'bridge_4amr.yaml' if '", four_robots, "'.lower() == 'true' else 'bridge.yaml'"]),
    ])

    generated_urdf_1 = "/tmp/factory_delivery_amr_1.urdf"
    generated_urdf_2 = "/tmp/factory_delivery_amr_2.urdf"
    generated_urdf_3 = "/tmp/factory_delivery_amr_3.urdf"
    generated_urdf_4 = "/tmp/factory_delivery_amr_4.urdf"

    # ========================================================================
    # GENERATE URDF FILES FOR ROBOT 1 (/amr_1) AND ROBOT 2 (/amr_2)
    # ========================================================================

    generate_urdf_1 = ExecuteProcess(
        cmd=[
            "xacro",
            xacro_file,
            "topic_prefix:=/amr_1",
            "-o",
            generated_urdf_1,
        ],
        output="screen",
    )

    generate_urdf_2 = ExecuteProcess(
        condition=IfCondition(spawn_two_or_more),
        cmd=[
            "xacro",
            xacro_file,
            "topic_prefix:=/amr_2",
            "-o",
            generated_urdf_2,
        ],
        output="screen",
    )

    generate_urdf_3 = ExecuteProcess(
        condition=IfCondition(four_robots),
        cmd=[
            "xacro",
            xacro_file,
            "topic_prefix:=/amr_3",
            "-o",
            generated_urdf_3,
        ],
        output="screen",
    )

    generate_urdf_4 = ExecuteProcess(
        condition=IfCondition(four_robots),
        cmd=[
            "xacro",
            xacro_file,
            "topic_prefix:=/amr_4",
            "-o",
            generated_urdf_4,
        ],
        output="screen",
    )


    # ========================================================================
    # START GAZEBO FORTRESS SERVER AND GUI
    #
    # -r:
    #   Start the simulation immediately.
    #
    # -v 4:
    #   Print detailed Gazebo diagnostic output.
    # ========================================================================

    gz_args_flag = PythonExpression(
        ["'-s -r -v 4 ' if '", LaunchConfiguration("headless"), "'.lower() == 'true' else '-r -v 4 '"]
    )

    start_gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                ros_gz_sim_share,
                "launch",
                "gz_sim.launch.py",
            )
        ),
        launch_arguments={
            "gz_args": [gz_args_flag, world_file],
            "on_exit_shutdown": "true",
        }.items(),
    )


    # ========================================================================
    # ROS 2 TO GAZEBO BRIDGE
    #
    # Topics are configured in:
    # config/bridge.yaml
    #
    # Expected topics:
    # - /clock
    # - /cmd_vel
    # - /odom
    # - /lift_position
    # - /scissor_left_a_position
    # - /scissor_left_b_position
    # - /scissor_right_a_position
    # - /scissor_right_b_position
    # ========================================================================

    bridge = TimerAction(
        period=3.0,
        actions=[
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="ros_gz_bridge",
                output="screen",
                parameters=[
                    {
                        "config_file": bridge_file,
                        "use_sim_time": True,
                    }
                ],
            )
        ],
    )


    # ========================================================================
    # SPAWN ROBOTS INTO GAZEBO
    #   - Single robot default (multi_robot:=false): amr_1 at (0.0, 0.0, 0.01)
    #   - Dual robot (multi_robot:=true): amr_1 at (0.0, +0.80), amr_2 at (0.0, -0.80)
    # ========================================================================

    amr_1_spawn_x = PythonExpression(
        ["'-4.5' if '", four_robots, "'.lower() == 'true' else '0.0'"]
    )
    amr_1_spawn_y = PythonExpression(
        ["'-3.5' if '", four_robots, "'.lower() == 'true' else ('0.80' if '", multi_robot, "'.lower() == 'true' else '0.0')"]
    )
    amr_2_spawn_x = PythonExpression(
        ["'5.5' if '", four_robots, "'.lower() == 'true' else '0.0'"]
    )
    amr_2_spawn_y = PythonExpression(
        ["'-3.5' if '", four_robots, "'.lower() == 'true' else '-0.80'"]
    )
    amr_2_spawn_yaw = PythonExpression(
        ["'3.14159' if '", four_robots, "'.lower() == 'true' else '0.0'"]
    )

    spawn_robot_1 = TimerAction(
        period=6.5,
        actions=[
            Node(
                package="ros_gz_sim",
                executable="create",
                name="spawn_factory_delivery_amr_1",
                output="screen",
                arguments=[
                    "-world",
                    "factory_world",
                    "-file",
                    generated_urdf_1,
                    "-name",
                    "amr_1",
                    "-x",
                    amr_1_spawn_x,
                    "-y",
                    amr_1_spawn_y,
                    "-z",
                    "0.01",
                ],
            )
        ],
    )

    spawn_robot_2 = TimerAction(
        period=7.5,
        condition=IfCondition(spawn_two_or_more),
        actions=[
            Node(
                package="ros_gz_sim",
                executable="create",
                name="spawn_factory_delivery_amr_2",
                output="screen",
                arguments=[
                    "-world",
                    "factory_world",
                    "-file",
                    generated_urdf_2,
                    "-name",
                    "amr_2",
                    "-x",
                    amr_2_spawn_x,
                    "-y",
                    amr_2_spawn_y,
                    "-z",
                    "0.01",
                    "-Y",
                    amr_2_spawn_yaw,
                ],
            )
        ],
    )

    spawn_robot_3 = TimerAction(
        period=8.5,
        condition=IfCondition(four_robots),
        actions=[
            Node(
                package="ros_gz_sim",
                executable="create",
                name="spawn_factory_delivery_amr_3",
                output="screen",
                arguments=[
                    "-world", "factory_world",
                    "-file", generated_urdf_3,
                    "-name", "amr_3",
                    "-x", "5.5", "-y", "3.5", "-z", "0.01", "-Y", "3.14159",
                ],
            )
        ],
    )

    spawn_robot_4 = TimerAction(
        period=9.5,
        condition=IfCondition(four_robots),
        actions=[
            Node(
                package="ros_gz_sim",
                executable="create",
                name="spawn_factory_delivery_amr_4",
                output="screen",
                arguments=[
                    "-world", "factory_world",
                    "-file", generated_urdf_4,
                    "-name", "amr_4",
                    "-x", "-4.5", "-y", "4.0", "-z", "0.01", "-Y", "0.0",
                ],
            )
        ],
    )

    # ========================================================================
    # LIFT AND SCISSOR SYNCHRONIZATION CONTROLLERS
    # ========================================================================

    lift_controller_amr_1 = TimerAction(
        period=9.0,
        actions=[
            Node(
                package=package_name,
                executable="lift_gazebo_controller.py",
                name="lift_gazebo_controller_amr_1",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": False,
                        "topic_prefix": "/amr_1",
                    }
                ],
            )
        ],
    )

    lift_controller_amr_2 = TimerAction(
        period=9.2,
        condition=IfCondition(spawn_two_or_more),
        actions=[
            Node(
                package=package_name,
                executable="lift_gazebo_controller.py",
                name="lift_gazebo_controller_amr_2",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": False,
                        "topic_prefix": "/amr_2",
                    }
                ],
            )
        ],
    )

    lift_controller_amr_3 = TimerAction(
        period=9.4,
        condition=IfCondition(four_robots),
        actions=[
            Node(
                package=package_name,
                executable="lift_gazebo_controller.py",
                name="lift_gazebo_controller_amr_3",
                output="screen",
                parameters=[{"use_sim_time": False, "topic_prefix": "/amr_3"}],
            )
        ],
    )

    lift_controller_amr_4 = TimerAction(
        period=9.6,
        condition=IfCondition(four_robots),
        actions=[
            Node(
                package=package_name,
                executable="lift_gazebo_controller.py",
                name="lift_gazebo_controller_amr_4",
                output="screen",
                parameters=[{"use_sim_time": False, "topic_prefix": "/amr_4"}],
            )
        ],
    )

    # ========================================================================
    # ROBOT STATE PUBLISHERS (TF TREE: base_footprint -> base_link -> sensors)
    # ========================================================================

    robot_description_1 = ParameterValue(
        Command(["xacro ", xacro_file, " topic_prefix:=/amr_1"]),
        value_type=str,
    )
    robot_description_2 = ParameterValue(
        Command(["xacro ", xacro_file, " topic_prefix:=/amr_2"]),
        value_type=str,
    )
    robot_description_3 = ParameterValue(
        Command(["xacro ", xacro_file, " topic_prefix:=/amr_3"]),
        value_type=str,
    )
    robot_description_4 = ParameterValue(
        Command(["xacro ", xacro_file, " topic_prefix:=/amr_4"]),
        value_type=str,
    )

    rsp_node_1 = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher_amr_1",
        namespace="amr_1",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description_1,
                "frame_prefix": "amr_1/",
                "use_sim_time": True,
            }
        ],
        remappings=[
            ("/tf", "/tf"),
            ("/tf_static", "/tf_static"),
        ],
    )

    rsp_node_2 = Node(
        condition=IfCondition(spawn_two_or_more),
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher_amr_2",
        namespace="amr_2",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description_2,
                "frame_prefix": "amr_2/",
                "use_sim_time": True,
            }
        ],
        remappings=[
            ("/tf", "/tf"),
            ("/tf_static", "/tf_static"),
        ],
    )

    rsp_node_3 = Node(
        condition=IfCondition(four_robots),
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher_amr_3",
        namespace="amr_3",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description_3,
                "frame_prefix": "amr_3/",
                "use_sim_time": True,
            }
        ],
        remappings=[("/tf", "/tf"), ("/tf_static", "/tf_static")],
    )

    rsp_node_4 = Node(
        condition=IfCondition(four_robots),
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher_amr_4",
        namespace="amr_4",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description_4,
                "frame_prefix": "amr_4/",
                "use_sim_time": True,
            }
        ],
        remappings=[("/tf", "/tf"), ("/tf_static", "/tf_static")],
    )

    # ========================================================================
    # COMPLETE LAUNCH DESCRIPTION
    # ========================================================================

    return LaunchDescription(
        [
            declare_headless,
            declare_lite,
            declare_multi_robot,
            declare_four_robots,
            set_ign_resource_path,
            set_gz_resource_path,
            set_sdf_path,
            generate_urdf_1,
            generate_urdf_2,
            generate_urdf_3,
            generate_urdf_4,
            start_gazebo,
            bridge,
            rsp_node_1,
            rsp_node_2,
            rsp_node_3,
            rsp_node_4,
            spawn_robot_1,
            spawn_robot_2,
            spawn_robot_3,
            spawn_robot_4,
            lift_controller_amr_1,
            lift_controller_amr_2,
            lift_controller_amr_3,
            lift_controller_amr_4,
        ]
    )