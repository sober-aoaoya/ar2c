import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from robot_common_launch import (
    detect_controllers,
    create_controller_spawners,
    get_ros2_control_robot_description,
    parse_launch_mode,
    create_launch_mode_arguments,
)


def launch_setup(context, *args, **kwargs):
    robot_name = context.launch_configurations['robot']
    robot_type = context.launch_configurations.get('type', '')
    hardware = context.launch_configurations.get('hardware', 'mock_components')
    world = context.launch_configurations.get('world', 'dart')

    use_sim_time = hardware in ['gz', 'isaac']
    _, rviz_only, use_rviz = parse_launch_mode(context)

    controller_manager_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('robot_common_launch'), 'launch'),
            '/controller_manager.launch.py',
        ]),
        launch_arguments=[
            ('robot', robot_name),
            ('type', robot_type),
            ('use_sim_time', str(use_sim_time)),
            ('world', world),
            ('hardware', hardware),
        ],
    )

    controller_param_file = os.path.join(
        get_package_share_directory("ee_6d_track_controller"),
        "config",
        "ee_6d_track_controller.yaml",
    )

    ee_track_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['ee_6d_track_controller', '--param-file', controller_param_file],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    enable_gripper = context.launch_configurations.get('enable_gripper', 'true').lower() == 'true'
    hand_controller_spawners = []
    if enable_gripper:
        robot_description = get_ros2_control_robot_description(robot_name, robot_type, hardware)
        hand_controllers = detect_controllers(
            robot_name, robot_type, ['hand', 'gripper'], robot_description=robot_description)
        hand_controller_spawners = create_controller_spawners(hand_controllers, use_sim_time)

    rviz_node = None
    if use_rviz:
        rviz_config_path = os.path.join(
            get_package_share_directory("ee_6d_track_controller"), "config", "demo.rviz")
        if not os.path.exists(rviz_config_path):
            rviz_config_path = os.path.join(
                get_package_share_directory("ocs2_arm_controller"), "config", "demo.rviz")
        rviz_parameters = [
            {'use_sim_time': use_sim_time},
            {'joint_controllers': ['ee_6d_track_controller']},
        ]
        if enable_gripper and hand_controllers:
            rviz_parameters.append({'hand_controllers': [c['name'] for c in hand_controllers]})
        rviz_node = Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="log",
            arguments=["-d", rviz_config_path],
            parameters=rviz_parameters,
        )

    nodes = []
    if rviz_only:
        if rviz_node:
            nodes.append(rviz_node)
    else:
        if rviz_node:
            nodes.append(rviz_node)
        nodes.append(controller_manager_launch)
        nodes.append(ee_track_controller_spawner)
        nodes.extend(hand_controller_spawners)

    return nodes


def generate_launch_description():
    robot_name_arg = DeclareLaunchArgument(
        "robot",
        default_value="z1",
        description="Robot name"
    )

    robot_type_arg = DeclareLaunchArgument(
        "type",
        default_value="",
        description="Robot type"
    )

    hardware_arg = DeclareLaunchArgument(
        "hardware",
        default_value="mock_components",
        description="Hardware type: gz, isaac, mock_components"
    )

    world_arg = DeclareLaunchArgument(
        'world', default_value='dart', description='Gz sim world (only used when hardware=gz)'
    )

    enable_gripper_arg = DeclareLaunchArgument(
        'enable_gripper',
        default_value='true',
        description='Enable hand/gripper controllers'
    )

    launch_mode_args = create_launch_mode_arguments()

    return LaunchDescription([
        robot_name_arg,
        robot_type_arg,
        hardware_arg,
        world_arg,
        enable_gripper_arg,
        *launch_mode_args,
        OpaqueFunction(function=launch_setup),
    ])
