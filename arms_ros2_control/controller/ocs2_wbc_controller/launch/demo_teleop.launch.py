import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from robot_common_launch import (
    create_controller_spawners,
    detect_controllers,
    get_ros2_control_robot_description,
)


def launch_setup(context, *args, **kwargs):
    robot_name     = context.launch_configurations['robot']
    robot_type     = context.launch_configurations.get('type', '')
    hardware       = context.launch_configurations.get('hardware', 'mock_components')
    world          = context.launch_configurations.get('world', 'dart')
    use_rviz       = context.launch_configurations.get('use_rviz', 'true').lower() == 'true'
    enable_gripper = context.launch_configurations.get('enable_gripper', 'true').lower() == 'true'

    use_sim_time = hardware in ['gz', 'isaac']

    controller_manager_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('robot_common_launch'), 'launch'),
            '/controller_manager.launch.py',
        ]),
        launch_arguments=[
            ('robot',        robot_name),
            ('type',         robot_type),
            ('use_sim_time', str(use_sim_time)),
            ('world',        world),
            ('hardware',     hardware),
        ],
    )

    controller_param_file = os.path.join(
        get_package_share_directory('ocs2_wbc_controller'),
        'config',
        'ocs2_wbc_controller.yaml',
    )

    wbc_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['ocs2_wbc_controller', '--param-file', controller_param_file],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    hand_controller_spawners = []
    if enable_gripper:
        robot_description = get_ros2_control_robot_description(
            robot_name, robot_type, hardware)
        hand_controllers = detect_controllers(
            robot_name, robot_type, ['hand', 'gripper'],
            robot_description=robot_description)
        hand_controller_spawners = create_controller_spawners(
            hand_controllers, use_sim_time)

    rviz_node = None
    if use_rviz:
        rviz_config_path = os.path.join(
            get_package_share_directory('ocs2_wbc_controller'), 'config', 'demo.rviz')
        if not os.path.exists(rviz_config_path):
            rviz_config_path = os.path.join(
                get_package_share_directory('ocs2_arm_controller'), 'config', 'demo.rviz')
        rviz_node = Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='log',
            arguments=['-d', rviz_config_path],
            parameters=[{'use_sim_time': use_sim_time},
                        {'joint_controllers': ['ocs2_wbc_controller']}],
        )

    nodes = [controller_manager_launch, wbc_controller_spawner]
    nodes.extend(hand_controller_spawners)
    if rviz_node:
        nodes.append(rviz_node)
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot',    default_value='z1'),
        DeclareLaunchArgument('type',     default_value=''),
        DeclareLaunchArgument('hardware', default_value='mock_components'),
        DeclareLaunchArgument('world',    default_value='dart'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('enable_gripper', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
