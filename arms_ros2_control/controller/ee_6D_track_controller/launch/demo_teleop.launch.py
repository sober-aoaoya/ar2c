import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from robot_common_launch import (
    create_controller_spawners,
    detect_controllers,
    get_info_file_name,
    get_robot_package_path,
    get_ros2_control_robot_description,
    parse_task_info,
    prepare_arms_target_manager_parameters,
)


def launch_setup(context, *args, **kwargs):
    robot_name = context.launch_configurations['robot']
    robot_type = context.launch_configurations.get('type', '')
    hardware = context.launch_configurations.get('hardware', 'mock_components')
    world = context.launch_configurations.get('world', 'dart')
    use_rviz = context.launch_configurations.get('use_rviz', 'true').lower() == 'true'
    enable_gripper = context.launch_configurations.get('enable_gripper', 'true').lower() == 'true'
    enable_arms_target_manager = context.launch_configurations.get('enable_arms_target_manager', 'true').lower() == 'true'
    enable_vr = context.launch_configurations.get('enable_vr', 'false').lower() == 'true'
    joy_config = context.launch_configurations.get('joy_config', 'default')
    joy_dev = context.launch_configurations.get('joy_dev', '/dev/input/js0')
    joy_deadzone = context.launch_configurations.get('joy_deadzone', '0.05')
    joy_autorepeat_rate = context.launch_configurations.get('joy_autorepeat_rate', '100.0')
    marker_fixed_frame = context.launch_configurations.get('marker_fixed_frame', '')

    use_sim_time = hardware in ['gz', 'isaac']

    controller_manager_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('robot_common_launch'), 'launch'),
            '/controller_manager.launch.py',
        ]),
        launch_arguments={
            'robot': robot_name,
            'type': robot_type,
            'use_sim_time': str(use_sim_time),
            'world': world,
            'hardware': hardware,
        }.items(),
    )

    robot_pkg_path = get_robot_package_path(robot_name)
    controller_param_file = None
    if robot_pkg_path:
        robot_controller_param_file = os.path.join(
            robot_pkg_path,
            'config',
            'ros2_control',
            'ros2_controllers.yaml'
        )
        if os.path.exists(robot_controller_param_file):
            controller_param_file = robot_controller_param_file
    if controller_param_file is None:
        controller_param_file = os.path.join(
            get_package_share_directory('ee_6d_track_controller'),
            'config',
            'ee_6d_track_controller.yaml'
        )

    ensure_controller_script = (
        "set -e; "
        "controllers=\"$(ros2 control list_controllers 2>/dev/null || true)\"; "
        "if echo \"$controllers\" | grep -q '^ee_6d_track_controller\\b'; then "
        "  if echo \"$controllers\" | grep -q '^ee_6d_track_controller\\b.*\\bactive\\b'; then "
        "    echo '[INFO] ee_6d_track_controller already active, skip spawning.'; "
        "  else "
        "    echo '[INFO] ee_6d_track_controller exists but not active, try activate.'; "
        "    ros2 control set_controller_state ee_6d_track_controller active || true; "
        "  fi; "
        "else "
        f"  ros2 run controller_manager spawner ee_6d_track_controller --controller-type ee_6d_track_controller/Ee6DTrackController --param-file {controller_param_file}; "
        "fi"
    )

    ee_controller_ensure = TimerAction(
        period=1.5,
        actions=[
            ExecuteProcess(
                cmd=['bash', '-lc', ensure_controller_script],
                output='screen',
            )
        ]
    )

    info_file_name = get_info_file_name(robot_name, robot_type)
    task_file_path = None
    if robot_pkg_path:
        task_file_path = os.path.join(
            robot_pkg_path,
            'config',
            'ocs2',
            f'{info_file_name}.info'
        )

    hand_controllers = []
    hand_controller_spawners = []
    if enable_gripper:
        robot_description = get_ros2_control_robot_description(robot_name, robot_type, hardware)
        hand_controllers = detect_controllers(
            robot_name,
            robot_type,
            ['hand', 'gripper'],
            robot_description=robot_description
        )
        hand_controller_spawners = create_controller_spawners(hand_controllers, use_sim_time)

    hand_controller_names = [c['name'] for c in hand_controllers] if hand_controllers else []

    arms_target_manager_node = None
    if enable_arms_target_manager and task_file_path and os.path.exists(task_file_path):
        if marker_fixed_frame != '':
            marker_frame_override = marker_fixed_frame
        else:
            _, control_base_frame = parse_task_info(task_file_path)
            marker_frame_override = control_base_frame
        arms_target_manager_parameters = prepare_arms_target_manager_parameters(
            task_file_path=task_file_path,
            config_file_path=None,
            marker_fixed_frame=marker_frame_override,
            hand_controllers=hand_controller_names if hand_controller_names else None,
        )
        arms_target_manager_parameters.append({'enable_vr': enable_vr})
        arms_target_manager_parameters.append({'enable_current_target_joint_sync': False})
        arms_target_manager_parameters.append({'use_sim_time': use_sim_time})
        arms_target_manager_node = Node(
            package='arms_target_manager',
            executable='arms_target_manager_node',
            name='arms_target_manager',
            output='screen',
            parameters=arms_target_manager_parameters,
        )

    teleop_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('arms_teleop'), 'launch'),
            '/joystick_teleop.launch.py',
        ]),
        launch_arguments=[
            ('joy_dev', joy_dev),
            ('joy_deadzone', joy_deadzone),
            ('joy_autorepeat_rate', joy_autorepeat_rate),
            ('config', joy_config),
            ('mirror_movement', 'false' if hardware == 'mujoco' else 'true'),
        ],
    )

    rviz_node = None
    if use_rviz:
        rviz_config = os.path.join(
            get_package_share_directory('ee_6d_track_controller'),
            'config',
            'demo.rviz'
        )
        if not os.path.exists(rviz_config):
            rviz_config = os.path.join(
                get_package_share_directory('ocs2_arm_controller'),
                'config',
                'demo.rviz'
            )
        if os.path.exists(rviz_config):
            rviz_parameters = [{'use_sim_time': use_sim_time}]
            if hand_controller_names:
                rviz_parameters.append({'hand_controllers': hand_controller_names})
            rviz_node = Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='log',
                arguments=['-d', rviz_config],
                parameters=rviz_parameters,
            )

    nodes = [
        controller_manager_launch,
        ee_controller_ensure,
        teleop_launch,
    ]
    if arms_target_manager_node:
        nodes.append(arms_target_manager_node)
    nodes.extend(hand_controller_spawners)
    if rviz_node:
        nodes.append(rviz_node)

    return nodes


def generate_launch_description():
    robot_name_arg = DeclareLaunchArgument(
        'robot',
        default_value='z1',
        description='Robot name'
    )

    robot_type_arg = DeclareLaunchArgument(
        'type',
        default_value='',
        description='Robot type'
    )

    hardware_arg = DeclareLaunchArgument(
        'hardware',
        default_value='mock_components',
        description="Hardware type: 'gz', 'isaac', 'mock_components', or real hardware plugin"
    )

    world_arg = DeclareLaunchArgument(
        'world',
        default_value='dart',
        description='Gz sim world (used when hardware=gz)'
    )

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Whether to launch rviz'
    )

    enable_arms_target_manager_arg = DeclareLaunchArgument(
        'enable_arms_target_manager',
        default_value='true',
        description='Whether to launch arms_target_manager'
    )

    enable_gripper_arg = DeclareLaunchArgument(
        'enable_gripper',
        default_value='true',
        description='Whether to auto-detect and spawn hand/gripper controllers'
    )

    enable_vr_arg = DeclareLaunchArgument(
        'enable_vr',
        default_value='false',
        description='Whether to enable VR input handler in arms_target_manager'
    )

    joy_config_arg = DeclareLaunchArgument(
        'joy_config',
        default_value='default',
        description='Joystick mapping config name in arms_teleop/config (without .yaml)'
    )

    joy_dev_arg = DeclareLaunchArgument(
        'joy_dev',
        default_value='/dev/input/js0',
        description='Joystick device path'
    )

    joy_deadzone_arg = DeclareLaunchArgument(
        'joy_deadzone',
        default_value='0.05',
        description='joy_node deadzone'
    )

    joy_autorepeat_rate_arg = DeclareLaunchArgument(
        'joy_autorepeat_rate',
        default_value='100.0',
        description='joy_node autorepeat rate'
    )

    marker_fixed_frame_arg = DeclareLaunchArgument(
        'marker_fixed_frame',
        default_value='world',
        description='Override marker fixed frame; empty string means use target_manager config/task default'
    )

    return LaunchDescription([
        robot_name_arg,
        robot_type_arg,
        hardware_arg,
        world_arg,
        use_rviz_arg,
        enable_arms_target_manager_arg,
        enable_gripper_arg,
        enable_vr_arg,
        joy_config_arg,
        joy_dev_arg,
        joy_deadzone_arg,
        joy_autorepeat_rate_arg,
        marker_fixed_frame_arg,
        OpaqueFunction(function=launch_setup),
    ])
