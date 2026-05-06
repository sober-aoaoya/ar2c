#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # Launch arguments
    joy_dev = LaunchConfiguration('joy_dev')
    joy_dev_arg = DeclareLaunchArgument(
        'joy_dev',
        default_value='/dev/input/js0',
        description='Joystick device file'
    )

    joy_deadzone = LaunchConfiguration('joy_deadzone')
    joy_deadzone_arg = DeclareLaunchArgument(
        'joy_deadzone',
        default_value='0.05',
        description='joy_node deadzone'
    )

    joy_autorepeat_rate = LaunchConfiguration('joy_autorepeat_rate')
    joy_autorepeat_rate_arg = DeclareLaunchArgument(
        'joy_autorepeat_rate',
        default_value='100.0',
        description='joy_node autorepeat rate'
    )
    
    # Config file name argument (without .yaml extension)
    config = LaunchConfiguration('config')
    config_arg = DeclareLaunchArgument(
        'config',
        default_value='default',
        description='Name of joystick configuration file (without .yaml extension)'
    )
    
    # Build full config file path with automatic .yaml extension
    config_file = PathJoinSubstitution([
        FindPackageShare('arms_teleop'),
        'config',
        [config, TextSubstitution(text='.yaml')]
    ])

    mirror_movement = LaunchConfiguration('mirror_movement')
    mirror_movement_arg = DeclareLaunchArgument(
        'mirror_movement',
        default_value='true',
        description='Whether to mirror arm joystick X/Y direction'
    )
    
    # Joy node to read joystick input
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        parameters=[{
            'dev': joy_dev,
            'deadzone': joy_deadzone,
            'autorepeat_rate': joy_autorepeat_rate
        }]
    )
    
    # Joystick teleop node with config file
    joystick_teleop_node = Node(
        package='arms_teleop',
        executable='joystick_teleop',
        name='joystick_teleop',
        output='screen',
        parameters=[
            config_file,
            {'mirror_movement': mirror_movement},
        ]
    )
    
    return LaunchDescription([
        joy_dev_arg,
        joy_deadzone_arg,
        joy_autorepeat_rate_arg,
        config_arg,
        mirror_movement_arg,
        joy_node,
        joystick_teleop_node
    ]) 
