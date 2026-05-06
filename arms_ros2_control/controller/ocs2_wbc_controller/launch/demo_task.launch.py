import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    package_share = get_package_share_directory("ocs2_wbc_controller")
    launch_dir = os.path.join(package_share, "launch")
    config_dir = os.path.join(package_share, "config")

    robot_name = context.launch_configurations["robot"]
    robot_type = context.launch_configurations.get("type", "")
    hardware = context.launch_configurations.get("hardware", "mock_components")
    world = context.launch_configurations.get("world", "dart")
    enable_gripper = context.launch_configurations.get("enable_gripper", "true")

    use_sim_time = hardware in ["gz", "isaac"]

    base_demo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "demo.launch.py")),
        launch_arguments=[
            ("robot", robot_name),
            ("type", robot_type),
            ("hardware", hardware),
            ("world", world),
            ("enable_gripper", enable_gripper),
        ],
    )

    demo_config = LaunchConfiguration("demo_config").perform(context)

    demo_node = Node(
        package="ocs2_wbc_controller",
        executable="wbc_task_demo.py",
        name="wbc_task_demo",
        output="screen",
        parameters=[
            os.path.join(config_dir, "wbc_task_demo.yaml")
            if not demo_config
            else demo_config,
            {"use_sim_time": use_sim_time},
        ],
    )

    return [base_demo_launch, demo_node]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot", default_value="z1"),
            DeclareLaunchArgument("type", default_value=""),
            DeclareLaunchArgument("hardware", default_value="mock_components"),
            DeclareLaunchArgument("world", default_value="dart"),
            DeclareLaunchArgument("enable_gripper", default_value="true"),
            DeclareLaunchArgument(
                "demo_config",
                default_value="",
                description="Optional absolute path to a demo parameter yaml file.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
