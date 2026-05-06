import os
from typing import Dict

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEMO_OVERRIDE_MAP = {
    "base_frame": "base_frame",
    "ee_frame": "ee_frame",
    "control_input_topic": "control_input_topic",
    "fsm_topic": "fsm_topic",
    "start_topic": "start_topic",
    "export_topic": "export_topic",
    "timer_hz": "timer_hz",
    "target_id": "target_id",
    "robot_name": "robot_name",
    "linear_scale": "linear_scale",
    "angular_scale": "angular_scale",
    "use_local_frame": "use_local_frame",
    "kp_pos": "kp_pos",
    "kp_ang": "kp_ang",
    "max_lin_vel": "max_lin_vel",
    "max_ang_vel": "max_ang_vel",
    "max_input_linear": "max_input_linear",
    "max_input_angular": "max_input_angular",
    "pre_move_duration": "pre_move_duration",
    "cycle_period": "cycle_period",
    "test_cycle_multiple": "test_cycle_multiple",
    "point_a.x": "a_x",
    "point_a.y": "a_y",
    "point_a.z": "a_z",
    "point_a.roll": "a_roll",
    "point_a.pitch": "a_pitch",
    "point_a.yaw": "a_yaw",
    "point_b.x": "b_x",
    "point_b.y": "b_y",
    "point_b.z": "b_z",
    "point_b.roll": "b_roll",
    "point_b.pitch": "b_pitch",
    "point_b.yaw": "b_yaw",
    "auto_export_csv": "auto_export_csv",
    "metrics_hz": "metrics_hz",
    "test_environment": "test_environment",
    "csv_path": "csv_path",
    "result_csv_path": "result_csv_path",
    "arrival_csv_path": "arrival_csv_path",
    "result_output_dir": "result_output_dir",
}


def _non_empty_overrides(context, key_to_launch_name):
    out = {}
    for param_key, launch_name in key_to_launch_name.items():
        raw = context.launch_configurations.get(launch_name, "")
        if raw is not None and str(raw).strip() != "":
            out[param_key] = LaunchConfiguration(launch_name)
    return out


def _load_demo_line_yaml_params(param_file: str) -> Dict[str, object]:
    if not os.path.isfile(param_file):
        return {}
    with open(param_file, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    node_data = data.get("demo_line", {})
    ros_params = node_data.get("ros__parameters", {})
    return ros_params if isinstance(ros_params, dict) else {}


def _parse_override_value(raw: str):
    try:
        parsed = yaml.safe_load(raw)
    except yaml.YAMLError:
        return raw
    return raw if parsed is None else parsed


def _collect_effective_demo_params(context, param_file: str, key_to_launch_name):
    effective = dict(_load_demo_line_yaml_params(param_file))
    overridden = set()
    for param_key, launch_name in key_to_launch_name.items():
        raw = context.launch_configurations.get(launch_name, "")
        if raw is not None and str(raw).strip() != "":
            effective[param_key] = _parse_override_value(str(raw))
            overridden.add(param_key)
    return effective, overridden


def _print_effective_demo_params(param_file: str, effective_params, overridden):
    print("[demo_line.launch] Effective demo_line parameters:")
    print(f"[demo_line.launch]   param_file={param_file}")
    for key in DEMO_OVERRIDE_MAP.keys():
        if key in effective_params:
            src = "override" if key in overridden else "yaml"
            print(f"[demo_line.launch]   {key}: {effective_params[key]!r} ({src})")
        else:
            print(f"[demo_line.launch]   {key}: <MISSING>")


def launch_setup(context, *args, **kwargs):
    demo_line_param_file = context.launch_configurations.get("demo_line_param_file", "").strip()
    if not demo_line_param_file:
        demo_line_param_file = os.path.join(
            get_package_share_directory("ee_6d_track_controller"),
            "config",
            "demo_line.yaml",
        )

    base_launch_overrides = _non_empty_overrides(
        context,
        {
            "robot": "robot",
            "type": "type",
            "hardware": "hardware",
            "world": "world",
            "enable_gripper": "enable_gripper",
        },
    )

    base_demo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ee_6d_track_controller"),
                "launch",
                "demo.launch.py",
            )
        ),
        launch_arguments=base_launch_overrides.items(),
    )

    demo_overrides = _non_empty_overrides(
        context,
        DEMO_OVERRIDE_MAP,
    )
    effective_params, overridden = _collect_effective_demo_params(
        context, demo_line_param_file, DEMO_OVERRIDE_MAP
    )
    _print_effective_demo_params(demo_line_param_file, effective_params, overridden)

    demo_line_node = Node(
        package="ee_6d_track_controller",
        executable="demo_line.py",
        name="demo_line",
        output="screen",
        parameters=[
            demo_line_param_file,
            demo_overrides,
        ],
    )

    return [base_demo_launch, demo_line_node]


def generate_launch_description():
    args = [
        DeclareLaunchArgument("robot", default_value=""),
        DeclareLaunchArgument("type", default_value=""),
        DeclareLaunchArgument("hardware", default_value=""),
        DeclareLaunchArgument("world", default_value=""),
        DeclareLaunchArgument("enable_gripper", default_value=""),
        DeclareLaunchArgument("demo_line_param_file", default_value=""),
        DeclareLaunchArgument("base_frame", default_value=""),
        DeclareLaunchArgument("ee_frame", default_value=""),
        DeclareLaunchArgument("control_input_topic", default_value=""),
        DeclareLaunchArgument("fsm_topic", default_value=""),
        DeclareLaunchArgument("start_topic", default_value=""),
        DeclareLaunchArgument("export_topic", default_value=""),
        DeclareLaunchArgument("timer_hz", default_value=""),
        DeclareLaunchArgument("target_id", default_value=""),
        DeclareLaunchArgument("robot_name", default_value=""),
        DeclareLaunchArgument("linear_scale", default_value=""),
        DeclareLaunchArgument("angular_scale", default_value=""),
        DeclareLaunchArgument("use_local_frame", default_value=""),
        DeclareLaunchArgument("kp_pos", default_value=""),
        DeclareLaunchArgument("kp_ang", default_value=""),
        DeclareLaunchArgument("max_lin_vel", default_value=""),
        DeclareLaunchArgument("max_ang_vel", default_value=""),
        DeclareLaunchArgument("max_input_linear", default_value=""),
        DeclareLaunchArgument("max_input_angular", default_value=""),
        DeclareLaunchArgument("pre_move_duration", default_value=""),
        DeclareLaunchArgument("cycle_period", default_value=""),
        DeclareLaunchArgument("test_cycle_multiple", default_value=""),
        DeclareLaunchArgument("a_x", default_value=""),
        DeclareLaunchArgument("a_y", default_value=""),
        DeclareLaunchArgument("a_z", default_value=""),
        DeclareLaunchArgument("a_roll", default_value=""),
        DeclareLaunchArgument("a_pitch", default_value=""),
        DeclareLaunchArgument("a_yaw", default_value=""),
        DeclareLaunchArgument("b_x", default_value=""),
        DeclareLaunchArgument("b_y", default_value=""),
        DeclareLaunchArgument("b_z", default_value=""),
        DeclareLaunchArgument("b_roll", default_value=""),
        DeclareLaunchArgument("b_pitch", default_value=""),
        DeclareLaunchArgument("b_yaw", default_value=""),
        DeclareLaunchArgument("auto_export_csv", default_value=""),
        DeclareLaunchArgument("metrics_hz", default_value=""),
        DeclareLaunchArgument("test_environment", default_value=""),
        DeclareLaunchArgument("csv_path", default_value=""),
        DeclareLaunchArgument("result_csv_path", default_value=""),
        DeclareLaunchArgument("arrival_csv_path", default_value=""),
        DeclareLaunchArgument("result_output_dir", default_value=""),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=launch_setup)])
