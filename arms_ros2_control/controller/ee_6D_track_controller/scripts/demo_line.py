#!/usr/bin/env python3
import csv
import math
import os
from dataclasses import dataclass
from datetime import datetime
from typing import Dict, List, Optional, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from std_msgs.msg import Bool, Empty, Int32
from tf2_ros import Buffer, TransformException, TransformListener

from arms_ros2_control_msgs.msg import Inputs

EXPECTED_PARAM_FILE = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "config", "demo_line.yaml")
)

REQUIRED_PARAM_NAMES = (
    "base_frame",
    "ee_frame",
    "control_input_topic",
    "fsm_topic",
    "start_topic",
    "export_topic",
    "timer_hz",
    "target_id",
    "robot_name",
    "linear_scale",
    "angular_scale",
    "use_local_frame",
    "kp_pos",
    "kp_ang",
    "max_lin_vel",
    "max_ang_vel",
    "max_input_linear",
    "max_input_angular",
    "pre_move_duration",
    "cycle_period",
    "test_cycle_multiple",
    "point_a.x",
    "point_a.y",
    "point_a.z",
    "point_a.roll",
    "point_a.pitch",
    "point_a.yaw",
    "point_b.x",
    "point_b.y",
    "point_b.z",
    "point_b.roll",
    "point_b.pitch",
    "point_b.yaw",
    "auto_export_csv",
    "csv_path",
    "result_csv_path",
    "arrival_csv_path",
    "result_output_dir",
    "metrics_hz",
    "test_environment",
)


def clamp_norm(vec: np.ndarray, max_norm: float) -> np.ndarray:
    n = float(np.linalg.norm(vec))
    if n < 1e-12 or n <= max_norm:
        return vec
    return vec * (max_norm / n)


def normalize_quat_wxyz(q: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(q))
    if n < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
    return q / n


def quat_mul_wxyz(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array([
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ], dtype=float)


def quat_inv_wxyz(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    return np.array([w, -x, -y, -z], dtype=float)


def quat_to_rotmat_wxyz(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array([
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
    ], dtype=float)


def rpy_to_quat_wxyz(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return normalize_quat_wxyz(np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ], dtype=float))


def slerp_wxyz(q0: np.ndarray, q1: np.ndarray, u: float) -> np.ndarray:
    q0n = normalize_quat_wxyz(q0)
    q1n = normalize_quat_wxyz(q1)
    dot = float(np.dot(q0n, q1n))
    if dot < 0.0:
        q1n = -q1n
        dot = -dot
    dot = min(max(dot, -1.0), 1.0)
    if dot > 0.9995:
        return normalize_quat_wxyz((1.0 - u) * q0n + u * q1n)
    theta_0 = math.acos(dot)
    sin_theta_0 = math.sin(theta_0)
    theta = theta_0 * u
    sin_theta = math.sin(theta)
    s0 = math.cos(theta) - dot * sin_theta / sin_theta_0
    s1 = sin_theta / sin_theta_0
    return normalize_quat_wxyz(s0 * q0n + s1 * q1n)


def quat_error_rotvec(desired_wxyz: np.ndarray, current_wxyz: np.ndarray) -> np.ndarray:
    q_err = quat_mul_wxyz(desired_wxyz, quat_inv_wxyz(current_wxyz))
    q_err = normalize_quat_wxyz(q_err)
    if q_err[0] < 0.0:
        q_err = -q_err
    w = min(max(float(q_err[0]), -1.0), 1.0)
    angle = 2.0 * math.acos(w)
    s = math.sqrt(max(1e-12, 1.0 - w * w))
    axis = q_err[1:] / s
    if angle > math.pi:
        angle -= 2.0 * math.pi
    return axis * angle


def smoothstep01(u: float) -> float:
    u = min(max(u, 0.0), 1.0)
    return 3.0 * u * u - 2.0 * u * u * u


def smoothstep01_derivative(u: float) -> float:
    u = min(max(u, 0.0), 1.0)
    return 6.0 * u * (1.0 - u)


def normalize_test_environment(raw: str) -> str:
    key = raw.strip().lower()
    if key in ("mock", "mock_component", "mock_components"):
        return "mock_component"
    if key in ("mujoco", "mj"):
        return "mujoco"
    if key in ("real", "hardware", "system", "real_hardware"):
        return "real"
    return key if key else "unknown"


def sanitize_tag(raw: str) -> str:
    text = raw.strip()
    if not text:
        return "unknown"
    return "".join(c if c.isalnum() or c in ("-", "_") else "_" for c in text)


@dataclass
class Pose:
    p: np.ndarray
    q_wxyz: np.ndarray


class DemoLineNode(Node):
    def __init__(self) -> None:
        super().__init__("demo_line")

        for param_name in REQUIRED_PARAM_NAMES:
            self.declare_parameter(param_name)
        self._assert_required_parameters_from_file()

        self.base_frame = str(self.get_parameter("base_frame").value)
        self.ee_frame = str(self.get_parameter("ee_frame").value)
        self.use_local_frame = bool(self.get_parameter("use_local_frame").value)
        self.target_id = int(self.get_parameter("target_id").value)
        self.robot_name = sanitize_tag(str(self.get_parameter("robot_name").value))
        self.linear_scale = float(self.get_parameter("linear_scale").value)
        self.angular_scale = float(self.get_parameter("angular_scale").value)
        self.kp_pos = float(self.get_parameter("kp_pos").value)
        self.kp_ang = float(self.get_parameter("kp_ang").value)
        self.max_lin_vel = float(self.get_parameter("max_lin_vel").value)
        self.max_ang_vel = float(self.get_parameter("max_ang_vel").value)
        self.max_input_linear = float(self.get_parameter("max_input_linear").value)
        self.max_input_angular = float(self.get_parameter("max_input_angular").value)
        self.pre_move_duration = max(0.1, float(self.get_parameter("pre_move_duration").value))
        self.cycle_period = max(0.2, float(self.get_parameter("cycle_period").value))
        self.test_cycle_multiple = max(1, int(self.get_parameter("test_cycle_multiple").value))
        self.step_hold_time = self.cycle_period * 0.5
        self.test_duration = self.cycle_period * float(self.test_cycle_multiple)
        self.auto_export_csv = bool(self.get_parameter("auto_export_csv").value)
        self.csv_path = str(self.get_parameter("csv_path").value)
        self.result_csv_path = str(self.get_parameter("result_csv_path").value).strip() or self.csv_path
        self.arrival_csv_path = str(self.get_parameter("arrival_csv_path").value).strip()
        if not self.arrival_csv_path:
            csv_root, csv_ext = os.path.splitext(self.result_csv_path)
            csv_ext = csv_ext if csv_ext else ".csv"
            self.arrival_csv_path = f"{csv_root}_arrival{csv_ext}"
        self.result_output_dir = str(self.get_parameter("result_output_dir").value).strip()
        self.metrics_hz = max(1.0, float(self.get_parameter("metrics_hz").value))
        self.metrics_dt = 1.0 / self.metrics_hz
        self.test_environment = normalize_test_environment(str(self.get_parameter("test_environment").value))

        a_pos = np.array([
            float(self.get_parameter("point_a.x").value),
            float(self.get_parameter("point_a.y").value),
            float(self.get_parameter("point_a.z").value),
        ], dtype=float)
        b_pos = np.array([
            float(self.get_parameter("point_b.x").value),
            float(self.get_parameter("point_b.y").value),
            float(self.get_parameter("point_b.z").value),
        ], dtype=float)
        self.a_rpy = np.array([
            float(self.get_parameter("point_a.roll").value),
            float(self.get_parameter("point_a.pitch").value),
            float(self.get_parameter("point_a.yaw").value),
        ], dtype=float)
        self.b_rpy = np.array([
            float(self.get_parameter("point_b.roll").value),
            float(self.get_parameter("point_b.pitch").value),
            float(self.get_parameter("point_b.yaw").value),
        ], dtype=float)
        self.pose_a = Pose(a_pos, rpy_to_quat_wxyz(*self.a_rpy.tolist()))
        self.pose_b = Pose(b_pos, rpy_to_quat_wxyz(*self.b_rpy.tolist()))

        self.inputs_pub = self.create_publisher(
            Inputs, str(self.get_parameter("control_input_topic").value), 10
        )
        self.fsm_sub = self.create_subscription(
            Int32, str(self.get_parameter("fsm_topic").value), self.on_fsm_command, 10
        )
        self.start_sub = self.create_subscription(
            Bool, str(self.get_parameter("start_topic").value), self.on_start, 10
        )
        self.export_sub = self.create_subscription(
            Empty, str(self.get_parameter("export_topic").value), self.on_export, 10
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        timer_hz = max(1.0, float(self.get_parameter("timer_hz").value))
        self.dt = 1.0 / timer_hz
        self.timer = self.create_timer(self.dt, self.on_timer)

        self.current_state = "HOLD"
        self.in_track6d = False
        self.prev_in_track6d = False

        self.phase = "IDLE"
        self.phase_start_t = self.get_clock().now()
        self.prepare_from = self.pose_a
        self.last_pose: Optional[Pose] = None

        self.start_requested = False
        self.stop_requested = False

        self.current_target_label = "A"
        self.current_target_pose = self.pose_a
        self.run_start_time_s: Optional[float] = None
        self.last_switch_time_s: Optional[float] = None
        self.step_index = 0

        self.current_result_csv_path = self.result_csv_path
        self.current_arrival_csv_path = self.arrival_csv_path
        self.records: List[Dict[str, float]] = []
        self.error_samples: List[Dict[str, float]] = []
        self.last_metrics_sample_time = -1e9

        self.get_logger().info(
            "demo_line (step response) ready. Enter TRACK6D then start:\n"
            "  ros2 topic pub --once /demo_line/start std_msgs/msg/Bool '{data: true}'"
        )

    def _assert_required_parameters_from_file(self) -> None:
        missing = []
        for param_name in REQUIRED_PARAM_NAMES:
            param = self.get_parameter(param_name)
            if param.type_ == Parameter.Type.NOT_SET:
                missing.append(param_name)
        if missing:
            missing_text = ", ".join(missing)
            raise RuntimeError(
                "Missing required ROS parameters: "
                f"{missing_text}. Please provide all parameters in {EXPECTED_PARAM_FILE}."
            )

    def on_start(self, msg: Bool) -> None:
        self.start_requested = bool(msg.data)
        self.stop_requested = not bool(msg.data)
        if self.start_requested:
            self.get_logger().info("Received start=true, will run A/B step-response test in TRACK6D.")
        else:
            self.get_logger().info("Received start=false, stop test and hold.")

    def on_export(self, _: Empty) -> None:
        self.export_csv()

    def on_fsm_command(self, msg: Int32) -> None:
        valid, new_state = self.validate_fsm_transition(self.current_state, int(msg.data))
        if valid:
            if new_state != self.current_state:
                self.get_logger().info(f"FSM transition: {self.current_state} -> {new_state} (cmd={msg.data})")
            self.current_state = new_state

    @staticmethod
    def validate_fsm_transition(current_state: str, command: int) -> Tuple[bool, str]:
        if command == 1 and current_state in ("HOLD", "WORK", "TRACK6D"):
            return True, "HOME"
        if command == 2 and current_state in ("HOME", "WORK", "TRACK6D"):
            return True, "HOLD"
        if command == 3 and current_state == "WORK":
            return True, "TRACK6D"
        if command == 4 and current_state in ("HOME", "HOLD", "TRACK6D"):
            return True, "WORK"
        return False, current_state

    def _lookup_current_pose(self) -> Optional[Pose]:
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, self.ee_frame, Time())
        except TransformException:
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        return Pose(
            p=np.array([t.x, t.y, t.z], dtype=float),
            q_wxyz=normalize_quat_wxyz(np.array([q.w, q.x, q.y, q.z], dtype=float)),
        )

    def _publish_zero_input(self) -> None:
        msg = Inputs()
        msg.x = 0.0
        msg.y = 0.0
        msg.z = 0.0
        msg.roll = 0.0
        msg.pitch = 0.0
        msg.yaw = 0.0
        msg.target = self.target_id
        msg.hand_command = -1
        self.inputs_pub.publish(msg)

    def _publish_velocity_command(self, v_world: np.ndarray, w_world: np.ndarray, current_q: np.ndarray) -> None:
        v_world = clamp_norm(v_world, self.max_lin_vel)
        w_world = clamp_norm(w_world, self.max_ang_vel)

        if self.use_local_frame:
            r = quat_to_rotmat_wxyz(current_q)
            v_cmd = r.T @ v_world
            w_cmd = r.T @ w_world
        else:
            v_cmd = v_world
            w_cmd = w_world

        lin_scale = max(1e-6, self.linear_scale)
        ang_scale = max(1e-6, self.angular_scale)

        u_lin = clamp_norm(v_cmd / lin_scale, self.max_input_linear)
        u_ang = clamp_norm(w_cmd / ang_scale, self.max_input_angular)

        msg = Inputs()
        msg.x = float(u_lin[0])
        msg.y = float(u_lin[1])
        msg.z = float(u_lin[2])
        msg.roll = float(u_ang[0])
        msg.pitch = float(u_ang[1])
        msg.yaw = float(u_ang[2])
        msg.target = self.target_id
        msg.hand_command = -1
        self.inputs_pub.publish(msg)

    def _compute_prepare_a(self, now_s: float) -> Pose:
        elapsed = now_s - self.phase_start_t.nanoseconds * 1e-9
        u = min(max(elapsed / self.pre_move_duration, 0.0), 1.0)
        s = smoothstep01(u)
        start = self.prepare_from
        end = self.pose_a
        p = (1.0 - s) * start.p + s * end.p
        q = slerp_wxyz(start.q_wxyz, end.q_wxyz, s)
        if u >= 1.0 and self.phase == "PREPARE_A":
            self.phase = "WAIT_START"
            self.current_target_label = "A"
            self.current_target_pose = self.pose_a
            self.get_logger().info("Reached A. Waiting /demo_line/start=true.")
        return Pose(p, q)

    def _toggle_target(self, now_s: float) -> None:
        prev_label = self.current_target_label
        self._record_switch_snapshot(prev_label)
        if self.current_target_label == "A":
            self.current_target_label = "B"
            self.current_target_pose = self.pose_b
        else:
            self.current_target_label = "A"
            self.current_target_pose = self.pose_a
        self.step_index += 1
        self.last_switch_time_s = now_s
        self.get_logger().info(f"Step switch: {prev_label} -> {self.current_target_label} (step_index={self.step_index})")

    def _record_switch_snapshot(self, point_label: str) -> None:
        if self.last_pose is None:
            return
        target = self.pose_a if point_label == "A" else self.pose_b
        pos_err = float(np.linalg.norm(target.p - self.last_pose.p))
        ori_err = float(np.linalg.norm(quat_error_rotvec(target.q_wxyz, self.last_pose.q_wxyz)))
        now_s = self.get_clock().now().nanoseconds * 1e-9
        self.records.append(
            {
                "time_sec": now_s,
                "event": "switch_end",
                "target_point": point_label,
                "pos_err_m": pos_err,
                "ori_err_rad": ori_err,
                "actual_x": float(self.last_pose.p[0]),
                "actual_y": float(self.last_pose.p[1]),
                "actual_z": float(self.last_pose.p[2]),
                "target_x": float(target.p[0]),
                "target_y": float(target.p[1]),
                "target_z": float(target.p[2]),
            }
        )

    def _cycle_tag(self) -> str:
        return f"{self.cycle_period:.3f}".replace(".", "p")

    def _resolve_output_dir(self) -> str:
        if self.result_output_dir:
            return os.path.expanduser(self.result_output_dir)
        result_dir = os.path.dirname(os.path.expanduser(self.result_csv_path))
        return result_dir if result_dir else os.getcwd()

    def _prepare_output_paths_for_test(self) -> None:
        out_dir = self._resolve_output_dir()
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        env_tag = sanitize_tag(self.test_environment)
        cycle_tag = self._cycle_tag()
        base = (
            f"demo_line_result_{self.robot_name}_T{cycle_tag}_N{self.test_cycle_multiple}"
            f"_{env_tag}_{stamp}"
        )
        self.current_result_csv_path = os.path.join(out_dir, f"{base}.csv")
        self.current_arrival_csv_path = os.path.join(out_dir, f"{base}_arrival.csv")

    def _append_error_sample(self, now_s: float, desired: Pose) -> None:
        # Only collect metrics during the formal step-response phase.
        if self.phase != "RUN_STEP":
            return
        if self.last_pose is None:
            return
        if (now_s - self.last_metrics_sample_time) < self.metrics_dt:
            return
        self.last_metrics_sample_time = now_s

        pos_err = float(np.linalg.norm(desired.p - self.last_pose.p))
        ori_err = float(np.linalg.norm(quat_error_rotvec(desired.q_wxyz, self.last_pose.q_wxyz)))
        self.error_samples.append(
            {
                "time_sec": now_s,
                "phase": self.phase,
                "desired_point": self.current_target_label,
                "step_index": self.step_index,
                "pos_err_m": pos_err,
                "ori_err_rad": ori_err,
                "target_x": float(desired.p[0]),
                "target_y": float(desired.p[1]),
                "target_z": float(desired.p[2]),
                "actual_x": float(self.last_pose.p[0]),
                "actual_y": float(self.last_pose.p[1]),
                "actual_z": float(self.last_pose.p[2]),
                "target_qw": float(desired.q_wxyz[0]),
                "target_qx": float(desired.q_wxyz[1]),
                "target_qy": float(desired.q_wxyz[2]),
                "target_qz": float(desired.q_wxyz[3]),
                "actual_qw": float(self.last_pose.q_wxyz[0]),
                "actual_qx": float(self.last_pose.q_wxyz[1]),
                "actual_qy": float(self.last_pose.q_wxyz[2]),
                "actual_qz": float(self.last_pose.q_wxyz[3]),
                "cycle_period": self.cycle_period,
                "test_cycle_multiple": self.test_cycle_multiple,
                "robot_name": self.robot_name,
                "test_environment": self.test_environment,
                "a_x": float(self.pose_a.p[0]),
                "a_y": float(self.pose_a.p[1]),
                "a_z": float(self.pose_a.p[2]),
                "a_roll": float(self.a_rpy[0]),
                "a_pitch": float(self.a_rpy[1]),
                "a_yaw": float(self.a_rpy[2]),
                "b_x": float(self.pose_b.p[0]),
                "b_y": float(self.pose_b.p[1]),
                "b_z": float(self.pose_b.p[2]),
                "b_roll": float(self.b_rpy[0]),
                "b_pitch": float(self.b_rpy[1]),
                "b_yaw": float(self.b_rpy[2]),
            }
        )

    def export_result_csv(self) -> None:
        if not self.error_samples:
            self.get_logger().warn("No error samples to export.")
            return
        out_path = os.path.expanduser(self.current_result_csv_path)
        out_dir = os.path.dirname(out_path)
        if out_dir:
            os.makedirs(out_dir, exist_ok=True)
        keys = [
            "time_sec", "phase", "desired_point", "step_index",
            "pos_err_m", "ori_err_rad",
            "target_x", "target_y", "target_z",
            "actual_x", "actual_y", "actual_z",
            "target_qw", "target_qx", "target_qy", "target_qz",
            "actual_qw", "actual_qx", "actual_qy", "actual_qz",
            "cycle_period", "test_cycle_multiple", "robot_name", "test_environment",
            "a_x", "a_y", "a_z", "a_roll", "a_pitch", "a_yaw",
            "b_x", "b_y", "b_z", "b_roll", "b_pitch", "b_yaw",
        ]
        with open(out_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=keys)
            writer.writeheader()
            writer.writerows(self.error_samples)
        self.get_logger().info(f"Result CSV exported: {out_path} ({len(self.error_samples)} rows)")

    def export_arrival_csv(self) -> None:
        if not self.records:
            self.get_logger().warn("No switch records to export.")
            return
        out_path = os.path.expanduser(self.current_arrival_csv_path)
        out_dir = os.path.dirname(out_path)
        if out_dir:
            os.makedirs(out_dir, exist_ok=True)
        keys = [
            "time_sec", "event", "target_point",
            "pos_err_m", "ori_err_rad",
            "actual_x", "actual_y", "actual_z",
            "target_x", "target_y", "target_z",
        ]
        with open(out_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=keys)
            writer.writeheader()
            writer.writerows(self.records)
        self.get_logger().info(f"Arrival CSV exported: {out_path} ({len(self.records)} rows)")

    def export_csv(self) -> None:
        self.export_result_csv()
        self.export_arrival_csv()

    def _start_step_test(self, now_s: float) -> None:
        self.records.clear()
        self.error_samples.clear()
        self.last_metrics_sample_time = -1e9
        self._prepare_output_paths_for_test()
        self.phase = "RUN_STEP"
        self.run_start_time_s = now_s
        self.last_switch_time_s = now_s
        self.step_index = 0
        self.current_target_label = "A"
        self.current_target_pose = self.pose_a
        self.start_requested = False
        self.get_logger().info(
            "Step-response test started. "
            f"step_hold={self.step_hold_time:.3f}s, test_duration={self.test_duration:.3f}s"
        )

    def on_timer(self) -> None:
        pose = self._lookup_current_pose()
        if pose is not None:
            self.last_pose = pose

        self.in_track6d = self.current_state == "TRACK6D"
        if self.in_track6d != self.prev_in_track6d:
            if self.in_track6d:
                self.get_logger().info("Detected TRACK6D state. Smoothly move to A before step test.")
                self.phase = "PREPARE_A"
                self.phase_start_t = self.get_clock().now()
                self.prepare_from = self.last_pose if self.last_pose is not None else self.pose_a
            else:
                self.get_logger().info("Exited TRACK6D state. Stop output immediately.")
                self.phase = "IDLE"
                self.start_requested = False
                self.stop_requested = False
                self._publish_zero_input()
            self.prev_in_track6d = self.in_track6d

        if not self.in_track6d or self.last_pose is None:
            return

        now_s = self.get_clock().now().nanoseconds * 1e-9
        desired = self.last_pose

        if self.phase == "PREPARE_A":
            desired = self._compute_prepare_a(now_s)
        elif self.phase == "WAIT_START":
            desired = self.pose_a
            if self.start_requested:
                self._start_step_test(now_s)
                desired = self.current_target_pose
        elif self.phase == "RUN_STEP":
            desired = self.current_target_pose
            if self.stop_requested:
                self.stop_requested = False
                self.phase = "WAIT_START"
                self._publish_zero_input()
                self.get_logger().info("Paused by start=false.")
            else:
                if self.last_switch_time_s is not None and (now_s - self.last_switch_time_s) >= self.step_hold_time:
                    self._toggle_target(now_s)
                    desired = self.current_target_pose
                if self.run_start_time_s is not None and (now_s - self.run_start_time_s) >= self.test_duration:
                    self._record_switch_snapshot(self.current_target_label)
                    self.phase = "WAIT_START"
                    self._publish_zero_input()
                    self.get_logger().info(
                        "Test completed by duration limit. "
                        f"duration={self.test_duration:.3f}s, exporting result CSV."
                    )
                    self.export_csv()
        else:
            desired = self.last_pose

        pos_err = desired.p - self.last_pose.p
        rotvec_err = quat_error_rotvec(desired.q_wxyz, self.last_pose.q_wxyz)
        self._append_error_sample(now_s, desired)
        v_cmd = self.kp_pos * pos_err
        w_cmd = self.kp_ang * rotvec_err
        self._publish_velocity_command(v_cmd, w_cmd, self.last_pose.q_wxyz)

    def destroy_node(self) -> bool:
        if self.auto_export_csv:
            self.export_csv()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DemoLineNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
