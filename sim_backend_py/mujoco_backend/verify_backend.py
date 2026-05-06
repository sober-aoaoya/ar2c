#!/usr/bin/env python3
from __future__ import annotations

import argparse
import os
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from control_msgs.msg import DynamicJointState
from mit_motor_msgs.msg import MITJointCommand
from mit_motor_msgs.msg import MITJointCommandArray
from rclpy.node import Node


class BackendVerifier(Node):
    def __init__(self, joint_names: list[str], cmd_topic: str, state_topic: str, rate_hz: float) -> None:
        super().__init__("lightarm_backend_verifier")
        self.joint_names = joint_names
        self.period = 1.0 / rate_hz
        self.latest_positions: dict[str, float] = {}
        self.state_count = 0
        self.publisher = self.create_publisher(MITJointCommandArray, cmd_topic, 10)
        self.subscription = self.create_subscription(
            DynamicJointState,
            state_topic,
            self._on_state,
            10,
        )

    def _on_state(self, msg: DynamicJointState) -> None:
        for name, iface in zip(msg.joint_names, msg.interface_values):
            for i_name, i_value in zip(iface.interface_names, iface.values):
                if i_name == "position":
                    self.latest_positions[name] = float(i_value)
        self.state_count += 1

    def wait_for_state(self, timeout_sec: float) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.state_count > 0:
                return True
        return False

    def send_command_for(self, q_values: list[float], kp: float, kd: float, tau: float, duration_sec: float) -> None:
        deadline = time.monotonic() + duration_sec
        while time.monotonic() < deadline and rclpy.ok():
            msg = MITJointCommandArray()
            msg.stamp = self.get_clock().now().to_msg()
            for name, q in zip(self.joint_names, q_values):
                cmd = MITJointCommand()
                cmd.name = name
                cmd.q = float(q)
                cmd.dq = 0.0
                cmd.kp = float(kp)
                cmd.kd = float(kd)
                cmd.tau = float(tau)
                msg.commands.append(cmd)
            self.publisher.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(self.period)


def _start_backend_process(mjcf_path: str) -> subprocess.Popen:
    module_root = Path(__file__).resolve().parents[1]
    env = os.environ.copy()
    env["LIGHTARM_MJCF"] = mjcf_path
    return subprocess.Popen(
        [sys.executable, "-m", "mujoco_backend.main"],
        cwd=str(module_root),
        env=env,
    )


def _stop_process(proc: subprocess.Popen | None) -> None:
    if proc is None or proc.poll() is not None:
        return
    proc.terminate()
    try:
        proc.wait(timeout=3.0)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=3.0)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mjcf", default=os.environ.get("LIGHTARM_MJCF", ""))
    parser.add_argument("--cmd-topic", default="mit_joint_commands")
    parser.add_argument("--state-topic", default="arm_joint_states")
    parser.add_argument("--rate-hz", type=float, default=200.0)
    parser.add_argument("--duration-sec", type=float, default=2.5)
    parser.add_argument("--move-threshold", type=float, default=0.02)
    parser.add_argument("--joint-index", type=int, default=1)
    args = parser.parse_args()

    if not args.mjcf:
        print("FAIL: 缺少 MJCF 路径，请设置 --mjcf 或环境变量 LIGHTARM_MJCF")
        return 1
    if not Path(args.mjcf).exists():
        print(f"FAIL: MJCF 文件不存在: {args.mjcf}")
        return 1

    joint_names = [f"joint{i}" for i in range(1, 7)]
    if args.joint_index < 0 or args.joint_index >= len(joint_names):
        print("FAIL: --joint-index 只能是 0~5")
        return 1

    backend_proc: subprocess.Popen | None = None
    verifier: BackendVerifier | None = None
    try:
        backend_proc = _start_backend_process(args.mjcf)
        time.sleep(1.0)

        rclpy.init()
        verifier = BackendVerifier(
            joint_names=joint_names,
            cmd_topic=args.cmd_topic,
            state_topic=args.state_topic,
            rate_hz=args.rate_hz,
        )

        if not verifier.wait_for_state(timeout_sec=10.0):
            print("FAIL: 10秒内未收到仿真状态 /arm_joint_states")
            return 2

        test_joint = joint_names[args.joint_index]
        initial = verifier.latest_positions.get(test_joint, 0.0)
        q_cmd = [0.0] * len(joint_names)
        q_cmd[args.joint_index] = 1.0
        verifier.send_command_for(q_values=q_cmd, kp=30.0, kd=3.0, tau=0.0, duration_sec=args.duration_sec)
        verifier.wait_for_state(timeout_sec=1.0)
        final = verifier.latest_positions.get(test_joint, 0.0)
        delta = abs(final - initial)
        passed = delta >= args.move_threshold

        verifier.send_command_for(q_values=[0.0] * len(joint_names), kp=20.0, kd=2.0, tau=0.0, duration_sec=0.8)
        status = "PASS" if passed else "FAIL"
        print(
            f"{status}: joint={test_joint} initial={initial:.4f} final={final:.4f} "
            f"delta={delta:.4f} threshold={args.move_threshold:.4f}"
        )
        return 0 if passed else 3
    finally:
        if verifier is not None:
            verifier.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        _stop_process(backend_proc)


if __name__ == "__main__":
    raise SystemExit(main())
