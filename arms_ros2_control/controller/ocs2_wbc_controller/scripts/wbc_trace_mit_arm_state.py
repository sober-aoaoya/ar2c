#!/usr/bin/env python3
"""
Compare MIT commands (mit_joint_commands_sim) vs arm_joint_states for one joint.
Use when one DOF (e.g. joint1) appears stuck while others move.

  ros2 run ocs2_wbc_controller wbc_trace_mit_arm_state.py --ros-args \
    -p joint_name:=joint1 -p cmd_topic:=mit_joint_commands_sim -p state_topic:=arm_joint_states
"""

from __future__ import annotations

import argparse

import rclpy
from control_msgs.msg import DynamicJointState
from mit_motor_msgs.msg import MITJointCommandArray
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import QoSReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data


class TraceNode(Node):
    def __init__(self, joint_name: str, cmd_topic: str, state_topic: str) -> None:
        super().__init__("wbc_trace_mit_arm_state")
        self._joint = joint_name
        self._last_cmd: dict[str, float] | None = None
        self._last_state: dict[str, float] | None = None

        cmd_qos = QoSProfile(depth=10)
        cmd_qos.reliability = QoSReliabilityPolicy.RELIABLE
        cmd_qos.durability = QoSDurabilityPolicy.VOLATILE

        self.create_subscription(
            MITJointCommandArray, cmd_topic, self._on_cmd, cmd_qos
        )
        # arm_joint_states 由 mujoco_backend 用 qos_profile_sensor_data 发布（BEST_EFFORT）；
        # 默认 rclpy 订阅为 RELIABLE，会导致 “incompatible QoS” 且收不到消息。
        self.create_subscription(
            DynamicJointState, state_topic, self._on_state, qos_profile_sensor_data
        )
        self.create_timer(0.5, self._print)

        self.get_logger().info(
            f"Tracing [{joint_name}] cmd_topic={cmd_topic} state_topic={state_topic}"
        )

    def _on_cmd(self, msg: MITJointCommandArray) -> None:
        for c in msg.commands:
            if c.name == self._joint:
                self._last_cmd = {
                    "q": float(c.q),
                    "dq": float(c.dq),
                    "kp": float(c.kp),
                    "kd": float(c.kd),
                    "tau": float(c.tau),
                }
                return

    def _on_state(self, msg: DynamicJointState) -> None:
        for i, name in enumerate(msg.joint_names):
            if name != self._joint:
                continue
            iv = msg.interface_values[i]
            pos = vel = eff = float("nan")
            for k, iname in enumerate(iv.interface_names):
                if k >= len(iv.values):
                    break
                if iname == "position":
                    pos = float(iv.values[k])
                elif iname == "velocity":
                    vel = float(iv.values[k])
                elif iname == "effort":
                    eff = float(iv.values[k])
            self._last_state = {"q": pos, "dq": vel, "tau": eff}
            return

    def _print(self) -> None:
        c = self._last_cmd
        s = self._last_state
        if c is None:
            self.get_logger().warning(f"No MIT command seen yet for [{self._joint}]")
            return
        if s is None:
            self.get_logger().warning(f"No state seen yet for [{self._joint}]")
            return
        pd = c["kp"] * (c["q"] - s["q"]) + c["kd"] * (c["dq"] - s["dq"])
        tau_pd_ff = pd + c["tau"]
        self.get_logger().info(
            f"[{self._joint}] state q={s['q']:.5f} dq={s['dq']:.5f} | "
            f"MIT q={c['q']:.5f} dq={c['dq']:.5f} kp={c['kp']:.1f} kd={c['kd']:.1f} tau_ff={c['tau']:.3f} | "
            f"pd_tau={pd:.3f} pd+ff={tau_pd_ff:.3f}"
        )


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--joint-name", default="joint1")
    p.add_argument("--cmd-topic", default="mit_joint_commands_sim")
    p.add_argument("--state-topic", default="arm_joint_states")
    args, ros_args = p.parse_known_args()

    rclpy.init(args=ros_args)
    node = TraceNode(args.joint_name, args.cmd_topic, args.state_topic)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
