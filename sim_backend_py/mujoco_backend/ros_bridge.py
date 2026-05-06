#!/usr/bin/env python3
"""
ROS2 桥接模块
功能：连接 MuJoCo 仿真与 ROS2 通信

功能：
- 订阅 MIT 电机命令
- 发布关节状态
- 线程安全的命令缓存
"""

from __future__ import annotations

from dataclasses import dataclass
from threading import Lock
from typing import Dict
from typing import Iterable

import numpy as np
import rclpy
from control_msgs.msg import DynamicJointState
from control_msgs.msg import InterfaceValue
from mit_motor_msgs.msg import MITJointCommand
from mit_motor_msgs.msg import MITJointCommandArray
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import QoSReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data


@dataclass
class JointCommandValue:
    """关节命令值数据类"""
    q: float      # 目标位置
    dq: float     # 目标速度
    kp: float     # 刚度
    kd: float     # 阻尼
    tau: float    # 前馈力矩


class RosBridge(Node):
    """ROS2 桥接器节点"""

    def __init__(
        self,
        joint_names: Iterable[str],
        cmd_topic: str = "mit_joint_commands",
        state_topic: str = "arm_joint_states",
    ) -> None:
        """
        初始化桥接器
        
        参数：
            joint_names: 关节名称列表
            cmd_topic: 命令订阅主题
            state_topic: 状态发布主题
        """
        super().__init__("lightarm_mujoco_bridge")
        self.joint_names = list(joint_names)
        self._lock = Lock()
        
        # 初始化命令缓存
        self._latest_cmd: Dict[str, JointCommandValue] = {
            name: JointCommandValue(0.0, 0.0, 0.0, 0.0, 0.0) for name in self.joint_names
        }

        # 配置 QoS：与 mujoco_ros2_control（C++）发布端一致使用 RELIABLE，
        # 避免 BEST_EFFORT 订阅与 RELIABLE 发布组合在部分 DDS 下丢包或长期不匹配。
        cmd_qos = QoSProfile(depth=10)
        cmd_qos.reliability = QoSReliabilityPolicy.RELIABLE
        cmd_qos.durability = QoSDurabilityPolicy.VOLATILE

        # 创建订阅器
        self._cmd_sub = self.create_subscription(
            MITJointCommandArray, cmd_topic, self._cmd_cb, cmd_qos
        )
        
        # 创建发布器
        self._state_pub = self.create_publisher(DynamicJointState, state_topic, qos_profile_sensor_data)

    def _cmd_cb(self, msg: MITJointCommandArray) -> None:
        """命令回调函数"""
        with self._lock:
            for cmd in msg.commands:
                if cmd.name in self._latest_cmd:
                    self._latest_cmd[cmd.name] = JointCommandValue(
                        q=float(cmd.q),
                        dq=float(cmd.dq),
                        kp=float(cmd.kp),
                        kd=float(cmd.kd),
                        tau=float(cmd.tau),
                    )

    def spin_once(self, timeout_sec: float = 0.0) -> None:
        """处理一次 ROS2 消息"""
        rclpy.spin_once(self, timeout_sec=timeout_sec)

    def get_latest_command(self) -> Dict[str, JointCommandValue]:
        """获取最新命令（线程安全）"""
        with self._lock:
            return dict(self._latest_cmd)

    def publish_state(
        self,
        q: np.ndarray,
        qd: np.ndarray,
        tau: np.ndarray,
    ) -> None:
        """
        发布关节状态
        
        参数：
            q: 位置数组
            qd: 速度数组
            tau: 力矩数组
        """
        msg = DynamicJointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        for i, name in enumerate(self.joint_names):
            interface_value = InterfaceValue()
            interface_value.interface_names = ["position", "velocity", "effort"]
            interface_value.values = [float(q[i]), float(qd[i]), float(tau[i])]
            msg.joint_names.append(name)
            msg.interface_values.append(interface_value)
        self._state_pub.publish(msg)


def to_ros_msg(cmds: Dict[str, JointCommandValue]) -> MITJointCommandArray:
    """
    将命令字典转换为 ROS 消息
    
    参数：
        cmds: 关节命令字典
    
    返回：
        MITJointCommandArray 消息
    """
    msg = MITJointCommandArray()
    msg.stamp = rclpy.clock.Clock().now().to_msg()
    for name, values in cmds.items():
        cmd = MITJointCommand()
        cmd.name = name
        cmd.q = values.q
        cmd.dq = values.dq
        cmd.kp = values.kp
        cmd.kd = values.kd
        cmd.tau = values.tau
        msg.commands.append(cmd)
    return msg
