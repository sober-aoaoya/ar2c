#!/usr/bin/env python3
"""
MuJoCo 控制器模块
功能：执行 MuJoCo 仿真步进和 MIT 电机控制

控制律：tau = kp * (q_des - q) + kd * (dq_des - dq) + tau_ff
"""

from __future__ import annotations

from dataclasses import dataclass
import time
from typing import Dict
from typing import Final
from typing import Iterable

import mujoco
import numpy as np

from mujoco_backend.ros_bridge import JointCommandValue


@dataclass
class JointIndices:
    """关节索引数据类"""
    qpos: int     # 位置索引
    qvel: int     # 速度索引
    dof: int      # 自由度索引
    actuator: int # 执行器索引


class MujocoController:
    """MuJoCo 控制器"""

    SUPPORTED_CONTROL_MODES: Final[tuple[str, str, str]] = ("mit", "tau_only", "pd_only")

    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        joint_names: Iterable[str],
        control_mode: str = "mit",
    ) -> None:
        """
        初始化控制器
        
        参数：
            model: MuJoCo 模型
            data: MuJoCo 数据
            joint_names: 关节名称列表
            control_mode: 控制模式，可选 mit / tau_only / pd_only
        """
        self.model = model
        self.data = data
        self.joint_names = list(joint_names)
        self.control_mode = self._normalize_control_mode(control_mode)
        self.indices = self._build_indices()
        self._debug_log_period_sec = 1.0
        self._last_debug_log_monotonic = 0.0

    def _normalize_control_mode(self, control_mode: str) -> str:
        mode = control_mode.strip().lower()
        if mode not in self.SUPPORTED_CONTROL_MODES:
            supported = ", ".join(self.SUPPORTED_CONTROL_MODES)
            raise ValueError(f"不支持的控制模式: {control_mode}，可选值: {supported}")
        return mode

    def _compute_command_torque_components(
        self, cmd: JointCommandValue, q: float, dq: float
    ) -> tuple[float, float, float]:
        pd_tau = cmd.kp * (cmd.q - q) + cmd.kd * (cmd.dq - dq)
        ff_tau = cmd.tau
        if self.control_mode == "tau_only":
            return pd_tau, ff_tau, ff_tau
        if self.control_mode == "pd_only":
            return pd_tau, ff_tau, pd_tau
        return pd_tau, ff_tau, pd_tau + ff_tau

    def _build_indices(self) -> Dict[str, JointIndices]:
        """
        构建关节索引映射
        
        返回：
            关节名称到索引的映射字典
        """
        indices: Dict[str, JointIndices] = {}
        for name in self.joint_names:
            # 获取关节 ID
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            # 获取执行器 ID
            aid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            if jid < 0 or aid < 0:
                raise RuntimeError(f"找不到关节或执行器: {name}")
            indices[name] = JointIndices(
                qpos=int(self.model.jnt_qposadr[jid]),
                qvel=int(self.model.jnt_dofadr[jid]),
                dof=int(self.model.jnt_dofadr[jid]),
                actuator=aid,
            )
        return indices

    def step(self, commands: Dict[str, JointCommandValue], decimation: int = 1) -> None:
        """
        执行仿真步进
        
        参数：
            commands: 关节命令字典
            decimation: 步进次数
        """
        now = time.monotonic()
        should_log_debug = now - self._last_debug_log_monotonic >= self._debug_log_period_sec

        for substep in range(max(1, decimation)):
            debug_parts: list[str] = []
            for name in self.joint_names:
                idx = self.indices[name]
                cmd = commands[name]
                
                # 获取当前状态
                q = float(self.data.qpos[idx.qpos])
                dq = float(self.data.qvel[idx.qvel])
                
                # 根据模式选择最终执行的控制律。
                pd_tau, ff_tau, tau_selected = self._compute_command_torque_components(cmd, q, dq)
                tau_final = tau_selected

                # 力矩限幅
                force_min = float(self.model.actuator_forcerange[idx.actuator, 0])
                force_max = float(self.model.actuator_forcerange[idx.actuator, 1])
                if np.isfinite(force_min) and np.isfinite(force_max):
                    tau_final = float(np.clip(tau_final, force_min, force_max))

                if should_log_debug and substep == 0:
                    clipped = abs(tau_final - tau_selected) > 1.0e-9
                    debug_parts.append(
                        f" [{name}] pd_tau={pd_tau:.4f} ff_tau={ff_tau:.4f}"
                        f" tau_sel={tau_selected:.4f} tau_final={tau_final:.4f}"
                        f" clipped={int(clipped)}"
                    )
                
                # 设置控制量
                self.data.ctrl[idx.actuator] = tau_final

            if should_log_debug and substep == 0 and debug_parts:
                print(
                    f"[mujoco_backend] torque debug mode={self.control_mode}:"
                    + "".join(debug_parts)
                )
                self._last_debug_log_monotonic = now
            
            # 执行仿真步进
            mujoco.mj_step(self.model, self.data)

    def read_joint_state(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        读取关节状态
        
        返回：
            (位置数组, 速度数组, 力矩数组)
        """
        q = np.zeros(len(self.joint_names), dtype=np.float64)
        qd = np.zeros(len(self.joint_names), dtype=np.float64)
        tau = np.zeros(len(self.joint_names), dtype=np.float64)
        for i, name in enumerate(self.joint_names):
            idx = self.indices[name]
            q[i] = self.data.qpos[idx.qpos]
            qd[i] = self.data.qvel[idx.qvel]
            tau[i] = self.data.qfrc_actuator[idx.dof]
        return q, qd, tau
