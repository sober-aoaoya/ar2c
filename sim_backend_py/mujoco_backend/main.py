#!/usr/bin/env python3
"""
MuJoCo 仿真后端主程序
功能：启动 MuJoCo 仿真并与 ROS2 通信

工作流程：
1. 加载 MJCF 模型文件
2. 初始化 MuJoCo 仿真
3. 创建 ROS2 桥接器
4. 循环执行：接收命令 -> 仿真步进 -> 发布状态
"""

from __future__ import annotations

import argparse
import os
import time

import mujoco
import mujoco.viewer
import rclpy

from mujoco_backend.controllers.mujoco_controller import MujocoController
from mujoco_backend.ros_bridge import RosBridge


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--mjcf",
        default=os.environ.get("MUJOCO_MJCF", os.environ.get("LIGHTARM_MJCF", "")),
    )
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--cmd-topic", default=os.environ.get("LIGHTARM_MIT_CMD_TOPIC", "mit_joint_commands_sim"))
    parser.add_argument("--state-topic", default=os.environ.get("LIGHTARM_STATE_TOPIC", "arm_joint_states"))
    parser.add_argument(
        "--control-mode",
        default=os.environ.get("MUJOCO_CONTROL_MODE", "mit"),
        choices=("mit", "tau_only", "pd_only"),
        help="Command execution mode in MuJoCo backend",
    )
    parser.add_argument(
        "--joint-names",
        default=os.environ.get("MUJOCO_JOINT_NAMES", "joint1,joint2,joint3,joint4,joint5,joint6"),
        help="Comma separated joint names used by ros2_control and actuator names in MJCF",
    )
    parser.add_argument(
        "--max-substeps",
        type=int,
        default=int(os.environ.get("MUJOCO_MAX_SUBSTEPS", "30")),
        help="Maximum MuJoCo integration steps per outer loop to reduce control lag",
    )
    parser.add_argument(
        "--with-gripper",
        action="store_true",
        help="Prefer loading *_gripper_scene.xml / *_gripper.xml variant when available",
    )
    parser.add_argument(
        "--gripper-joint-name",
        default=os.environ.get("MUJOCO_GRIPPER_JOINT", "jointGripper"),
        help="Gripper joint name to append when --with-gripper is enabled",
    )
    return parser.parse_args()


def _resolve_mjcf_path(mjcf_path: str, with_gripper: bool) -> str:
    if (not with_gripper) or (not mjcf_path):
        return mjcf_path

    candidates: list[str] = []
    if mjcf_path.endswith("_scene.xml"):
        candidates.append(mjcf_path[:-10] + "_gripper_scene.xml")
        candidates.append(mjcf_path[:-10] + "_scene_with_gripper.xml")
    if mjcf_path.endswith(".xml"):
        candidates.append(mjcf_path[:-4] + "_gripper.xml")
        candidates.append(mjcf_path[:-4] + "_with_gripper.xml")

    for candidate in candidates:
        if os.path.exists(candidate):
            print(f"[mujoco_backend] with-gripper enabled, using: {candidate}")
            return candidate

    print(f"[mujoco_backend] with-gripper enabled, but no variant found for {mjcf_path}, fallback to original")
    return mjcf_path


def main() -> None:
    args = _parse_args()
    gui_enabled = args.gui and not args.headless
    bridge: RosBridge | None = None
    rclpy.init()

    mjcf_path = args.mjcf
    if not mjcf_path:
        raise RuntimeError("需要通过 --mjcf 或环境变量 MUJOCO_MJCF 指定 MJCF 文件路径")
    mjcf_path = _resolve_mjcf_path(mjcf_path, args.with_gripper)

    model = mujoco.MjModel.from_xml_path(mjcf_path)
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)

    joint_names = [name.strip() for name in args.joint_names.split(",") if name.strip()]
    if args.with_gripper and args.gripper_joint_name and args.gripper_joint_name not in joint_names:
        joint_names.append(args.gripper_joint_name)
    if not joint_names:
        raise RuntimeError("joint-names 不能为空")
    bridge = RosBridge(
        joint_names=joint_names,
        cmd_topic=args.cmd_topic,
        state_topic=args.state_topic,
    )
    controller = MujocoController(
        model=model,
        data=data,
        joint_names=joint_names,
        control_mode=args.control_mode,
    )
    print(
        "[mujoco_backend] starting with "
        f"control_mode={controller.control_mode}, cmd_topic={args.cmd_topic}, state_topic={args.state_topic}"
    )

    viewer_ctx = None
    if gui_enabled:
        viewer_ctx = mujoco.viewer.launch_passive(model, data)
        viewer_ctx.__enter__()
    viewer = viewer_ctx
    dt = float(model.opt.timestep) if model.opt.timestep > 0.0 else 0.001
    max_substeps = max(1, int(args.max_substeps))
    last_wall_time = time.perf_counter()

    try:
        while rclpy.ok():
            if viewer is not None and not viewer.is_running():
                break
            now = time.perf_counter()
            elapsed = max(0.0, now - last_wall_time)
            last_wall_time = now
            n_substeps = int(round(elapsed / dt))
            n_substeps = max(1, min(max_substeps, n_substeps))

            try:
                bridge.spin_once(timeout_sec=0.0)
            except Exception as exc:
                if (not rclpy.ok()) or ("context" in str(exc).lower() and "invalid" in str(exc).lower()):
                    break
                raise
            
            commands = bridge.get_latest_command()
            controller.step(commands=commands, decimation=n_substeps)
            q, qd, tau = controller.read_joint_state()
            try:
                bridge.publish_state(q=q, qd=qd, tau=tau)
            except Exception as exc:
                if (not rclpy.ok()) or ("context" in str(exc).lower() and "invalid" in str(exc).lower()):
                    break
                raise
            if viewer is not None:
                viewer.sync()
    except KeyboardInterrupt:
        pass
    finally:
        if viewer_ctx is not None:
            viewer_ctx.__exit__(None, None, None)
        if bridge is not None:
            bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
