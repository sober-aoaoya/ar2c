#!/usr/bin/env python3

import math
from typing import List, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.node import Node
from std_msgs.msg import Int32


class WbcTaskDemo(Node):
    """Task demo publisher for the ocs2_wbc_controller WBC mode."""

    CMD_STOP = 0
    CMD_TWO_POINT = 1
    CMD_TWIST = 2
    CMD_CIRCLE = 3

    FSM_WORK = 102
    FSM_WBC = 103

    def __init__(self) -> None:
        super().__init__("wbc_task_demo")

        self._declare_parameters()

        self.use_sim_time = self.get_parameter("use_sim_time").value
        self.frame_id = self.get_parameter("frame_id").value
        self.publish_rate_hz = float(self.get_parameter("publish_rate_hz").value)

        self.task_command_topic = self.get_parameter("task_command_topic").value
        self.fsm_command_topic = self.get_parameter("fsm_command_topic").value
        self.pose_cmd_topic = self.get_parameter("pose_cmd_topic").value
        self.twist_cmd_topic = self.get_parameter("twist_cmd_topic").value

        self.auto_switch_to_wbc = bool(self.get_parameter("auto_switch_to_wbc").value)
        self.auto_start_task = int(self.get_parameter("auto_start_task").value)
        self.auto_start_delay_sec = float(self.get_parameter("auto_start_delay_sec").value)
        self.work_transition_delay_sec = float(
            self.get_parameter("work_transition_delay_sec").value
        )
        self.wbc_transition_delay_sec = float(
            self.get_parameter("wbc_transition_delay_sec").value
        )

        self.two_point_period_sec = float(self.get_parameter("two_point_period_sec").value)
        self.two_point_count = int(self.get_parameter("two_point_count").value)
        self.two_point_start_with_a = bool(
            self.get_parameter("two_point_start_with_a").value
        )
        self.point_a_position = self._get_float_list("point_a_position", 3)
        self.point_a_orientation = self._get_float_list("point_a_orientation_wxyz", 4)
        self.point_b_position = self._get_float_list("point_b_position", 3)
        self.point_b_orientation = self._get_float_list("point_b_orientation_wxyz", 4)

        self.twist_duration_sec = float(self.get_parameter("twist_duration_sec").value)
        self.twist_linear = self._get_float_list("twist_linear", 3)
        self.twist_angular = self._get_float_list("twist_angular", 3)

        self.circle_center = self._get_float_list("circle_center", 3)
        self.circle_radius = float(self.get_parameter("circle_radius").value)
        self.circle_plane = str(self.get_parameter("circle_plane").value).lower()
        self.circle_duration_sec = float(self.get_parameter("circle_duration_sec").value)
        self.circle_angular_speed = float(
            self.get_parameter("circle_angular_speed").value
        )
        self.circle_start_angle = float(self.get_parameter("circle_start_angle").value)
        self.circle_orientation = self._get_float_list("circle_orientation_wxyz", 4)
        if self.circle_plane not in ("xy", "xz", "yz"):
            raise ValueError(
                f"Unsupported circle_plane '{self.circle_plane}', expected xy/xz/yz"
            )

        self.pose_pub = self.create_publisher(PoseStamped, self.pose_cmd_topic, 10)
        self.twist_pub = self.create_publisher(TwistStamped, self.twist_cmd_topic, 10)
        self.fsm_pub = self.create_publisher(Int32, self.fsm_command_topic, 10)
        self.task_sub = self.create_subscription(
            Int32, self.task_command_topic, self._on_task_command, 10
        )

        self.active_task = self.CMD_STOP
        self.task_started_sec = 0.0
        self.pending_task = self.CMD_STOP
        self.pending_work_at_sec = None
        self.pending_wbc_at_sec = None
        self.pending_start_task_at_sec = None

        self.two_point_next_switch_sec = 0.0
        self.two_point_switch_count = 0
        self.two_point_next_is_a = self.two_point_start_with_a

        self.timer = self.create_timer(1.0 / max(self.publish_rate_hz, 1.0), self._on_timer)
        self.auto_start_timer = None
        if self.auto_start_task in (self.CMD_TWO_POINT, self.CMD_TWIST, self.CMD_CIRCLE):
            self.auto_start_timer = self.create_timer(
                max(self.auto_start_delay_sec, 0.0), self._on_auto_start
            )

        self.get_logger().info(
            f"WBC task demo ready. Listen on '{self.task_command_topic}' for task "
            "commands: 0=stop, 1=two_point_pose, 2=twist, 3=circle."
        )

    def _declare_parameters(self) -> None:
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", False)
        self.declare_parameter("frame_id", "world")
        self.declare_parameter("publish_rate_hz", 50.0)

        self.declare_parameter("task_command_topic", "/wbc_demo/task_command")
        self.declare_parameter("fsm_command_topic", "/fsm_command")
        self.declare_parameter("pose_cmd_topic", "/wbc/ee_pose_cmd")
        self.declare_parameter("twist_cmd_topic", "/wbc/ee_twist_cmd")

        self.declare_parameter("auto_switch_to_wbc", True)
        self.declare_parameter("auto_start_task", 0)
        self.declare_parameter("auto_start_delay_sec", 2.0)
        self.declare_parameter("work_transition_delay_sec", 0.5)
        self.declare_parameter("wbc_transition_delay_sec", 0.8)

        self.declare_parameter("two_point_period_sec", 6.0)
        self.declare_parameter("two_point_count", 3)
        self.declare_parameter("two_point_start_with_a", True)
        self.declare_parameter("point_a_position", [0.35, -0.10, 0.35])
        self.declare_parameter("point_a_orientation_wxyz", [1.0, 0.0, 0.0, 0.0])
        self.declare_parameter("point_b_position", [0.35, 0.10, 0.35])
        self.declare_parameter("point_b_orientation_wxyz", [1.0, 0.0, 0.0, 0.0])

        self.declare_parameter("twist_duration_sec", 5.0)
        self.declare_parameter("twist_linear", [0.1, 0.0, 0.1])
        self.declare_parameter("twist_angular", [0.0, 0.0, 0.0])

        self.declare_parameter("circle_center", [0.35, 0.0, 0.35])
        self.declare_parameter("circle_radius", 0.08)
        self.declare_parameter("circle_plane", "xz")
        self.declare_parameter("circle_duration_sec", 10.0)
        self.declare_parameter("circle_angular_speed", 0.8)
        self.declare_parameter("circle_start_angle", 0.0)
        self.declare_parameter("circle_orientation_wxyz", [1.0, 0.0, 0.0, 0.0])

    def _get_float_list(self, name: str, expected_size: int) -> List[float]:
        values = [float(v) for v in self.get_parameter(name).value]
        if len(values) != expected_size:
            raise ValueError(
                f"Parameter '{name}' expects {expected_size} elements, got {len(values)}"
            )
        return values

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_auto_start(self) -> None:
        if self.auto_start_timer is not None:
            self.auto_start_timer.cancel()
            self.auto_start_timer = None
        self.get_logger().info(f"Auto start task={self.auto_start_task}")
        self._request_start(self.auto_start_task)

    def _on_task_command(self, msg: Int32) -> None:
        command = int(msg.data)
        if command == self.CMD_STOP:
            self.get_logger().info("Received stop command.")
            self._stop_task()
            return

        if command not in (self.CMD_TWO_POINT, self.CMD_TWIST, self.CMD_CIRCLE):
            self.get_logger().warn(f"Unknown task command: {command}")
            return

        self.get_logger().info(f"Received task command: {command}")
        self._request_start(command)

    def _request_start(self, task_command: int) -> None:
        self._stop_task(reset_schedule=False)

        if not self.auto_switch_to_wbc:
            self._start_task(task_command)
            return

        now_sec = self._now_sec()
        self.pending_task = task_command
        self.pending_work_at_sec = now_sec
        self.pending_wbc_at_sec = now_sec + max(self.work_transition_delay_sec, 0.0)
        self.pending_start_task_at_sec = (
            self.pending_wbc_at_sec + max(self.wbc_transition_delay_sec, 0.0)
        )
        self.get_logger().info(
            f"Scheduling WORK->WBC transition before task {task_command} starts."
        )

    def _clear_schedule(self) -> None:
        self.pending_task = self.CMD_STOP
        self.pending_work_at_sec = None
        self.pending_wbc_at_sec = None
        self.pending_start_task_at_sec = None

    def _stop_task(self, reset_schedule: bool = True) -> None:
        was_active = self.active_task != self.CMD_STOP
        self.active_task = self.CMD_STOP
        self.task_started_sec = 0.0
        self.two_point_switch_count = 0
        self.two_point_next_switch_sec = 0.0
        self.two_point_next_is_a = self.two_point_start_with_a
        self._publish_zero_twist()
        if reset_schedule:
            self._clear_schedule()
        if was_active:
            self.get_logger().info("Task stopped.")

    def _start_task(self, task_command: int) -> None:
        self._clear_schedule()
        self.active_task = task_command
        self.task_started_sec = self._now_sec()

        if task_command == self.CMD_TWO_POINT:
            self.two_point_switch_count = 0
            self.two_point_next_switch_sec = self.task_started_sec
            self.two_point_next_is_a = self.two_point_start_with_a
            self.get_logger().info(
                "Start two-point pose task: "
                f"period={self.two_point_period_sec:.3f}s count={self.two_point_count}"
            )
        elif task_command == self.CMD_TWIST:
            self.get_logger().info(
                "Start twist task: "
                f"duration={self.twist_duration_sec:.3f}s "
                f"linear={self.twist_linear} angular={self.twist_angular}"
            )
        elif task_command == self.CMD_CIRCLE:
            self.get_logger().info(
                "Start circle task: "
                f"center={self.circle_center} radius={self.circle_radius:.3f} "
                f"plane={self.circle_plane} duration={self.circle_duration_sec:.3f}s"
            )

    def _on_timer(self) -> None:
        now_sec = self._now_sec()

        if self.pending_work_at_sec is not None and now_sec >= self.pending_work_at_sec:
            self._publish_fsm_command(self.FSM_WORK)
            self.pending_work_at_sec = None

        if self.pending_wbc_at_sec is not None and now_sec >= self.pending_wbc_at_sec:
            self._publish_fsm_command(self.FSM_WBC)
            self.pending_wbc_at_sec = None

        if (
            self.pending_start_task_at_sec is not None
            and now_sec >= self.pending_start_task_at_sec
        ):
            task_command = self.pending_task
            self.pending_start_task_at_sec = None
            self._start_task(task_command)

        if self.active_task == self.CMD_TWO_POINT:
            self._run_two_point(now_sec)
        elif self.active_task == self.CMD_TWIST:
            self._run_twist(now_sec)
        elif self.active_task == self.CMD_CIRCLE:
            self._run_circle(now_sec)

    def _run_two_point(self, now_sec: float) -> None:
        if self.two_point_period_sec <= 0.0:
            self.get_logger().warn("two_point_period_sec must be > 0, stopping task.")
            self._stop_task()
            return

        if now_sec < self.two_point_next_switch_sec:
            return

        if self.two_point_count > 0 and self.two_point_switch_count >= self.two_point_count:
            self._stop_task()
            return

        if self.two_point_next_is_a:
            self._publish_pose(self.point_a_position, self.point_a_orientation)
            point_name = "A"
        else:
            self._publish_pose(self.point_b_position, self.point_b_orientation)
            point_name = "B"

        self.two_point_switch_count += 1
        self.two_point_next_switch_sec = now_sec + self.two_point_period_sec
        self.two_point_next_is_a = not self.two_point_next_is_a
        total = "inf" if self.two_point_count <= 0 else str(self.two_point_count)
        self.get_logger().info(
            f"Two-point publish {point_name} ({self.two_point_switch_count}/{total})"
        )

    def _run_twist(self, now_sec: float) -> None:
        if self.twist_duration_sec > 0.0:
            elapsed = now_sec - self.task_started_sec
            if elapsed >= self.twist_duration_sec:
                self._stop_task()
                return

        self._publish_twist(self.twist_linear, self.twist_angular)

    def _run_circle(self, now_sec: float) -> None:
        elapsed = now_sec - self.task_started_sec
        if self.circle_duration_sec > 0.0 and elapsed >= self.circle_duration_sec:
            self._stop_task()
            return

        angle = self.circle_start_angle + self.circle_angular_speed * elapsed
        position = self._circle_position(angle)
        velocity = self._circle_velocity(angle)
        self._publish_pose(position, self.circle_orientation)
        # Velocity feedforward: publish tangent velocity to reduce tracking lag
        self._publish_twist(velocity, [0.0, 0.0, 0.0])

    def _circle_position(self, angle: float) -> Tuple[float, float, float]:
        cx, cy, cz = self.circle_center
        r = self.circle_radius

        if self.circle_plane == "xy":
            return (cx + r * math.cos(angle), cy + r * math.sin(angle), cz)
        if self.circle_plane == "xz":
            return (cx + r * math.cos(angle), cy, cz + r * math.sin(angle))
        if self.circle_plane == "yz":
            return (cx, cy + r * math.cos(angle), cz + r * math.sin(angle))

        raise ValueError(
            f"Unsupported circle_plane '{self.circle_plane}', expected one of: xy, xz, yz"
        )

    def _circle_velocity(self, angle: float) -> Tuple[float, float, float]:
        """Tangent velocity of the circle at the given angle for feedforward."""
        r = self.circle_radius
        w = self.circle_angular_speed

        if self.circle_plane == "xy":
            return (-r * w * math.sin(angle), r * w * math.cos(angle), 0.0)
        if self.circle_plane == "xz":
            return (-r * w * math.sin(angle), 0.0, r * w * math.cos(angle))
        if self.circle_plane == "yz":
            return (0.0, -r * w * math.sin(angle), r * w * math.cos(angle))

        raise ValueError(
            f"Unsupported circle_plane '{self.circle_plane}', expected one of: xy, xz, yz"
        )

    def _publish_pose(self, position: List[float], orientation_wxyz: List[float]) -> None:
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.pose.position.x = float(position[0])
        msg.pose.position.y = float(position[1])
        msg.pose.position.z = float(position[2])
        msg.pose.orientation.w = float(orientation_wxyz[0])
        msg.pose.orientation.x = float(orientation_wxyz[1])
        msg.pose.orientation.y = float(orientation_wxyz[2])
        msg.pose.orientation.z = float(orientation_wxyz[3])
        self.pose_pub.publish(msg)

    def _publish_twist(self, linear: List[float], angular: List[float]) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.twist.linear.x = float(linear[0])
        msg.twist.linear.y = float(linear[1])
        msg.twist.linear.z = float(linear[2])
        msg.twist.angular.x = float(angular[0])
        msg.twist.angular.y = float(angular[1])
        msg.twist.angular.z = float(angular[2])
        self.twist_pub.publish(msg)

    def _publish_zero_twist(self) -> None:
        self._publish_twist([0.0, 0.0, 0.0], [0.0, 0.0, 0.0])

    def _publish_fsm_command(self, command: int) -> None:
        msg = Int32()
        msg.data = command
        self.fsm_pub.publish(msg)
        self.get_logger().info(f"Published /fsm_command={command}")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WbcTaskDemo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
