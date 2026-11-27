"""Single authoritative ROS 2 velocity command node for AgileX Limo Pro."""

from __future__ import annotations

import json
import time
from typing import Any, Optional

from geometry_msgs.msg import Twist
from icv_teleop.config_loader import load_yaml_config
from icv_teleop.input_processing import ProcessedInput
from icv_teleop.safety import (
    SafetyConfig,
    SafetyManager,
    validate_publish_target,
)
from icv_teleop.vehicle_control import DriveMode, VehicleController

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String


class VehicleControllerNode(Node):
    """Vehicle Control Layer: single Twist publisher enforcing safety and drive kinematics."""

    def __init__(self) -> None:
        super().__init__("vehicle_controller_node")

        self.g923_cfg = load_yaml_config("g923_config.yaml").get("g923", {})
        self.robot_cfg = load_yaml_config("robot_config.yaml").get("robot", {})
        self.safety_cfg = load_yaml_config("safety_config.yaml").get("safety", {})

        self.declare_parameter(
            "operating_mode", str(self.robot_cfg.get("operating_mode", "simulation"))
        )
        self.declare_parameter("drive_mode", str(self.robot_cfg.get("drive_mode", "differential")))

        self.operating_mode = str(self.get_parameter("operating_mode").value)
        drive_mode_str = str(self.get_parameter("drive_mode").value)

        topics = self.robot_cfg.get("topics", {})
        real_topic = str(topics.get("cmd_vel_real", "/cmd_vel"))
        sim_topic = str(topics.get("cmd_vel_sim", "/sim/cmd_vel"))
        target_topic = sim_topic if self.operating_mode == "simulation" else real_topic
        validate_publish_target(self.operating_mode, target_topic, real_topic)

        self.controller = VehicleController.from_config({"robot": self.robot_cfg})
        self.controller.drive_mode = (
            DriveMode.ACKERMANN
            if drive_mode_str.lower() == "ackermann"
            else DriveMode.DIFFERENTIAL
        )

        calibrated = bool(self.g923_cfg.get("calibrated", False))
        require_cal = bool(self.g923_cfg.get("require_calibration_for_real_robot", True))
        self.safety = SafetyManager(
            config=SafetyConfig.from_dict({"safety": self.safety_cfg}),
            operating_mode=self.operating_mode,
            require_calibration_for_real_robot=require_cal,
            calibrated=calibrated,
        )

        self._latest_input = ProcessedInput(valid=False)
        self._last_loop_time = time.monotonic()

        self.cmd_pub = self.create_publisher(Twist, target_topic, 10)
        self.safety_state_pub = self.create_publisher(
            String, str(self.safety_cfg.get("topics", {}).get("state", "/safety/state")), 10
        )

        self.create_subscription(
            Joy,
            str(self.g923_cfg.get("normalized_topic", "/g923/normalized_input")),
            self._on_normalized_input,
            10,
        )
        self.create_subscription(
            Bool,
            str(self.g923_cfg.get("connected_topic", "/g923/connected")),
            self._on_controller_connected,
            10,
        )
        self.create_subscription(
            Bool,
            str(self.safety_cfg.get("topics", {}).get("gui_estop", "/safety/gui_estop")),
            self._on_gui_estop,
            10,
        )
        self.create_subscription(
            Bool,
            str(self.safety_cfg.get("topics", {}).get("deadman_gui", "/safety/deadman_gui")),
            self._on_gui_deadman,
            10,
        )
        self.create_subscription(
            Bool,
            str(self.safety_cfg.get("topics", {}).get("estop_reset", "/safety/estop_reset")),
            self._on_estop_reset,
            10,
        )
        self.create_subscription(
            Bool,
            "/teleop/enable",
            self._on_teleop_enable,
            10,
        )
        self.create_subscription(
            String,
            str(topics.get("robot_status", "/robot/status")),
            self._on_robot_status,
            10,
        )

        rate_hz = max(10.0, float(self.robot_cfg.get("control_rate_hz", 50.0)))
        self.timer = self.create_timer(1.0 / rate_hz, self._on_control_loop)
        self.get_logger().info(
            f"VehicleControllerNode started: mode={self.operating_mode}, "
            f"drive_mode={self.controller.drive_mode.value}, topic={target_topic}"
        )

    def _on_normalized_input(self, msg: Joy) -> None:
        if len(msg.axes) < 3:
            return
        deadman = bool(msg.buttons[0]) if len(msg.buttons) > 0 else False
        estop = bool(msg.buttons[1]) if len(msg.buttons) > 1 else False
        estop_reset = bool(msg.buttons[2]) if len(msg.buttons) > 2 else False
        reverse_req = bool(msg.buttons[3]) if len(msg.buttons) > 3 else False

        self._latest_input = ProcessedInput(
            steering=float(msg.axes[0]),
            throttle=float(msg.axes[1]),
            brake=float(msg.axes[2]),
            steering_angle_deg=float(msg.axes[3]) if len(msg.axes) > 3 else 0.0,
            deadman_pressed=deadman,
            estop_pressed=estop,
            estop_reset_pressed=estop_reset,
            reverse_requested=reverse_req,
            valid=True,
        )
        if estop:
            self.safety.trigger_estop("Hardware E-stop button pressed")
        elif estop_reset:
            self.safety.reset_estop(confirm=True)
        self.safety.record_input(timestamp=time.monotonic(), hw_deadman=deadman)

    def _on_controller_connected(self, msg: Bool) -> None:
        self.safety.on_controller_connection(bool(msg.data))

    def _on_gui_estop(self, msg: Bool) -> None:
        if msg.data:
            self.safety.trigger_estop("Dashboard Emergency Stop triggered")

    def _on_gui_deadman(self, msg: Bool) -> None:
        self.safety.set_gui_deadman(bool(msg.data))

    def _on_estop_reset(self, msg: Bool) -> None:
        if msg.data:
            self.safety.acknowledge_reconnect()
            self.safety.reset_estop(confirm=True)

    def _on_teleop_enable(self, msg: Bool) -> None:
        self.safety.set_teleop_enabled(bool(msg.data))

    def _on_robot_status(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        reported_mode = str(payload.get("motion_mode", "")).lower()
        enforce = bool(self.robot_cfg.get("enforce_motion_mode_match", True))
        if enforce and reported_mode in ("differential", "ackermann"):
            self.safety.motion_mode_mismatch = reported_mode != self.controller.drive_mode.value

    def _publish_zero(self) -> None:
        self.cmd_pub.publish(Twist())

    def _on_control_loop(self) -> None:
        now = time.monotonic()
        dt = max(0.001, now - self._last_loop_time)
        self._last_loop_time = now

        decision = self.safety.evaluate(
            now=now,
            hw_deadman=self._latest_input.deadman_pressed,
            input_valid=self._latest_input.valid,
        )
        cmd = self.controller.compute_command(self._latest_input, decision, dt=dt)

        twist = Twist()
        twist.linear.x = float(cmd.linear_x)
        twist.angular.z = float(cmd.angular_z)
        self.cmd_pub.publish(twist)

        state_msg = String()
        state_msg.data = json.dumps(
            {
                "state": decision.state.value,
                "motion_allowed": decision.motion_allowed,
                "reason": decision.reason,
                "estop_active": decision.estop_active,
                "disconnect_latched": decision.disconnect_latched,
                "timed_out": decision.timed_out,
                "deadman_active": decision.deadman_active,
                "linear_x": cmd.linear_x,
                "angular_z": cmd.angular_z,
                "drive_mode": cmd.drive_mode.value,
            }
        )
        self.safety_state_pub.publish(state_msg)


def main(args: Any = None) -> None:
    rclpy.init(args=args)
    node = VehicleControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_zero()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
