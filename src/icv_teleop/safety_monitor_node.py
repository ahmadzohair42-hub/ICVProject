"""Independent ROS 2 safety watchdog node monitoring E-stop and input freshness."""

from __future__ import annotations

import json
import time
from typing import Any

from icv_teleop.config_loader import load_yaml_config
from icv_teleop.safety import SafetyConfig, SafetyManager

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String


class SafetyMonitorNode(Node):
    """Monitors safety invariants and publishes /safety/estop without duplicating /cmd_vel."""

    def __init__(self) -> None:
        super().__init__("safety_monitor_node")
        self.g923_cfg = load_yaml_config("g923_config.yaml").get("g923", {})
        self.robot_cfg = load_yaml_config("robot_config.yaml").get("robot", {})
        self.safety_cfg = load_yaml_config("safety_config.yaml").get("safety", {})

        self.declare_parameter(
            "operating_mode", str(self.robot_cfg.get("operating_mode", "simulation"))
        )
        op_mode = str(self.get_parameter("operating_mode").value)

        self.safety = SafetyManager(
            config=SafetyConfig.from_dict({"safety": self.safety_cfg}),
            operating_mode=op_mode,
            require_calibration_for_real_robot=bool(
                self.g923_cfg.get("require_calibration_for_real_robot", True)
            ),
            calibrated=bool(self.g923_cfg.get("calibrated", False)),
        )
        self._hw_deadman = False

        topics = self.safety_cfg.get("topics", {})
        self.estop_pub = self.create_publisher(
            Bool, str(topics.get("estop", "/safety/estop")), 10
        )
        self.allowed_pub = self.create_publisher(
            Bool, str(topics.get("command_allowed", "/safety/command_allowed")), 10
        )
        self.watchdog_pub = self.create_publisher(
            String, "/safety/watchdog", 10
        )

        self.create_subscription(
            Joy,
            str(self.g923_cfg.get("normalized_topic", "/g923/normalized_input")),
            self._on_input,
            10,
        )
        self.create_subscription(
            Bool,
            str(self.g923_cfg.get("connected_topic", "/g923/connected")),
            self._on_connected,
            10,
        )
        self.create_subscription(
            Bool,
            str(topics.get("gui_estop", "/safety/gui_estop")),
            self._on_gui_estop,
            10,
        )
        self.create_subscription(
            Bool,
            str(topics.get("estop_reset", "/safety/estop_reset")),
            self._on_estop_reset,
            10,
        )

        rate_hz = max(10.0, float(self.safety_cfg.get("publish_rate_hz", 50.0)))
        self.timer = self.create_timer(1.0 / rate_hz, self._on_timer)
        self.get_logger().info(f"SafetyMonitorNode active (mode={op_mode})")

    def _on_input(self, msg: Joy) -> None:
        self._hw_deadman = bool(msg.buttons[0]) if len(msg.buttons) > 0 else False
        estop_btn = bool(msg.buttons[1]) if len(msg.buttons) > 1 else False
        reset_btn = bool(msg.buttons[2]) if len(msg.buttons) > 2 else False
        if estop_btn:
            self.safety.trigger_estop("Hardware E-stop button pressed")
        elif reset_btn:
            self.safety.reset_estop(confirm=True)
        self.safety.record_input(timestamp=time.monotonic(), hw_deadman=self._hw_deadman)

    def _on_connected(self, msg: Bool) -> None:
        self.safety.on_controller_connection(bool(msg.data))

    def _on_gui_estop(self, msg: Bool) -> None:
        if msg.data:
            self.safety.trigger_estop("GUI E-stop button pressed")

    def _on_estop_reset(self, msg: Bool) -> None:
        if msg.data:
            self.safety.acknowledge_reconnect()
            self.safety.reset_estop(confirm=True)

    def _on_timer(self) -> None:
        decision = self.safety.evaluate(now=time.monotonic(), hw_deadman=self._hw_deadman)
        estop_msg = Bool()
        estop_msg.data = decision.estop_active
        self.estop_pub.publish(estop_msg)

        allowed_msg = Bool()
        allowed_msg.data = decision.motion_allowed
        self.allowed_pub.publish(allowed_msg)

        diag = String()
        diag.data = json.dumps(
            {
                "state": decision.state.value,
                "motion_allowed": decision.motion_allowed,
                "reason": decision.reason,
                "timed_out": decision.timed_out,
                "estop_active": decision.estop_active,
            }
        )
        self.watchdog_pub.publish(diag)


def main(args: Any = None) -> None:
    rclpy.init(args=args)
    node = SafetyMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
