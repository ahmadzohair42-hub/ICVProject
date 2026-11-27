"""ROS 2 node monitoring AgileX Limo Pro status, odometry, and motion mode."""

from __future__ import annotations

import json
import time
from typing import Any

from icv_teleop.config_loader import load_yaml_config
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String

try:
    from limo_msgs.msg import LimoStatus  # type: ignore

    HAS_LIMO_MSGS = True
except ImportError:
    LimoStatus = None  # type: ignore
    HAS_LIMO_MSGS = False


LIMO_MOTION_MODES = {
    0: "differential",
    1: "ackermann",
    2: "mecanum",
    3: "tracked",
}


class RobotStatusNode(Node):
    """Monitors Limo Pro telemetry topics and publishes unified connection status."""

    def __init__(self) -> None:
        super().__init__("robot_status_node")
        self.robot_cfg = load_yaml_config("robot_config.yaml").get("robot", {})
        self.safety_cfg = load_yaml_config("safety_config.yaml").get("safety", {})
        topics = self.robot_cfg.get("topics", {})

        self.declare_parameter(
            "operating_mode", str(self.robot_cfg.get("operating_mode", "simulation"))
        )
        self.operating_mode = str(self.get_parameter("operating_mode").value)
        self.heartbeat_timeout = float(
            self.safety_cfg.get("robot_heartbeat_timeout_sec", 1.5)
        )

        self._last_msg_time: float = 0.0
        self._battery_v: float = 0.0
        self._error_code: int = 0
        self._control_mode: int = 0
        self._motion_mode: str = str(self.robot_cfg.get("drive_mode", "differential"))
        self._odom_linear_x: float = 0.0

        self.status_pub = self.create_publisher(
            String, str(topics.get("robot_status", "/robot/status")), 10
        )
        self.conn_pub = self.create_publisher(
            Bool, str(topics.get("robot_connected", "/robot/connected")), 10
        )

        if HAS_LIMO_MSGS:
            self.create_subscription(
                LimoStatus, str(topics.get("limo_status", "/limo_status")), self._on_limo_status, 10
            )
        else:
            self.get_logger().warning(
                "limo_msgs not installed; falling back to /odom and /imu link monitoring."
            )

        self.create_subscription(
            Odometry, str(topics.get("odom", "/odom")), self._on_odom, 10
        )
        self.create_subscription(
            Imu, str(topics.get("imu", "/imu")), self._on_imu, 10
        )

        self.timer = self.create_timer(0.2, self._on_timer)
        self.get_logger().info(f"RobotStatusNode initialized (mode={self.operating_mode})")

    def _on_limo_status(self, msg: Any) -> None:
        self._last_msg_time = time.monotonic()
        self._battery_v = float(getattr(msg, "battery_voltage", 0.0))
        self._error_code = int(getattr(msg, "error_code", 0))
        self._control_mode = int(getattr(msg, "control_mode", 0))
        raw_mode = int(getattr(msg, "motion_mode", 0))
        self._motion_mode = LIMO_MOTION_MODES.get(raw_mode, f"unknown({raw_mode})")

    def _on_odom(self, msg: Odometry) -> None:
        self._last_msg_time = time.monotonic()
        self._odom_linear_x = float(msg.twist.twist.linear.x)

    def _on_imu(self, _msg: Imu) -> None:
        self._last_msg_time = time.monotonic()

    def _on_timer(self) -> None:
        now = time.monotonic()
        connected = (
            self._last_msg_time > 0.0
            and (now - self._last_msg_time) <= self.heartbeat_timeout
        )

        conn_msg = Bool()
        conn_msg.data = connected
        self.conn_pub.publish(conn_msg)

        status_msg = String()
        status_msg.data = json.dumps(
            {
                "connected": connected,
                "operating_mode": self.operating_mode,
                "limo_msgs_available": HAS_LIMO_MSGS,
                "motion_mode": self._motion_mode,
                "battery_voltage": self._battery_v,
                "error_code": self._error_code,
                "control_mode": self._control_mode,
                "odom_linear_x": self._odom_linear_x,
            }
        )
        self.status_pub.publish(status_msg)


def main(args: Any = None) -> None:
    rclpy.init(args=args)
    node = RobotStatusNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
