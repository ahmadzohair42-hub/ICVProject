"""ROS 2 node reading Logitech G923 (or simulated wheel) and publishing normalized inputs."""

from __future__ import annotations

import json
import time
from typing import Any, Optional

from icv_teleop.config_loader import load_yaml_config
from icv_teleop.hardware_g923 import EvdevWheelReader, find_g923_devices
from icv_teleop.input_processing import InputProcessor, ProcessedInput
try:
    from icv_teleop.simulation.simulated_wheel import SimulatedWheel
except ImportError:
    from simulation.simulated_wheel import SimulatedWheel

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String


class G923InputNode(Node):
    """Hardware Input Layer node publishing normalized G923 controls."""

    def __init__(self) -> None:
        super().__init__("g923_input_node")

        self.g923_cfg = load_yaml_config("g923_config.yaml").get("g923", {})
        self.robot_cfg = load_yaml_config("robot_config.yaml").get("robot", {})

        self.declare_parameter("operating_mode", str(self.robot_cfg.get("operating_mode", "simulation")))
        self.declare_parameter("backend", str(self.g923_cfg.get("backend", "auto")))
        self.declare_parameter("preferred_device_path", str(self.g923_cfg.get("preferred_device_path", "")))
        self.declare_parameter("sim_scenario", "slalom")
        self.declare_parameter("publish_rate_hz", float(self.g923_cfg.get("publish_rate_hz", 50.0)))

        self.operating_mode = str(self.get_parameter("operating_mode").value)
        self.backend = str(self.get_parameter("backend").value)
        self.preferred_path = str(self.get_parameter("preferred_device_path").value)
        self.sim_scenario = str(self.get_parameter("sim_scenario").value)
        rate_hz = max(10.0, float(self.get_parameter("publish_rate_hz").value))

        self.processor = InputProcessor.from_config({"g923": self.g923_cfg})
        self.sim_wheel = SimulatedWheel(self.processor, scenario=self.sim_scenario)
        self.reader: Optional[EvdevWheelReader] = None
        self.connected = False
        self.active_device_name = "Simulated G923" if self.operating_mode == "simulation" else "Disconnected"
        self._last_joy_msg: Optional[Joy] = None
        self._start_time = time.monotonic()

        self.norm_pub = self.create_publisher(
            Joy, str(self.g923_cfg.get("normalized_topic", "/g923/normalized_input")), 10
        )
        self.conn_pub = self.create_publisher(
            Bool, str(self.g923_cfg.get("connected_topic", "/g923/connected")), 10
        )
        self.status_pub = self.create_publisher(
            String, str(self.g923_cfg.get("status_topic", "/g923/status")), 10
        )

        if self.operating_mode != "simulation" and self.backend == "ros_joy":
            self.create_subscription(
                Joy,
                str(self.g923_cfg.get("joy_topic", "/joy")),
                self._on_ros_joy,
                10,
            )

        self._try_connect_hardware()
        self.timer = self.create_timer(1.0 / rate_hz, self._on_timer)
        self.get_logger().info(
            f"G923InputNode started (mode={self.operating_mode}, backend={self.backend})"
        )

    def _try_connect_hardware(self) -> None:
        if self.operating_mode == "simulation" or self.backend == "simulation":
            self.connected = True
            self.active_device_name = f"Simulated G923 ({self.sim_scenario})"
            return

        if self.backend == "ros_joy":
            self.active_device_name = "ROS /joy topic"
            return

        path = self.preferred_path
        if not path:
            matches = find_g923_devices(
                name_patterns=self.g923_cfg.get("device_name_patterns", ["Logitech G923", "G923"]),
                vendor_id=self.g923_cfg.get("vendor_id", "046d"),
                product_ids=self.g923_cfg.get("product_ids", ["c266", "c267", "c26e", "c26d"]),
            )
            if matches and matches[0].event_path:
                path = matches[0].event_path
                self.active_device_name = matches[0].name

        if not path:
            self.connected = False
            self.active_device_name = "Not detected"
            return

        try:
            reader = EvdevWheelReader(path)
            reader.open()
            self.reader = reader
            self.connected = True
            self.get_logger().info(f"Connected to Logitech G923 at {path}")
        except Exception as exc:
            self.reader = None
            self.connected = False
            self.get_logger().warning(f"Failed to open G923 at {path}: {exc}")

    def _on_ros_joy(self, msg: Joy) -> None:
        self._last_joy_msg = msg
        self.connected = True

    def _read_processed(self) -> Optional[ProcessedInput]:
        if self.operating_mode == "simulation" or self.backend == "simulation":
            frame = self.sim_wheel.sample(time.monotonic() - self._start_time)
            return self.processor.process_raw_axes(frame.axes, frame.buttons)

        if self.backend == "ros_joy":
            if self._last_joy_msg is None:
                return None
            return self.processor.process_raw_axes(
                self._last_joy_msg.axes, self._last_joy_msg.buttons
            )

        if self.reader is None:
            self._try_connect_hardware()
            return None

        try:
            snap = self.reader.read_snapshot()
            self.connected = True
            return self.processor.process_raw_axes(snap.values, snap.buttons)
        except OSError as exc:
            self.get_logger().error(f"Logitech G923 disconnected: {exc}")
            self.reader.close()
            self.reader = None
            self.connected = False
            self.processor.reset_filters()
            return None

    def _on_timer(self) -> None:
        processed = self._read_processed()

        conn_msg = Bool()
        conn_msg.data = bool(self.connected)
        self.conn_pub.publish(conn_msg)

        status_msg = String()
        status_msg.data = json.dumps(
            {
                "connected": self.connected,
                "device": self.active_device_name,
                "calibrated": bool(self.g923_cfg.get("calibrated", False)),
                "operating_mode": self.operating_mode,
            }
        )
        self.status_pub.publish(status_msg)

        if processed is None or not processed.valid:
            return

        out = Joy()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "g923"
        # Normalized axes contract: [steering, throttle, brake, steering_angle_deg]
        out.axes = [
            float(processed.steering),
            float(processed.throttle),
            float(processed.brake),
            float(processed.steering_angle_deg),
        ]
        # Normalized buttons contract: [deadman, estop, estop_reset, reverse_req]
        out.buttons = [
            int(processed.deadman_pressed),
            int(processed.estop_pressed),
            int(processed.estop_reset_pressed),
            int(processed.reverse_requested),
        ]
        self.norm_pub.publish(out)


def main(args: Any = None) -> None:
    rclpy.init(args=args)
    node = G923InputNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.reader is not None:
            node.reader.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
