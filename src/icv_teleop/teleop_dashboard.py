"""PySide6 Control Dashboard for AgileX Limo Pro Teleoperation with Logitech G923."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import sys
import threading
from typing import Any, Optional

from PySide6.QtCore import Qt, QTimer, QPointF, QRectF
from PySide6.QtGui import QColor, QFont, QPainter, QPen, QBrush
from PySide6.QtWidgets import (
    QApplication,
    QComboBox,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QProgressBar,
    QPushButton,
    QSlider,
    QVBoxLayout,
    QWidget,
)

from icv_teleop.config_loader import load_yaml_config
try:
    from icv_teleop.simulation.simulated_wheel import SCENARIOS
    from icv_teleop.simulation.simulation_controller import SimulationController
except ImportError:
    from simulation.simulated_wheel import SCENARIOS
    from simulation.simulation_controller import SimulationController

try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Joy
    from std_msgs.msg import Bool, String

    HAS_ROS2 = True
except ImportError:
    HAS_ROS2 = False


@dataclass
class DashboardState:
    """Thread-safe snapshot rendered by the GUI at 30 Hz."""

    operating_mode: str = "simulation"
    drive_mode: str = "differential"
    g923_connected: bool = False
    robot_connected: bool = False
    ros2_connected: bool = False
    safety_state: str = "SAFE_IDLE"
    safety_reason: str = "Startup safe idle"
    estop_active: bool = False
    deadman_active: bool = False
    teleop_running: bool = False
    steering_norm: float = 0.0
    steering_deg: float = 0.0
    throttle: float = 0.0
    brake: float = 0.0
    linear_x: float = 0.0
    angular_z: float = 0.0
    battery_voltage: float = 0.0


class SteeringWheelWidget(QWidget):
    """Custom QPainter widget visualizing the Logitech G923 steering wheel rotation."""

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._angle_deg = 0.0
        self._norm = 0.0
        self.setMinimumSize(210, 210)

    def set_steering(self, norm: float, angle_deg: float) -> None:
        self._norm = max(-1.0, min(1.0, norm))
        self._angle_deg = angle_deg
        self.update()

    def paintEvent(self, _event: Any) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        w, h = self.width(), self.height()
        side = min(w, h) - 24
        cx, cy = w / 2.0, h / 2.0
        radius = side / 2.0

        # Background dial ring
        painter.setPen(QPen(QColor("#334155"), 2))
        painter.setBrush(QBrush(QColor("#0f172a")))
        painter.drawEllipse(QPointF(cx, cy), radius + 6, radius + 6)

        # Rotating wheel group
        painter.save()
        painter.translate(cx, cy)
        painter.rotate(self._angle_deg)

        # Outer rim
        painter.setPen(QPen(QColor("#cbd5e1"), 14))
        painter.setBrush(Qt.NoBrush)
        painter.drawEllipse(QPointF(0, 0), radius - 8, radius - 8)

        # G923 signature blue top-center stripe
        painter.setPen(QPen(QColor("#0ea5e9"), 14, Qt.SolidLine, Qt.FlatCap))
        rect = QRectF(-(radius - 8), -(radius - 8), 2 * (radius - 8), 2 * (radius - 8))
        painter.drawArc(rect, 80 * 16, 20 * 16)

        # Spokes (horizontal + bottom vertical)
        spoke_pen = QPen(QColor("#64748b"), 10, Qt.SolidLine, Qt.RoundCap)
        painter.setPen(spoke_pen)
        inner = radius - 14
        painter.drawLine(QPointF(-inner, 0), QPointF(inner, 0))
        painter.drawLine(QPointF(0, 0), QPointF(0, inner))

        # Center hub
        painter.setPen(QPen(QColor("#38bdf8"), 2))
        painter.setBrush(QBrush(QColor("#1e293b")))
        painter.drawEllipse(QPointF(0, 0), 22, 22)

        painter.restore()

        # Angle readout text
        painter.setPen(QColor("#f8fafc"))
        painter.setFont(QFont("Sans Serif", 10, QFont.Bold))
        painter.drawText(
            QRectF(0, h - 22, w, 20),
            Qt.AlignCenter,
            f"Angle: {self._angle_deg:+.1f}° ({self._norm:+.2f})",
        )


class StatusIndicator(QFrame):
    """Compact status card with color-coded indicator pill."""

    def __init__(self, title: str, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setFrameShape(QFrame.StyledPanel)
        self.setStyleSheet(
            "QFrame { background-color: #1e293b; border: 1px solid #334155; border-radius: 8px; }"
        )
        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 8, 10, 8)
        self.title_lbl = QLabel(title)
        self.title_lbl.setStyleSheet("color: #94a3b8; font-size: 11px; border: none;")
        self.value_lbl = QLabel("UNKNOWN")
        self.value_lbl.setStyleSheet(
            "color: #f8fafc; font-size: 13px; font-weight: bold; border: none;"
        )
        layout.addWidget(self.title_lbl)
        layout.addWidget(self.value_lbl)

    def set_status(self, text: str, color: str) -> None:
        self.value_lbl.setText(text)
        self.value_lbl.setStyleSheet(
            f"color: {color}; font-size: 13px; font-weight: bold; border: none;"
        )


class Ros2Bridge:
    """Background-thread ROS 2 bridge keeping Qt UI completely non-blocking."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._state = DashboardState(ros2_connected=True)
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._node: Any = None
        self._pubs: dict[str, Any] = {}

    def start(self) -> None:
        if not HAS_ROS2:
            raise RuntimeError("rclpy is not available in this Python environment.")
        rclpy.init(args=None)
        g923_cfg = load_yaml_config("g923_config.yaml").get("g923", {})
        robot_cfg = load_yaml_config("robot_config.yaml").get("robot", {})
        safety_cfg = load_yaml_config("safety_config.yaml").get("safety", {})
        s_topics = safety_cfg.get("topics", {})
        r_topics = robot_cfg.get("topics", {})

        self._state.operating_mode = str(robot_cfg.get("operating_mode", "simulation"))
        self._state.drive_mode = str(robot_cfg.get("drive_mode", "differential"))

        node = Node("teleop_dashboard_node")
        self._node = node

        self._pubs["gui_estop"] = node.create_publisher(
            Bool, str(s_topics.get("gui_estop", "/safety/gui_estop")), 10
        )
        self._pubs["estop_reset"] = node.create_publisher(
            Bool, str(s_topics.get("estop_reset", "/safety/estop_reset")), 10
        )
        self._pubs["deadman_gui"] = node.create_publisher(
            Bool, str(s_topics.get("deadman_gui", "/safety/deadman_gui")), 10
        )
        self._pubs["teleop_enable"] = node.create_publisher(Bool, "/teleop/enable", 10)

        node.create_subscription(
            Joy, str(g923_cfg.get("normalized_topic", "/g923/normalized_input")), self._on_joy, 10
        )
        node.create_subscription(
            Bool, str(g923_cfg.get("connected_topic", "/g923/connected")), self._on_g923_conn, 10
        )
        node.create_subscription(
            Bool, str(r_topics.get("robot_connected", "/robot/connected")), self._on_robot_conn, 10
        )
        node.create_subscription(
            String, str(r_topics.get("robot_status", "/robot/status")), self._on_robot_status, 10
        )
        node.create_subscription(
            String, str(s_topics.get("state", "/safety/state")), self._on_safety_state, 10
        )

        self._running = True
        self._thread = threading.Thread(target=self._spin_loop, daemon=True)
        self._thread.start()

    def _spin_loop(self) -> None:
        while self._running and rclpy.ok():
            rclpy.spin_once(self._node, timeout_sec=0.05)

    def _on_joy(self, msg: Any) -> None:
        with self._lock:
            if len(msg.axes) >= 3:
                self._state.steering_norm = float(msg.axes[0])
                self._state.throttle = float(msg.axes[1])
                self._state.brake = float(msg.axes[2])
                self._state.steering_deg = (
                    float(msg.axes[3]) if len(msg.axes) > 3 else self._state.steering_norm * 450.0
                )

    def _on_g923_conn(self, msg: Any) -> None:
        with self._lock:
            self._state.g923_connected = bool(msg.data)

    def _on_robot_conn(self, msg: Any) -> None:
        with self._lock:
            self._state.robot_connected = bool(msg.data)

    def _on_robot_status(self, msg: Any) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self._lock:
            self._state.battery_voltage = float(data.get("battery_voltage", 0.0))

    def _on_safety_state(self, msg: Any) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self._lock:
            self._state.safety_state = str(data.get("state", "SAFE_IDLE"))
            self._state.safety_reason = str(data.get("reason", ""))
            self._state.estop_active = bool(data.get("estop_active", False))
            self._state.deadman_active = bool(data.get("deadman_active", False))
            self._state.linear_x = float(data.get("linear_x", 0.0))
            self._state.angular_z = float(data.get("angular_z", 0.0))
            self._state.drive_mode = str(data.get("drive_mode", self._state.drive_mode))

    def publish_bool(self, key: str, value: bool) -> None:
        if key in self._pubs:
            msg = Bool()
            msg.data = bool(value)
            self._pubs[key].publish(msg)

    def snapshot(self) -> DashboardState:
        with self._lock:
            return DashboardState(**self._state.__dict__)

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self._node is not None:
            self._node.destroy_node()
            rclpy.shutdown()


class TeleopDashboardWindow(QMainWindow):
    """Main desktop control dashboard for AgileX Limo Pro teleoperation."""

    def __init__(self, use_ros: bool = False) -> None:
        super().__init__()
        self.setWindowTitle("TELEOPERATION UGV CONTROL SYSTEM")
        self.resize(980, 680)
        self.setStyleSheet("QMainWindow { background-color: #0b1120; color: #f8fafc; }")

        self.use_ros = use_ros and HAS_ROS2
        self.ros_bridge: Optional[Ros2Bridge] = None
        self.sim_controller: Optional[SimulationController] = None
        self._teleop_started = False
        self._deadman_enabled = False

        if self.use_ros:
            self.ros_bridge = Ros2Bridge()
            self.ros_bridge.start()
        else:
            self.sim_controller = SimulationController(scenario="slalom")

        self._build_ui()

        self._timer = QTimer(self)
        self._timer.timeout.connect(self._refresh)
        self._timer.start(33)  # ~30 Hz smooth UI updates

    def _build_ui(self) -> None:
        root = QWidget()
        self.setCentralWidget(root)
        main_layout = QVBoxLayout(root)
        main_layout.setContentsMargins(16, 16, 16, 16)
        main_layout.setSpacing(12)

        # Header
        header_row = QHBoxLayout()
        title_box = QVBoxLayout()
        title = QLabel("TELEOPERATION UGV CONTROL SYSTEM")
        title.setStyleSheet("font-size: 20px; font-weight: bold; color: #38bdf8;")
        subtitle = QLabel(
            "ICVProject — AgileX Limo Pro Teleoperation using Logitech G923 TRUEFORCE"
        )
        subtitle.setStyleSheet("font-size: 12px; color: #94a3b8;")
        title_box.addWidget(title)
        title_box.addWidget(subtitle)
        header_row.addLayout(title_box)
        header_row.addStretch()

        self.mode_badge = QLabel("SIMULATION MODE (ISOLATED)")
        self.mode_badge.setStyleSheet(
            "background-color: #1e3a8a; color: #bae6fd; padding: 6px 12px; "
            "border-radius: 6px; font-weight: bold; font-size: 12px;"
        )
        header_row.addWidget(self.mode_badge)
        main_layout.addLayout(header_row)

        # Top connection & safety status cards
        status_grid = QGridLayout()
        self.ind_g923 = StatusIndicator("LOGITECH G923")
        self.ind_robot = StatusIndicator("LIMO PRO UGV")
        self.ind_ros = StatusIndicator("ROS 2 LINK")
        self.ind_safety = StatusIndicator("SAFETY / E-STOP")
        self.ind_drive_mode = StatusIndicator("ROBOT DRIVE MODE")
        status_grid.addWidget(self.ind_g923, 0, 0)
        status_grid.addWidget(self.ind_robot, 0, 1)
        status_grid.addWidget(self.ind_ros, 0, 2)
        status_grid.addWidget(self.ind_safety, 0, 3)
        status_grid.addWidget(self.ind_drive_mode, 0, 4)
        main_layout.addLayout(status_grid)

        # Middle telemetry panel: Steering wheel + Pedals & Velocity
        mid_row = QHBoxLayout()

        steer_group = QGroupBox("Steering Wheel Input")
        steer_group.setStyleSheet(
            "QGroupBox { border: 1px solid #334155; border-radius: 8px; margin-top: 8px; "
            "padding: 12px; font-weight: bold; color: #e2e8f0; }"
        )
        steer_layout = QVBoxLayout(steer_group)
        self.wheel_widget = SteeringWheelWidget()
        steer_layout.addWidget(self.wheel_widget, alignment=Qt.AlignCenter)
        mid_row.addWidget(steer_group, stretch=1)

        tel_group = QGroupBox("Pedals & Commanded Velocity")
        tel_group.setStyleSheet(steer_group.styleSheet())
        tel_layout = QVBoxLayout(tel_group)
        tel_layout.setSpacing(10)

        self.accel_lbl = QLabel("Accelerator: 0%")
        self.accel_bar = QProgressBar()
        self.accel_bar.setRange(0, 100)
        self.accel_bar.setStyleSheet(
            "QProgressBar { background: #0f172a; border: 1px solid #334155; border-radius: 4px; height: 22px; text-align: center; } "
            "QProgressBar::chunk { background-color: #22c55e; border-radius: 3px; }"
        )

        self.brake_lbl = QLabel("Brake: 0%")
        self.brake_bar = QProgressBar()
        self.brake_bar.setRange(0, 100)
        self.brake_bar.setStyleSheet(
            "QProgressBar { background: #0f172a; border: 1px solid #334155; border-radius: 4px; height: 22px; text-align: center; } "
            "QProgressBar::chunk { background-color: #ef4444; border-radius: 3px; }"
        )

        vel_row = QHBoxLayout()
        self.lin_vel_card = StatusIndicator("LINEAR VELOCITY (m/s)")
        self.ang_vel_card = StatusIndicator("ANGULAR / STEER CMD")
        vel_row.addWidget(self.lin_vel_card)
        vel_row.addWidget(self.ang_vel_card)

        self.reason_lbl = QLabel("Status: Safe startup (zero velocity)")
        self.reason_lbl.setStyleSheet("color: #cbd5e1; font-size: 12px;")

        tel_layout.addWidget(self.accel_lbl)
        tel_layout.addWidget(self.accel_bar)
        tel_layout.addWidget(self.brake_lbl)
        tel_layout.addWidget(self.brake_bar)
        tel_layout.addLayout(vel_row)
        tel_layout.addWidget(self.reason_lbl)
        mid_row.addWidget(tel_group, stretch=1)

        main_layout.addLayout(mid_row)

        # Operator controls
        ctrl_group = QGroupBox("Operator & Safety Controls")
        ctrl_group.setStyleSheet(steer_group.styleSheet())
        ctrl_layout = QHBoxLayout(ctrl_group)

        self.btn_start_stop = QPushButton("Start Teleoperation")
        self.btn_start_stop.setStyleSheet(
            "background-color: #2563eb; color: white; font-weight: bold; padding: 10px 14px; border-radius: 6px;"
        )
        self.btn_start_stop.clicked.connect(self._toggle_teleop)

        self.btn_deadman = QPushButton("Enable Control (Dead-Man): OFF")
        self.btn_deadman.setCheckable(True)
        self.btn_deadman.setStyleSheet(
            "background-color: #334155; color: #f8fafc; font-weight: bold; padding: 10px 14px; border-radius: 6px;"
        )
        self.btn_deadman.clicked.connect(self._toggle_deadman)

        self.btn_estop = QPushButton("EMERGENCY STOP")
        self.btn_estop.setStyleSheet(
            "background-color: #dc2626; color: white; font-weight: bold; padding: 12px 20px; border-radius: 6px; font-size: 14px;"
        )
        self.btn_estop.clicked.connect(self._trigger_estop)

        self.btn_reset_estop = QPushButton("Reset E-Stop")
        self.btn_reset_estop.setStyleSheet(
            "background-color: #475569; color: white; font-weight: bold; padding: 10px 14px; border-radius: 6px;"
        )
        self.btn_reset_estop.clicked.connect(self._reset_estop)

        ctrl_layout.addWidget(self.btn_start_stop)
        ctrl_layout.addWidget(self.btn_deadman)
        ctrl_layout.addWidget(self.btn_estop)
        ctrl_layout.addWidget(self.btn_reset_estop)
        main_layout.addWidget(ctrl_group)

        # Simulation controls (visible when running standalone simulation)
        if not self.use_ros and self.sim_controller is not None:
            sim_group = QGroupBox("Simulation Controls (No Physical Robot Commands Sent)")
            sim_group.setStyleSheet(steer_group.styleSheet())
            sim_layout = QGridLayout(sim_group)

            sim_layout.addWidget(QLabel("Scenario:"), 0, 0)
            self.scenario_combo = QComboBox()
            self.scenario_combo.addItems(list(SCENARIOS))
            self.scenario_combo.setCurrentText(self.sim_controller.wheel.scenario)
            self.scenario_combo.currentTextChanged.connect(self._on_scenario_change)
            sim_layout.addWidget(self.scenario_combo, 0, 1)

            sim_layout.addWidget(QLabel("Drive Mode:"), 0, 2)
            self.drive_combo = QComboBox()
            self.drive_combo.addItems(["differential", "ackermann"])
            self.drive_combo.setCurrentText(self.sim_controller.controller.drive_mode.value)
            self.drive_combo.currentTextChanged.connect(self.sim_controller.set_drive_mode)
            sim_layout.addWidget(self.drive_combo, 0, 3)

            sim_layout.addWidget(QLabel("Manual Steering:"), 1, 0)
            self.slider_steer = QSlider(Qt.Horizontal)
            self.slider_steer.setRange(-100, 100)
            self.slider_steer.valueChanged.connect(self._on_manual_sliders)
            sim_layout.addWidget(self.slider_steer, 1, 1)

            sim_layout.addWidget(QLabel("Manual Accel:"), 1, 2)
            self.slider_accel = QSlider(Qt.Horizontal)
            self.slider_accel.setRange(0, 100)
            self.slider_accel.valueChanged.connect(self._on_manual_sliders)
            sim_layout.addWidget(self.slider_accel, 1, 3)

            sim_layout.addWidget(QLabel("Manual Brake:"), 2, 0)
            self.slider_brake = QSlider(Qt.Horizontal)
            self.slider_brake.setRange(0, 100)
            self.slider_brake.valueChanged.connect(self._on_manual_sliders)
            sim_layout.addWidget(self.slider_brake, 2, 1)

            main_layout.addWidget(sim_group)

    def _on_scenario_change(self, scenario: str) -> None:
        if self.sim_controller is not None:
            self.sim_controller.wheel.set_scenario(scenario)
            self.sim_controller.wheel.manual_deadman = self._deadman_enabled

    def _on_manual_sliders(self) -> None:
        if self.sim_controller is None:
            return
        self.sim_controller.wheel.manual_steering = self.slider_steer.value() / 100.0
        self.sim_controller.wheel.manual_throttle = self.slider_accel.value() / 100.0
        self.sim_controller.wheel.manual_brake = self.slider_brake.value() / 100.0
        self.sim_controller.wheel.manual_deadman = self._deadman_enabled

    def _toggle_teleop(self) -> None:
        self._teleop_started = not self._teleop_started
        if self.sim_controller is not None:
            if self._teleop_started:
                self.sim_controller.start()
            else:
                self.sim_controller.stop()
                self._deadman_enabled = False
                self.btn_deadman.setChecked(False)
        elif self.ros_bridge is not None:
            self.ros_bridge.publish_bool("teleop_enable", self._teleop_started)

        self.btn_start_stop.setText(
            "Stop Teleoperation" if self._teleop_started else "Start Teleoperation"
        )

    def _toggle_deadman(self) -> None:
        self._deadman_enabled = self.btn_deadman.isChecked()
        if self.sim_controller is not None:
            self.sim_controller.safety.set_gui_deadman(self._deadman_enabled)
            self.sim_controller.wheel.manual_deadman = self._deadman_enabled
        elif self.ros_bridge is not None:
            self.ros_bridge.publish_bool("deadman_gui", self._deadman_enabled)

        self.btn_deadman.setText(
            f"Enable Control (Dead-Man): {'ON' if self._deadman_enabled else 'OFF'}"
        )
        self.btn_deadman.setStyleSheet(
            f"background-color: {'#15803d' if self._deadman_enabled else '#334155'}; "
            "color: #f8fafc; font-weight: bold; padding: 10px 14px; border-radius: 6px;"
        )

    def _trigger_estop(self) -> None:
        self._deadman_enabled = False
        self.btn_deadman.setChecked(False)
        self.btn_deadman.setText("Enable Control (Dead-Man): OFF")
        if self.sim_controller is not None:
            self.sim_controller.safety.trigger_estop("Dashboard Emergency Stop button")
        elif self.ros_bridge is not None:
            self.ros_bridge.publish_bool("gui_estop", True)

    def _reset_estop(self) -> None:
        if self.sim_controller is not None:
            self.sim_controller.safety.acknowledge_reconnect()
            self.sim_controller.safety.reset_estop(confirm=True)
        elif self.ros_bridge is not None:
            self.ros_bridge.publish_bool("estop_reset", True)

    def _refresh(self) -> None:
        if self.sim_controller is not None:
            tel = self.sim_controller.step()
            st = DashboardState(
                operating_mode=tel.operating_mode,
                drive_mode=tel.drive_mode,
                g923_connected=tel.g923_connected,
                robot_connected=tel.robot_connected,
                ros2_connected=tel.ros2_connected,
                safety_state=tel.safety.state.value,
                safety_reason=tel.safety.reason,
                estop_active=tel.safety.estop_active,
                deadman_active=tel.safety.deadman_active,
                teleop_running=self.sim_controller.teleop_running,
                steering_norm=tel.processed_input.steering,
                steering_deg=tel.processed_input.steering_angle_deg,
                throttle=tel.processed_input.throttle,
                brake=tel.processed_input.brake,
                linear_x=tel.command.linear_x,
                angular_z=tel.command.angular_z,
            )
        elif self.ros_bridge is not None:
            st = self.ros_bridge.snapshot()
        else:
            return

        if st.operating_mode == "simulation":
            self.mode_badge.setText("SIMULATION MODE (ISOLATED)")
            self.mode_badge.setStyleSheet(
                "background-color: #1e3a8a; color: #bae6fd; padding: 6px 12px; border-radius: 6px; font-weight: bold;"
            )
        else:
            self.mode_badge.setText("REAL ROBOT MODE (LIVE /cmd_vel)")
            self.mode_badge.setStyleSheet(
                "background-color: #7c2d12; color: #fed7aa; padding: 6px 12px; border-radius: 6px; font-weight: bold;"
            )

        self.ind_g923.set_status(
            "SIMULATED" if st.operating_mode == "simulation" else ("CONNECTED" if st.g923_connected else "DISCONNECTED"),
            "#38bdf8" if st.operating_mode == "simulation" else ("#22c55e" if st.g923_connected else "#ef4444"),
        )
        self.ind_robot.set_status(
            "SIMULATED" if st.operating_mode == "simulation" else ("CONNECTED" if st.robot_connected else "DISCONNECTED"),
            "#38bdf8" if st.operating_mode == "simulation" else ("#22c55e" if st.robot_connected else "#ef4444"),
        )
        self.ind_ros.set_status(
            "CONNECTED" if st.ros2_connected else "STANDALONE SIM",
            "#22c55e" if st.ros2_connected else "#f59e0b",
        )
        safety_color = (
            "#ef4444"
            if st.estop_active or "LATCHED" in st.safety_state
            else ("#22c55e" if st.safety_state == "ARMED" else "#f59e0b")
        )
        self.ind_safety.set_status(st.safety_state, safety_color)
        self.ind_drive_mode.set_status(st.drive_mode.upper(), "#e2e8f0")

        self.wheel_widget.set_steering(st.steering_norm, st.steering_deg)
        accel_pct = int(round(st.throttle * 100))
        brake_pct = int(round(st.brake * 100))
        self.accel_lbl.setText(f"Accelerator: {accel_pct}%")
        self.accel_bar.setValue(accel_pct)
        self.brake_lbl.setText(f"Brake: {brake_pct}%")
        self.brake_bar.setValue(brake_pct)

        self.lin_vel_card.set_status(f"{st.linear_x:+.3f} m/s", "#38bdf8")
        unit = "rad" if st.drive_mode == "ackermann" else "rad/s"
        self.ang_vel_card.set_status(f"{st.angular_z:+.3f} {unit}", "#38bdf8")
        self.reason_lbl.setText(f"Status: {st.safety_reason}")

    def closeEvent(self, event: Any) -> None:
        if self.ros_bridge is not None:
            self.ros_bridge.stop()
        super().closeEvent(event)


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Teleoperation UGV PySide6 Control Dashboard")
    parser.add_argument(
        "--mode",
        choices=["auto", "sim", "ros"],
        default="auto",
        help="Backend mode: 'sim' (standalone simulation), 'ros' (ROS 2 topics), 'auto'",
    )
    args, qt_args = parser.parse_known_args(argv)

    use_ros = args.mode == "ros" or (args.mode == "auto" and HAS_ROS2)
    app = QApplication([sys.argv[0], *qt_args])
    win = TeleopDashboardWindow(use_ros=use_ros)
    win.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
