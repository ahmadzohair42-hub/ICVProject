"""Safety state machine, emergency stop latching, watchdog, and mode isolation."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import time
from typing import Any, Dict, Optional


class SafetyState(str, Enum):
    """Discrete safety supervisor states."""

    SAFE_IDLE = "SAFE_IDLE"
    ARMED = "ARMED"
    ESTOP_LATCHED = "ESTOP_LATCHED"
    DISCONNECTED_LATCHED = "DISCONNECTED_LATCHED"
    TIMEOUT_LATCHED = "TIMEOUT_LATCHED"
    CALIBRATION_REQUIRED = "CALIBRATION_REQUIRED"
    MODE_MISMATCH = "MODE_MISMATCH"


@dataclass
class SafetyConfig:
    """Safety rules loaded from safety_config.yaml."""

    startup_zero_velocity: bool = True
    require_deadman_enable: bool = True
    deadman_mode: str = "hold"  # "hold" or "toggle"
    input_timeout_sec: float = 0.25
    robot_heartbeat_timeout_sec: float = 1.5
    stop_on_controller_disconnect: bool = True
    lockout_after_disconnect: bool = True
    lockout_after_estop: bool = True

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "SafetyConfig":
        safety = data.get("safety", data)
        return cls(
            startup_zero_velocity=bool(safety.get("startup_zero_velocity", True)),
            require_deadman_enable=bool(safety.get("require_deadman_enable", True)),
            deadman_mode=str(safety.get("deadman_mode", "hold")).lower(),
            input_timeout_sec=max(0.05, float(safety.get("input_timeout_sec", 0.25))),
            robot_heartbeat_timeout_sec=max(
                0.1, float(safety.get("robot_heartbeat_timeout_sec", 1.5))
            ),
            stop_on_controller_disconnect=bool(
                safety.get("stop_on_controller_disconnect", True)
            ),
            lockout_after_disconnect=bool(safety.get("lockout_after_disconnect", True)),
            lockout_after_estop=bool(safety.get("lockout_after_estop", True)),
        )


@dataclass
class SafetyDecision:
    """Output of a single safety evaluation cycle."""

    motion_allowed: bool
    state: SafetyState
    reason: str
    estop_active: bool
    disconnect_latched: bool
    timed_out: bool
    deadman_active: bool


def validate_publish_target(operating_mode: str, target_topic: str, real_topic: str = "/cmd_vel") -> None:
    """Enforce simulation isolation so simulation never publishes to physical robot topics."""
    if operating_mode == "simulation" and target_topic == real_topic:
        raise RuntimeError(
            f"SAFETY ISOLATION VIOLATION: Simulation mode cannot publish to '{real_topic}'."
        )


class SafetyManager:
    """Stateful safety supervisor enforcing E-stop, dead-man, and watchdogs."""

    def __init__(
        self,
        config: Optional[SafetyConfig] = None,
        operating_mode: str = "simulation",
        require_calibration_for_real_robot: bool = True,
        calibrated: bool = False,
    ) -> None:
        self.config = config or SafetyConfig()
        self.operating_mode = operating_mode
        self.require_calibration_for_real_robot = require_calibration_for_real_robot
        self.calibrated = calibrated

        self.estop_active: bool = False
        self.disconnect_latched: bool = False
        self.controller_connected: bool = False
        self.teleop_enabled: bool = False  # Operator start/stop master switch
        self.gui_deadman_active: bool = False
        self._toggle_deadman_state: bool = False
        self._prev_hw_deadman: bool = False
        self.last_input_time: Optional[float] = None
        self.motion_mode_mismatch: bool = False

    def set_teleop_enabled(self, enabled: bool) -> None:
        """Start or stop teleoperation master enable."""
        self.teleop_enabled = bool(enabled)
        if not self.teleop_enabled:
            self._toggle_deadman_state = False
            self.gui_deadman_active = False

    def set_gui_deadman(self, active: bool) -> None:
        """Update dashboard dead-man switch state."""
        self.gui_deadman_active = bool(active)

    def trigger_estop(self, reason: str = "Operator Emergency Stop") -> None:
        """Latch emergency stop immediately until deliberately reset."""
        self.estop_active = True
        self._toggle_deadman_state = False
        self.gui_deadman_active = False
        self._estop_reason = reason

    def reset_estop(self, confirm: bool = False) -> bool:
        """Reset E-stop ONLY when explicitly confirmed and controller is connected."""
        if not confirm:
            return False
        if self.config.stop_on_controller_disconnect and not self.controller_connected:
            return False
        self.estop_active = False
        self._toggle_deadman_state = False
        return True

    def on_controller_connection(self, connected: bool) -> None:
        """Track controller connectivity and latch lockout on disconnection."""
        if self.controller_connected and not connected:
            if self.config.lockout_after_disconnect:
                self.disconnect_latched = True
            self._toggle_deadman_state = False
            self.gui_deadman_active = False
        self.controller_connected = bool(connected)

    def acknowledge_reconnect(self) -> bool:
        """Deliberate operator acknowledgment after controller reconnection."""
        if not self.controller_connected:
            return False
        self.disconnect_latched = False
        return True

    def record_input(self, timestamp: Optional[float] = None, hw_deadman: bool = False) -> None:
        """Update watchdog timestamp and process hardware dead-man transitions."""
        self.last_input_time = time.monotonic() if timestamp is None else timestamp
        if self.config.deadman_mode == "toggle":
            if hw_deadman and not self._prev_hw_deadman:
                self._toggle_deadman_state = not self._toggle_deadman_state
        else:
            self._toggle_deadman_state = bool(hw_deadman)
        self._prev_hw_deadman = bool(hw_deadman)

    def _is_deadman_active(self, hw_deadman: bool) -> bool:
        if not self.config.require_deadman_enable:
            return True
        if self.config.deadman_mode == "toggle":
            return self._toggle_deadman_state or self.gui_deadman_active
        return bool(hw_deadman) or self.gui_deadman_active

    def evaluate(
        self,
        now: Optional[float] = None,
        hw_deadman: bool = False,
        input_valid: bool = True,
    ) -> SafetyDecision:
        """Evaluate all safety interlocks and return whether motion is allowed."""
        current = time.monotonic() if now is None else now
        deadman_ok = self._is_deadman_active(hw_deadman)

        if (
            self.operating_mode == "real_robot"
            and self.require_calibration_for_real_robot
            and not self.calibrated
        ):
            return SafetyDecision(
                motion_allowed=False,
                state=SafetyState.CALIBRATION_REQUIRED,
                reason="G923 calibration required before driving physical robot",
                estop_active=self.estop_active,
                disconnect_latched=self.disconnect_latched,
                timed_out=False,
                deadman_active=deadman_ok,
            )

        if self.estop_active:
            return SafetyDecision(
                motion_allowed=False,
                state=SafetyState.ESTOP_LATCHED,
                reason="Emergency stop active (deliberate reset required)",
                estop_active=True,
                disconnect_latched=self.disconnect_latched,
                timed_out=False,
                deadman_active=deadman_ok,
            )

        if self.config.stop_on_controller_disconnect and (
            not self.controller_connected or self.disconnect_latched
        ):
            reason = (
                "Controller disconnected"
                if not self.controller_connected
                else "Reconnected; deliberate operator re-enable required"
            )
            return SafetyDecision(
                motion_allowed=False,
                state=SafetyState.DISCONNECTED_LATCHED,
                reason=reason,
                estop_active=False,
                disconnect_latched=True,
                timed_out=False,
                deadman_active=deadman_ok,
            )

        if self.motion_mode_mismatch and self.operating_mode == "real_robot":
            return SafetyDecision(
                motion_allowed=False,
                state=SafetyState.MODE_MISMATCH,
                reason="Robot chassis motion_mode does not match configured drive_mode",
                estop_active=False,
                disconnect_latched=False,
                timed_out=False,
                deadman_active=deadman_ok,
            )

        if not input_valid:
            return SafetyDecision(
                motion_allowed=False,
                state=SafetyState.TIMEOUT_LATCHED,
                reason="Invalid input frame received",
                estop_active=False,
                disconnect_latched=False,
                timed_out=True,
                deadman_active=deadman_ok,
            )

        if (
            self.last_input_time is None
            or (current - self.last_input_time) > self.config.input_timeout_sec
        ):
            return SafetyDecision(
                motion_allowed=False,
                state=SafetyState.TIMEOUT_LATCHED,
                reason="Input watchdog timeout exceeded",
                estop_active=False,
                disconnect_latched=False,
                timed_out=True,
                deadman_active=deadman_ok,
            )

        if not self.teleop_enabled:
            return SafetyDecision(
                motion_allowed=False,
                state=SafetyState.SAFE_IDLE,
                reason="Teleoperation stopped (operator start required)",
                estop_active=False,
                disconnect_latched=False,
                timed_out=False,
                deadman_active=deadman_ok,
            )

        if not deadman_ok:
            return SafetyDecision(
                motion_allowed=False,
                state=SafetyState.SAFE_IDLE,
                reason="Dead-man enable not engaged",
                estop_active=False,
                disconnect_latched=False,
                timed_out=False,
                deadman_active=False,
            )

        return SafetyDecision(
            motion_allowed=True,
            state=SafetyState.ARMED,
            reason="Teleoperation armed",
            estop_active=False,
            disconnect_latched=False,
            timed_out=False,
            deadman_active=True,
        )
