"""Logitech G923 input normalization, deadzones, sensitivity, and smoothing."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any, Dict, Optional, Sequence, Tuple


def _is_valid_number(value: Any) -> bool:
    if value is None or isinstance(value, bool):
        return False
    try:
        numeric = float(value)
    except (TypeError, ValueError):
        return False
    return math.isfinite(numeric)


def clamp(value: float, low: float, high: float) -> float:
    """Clamp numeric value inclusively within [low, high]."""
    return max(low, min(high, value))


@dataclass
class SteeringCalibration:
    """Calibration and shaping parameters for the steering wheel axis."""

    axis_index: int = 0
    evdev_code: str = "ABS_X"
    raw_min: float = -32768.0
    raw_center: float = 0.0
    raw_max: float = 32767.0
    invert: bool = False
    deadzone: float = 0.03
    sensitivity: float = 1.0
    smoothing_alpha: float = 0.35
    max_wheel_angle_deg: float = 450.0

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "SteeringCalibration":
        return cls(
            axis_index=int(data.get("axis_index", 0)),
            evdev_code=str(data.get("evdev_code", "ABS_X")),
            raw_min=float(data.get("raw_min", -32768.0)),
            raw_center=float(data.get("raw_center", 0.0)),
            raw_max=float(data.get("raw_max", 32767.0)),
            invert=bool(data.get("invert", False)),
            deadzone=clamp(float(data.get("deadzone", 0.03)), 0.0, 0.95),
            sensitivity=max(0.1, float(data.get("sensitivity", 1.0))),
            smoothing_alpha=clamp(float(data.get("smoothing_alpha", 0.35)), 0.01, 1.0),
            max_wheel_angle_deg=max(1.0, float(data.get("max_wheel_angle_deg", 450.0))),
        )


@dataclass
class PedalCalibration:
    """Calibration and shaping parameters for an analog pedal axis."""

    axis_index: int = 1
    evdev_code: str = "ABS_Y"
    raw_released: float = 1.0
    raw_pressed: float = -1.0
    invert: bool = False
    deadzone: float = 0.04
    sensitivity: float = 1.0
    smoothing_alpha: float = 0.30

    @classmethod
    def from_dict(cls, data: Dict[str, Any], default_index: int = 1) -> "PedalCalibration":
        return cls(
            axis_index=int(data.get("axis_index", default_index)),
            evdev_code=str(data.get("evdev_code", "ABS_Y")),
            raw_released=float(data.get("raw_released", 1.0)),
            raw_pressed=float(data.get("raw_pressed", -1.0)),
            invert=bool(data.get("invert", False)),
            deadzone=clamp(float(data.get("deadzone", 0.04)), 0.0, 0.95),
            sensitivity=max(0.1, float(data.get("sensitivity", 1.0))),
            smoothing_alpha=clamp(float(data.get("smoothing_alpha", 0.30)), 0.01, 1.0),
        )


@dataclass
class ButtonMapping:
    """Button index and event code configuration."""

    deadman_index: int = 0
    estop_index: int = 1
    estop_reset_index: int = 2
    reverse_enable_index: int = 4

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "ButtonMapping":
        return cls(
            deadman_index=int(data.get("deadman", {}).get("index", 0)),
            estop_index=int(data.get("estop", {}).get("index", 1)),
            estop_reset_index=int(data.get("estop_reset", {}).get("index", 2)),
            reverse_enable_index=int(data.get("reverse_enable", {}).get("index", 4)),
        )


@dataclass
class ProcessedInput:
    """Normalized and validated operator control snapshot."""

    steering: float = 0.0
    throttle: float = 0.0
    brake: float = 0.0
    steering_angle_deg: float = 0.0
    deadman_pressed: bool = False
    estop_pressed: bool = False
    estop_reset_pressed: bool = False
    reverse_requested: bool = False
    valid: bool = True
    error_reason: str = ""


def normalize_steering(raw_value: Any, cal: SteeringCalibration) -> Tuple[float, bool]:
    """Normalize raw steering wheel input to [-1.0 (left), +1.0 (right)]."""
    if not _is_valid_number(raw_value):
        return 0.0, False

    raw = float(raw_value)
    if cal.raw_max <= cal.raw_min:
        return 0.0, False

    center = clamp(cal.raw_center, cal.raw_min, cal.raw_max)
    if raw <= center:
        span = center - cal.raw_min
        norm = -(center - raw) / span if span > 1e-9 else 0.0
    else:
        span = cal.raw_max - center
        norm = (raw - center) / span if span > 1e-9 else 0.0

    norm = clamp(norm, -1.0, 1.0)
    if cal.invert:
        norm = -norm

    magnitude = abs(norm)
    if magnitude <= cal.deadzone:
        return 0.0, True

    rescaled = (magnitude - cal.deadzone) / (1.0 - cal.deadzone)
    shaped = clamp(rescaled, 0.0, 1.0) ** cal.sensitivity
    return math.copysign(shaped, norm), True


def normalize_pedal(raw_value: Any, cal: PedalCalibration) -> Tuple[float, bool]:
    """Normalize raw pedal input to [0.0 (released), 1.0 (fully pressed)]."""
    if not _is_valid_number(raw_value):
        return 0.0, False

    raw = float(raw_value)
    span = cal.raw_pressed - cal.raw_released
    if abs(span) < 1e-9:
        return 0.0, False

    ratio = clamp((raw - cal.raw_released) / span, 0.0, 1.0)
    if cal.invert:
        ratio = 1.0 - ratio

    if ratio <= cal.deadzone:
        return 0.0, True

    rescaled = (ratio - cal.deadzone) / (1.0 - cal.deadzone)
    shaped = clamp(rescaled, 0.0, 1.0) ** cal.sensitivity
    return clamp(shaped, 0.0, 1.0), True


@dataclass
class InputProcessor:
    """Stateful processor applying calibration, filtering, and button mapping."""

    steering_cal: SteeringCalibration = field(default_factory=SteeringCalibration)
    throttle_cal: PedalCalibration = field(default_factory=lambda: PedalCalibration(axis_index=1))
    brake_cal: PedalCalibration = field(default_factory=lambda: PedalCalibration(axis_index=2))
    buttons: ButtonMapping = field(default_factory=ButtonMapping)
    _prev_steering: Optional[float] = None
    _prev_throttle: Optional[float] = None
    _prev_brake: Optional[float] = None

    @classmethod
    def from_config(cls, config: Dict[str, Any]) -> "InputProcessor":
        g923 = config.get("g923", config)
        axes = g923.get("axes", {})
        return cls(
            steering_cal=SteeringCalibration.from_dict(axes.get("steering", {})),
            throttle_cal=PedalCalibration.from_dict(axes.get("accelerator", {}), default_index=1),
            brake_cal=PedalCalibration.from_dict(axes.get("brake", {}), default_index=2),
            buttons=ButtonMapping.from_dict(g923.get("buttons", {})),
        )

    def reset_filters(self) -> None:
        """Reset EMA smoothing history so stale values never bleed through."""
        self._prev_steering = None
        self._prev_throttle = None
        self._prev_brake = None

    def _ema(self, value: float, prev: Optional[float], alpha: float) -> float:
        if prev is None or alpha >= 1.0:
            return value
        return alpha * value + (1.0 - alpha) * prev

    def process_raw_axes(
        self,
        axes: Sequence[Any],
        buttons: Sequence[Any] = (),
    ) -> ProcessedInput:
        """Convert raw axis/button sequences into validated normalized controls."""
        req_max_idx = max(
            self.steering_cal.axis_index,
            self.throttle_cal.axis_index,
            self.brake_cal.axis_index,
        )
        if len(axes) <= req_max_idx:
            self.reset_filters()
            return ProcessedInput(
                valid=False,
                error_reason=f"Expected at least {req_max_idx + 1} axes, got {len(axes)}",
            )

        raw_steer = axes[self.steering_cal.axis_index]
        raw_throttle = axes[self.throttle_cal.axis_index]
        raw_brake = axes[self.brake_cal.axis_index]

        steer_norm, steer_ok = normalize_steering(raw_steer, self.steering_cal)
        throt_norm, throt_ok = normalize_pedal(raw_throttle, self.throttle_cal)
        brake_norm, brake_ok = normalize_pedal(raw_brake, self.brake_cal)

        if not (steer_ok and throt_ok and brake_ok):
            self.reset_filters()
            return ProcessedInput(
                valid=False,
                error_reason="Invalid or non-finite raw axis sample",
            )

        steer = clamp(
            self._ema(steer_norm, self._prev_steering, self.steering_cal.smoothing_alpha),
            -1.0,
            1.0,
        )
        throt = clamp(
            self._ema(throt_norm, self._prev_throttle, self.throttle_cal.smoothing_alpha),
            0.0,
            1.0,
        )
        brake = clamp(
            self._ema(brake_norm, self._prev_brake, self.brake_cal.smoothing_alpha),
            0.0,
            1.0,
        )
        self._prev_steering = steer
        self._prev_throttle = throt
        self._prev_brake = brake

        def _btn(idx: int) -> bool:
            if 0 <= idx < len(buttons):
                return bool(buttons[idx])
            return False

        return ProcessedInput(
            steering=steer,
            throttle=throt,
            brake=brake,
            steering_angle_deg=steer * self.steering_cal.max_wheel_angle_deg,
            deadman_pressed=_btn(self.buttons.deadman_index),
            estop_pressed=_btn(self.buttons.estop_index),
            estop_reset_pressed=_btn(self.buttons.estop_reset_index),
            reverse_requested=_btn(self.buttons.reverse_enable_index),
            valid=True,
        )
