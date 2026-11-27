"""Simulated Logitech G923 steering wheel and pedal generator for hardware-free testing."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List, Tuple

from icv_teleop.input_processing import InputProcessor, clamp


SCENARIOS = ("manual", "slalom", "figure8", "accelerate_brake", "estop_test")


@dataclass
class SimulatedRawFrame:
    """Raw simulated axes and buttons matching the configured G923 layout."""

    axes: List[float]
    buttons: List[int]
    scenario: str
    elapsed_sec: float


class SimulatedWheel:
    """Generates realistic raw Logitech G923 axis/button frames for simulation mode."""

    def __init__(self, processor: InputProcessor, scenario: str = "slalom") -> None:
        self.processor = processor
        self.scenario = scenario if scenario in SCENARIOS else "slalom"
        self.manual_steering: float = 0.0   # [-1.0, 1.0]
        self.manual_throttle: float = 0.0   # [0.0, 1.0]
        self.manual_brake: float = 0.0      # [0.0, 1.0]
        self.manual_deadman: bool = False
        self.manual_estop: bool = False
        self.manual_reverse: bool = False

    def set_scenario(self, scenario: str) -> None:
        if scenario in SCENARIOS:
            self.scenario = scenario

    def _steering_to_raw(self, norm: float) -> float:
        cal = self.processor.steering_cal
        norm = clamp(norm, -1.0, 1.0)
        if cal.invert:
            norm = -norm
        if norm <= 0.0:
            return cal.raw_center + norm * (cal.raw_center - cal.raw_min)
        return cal.raw_center + norm * (cal.raw_max - cal.raw_center)

    @staticmethod
    def _pedal_to_raw(norm: float, released: float, pressed: float, invert: bool) -> float:
        norm = clamp(norm, 0.0, 1.0)
        if invert:
            norm = 1.0 - norm
        return released + norm * (pressed - released)

    def _sample_normalized(self, t: float) -> Tuple[float, float, float, bool, bool, bool]:
        if self.scenario == "manual":
            return (
                self.manual_steering,
                self.manual_throttle,
                self.manual_brake,
                self.manual_deadman,
                self.manual_estop,
                self.manual_reverse,
            )

        if self.scenario == "slalom":
            steer = 0.75 * math.sin(0.9 * t)
            throttle = 0.55 + 0.15 * math.sin(0.45 * t)
            brake = 0.0
            return steer, clamp(throttle, 0.0, 1.0), brake, True, False, False

        if self.scenario == "figure8":
            phase = t % 12.0
            steer = 0.85 if phase < 6.0 else -0.85
            throttle = 0.60
            brake = 0.0
            return steer, throttle, brake, True, False, False

        if self.scenario == "accelerate_brake":
            cycle = t % 8.0
            if cycle < 3.5:
                throttle = min(1.0, cycle / 2.5)
                brake = 0.0
            elif cycle < 5.5:
                throttle = 0.0
                brake = 0.0  # Coasting phase
            else:
                throttle = 0.0
                brake = 0.95  # Full brake phase
            return 0.0, throttle, brake, True, False, False

        # estop_test: accelerate smoothly, trigger E-stop at t >= 3.0 s
        cycle = t % 7.0
        estop = 3.0 <= cycle < 5.5
        return 0.25 * math.sin(t), 0.65, 0.0, True, estop, False

    def sample(self, elapsed_sec: float) -> SimulatedRawFrame:
        """Return a raw axis/button frame representing the current wheel state."""
        steer, throttle, brake, deadman, estop, reverse_req = self._sample_normalized(elapsed_sec)

        num_axes = max(
            4,
            self.processor.steering_cal.axis_index + 1,
            self.processor.throttle_cal.axis_index + 1,
            self.processor.brake_cal.axis_index + 1,
        )
        axes = [0.0] * num_axes
        axes[self.processor.steering_cal.axis_index] = self._steering_to_raw(steer)
        axes[self.processor.throttle_cal.axis_index] = self._pedal_to_raw(
            throttle,
            self.processor.throttle_cal.raw_released,
            self.processor.throttle_cal.raw_pressed,
            self.processor.throttle_cal.invert,
        )
        axes[self.processor.brake_cal.axis_index] = self._pedal_to_raw(
            brake,
            self.processor.brake_cal.raw_released,
            self.processor.brake_cal.raw_pressed,
            self.processor.brake_cal.invert,
        )

        num_btns = max(
            8,
            self.processor.buttons.deadman_index + 1,
            self.processor.buttons.estop_index + 1,
            self.processor.buttons.estop_reset_index + 1,
            self.processor.buttons.reverse_enable_index + 1,
        )
        buttons = [0] * num_btns
        buttons[self.processor.buttons.deadman_index] = 1 if deadman else 0
        buttons[self.processor.buttons.estop_index] = 1 if estop else 0
        buttons[self.processor.buttons.reverse_enable_index] = 1 if reverse_req else 0

        return SimulatedRawFrame(
            axes=axes,
            buttons=buttons,
            scenario=self.scenario,
            elapsed_sec=elapsed_sec,
        )
