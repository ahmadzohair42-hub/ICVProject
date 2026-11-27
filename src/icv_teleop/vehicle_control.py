"""Vehicle control law converting normalized steering/pedals into Limo Pro Twist commands."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Any, Dict

from .input_processing import ProcessedInput, clamp
from .safety import SafetyDecision


class DriveMode(str, Enum):
    """Supported AgileX Limo Pro chassis kinematic modes."""

    DIFFERENTIAL = "differential"
    ACKERMANN = "ackermann"


@dataclass
class VehicleLimits:
    """Velocity, steering, and acceleration limits."""

    max_linear_velocity_mps: float = 0.50
    max_reverse_velocity_mps: float = 0.25
    allow_reverse: bool = False
    max_angular_velocity_radps: float = 1.20
    max_steering_angle_rad: float = 0.488
    wheelbase_m: float = 0.20
    invert_steering_output: bool = False
    max_linear_accel_mps2: float = 0.80
    max_linear_decel_mps2: float = 1.50
    coast_decel_mps2: float = 0.80
    brake_decel_mps2: float = 2.50
    full_brake_threshold: float = 0.90
    max_angular_accel_radps2: float = 3.00

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "VehicleLimits":
        robot = data.get("robot", data)
        lim = robot.get("limits", robot)
        return cls(
            max_linear_velocity_mps=max(0.0, float(lim.get("max_linear_velocity_mps", 0.50))),
            max_reverse_velocity_mps=max(0.0, float(lim.get("max_reverse_velocity_mps", 0.25))),
            allow_reverse=bool(lim.get("allow_reverse", False)),
            max_angular_velocity_radps=max(0.0, float(lim.get("max_angular_velocity_radps", 1.20))),
            max_steering_angle_rad=max(0.0, float(lim.get("max_steering_angle_rad", 0.488))),
            wheelbase_m=max(0.05, float(lim.get("wheelbase_m", 0.20))),
            invert_steering_output=bool(lim.get("invert_steering_output", False)),
            max_linear_accel_mps2=max(0.05, float(lim.get("max_linear_accel_mps2", 0.80))),
            max_linear_decel_mps2=max(0.05, float(lim.get("max_linear_decel_mps2", 1.50))),
            coast_decel_mps2=max(0.05, float(lim.get("coast_decel_mps2", 0.80))),
            brake_decel_mps2=max(0.05, float(lim.get("brake_decel_mps2", 2.50))),
            full_brake_threshold=clamp(float(lim.get("full_brake_threshold", 0.90)), 0.5, 1.0),
            max_angular_accel_radps2=max(0.05, float(lim.get("max_angular_accel_radps2", 3.00))),
        )


@dataclass
class VelocityCommand:
    """Output velocity command matching geometry_msgs/Twist semantics."""

    linear_x: float
    angular_z: float
    drive_mode: DriveMode
    braking: bool = False
    zeroed_by_safety: bool = False


def _move_toward(current: float, target: float, max_delta: float) -> float:
    delta = target - current
    if abs(delta) <= max_delta:
        return target
    return current + (max_delta if delta > 0.0 else -max_delta)


class VehicleController:
    """Converts operator inputs and safety state into smooth, bounded Twist velocities."""

    def __init__(
        self,
        limits: VehicleLimits | None = None,
        drive_mode: DriveMode = DriveMode.DIFFERENTIAL,
    ) -> None:
        self.limits = limits or VehicleLimits()
        self.drive_mode = drive_mode
        self.current_linear_x: float = 0.0
        self.current_angular_z: float = 0.0

    @classmethod
    def from_config(cls, config: Dict[str, Any]) -> "VehicleController":
        robot = config.get("robot", config)
        raw_mode = str(robot.get("drive_mode", "differential")).lower()
        mode = DriveMode.ACKERMANN if raw_mode == "ackermann" else DriveMode.DIFFERENTIAL
        return cls(limits=VehicleLimits.from_dict(config), drive_mode=mode)

    def reset(self) -> None:
        """Immediately zero internal velocity state."""
        self.current_linear_x = 0.0
        self.current_angular_z = 0.0

    def compute_command(
        self,
        op_input: ProcessedInput,
        safety: SafetyDecision,
        dt: float,
    ) -> VelocityCommand:
        """Compute bounded linear.x and angular.z commands for the configured drive mode."""
        if not safety.motion_allowed or not op_input.valid:
            self.reset()
            return VelocityCommand(
                linear_x=0.0,
                angular_z=0.0,
                drive_mode=self.drive_mode,
                braking=False,
                zeroed_by_safety=True,
            )

        dt = clamp(float(dt), 0.001, 0.5)
        throttle = clamp(op_input.throttle, 0.0, 1.0)
        brake = clamp(op_input.brake, 0.0, 1.0)
        steering = clamp(op_input.steering, -1.0, 1.0)

        # Longitudinal control
        braking = brake > 0.0
        if brake >= self.limits.full_brake_threshold:
            self.current_linear_x = 0.0
        elif braking:
            decel = max(self.limits.coast_decel_mps2, self.limits.brake_decel_mps2 * brake)
            self.current_linear_x = _move_toward(self.current_linear_x, 0.0, decel * dt)
        elif throttle > 0.0:
            if (
                op_input.reverse_requested
                and self.limits.allow_reverse
                and self.current_linear_x <= 0.05
            ):
                target_v = -throttle * self.limits.max_reverse_velocity_mps
            else:
                target_v = throttle * self.limits.max_linear_velocity_mps

            accelerating = abs(target_v) > abs(self.current_linear_x)
            rate = (
                self.limits.max_linear_accel_mps2
                if accelerating
                else self.limits.max_linear_decel_mps2
            )
            self.current_linear_x = _move_toward(self.current_linear_x, target_v, rate * dt)
        else:
            # Gradually coast to stop when accelerator is released
            self.current_linear_x = _move_toward(
                self.current_linear_x, 0.0, self.limits.coast_decel_mps2 * dt
            )

        min_v = (
            -self.limits.max_reverse_velocity_mps if self.limits.allow_reverse else 0.0
        )
        self.current_linear_x = clamp(
            self.current_linear_x, min_v, self.limits.max_linear_velocity_mps
        )

        # Lateral / Steering control:
        # Normalized steering: -1.0 = left, +1.0 = right.
        # ROS REP-103 convention: +angular.z turns left (CCW), -angular.z turns right (CW).
        ang_limit = (
            self.limits.max_steering_angle_rad
            if self.drive_mode == DriveMode.ACKERMANN
            else self.limits.max_angular_velocity_radps
        )
        sign = 1.0 if self.limits.invert_steering_output else -1.0
        target_ang = sign * steering * ang_limit
        self.current_angular_z = _move_toward(
            self.current_angular_z,
            target_ang,
            self.limits.max_angular_accel_radps2 * dt,
        )
        self.current_angular_z = clamp(self.current_angular_z, -ang_limit, ang_limit)

        return VelocityCommand(
            linear_x=self.current_linear_x,
            angular_z=self.current_angular_z,
            drive_mode=self.drive_mode,
            braking=braking,
            zeroed_by_safety=False,
        )
