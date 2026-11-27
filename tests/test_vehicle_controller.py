"""Automated tests for VehicleController steering direction, limits, and drive modes."""

import pytest

from icv_teleop.input_processing import ProcessedInput
from icv_teleop.safety import SafetyDecision, SafetyState
from icv_teleop.vehicle_control import DriveMode, VehicleController, VehicleLimits


def _armed_decision() -> SafetyDecision:
    return SafetyDecision(
        motion_allowed=True,
        state=SafetyState.ARMED,
        reason="Armed",
        estop_active=False,
        disconnect_latched=False,
        timed_out=False,
        deadman_active=True,
    )


def test_steering_direction_left_and_right():
    limits = VehicleLimits(
        max_angular_velocity_radps=1.5,
        max_angular_accel_radps2=100.0,
    )
    ctrl = VehicleController(limits=limits, drive_mode=DriveMode.DIFFERENTIAL)
    armed = _armed_decision()

    # -1.0 steering = full left -> positive angular.z (ROS REP-103 CCW left turn)
    cmd_left = ctrl.compute_command(ProcessedInput(steering=-1.0, valid=True), armed, dt=0.1)
    assert cmd_left.angular_z > 0.0
    assert cmd_left.angular_z == pytest.approx(1.5)

    # +1.0 steering = full right -> negative angular.z (ROS REP-103 CW right turn)
    cmd_right = ctrl.compute_command(ProcessedInput(steering=1.0, valid=True), armed, dt=0.1)
    assert cmd_right.angular_z < 0.0
    assert cmd_right.angular_z == pytest.approx(-1.5)


def test_maximum_speed_and_steering_restrictions():
    limits = VehicleLimits(
        max_linear_velocity_mps=0.5,
        max_angular_velocity_radps=1.2,
        max_steering_angle_rad=0.45,
        max_linear_accel_mps2=10.0,
        max_angular_accel_radps2=20.0,
    )
    armed = _armed_decision()

    diff_ctrl = VehicleController(limits=limits, drive_mode=DriveMode.DIFFERENTIAL)
    for _ in range(20):
        cmd = diff_ctrl.compute_command(
            ProcessedInput(steering=1.0, throttle=1.0, brake=0.0, valid=True), armed, dt=0.1
        )
    assert cmd.linear_x <= 0.5 + 1e-9
    assert abs(cmd.angular_z) <= 1.2 + 1e-9

    ack_ctrl = VehicleController(limits=limits, drive_mode=DriveMode.ACKERMANN)
    for _ in range(20):
        ack_cmd = ack_ctrl.compute_command(
            ProcessedInput(steering=-1.0, throttle=1.0, brake=0.0, valid=True), armed, dt=0.1
        )
    assert ack_cmd.linear_x <= 0.5 + 1e-9
    assert ack_cmd.angular_z == pytest.approx(0.45)


def test_coast_and_full_brake_stop():
    limits = VehicleLimits(
        max_linear_velocity_mps=0.5,
        max_linear_accel_mps2=5.0,
        coast_decel_mps2=1.0,
        full_brake_threshold=0.9,
    )
    ctrl = VehicleController(limits=limits)
    armed = _armed_decision()

    # Accelerate
    cmd = ctrl.compute_command(ProcessedInput(throttle=1.0, valid=True), armed, dt=0.2)
    assert cmd.linear_x == pytest.approx(0.5)

    # Release accelerator -> gradual slowdown
    coast = ctrl.compute_command(ProcessedInput(throttle=0.0, brake=0.0, valid=True), armed, dt=0.2)
    assert 0.0 < coast.linear_x < 0.5

    # Full brake -> immediate zero velocity stop
    stopped = ctrl.compute_command(ProcessedInput(throttle=0.0, brake=1.0, valid=True), armed, dt=0.05)
    assert stopped.linear_x == pytest.approx(0.0)


def test_reverse_blocked_unless_explicitly_enabled():
    limits = VehicleLimits(allow_reverse=False, max_linear_accel_mps2=5.0)
    ctrl = VehicleController(limits=limits)
    cmd = ctrl.compute_command(
        ProcessedInput(throttle=1.0, reverse_requested=True, valid=True),
        _armed_decision(),
        dt=0.1,
    )
    assert cmd.linear_x >= 0.0
