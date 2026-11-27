"""Automated tests for Logitech G923 input normalization, deadzones, and device parsing."""

import math
import pytest

from icv_teleop.hardware_g923 import parse_proc_bus_input_devices
from icv_teleop.input_processing import (
    ButtonMapping,
    InputProcessor,
    PedalCalibration,
    SteeringCalibration,
    normalize_pedal,
    normalize_steering,
)


def test_steering_normalization_bounds_and_center():
    cal = SteeringCalibration(raw_min=-32768.0, raw_center=0.0, raw_max=32767.0, deadzone=0.0)
    left, ok_l = normalize_steering(-32768.0, cal)
    center, ok_c = normalize_steering(0.0, cal)
    right, ok_r = normalize_steering(32767.0, cal)

    assert ok_l and ok_c and ok_r
    assert left == pytest.approx(-1.0)
    assert center == pytest.approx(0.0)
    assert right == pytest.approx(1.0)


def test_steering_asymmetric_center_and_deadzone():
    cal = SteeringCalibration(
        raw_min=0.0, raw_center=500.0, raw_max=1000.0, deadzone=0.05, sensitivity=1.0
    )
    val_dz, ok = normalize_steering(515.0, cal)  # 3% < 5% deadzone
    assert ok
    assert val_dz == pytest.approx(0.0)

    val_left, _ = normalize_steering(0.0, cal)
    val_right, _ = normalize_steering(1000.0, cal)
    assert val_left == pytest.approx(-1.0)
    assert val_right == pytest.approx(1.0)


def test_accelerator_normalization_ros_and_evdev_ranges():
    # ROS sensor_msgs/Joy style: released=+1.0, pressed=-1.0
    cal_joy = PedalCalibration(axis_index=1, raw_released=1.0, raw_pressed=-1.0, deadzone=0.0)
    assert normalize_pedal(1.0, cal_joy) == (pytest.approx(0.0), True)
    assert normalize_pedal(0.0, cal_joy) == (pytest.approx(0.5), True)
    assert normalize_pedal(-1.0, cal_joy) == (pytest.approx(1.0), True)

    # Raw Linux evdev style: released=255, pressed=0
    cal_evdev = PedalCalibration(axis_index=1, raw_released=255.0, raw_pressed=0.0, deadzone=0.0)
    assert normalize_pedal(255.0, cal_evdev) == (pytest.approx(0.0), True)
    assert normalize_pedal(0.0, cal_evdev) == (pytest.approx(1.0), True)


def test_brake_normalization_and_deadzone():
    cal = PedalCalibration(axis_index=2, raw_released=0.0, raw_pressed=255.0, deadzone=0.05)
    assert normalize_pedal(5.0, cal) == (pytest.approx(0.0), True)
    val, ok = normalize_pedal(255.0, cal)
    assert ok
    assert val == pytest.approx(1.0)


def test_invalid_inputs_rejected_safely():
    cal_s = SteeringCalibration()
    cal_p = PedalCalibration()
    assert normalize_steering(math.nan, cal_s) == (0.0, False)
    assert normalize_steering(math.inf, cal_s) == (0.0, False)
    assert normalize_pedal(None, cal_p) == (0.0, False)
    assert normalize_pedal(float("nan"), cal_p) == (0.0, False)


def test_input_processor_pipeline_and_short_array():
    proc = InputProcessor(
        steering_cal=SteeringCalibration(axis_index=0, deadzone=0.0, smoothing_alpha=1.0),
        throttle_cal=PedalCalibration(axis_index=1, raw_released=1.0, raw_pressed=-1.0, deadzone=0.0, smoothing_alpha=1.0),
        brake_cal=PedalCalibration(axis_index=2, raw_released=1.0, raw_pressed=-1.0, deadzone=0.0, smoothing_alpha=1.0),
        buttons=ButtonMapping(deadman_index=0, estop_index=1),
    )
    bad = proc.process_raw_axes([0.0], [])
    assert not bad.valid

    good = proc.process_raw_axes([-16384.0, -1.0, 1.0], [1, 0])
    assert good.valid
    assert good.steering == pytest.approx(-0.5)
    assert good.throttle == pytest.approx(1.0)
    assert good.brake == pytest.approx(0.0)
    assert good.deadman_pressed is True
    assert good.estop_pressed is False


def test_proc_bus_input_parser_finds_g923():
    sample_proc = """I: Bus=0003 Vendor=046d Product=c266 Version=0111
N: Name="Logitech G923 Racing Wheel for PlayStation 4 and PC"
H: Handlers=event18 js0
"""
    devices = parse_proc_bus_input_devices(sample_proc)
    assert len(devices) == 1
    assert devices[0].vendor_id == "046d"
    assert devices[0].product_id == "c266"
    assert devices[0].event_path == "/dev/input/event18"
    assert devices[0].js_path == "/dev/input/js0"
