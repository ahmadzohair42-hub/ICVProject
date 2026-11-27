"""Logitech G923 hardware inspection and interactive calibration utility."""

from __future__ import annotations

import argparse
from pathlib import Path
import time
from typing import Dict, List, Optional, Tuple

from .config_loader import load_yaml_config, resolve_config_path, save_yaml_config
from .hardware_g923 import AxisSnapshot, DetectedDevice, EvdevWheelReader, find_g923_devices


def _detect_most_active_axis(
    samples: List[List[float]],
) -> Optional[Tuple[int, float, float]]:
    """Return (axis_index, min_val, max_val) for the axis with the largest excursion."""
    if not samples or not samples[0]:
        return None
    num_axes = len(samples[0])
    best_idx = None
    best_span = 0.0
    best_min = 0.0
    best_max = 0.0
    for idx in range(num_axes):
        vals = [row[idx] for row in samples]
        lo, hi = min(vals), max(vals)
        span = hi - lo
        if span > best_span:
            best_span = span
            best_idx = idx
            best_min = lo
            best_max = hi
    if best_idx is None or best_span <= 1e-6:
        return None
    return best_idx, best_min, best_max


def _capture_window(reader: EvdevWheelReader, seconds: float = 3.5) -> Tuple[List[List[float]], List[List[int]]]:
    """Sample axes and buttons over a fixed time window while prompting the operator."""
    axis_samples: List[List[float]] = []
    btn_samples: List[List[int]] = []
    end_time = time.monotonic() + seconds
    while time.monotonic() < end_time:
        snap = reader.read_snapshot()
        axis_samples.append(snap.values)
        btn_samples.append(snap.buttons)
        time.sleep(0.02)
    return axis_samples, btn_samples


def _detect_pressed_button(btn_samples: List[List[int]]) -> Optional[int]:
    if not btn_samples or not btn_samples[0]:
        return None
    for row in btn_samples:
        for idx, val in enumerate(row):
            if val:
                return idx
    return None


def monitor_realtime(reader: EvdevWheelReader, duration_sec: float = 0.0) -> None:
    """Print live axis and button values in real time so user can inspect mappings."""
    print("Live Logitech G923 Axis & Button Monitor (Ctrl+C to stop)")
    start = time.monotonic()
    try:
        while duration_sec <= 0.0 or (time.monotonic() - start) < duration_sec:
            snap: AxisSnapshot = reader.read_snapshot()
            axes_str = " | ".join(
                f"[{i}] {code}: {val:8.2f}"
                for i, (code, val) in enumerate(zip(snap.codes, snap.values))
            )
            pressed = [
                f"[{i}]{code}"
                for i, (code, val) in enumerate(zip(snap.button_codes, snap.buttons))
                if val
            ]
            print(f"\rAxes: {axes_str} || Buttons: {pressed or 'none'}   ", end="", flush=True)
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    print("\nMonitor stopped.")


def run_interactive_calibration(
    reader: EvdevWheelReader,
    config_path: Path,
    config: Dict,
) -> Dict:
    """Guide operator through steering, accelerator, brake, and button calibration."""
    g923 = config.setdefault("g923", {})
    axes_cfg = g923.setdefault("axes", {})
    btn_cfg = g923.setdefault("buttons", {})

    print("\n=== Step 1: Steering Wheel Calibration ===")
    input("Center the steering wheel and press ENTER...")
    center_snap = reader.read_snapshot()
    print("Rotate steering wheel FULL LEFT, then FULL RIGHT within 4 seconds...")
    steer_samples, _ = _capture_window(reader, seconds=4.0)
    steer_res = _detect_most_active_axis(steer_samples)
    if steer_res is None:
        raise RuntimeError("No steering axis movement detected during calibration.")
    s_idx, s_min, s_max = steer_res
    s_center = center_snap.values[s_idx]
    s_code = center_snap.codes[s_idx]
    print(f"Detected Steering: axis[{s_idx}] ({s_code}) min={s_min}, center={s_center}, max={s_max}")

    print("\n=== Step 2: Accelerator Pedal Calibration ===")
    input("Release ALL pedals completely and press ENTER...")
    rest_snap = reader.read_snapshot()
    print("Press and release the ACCELERATOR pedal fully within 3.5 seconds...")
    accel_samples, _ = _capture_window(reader, seconds=3.5)
    accel_res = _detect_most_active_axis(accel_samples)
    if accel_res is None:
        raise RuntimeError("No accelerator axis movement detected.")
    a_idx, a_lo, a_hi = accel_res
    a_released = rest_snap.values[a_idx]
    a_pressed = a_lo if abs(a_lo - a_released) > abs(a_hi - a_released) else a_hi
    print(f"Detected Accelerator: axis[{a_idx}] ({rest_snap.codes[a_idx]}) released={a_released}, pressed={a_pressed}")

    print("\n=== Step 3: Brake Pedal Calibration ===")
    input("Release ALL pedals completely and press ENTER...")
    rest_snap = reader.read_snapshot()
    print("Press and release the BRAKE pedal fully within 3.5 seconds...")
    brake_samples, _ = _capture_window(reader, seconds=3.5)
    brake_res = _detect_most_active_axis(brake_samples)
    if brake_res is None:
        raise RuntimeError("No brake axis movement detected.")
    b_idx, b_lo, b_hi = brake_res
    b_released = rest_snap.values[b_idx]
    b_pressed = b_lo if abs(b_lo - b_released) > abs(b_hi - b_released) else b_hi
    print(f"Detected Brake: axis[{b_idx}] ({rest_snap.codes[b_idx]}) released={b_released}, pressed={b_pressed}")

    print("\n=== Step 4: Safety Buttons Calibration ===")
    print("Press your chosen DEAD-MAN enable button within 3 seconds...")
    _, dm_btns = _capture_window(reader, seconds=3.0)
    dm_idx = _detect_pressed_button(dm_btns)

    print("Press your chosen EMERGENCY STOP button within 3 seconds...")
    _, es_btns = _capture_window(reader, seconds=3.0)
    es_idx = _detect_pressed_button(es_btns)

    axes_cfg.setdefault("steering", {}).update(
        {
            "axis_index": int(s_idx),
            "evdev_code": s_code,
            "raw_min": float(s_min),
            "raw_center": float(s_center),
            "raw_max": float(s_max),
        }
    )
    axes_cfg.setdefault("accelerator", {}).update(
        {
            "axis_index": int(a_idx),
            "evdev_code": rest_snap.codes[a_idx],
            "raw_released": float(a_released),
            "raw_pressed": float(a_pressed),
        }
    )
    axes_cfg.setdefault("brake", {}).update(
        {
            "axis_index": int(b_idx),
            "evdev_code": rest_snap.codes[b_idx],
            "raw_released": float(b_released),
            "raw_pressed": float(b_pressed),
        }
    )
    if dm_idx is not None:
        btn_cfg.setdefault("deadman", {}).update(
            {"index": int(dm_idx), "evdev_code": rest_snap.button_codes[dm_idx]}
        )
    if es_idx is not None:
        btn_cfg.setdefault("estop", {}).update(
            {"index": int(es_idx), "evdev_code": rest_snap.button_codes[es_idx]}
        )

    g923["calibrated"] = True
    save_yaml_config(config_path, config)
    print(f"\nCalibration saved to {config_path} (calibrated: true).")
    return config


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Logitech G923 Hardware Inspector & Calibrator")
    parser.add_argument("--device", default="", help="Explicit /dev/input/eventX device path")
    parser.add_argument("--monitor", action="store_true", help="Display live raw axes and buttons")
    parser.add_argument("--config", default="", help="Path to g923_config.yaml")
    parser.add_argument("--list", action="store_true", help="List detected Logitech G923 devices")
    args = parser.parse_args(argv)

    config_path = resolve_config_path("g923_config.yaml", args.config or None)
    config = load_yaml_config("g923_config.yaml", str(config_path))
    g923_cfg = config.get("g923", {})

    devices: List[DetectedDevice] = find_g923_devices(
        name_patterns=g923_cfg.get("device_name_patterns", ["Logitech G923", "G923", "Logitech"]),
        vendor_id=g923_cfg.get("vendor_id", "046d"),
        product_ids=g923_cfg.get("product_ids", ["c266", "c267", "c26e", "c26d"]),
    )

    if args.list or not devices:
        print("=== Detected Logitech G923 Devices ===")
        if not devices:
            print("No Logitech G923 device detected via /proc/bus/input/devices.")
            print("Connect the wheel via USB and verify with `lsusb` and `ls /dev/input/`.")
            if not args.device:
                return 1
        else:
            for d in devices:
                print(
                    f"- {d.name} (Vendor={d.vendor_id}, Product={d.product_id}, "
                    f"event={d.event_path}, js={d.js_path})"
                )
        if args.list:
            return 0

    target_path = args.device or g923_cfg.get("preferred_device_path") or (
        devices[0].event_path if devices else ""
    )
    if not target_path:
        print("Error: Could not resolve an evdev event path for the G923.")
        return 1

    print(f"Opening input device: {target_path}")
    reader = EvdevWheelReader(target_path)
    try:
        reader.open()
        if args.monitor:
            monitor_realtime(reader)
        else:
            run_interactive_calibration(reader, config_path, config)
    except PermissionError:
        print(
            f"Permission denied opening {target_path}. Add your user to the 'input' group "
            "or install a udev rule for Logitech G923."
        )
        return 2
    finally:
        reader.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
