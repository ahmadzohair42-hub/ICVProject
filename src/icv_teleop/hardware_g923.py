"""Linux hardware discovery and input reader for Logitech G923 Racing Wheel."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
import re
from typing import Any, Dict, List, Optional, Sequence


@dataclass
class DetectedDevice:
    """Metadata for a discovered Linux input device."""

    name: str
    vendor_id: str
    product_id: str
    event_path: Optional[str] = None
    js_path: Optional[str] = None


@dataclass
class AxisSnapshot:
    """Current axis values and capabilities read from a device."""

    values: List[float] = field(default_factory=list)
    codes: List[str] = field(default_factory=list)
    mins: List[int] = field(default_factory=list)
    maxs: List[int] = field(default_factory=list)
    buttons: List[int] = field(default_factory=list)
    button_codes: List[str] = field(default_factory=list)


def parse_proc_bus_input_devices(text: str) -> List[DetectedDevice]:
    """Parse /proc/bus/input/devices content into DetectedDevice entries."""
    devices: List[DetectedDevice] = []
    for block in text.strip().split("\n\n"):
        if not block.strip():
            continue
        name = ""
        vendor = ""
        product = ""
        event_path = None
        js_path = None
        for line in block.splitlines():
            if line.startswith("N: Name="):
                name = line.split("=", 1)[1].strip().strip('"')
            elif line.startswith("I: "):
                m_v = re.search(r"Vendor=([0-9a-fA-F]+)", line)
                m_p = re.search(r"Product=([0-9a-fA-F]+)", line)
                if m_v:
                    vendor = m_v.group(1).lower()
                if m_p:
                    product = m_p.group(1).lower()
            elif line.startswith("H: Handlers="):
                handlers = line.split("=", 1)[1].split()
                for handler in handlers:
                    if handler.startswith("event"):
                        event_path = f"/dev/input/{handler}"
                    elif handler.startswith("js"):
                        js_path = f"/dev/input/{handler}"
        devices.append(
            DetectedDevice(
                name=name,
                vendor_id=vendor,
                product_id=product,
                event_path=event_path,
                js_path=js_path,
            )
        )
    return devices


def find_g923_devices(
    name_patterns: Sequence[str] = ("Logitech G923", "G923", "Logitech"),
    vendor_id: str = "046d",
    product_ids: Sequence[str] = ("c266", "c267", "c26e", "c26d"),
    proc_path: Path = Path("/proc/bus/input/devices"),
) -> List[DetectedDevice]:
    """Discover connected Logitech G923 devices from Linux proc input registry."""
    if not proc_path.is_file():
        return []
    text = proc_path.read_text(encoding="utf-8", errors="replace")
    all_devs = parse_proc_bus_input_devices(text)
    matches: List[DetectedDevice] = []
    pid_set = {pid.lower() for pid in product_ids}
    patterns = [p.lower() for p in name_patterns]

    for dev in all_devs:
        if not (dev.event_path or dev.js_path):
            continue
        is_vendor_match = dev.vendor_id == vendor_id.lower() and dev.product_id in pid_set
        is_name_match = any(pat in dev.name.lower() for pat in patterns)
        if is_vendor_match or is_name_match:
            matches.append(dev)
    return matches


class EvdevWheelReader:
    """Non-blocking Linux evdev reader for Logitech G923 axes and buttons."""

    def __init__(self, device_path: str) -> None:
        self.device_path = device_path
        self._device: Any = None
        self._abs_codes: List[int] = []
        self._abs_names: List[str] = []
        self._abs_mins: List[int] = []
        self._abs_maxs: List[int] = []
        self._abs_values: List[float] = []
        self._btn_codes: List[int] = []
        self._btn_names: List[str] = []
        self._btn_values: List[int] = []

    def open(self) -> None:
        """Open evdev device and enumerate absolute axes and buttons."""
        import evdev
        from evdev import ecodes

        self._device = evdev.InputDevice(self.device_path)
        caps = self._device.capabilities(verbose=False)

        self._abs_codes.clear()
        self._abs_names.clear()
        self._abs_mins.clear()
        self._abs_maxs.clear()
        self._abs_values.clear()

        for code, absinfo in caps.get(ecodes.EV_ABS, []):
            self._abs_codes.append(code)
            name = ecodes.ABS.get(code, f"ABS_{code}")
            if isinstance(name, (list, tuple)):
                name = name[0]
            self._abs_names.append(str(name))
            self._abs_mins.append(int(absinfo.min))
            self._abs_maxs.append(int(absinfo.max))
            self._abs_values.append(float(absinfo.value))

        self._btn_codes = list(caps.get(ecodes.EV_KEY, []))
        self._btn_names = []
        for code in self._btn_codes:
            bname = ecodes.BTN.get(code) or ecodes.KEY.get(code) or f"BTN_{code}"
            if isinstance(bname, (list, tuple)):
                bname = bname[0]
            self._btn_names.append(str(bname))
        active = set(self._device.active_keys())
        self._btn_values = [1 if code in active else 0 for code in self._btn_codes]

    def read_snapshot(self) -> AxisSnapshot:
        """Drain pending input events and return latest axes/buttons snapshot."""
        if self._device is None:
            raise RuntimeError("EvdevWheelReader is not open")

        from evdev import ecodes

        try:
            while True:
                event = self._device.read_one()
                if event is None:
                    break
                if event.type == ecodes.EV_ABS and event.code in self._abs_codes:
                    idx = self._abs_codes.index(event.code)
                    self._abs_values[idx] = float(event.value)
                elif event.type == ecodes.EV_KEY and event.code in self._btn_codes:
                    idx = self._btn_codes.index(event.code)
                    self._btn_values[idx] = 1 if event.value > 0 else 0
        except BlockingIOError:
            pass

        return AxisSnapshot(
            values=list(self._abs_values),
            codes=list(self._abs_names),
            mins=list(self._abs_mins),
            maxs=list(self._abs_maxs),
            buttons=list(self._btn_values),
            button_codes=list(self._btn_names),
        )

    def close(self) -> None:
        if self._device is not None:
            try:
                self._device.close()
            except Exception:
                pass
            self._device = None
