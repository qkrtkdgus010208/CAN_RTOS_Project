#!/usr/bin/env python3
"""
PXN V9 Gen2 USB HID Input Mapping and Monitoring Tool for NVIDIA Jetson.

Supports both Linux input interfaces:
  1. evdev  (/dev/input/event*) : Raw USB HID integer ranges from AbsInfo.
  2. joydev (/dev/input/js*)    : Standard 16-bit signed joystick interface
                                  (-32767..32767), accessible without root/input
                                  group on standard Ubuntu/Jetson udev setups.

Displays real-time raw axis values, rest baselines, observed min/max bounds,
polarity/direction classification, active held buttons (for 6-speed H-shifter
gear mapping), and button press/release logs.
"""

from __future__ import annotations

import argparse
import array
from collections import deque
from dataclasses import dataclass
from datetime import datetime
import fcntl
import glob
import json
import os
import selectors
import struct
import sys
import termios
import time
import tty
from typing import Dict, List, Optional, Tuple

try:
    import evdev
    from evdev import InputDevice, ecodes
except ImportError:
    print(
        "[ERROR] Required package 'evdev' is not installed.\n"
        "Install it in your active virtual environment with:\n"
        "  pip install evdev",
        file=sys.stderr,
    )
    sys.exit(1)


# Linux joystick.h ioctl constants and event flags for /dev/input/js* backend.
JSIOCGAXES = 0x80016A11
JSIOCGBUTTONS = 0x80016A12
JSIOCGNAME_64 = 0x80406A13
JSIOCGAXMAP = 0x80406A32
JSIOCGBTNMAP = 0x84006A34

JS_EVENT_BUTTON = 0x01
JS_EVENT_AXIS = 0x02
JS_EVENT_INIT = 0x80
JS_RAW_MIN = -32767
JS_RAW_MAX = 32767

# Built-in non-controller input device keywords.
IGNORED_NAME_KEYWORDS = (
    "hdmi",
    "hda",
    "gpio-keys",
    "power button",
    "sleep button",
    "lid switch",
    "video bus",
)

# Composite USB HID auxiliary endpoints exposed alongside racing wheels.
AUX_HID_SUFFIXES = (
    "keyboard",
    "mouse",
    "consumer control",
    "system control",
)

# Keywords used to recognize racing wheels and game controllers.
PREFERRED_NAME_KEYWORDS = (
    "pxn",
    "v9",
    "litestar",
    "wheel",
    "racing",
    "joystick",
    "gamepad",
    "controller",
    "xbox",
    "x-box",
    "shifter",
)


@dataclass
class SysfsDeviceInfo:
    """Metadata read from /sys/class/input without requiring /dev/input read access."""

    event_name: str
    dev_path: str
    name: str
    phys: str
    vendor_id: str
    product_id: str
    js_nodes: List[str]
    event_readable: bool
    js_readable: bool
    has_ev_abs: bool
    has_ev_key: bool

    @property
    def is_system_device(self) -> bool:
        lower_name = self.name.lower()
        return any(keyword in lower_name for keyword in IGNORED_NAME_KEYWORDS)

    @property
    def is_auxiliary_hid(self) -> bool:
        lower_name = self.name.lower().strip()
        if any(lower_name.endswith(suffix) for suffix in AUX_HID_SUFFIXES):
            if not self.has_ev_abs and not self.js_nodes:
                return True
        return False

    @property
    def is_primary_controller(self) -> bool:
        if self.is_system_device or self.is_auxiliary_hid:
            return False
        lower_name = self.name.lower()
        if any(keyword in lower_name for keyword in PREFERRED_NAME_KEYWORDS):
            return True
        if self.has_ev_abs or bool(self.js_nodes):
            return True
        return False


@dataclass
class AxisState:
    """Tracks hardware specification and runtime range for a single axis."""

    dev_node: str
    index: int
    code: int
    name: str
    hw_min: int
    hw_max: int
    hw_flat: int
    hw_fuzz: int
    rest_value: int
    current_value: int
    obs_min: int
    obs_max: int
    event_count: int = 0

    @property
    def hw_span(self) -> int:
        return self.hw_max - self.hw_min

    @property
    def hw_center(self) -> float:
        return (self.hw_min + self.hw_max) / 2.0

    def update(self, value: int, count_event: bool = True) -> None:
        self.current_value = value
        if value < self.obs_min:
            self.obs_min = value
        if value > self.obs_max:
            self.obs_max = value
        if count_event:
            self.event_count += 1

    def reset_baseline(self) -> None:
        self.rest_value = self.current_value

    def reset_minmax(self) -> None:
        self.obs_min = self.current_value
        self.obs_max = self.current_value
        self.event_count = 0

    def classify_polarity_and_ratio(self) -> Tuple[str, str, str]:
        """
        Infers axis polarity/type from hardware bounds and rest baseline.

        Returns:
            (mode_label, formatted_percentage, ascii_bar)
        """
        span = self.hw_span
        if span <= 0:
            return ("UNKNOWN", "N/A", "[          ]")

        # Hat / D-Pad switch axis (ABS_HAT0X / ABS_HAT0Y).
        if (self.hw_min == -1 and self.hw_max == 1) or self.name.startswith("ABS_HAT"):
            if self.current_value < 0:
                return ("HAT (Neg: L/Up)", "NEG (-)", "[<<<<<|     ]")
            if self.current_value > 0:
                return ("HAT (Pos: R/Dn)", "POS (+)", "[     |>>>>>]")
            return ("HAT (Center=0)", "ZERO(0)", "[     |     ]")

        rest_pos = (self.rest_value - self.hw_min) / float(span)

        # Case 1: Rest baseline sits near hardware minimum (normal unipolar pedal).
        if rest_pos <= 0.15:
            pct = ((self.current_value - self.hw_min) / float(span)) * 100.0
            pct = max(0.0, min(100.0, pct))
            filled = int(round((pct / 100.0) * 10))
            bar = "[" + ("#" * filled) + ("-" * (10 - filled)) + "]"
            return ("NORMAL (Min->Max)", f"{pct:5.1f}%", bar)

        # Case 2: Rest baseline sits near hardware maximum (inverted unipolar pedal).
        if rest_pos >= 0.85:
            pct = ((self.hw_max - self.current_value) / float(span)) * 100.0
            pct = max(0.0, min(100.0, pct))
            filled = int(round((pct / 100.0) * 10))
            bar = "[" + ("#" * filled) + ("-" * (10 - filled)) + "]"
            return ("INVERT (Max->Min)", f"{pct:5.1f}%", bar)

        # Case 3: Rest baseline sits near center (bipolar steering wheel or stick).
        half_span = span / 2.0
        norm = ((self.current_value - self.hw_center) / half_span) * 100.0
        norm = max(-100.0, min(100.0, norm))
        steps = int(round((abs(norm) / 100.0) * 5))
        if norm < -0.5:
            left = ("-" * (5 - steps)) + ("<" * steps)
            bar = f"[{left}|-----]"
        elif norm > 0.5:
            right = (">" * steps) + ("-" * (5 - steps))
            bar = f"[-----|{right}]"
        else:
            bar = "[-----|-----]"
        return ("CENTER (L-/R+)", f"{norm:+6.1f}%", bar)


@dataclass
class ButtonState:
    """Tracks press state and activation count for a single button or gear switch."""

    dev_node: str
    index: int
    code: int
    name: str
    is_pressed: bool = False
    press_count: int = 0
    last_changed_ts: float = 0.0


class JoydevReader:
    """Non-blocking reader for Linux /dev/input/js* joystick character devices."""

    def __init__(self, dev_path: str, sys_info: Optional[SysfsDeviceInfo] = None) -> None:
        self.path = dev_path
        self.sys_info = sys_info
        self.fd = os.open(dev_path, os.O_RDONLY | os.O_NONBLOCK)

        name_buf = array.array("B", [0] * 64)
        try:
            fcntl.ioctl(self.fd, JSIOCGNAME_64, name_buf)
            self.name = name_buf.tobytes().split(b"\x00", 1)[0].decode("utf-8", "replace")
        except OSError:
            self.name = sys_info.name if sys_info else "Unknown Joystick"

        axes_buf = array.array("B", [0])
        fcntl.ioctl(self.fd, JSIOCGAXES, axes_buf)
        self.num_axes = int(axes_buf[0])

        btns_buf = array.array("B", [0])
        fcntl.ioctl(self.fd, JSIOCGBUTTONS, btns_buf)
        self.num_buttons = int(btns_buf[0])

        axmap_buf = array.array("B", [0] * 0x40)
        try:
            fcntl.ioctl(self.fd, JSIOCGAXMAP, axmap_buf)
            self.axis_codes = [int(axmap_buf[i]) for i in range(self.num_axes)]
        except OSError:
            self.axis_codes = list(range(self.num_axes))

        btnmap_buf = array.array("H", [0] * 0x200)
        try:
            fcntl.ioctl(self.fd, JSIOCGBTNMAP, btnmap_buf)
            self.button_codes = [int(btnmap_buf[i]) for i in range(self.num_buttons)]
        except OSError:
            self.button_codes = [288 + i for i in range(self.num_buttons)]

    def fileno(self) -> int:
        return self.fd

    def read_events(self) -> List[Tuple[int, int, int, int]]:
        """Returns list of (timestamp_ms, value, event_type, index) tuples."""
        items: List[Tuple[int, int, int, int]] = []
        while True:
            try:
                raw = os.read(self.fd, 8)
                if len(raw) < 8:
                    break
                ts_ms, value, ev_type, number = struct.unpack("IhBB", raw)
                items.append((ts_ms, value, ev_type, number))
            except BlockingIOError:
                break
        return items

    def close(self) -> None:
        if self.fd >= 0:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = -1


class RawTerminalGuard:
    """Puts stdin into cbreak mode so single-key shortcuts work without Enter."""

    def __init__(self) -> None:
        self.fd: Optional[int] = None
        self.old_settings: Optional[list] = None

    def __enter__(self) -> "RawTerminalGuard":
        if sys.stdin.isatty():
            try:
                self.fd = sys.stdin.fileno()
                self.old_settings = termios.tcgetattr(self.fd)
                tty.setcbreak(self.fd)
            except termios.error:
                self.fd = None
                self.old_settings = None
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        if self.fd is not None and self.old_settings is not None:
            try:
                termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_settings)
            except termios.error:
                pass


def _read_sysfs_text(path: str, default: str = "") -> str:
    try:
        with open(path, "r", encoding="utf-8") as fp:
            return fp.read().strip()
    except OSError:
        return default


def resolve_axis_name(code: int) -> str:
    raw = ecodes.ABS.get(code, f"ABS_{code}")
    if isinstance(raw, (list, tuple)):
        return "/".join(str(item) for item in raw)
    return str(raw)


def resolve_button_name(code: int) -> str:
    raw = ecodes.BTN.get(code) or ecodes.KEY.get(code)
    if raw is None:
        return f"BTN_RAW_{code}"
    if isinstance(raw, (list, tuple)):
        # Prefer the specific name (e.g. BTN_TRIGGER or BTN_TRIGGER_HAPPY1).
        return str(raw[-1])
    return str(raw)


def scan_sysfs_input_devices() -> List[SysfsDeviceInfo]:
    """Enumerates /sys/class/input/event* nodes without needing /dev/input permissions."""
    results: List[SysfsDeviceInfo] = []
    sysfs_paths = sorted(
        glob.glob("/sys/class/input/event*"),
        key=lambda p: int(os.path.basename(p).replace("event", "") or -1),
    )

    for sys_path in sysfs_paths:
        event_name = os.path.basename(sys_path)
        dev_path = f"/dev/input/{event_name}"
        dev_dir = os.path.join(sys_path, "device")

        name = _read_sysfs_text(os.path.join(dev_dir, "name"), "Unknown")
        phys = _read_sysfs_text(os.path.join(dev_dir, "phys"), "")
        vendor_id = _read_sysfs_text(os.path.join(dev_dir, "id", "vendor"), "0000")
        product_id = _read_sysfs_text(os.path.join(dev_dir, "id", "product"), "0000")
        ev_mask_hex = _read_sysfs_text(os.path.join(dev_dir, "capabilities", "ev"), "0")

        try:
            ev_mask = int(ev_mask_hex.split()[-1], 16)
        except ValueError:
            ev_mask = 0

        has_ev_key = bool(ev_mask & (1 << ecodes.EV_KEY))
        has_ev_abs = bool(ev_mask & (1 << ecodes.EV_ABS))

        js_dirs = sorted(glob.glob(os.path.join(dev_dir, "js*")))
        js_nodes = [f"/dev/input/{os.path.basename(p)}" for p in js_dirs]

        event_readable = os.access(dev_path, os.R_OK)
        js_readable = any(os.access(j, os.R_OK) for j in js_nodes)

        results.append(
            SysfsDeviceInfo(
                event_name=event_name,
                dev_path=dev_path,
                name=name,
                phys=phys,
                vendor_id=vendor_id,
                product_id=product_id,
                js_nodes=js_nodes,
                event_readable=event_readable,
                js_readable=js_readable,
                has_ev_abs=has_ev_abs,
                has_ev_key=has_ev_key,
            )
        )

    return results


def print_device_inventory(devices: List[SysfsDeviceInfo]) -> None:
    print("=" * 100)
    print("Detected Linux Input Devices (/dev/input/event* and /dev/input/js*)")
    print("=" * 100)
    if not devices:
        print("No /sys/class/input/event* devices found.")
        return

    header = (
        f"{'Event Node':<18} {'JS Node':<14} {'VID:PID':<10} "
        f"{'evdev/js Perm':<15} {'Caps':<9} {'Name'}"
    )
    print(header)
    print("-" * 100)
    for info in devices:
        js_str = ",".join(os.path.basename(j) for j in info.js_nodes) or "-"
        vid_pid = f"{info.vendor_id}:{info.product_id}"
        ev_perm = "OK" if info.event_readable else "DENIED"
        js_perm = ("OK" if info.js_readable else "DENIED") if info.js_nodes else "-"
        perm_str = f"{ev_perm}/{js_perm}"
        caps = []
        if info.has_ev_abs:
            caps.append("ABS")
        if info.has_ev_key:
            caps.append("KEY")
        cap_str = "+".join(caps) if caps else "-"

        if info.is_primary_controller:
            role_tag = " [PRIMARY WHEEL/CONTROLLER]"
        elif info.is_auxiliary_hid:
            role_tag = " [AUX-HID]"
        else:
            role_tag = ""

        print(
            f"{info.dev_path:<18} {js_str:<14} {vid_pid:<10} "
            f"{perm_str:<15} {cap_str:<9} {info.name}{role_tag}"
        )
    print("=" * 100)


def print_permission_guidance(target_devices: List[SysfsDeviceInfo]) -> None:
    python_bin = sys.executable
    script_path = os.path.abspath(__file__)
    print("\n[PERMISSION ERROR] Read access denied for requested controller node(s):")
    for info in target_devices:
        print(f"  - {info.dev_path} ({info.name}, VID:PID={info.vendor_id}:{info.product_id})")
    print("\nFix Option 1 (Recommended permanent fix - add user to 'input' group):")
    print("  sudo usermod -aG input $USER")
    print("  # Re-login (or run 'newgrp input') for group changes to take effect.")
    print("\nFix Option 2 (Immediate run with virtualenv Python under sudo):")
    print(f"  sudo {python_bin} {script_path} --backend evdev")


def print_no_controller_guidance(all_devices: List[SysfsDeviceInfo]) -> None:
    print("\n[NO CONTROLLER DETECTED] PXN V9 Gen2 was not found on USB /dev/input.")
    print_device_inventory(all_devices)
    print("\nTroubleshooting Checklist:")
    print("  1. Connect the pedals and 6-speed H-shifter to the back of the wheel base FIRST.")
    print("  2. Plug the main USB cable from the wheel base into the Jetson USB port.")
    print("  3. Verify USB enumeration in terminal:")
    print("       lsusb")
    print("       ls -la /dev/input/by-id/ /dev/input/js* /dev/input/event*")
    print("  4. Check PXN V9 Gen2 Input Mode (MODE button on the wheel):")
    print("       - Hold 'MODE' button for 3 seconds to toggle between D-Input and X-Input.")
    print("       - Red LED (steady)    : D-Input mode (Required for 3 pedals + 6-speed H-shifter).")
    print("       - Purple LED (steady) : X-Input mode (Xbox gamepad emulation).")
    print("  5. Run with '--wait' to automatically start as soon as the USB cable is plugged in.")


class WheelInputMonitor:
    """Unified state tracker and terminal UI renderer for evdev and joydev backends."""

    def __init__(
        self,
        backend_name: str,
        evdev_devices: List[InputDevice],
        joydev_devices: List[JoydevReader],
        sysfs_map: Dict[str, SysfsDeviceInfo],
        mode: str = "dashboard",
        fallback_note: str = "",
    ) -> None:
        self.backend_name = backend_name
        self.evdev_devices = evdev_devices
        self.joydev_devices = joydev_devices
        self.sysfs_map = sysfs_map
        self.mode = mode
        self.fallback_note = fallback_note

        total_devs = len(evdev_devices) + len(joydev_devices)
        self.multi_device = total_devs > 1

        self.axes: Dict[Tuple[str, int], AxisState] = {}
        self.buttons: Dict[Tuple[str, int], ButtonState] = {}
        self.recent_events: deque[str] = deque(maxlen=8)
        self.status_banner: str = (
            "Center steering wheel & release all pedals, then press 'b' to capture Rest Baseline."
        )

        if self.backend_name == "evdev":
            self._init_evdev()
        else:
            self._init_joydev()

    def _init_evdev(self) -> None:
        for dev in self.evdev_devices:
            dev_node = os.path.basename(dev.path)
            caps = dev.capabilities(absinfo=True)

            for idx, (code, absinfo) in enumerate(caps.get(ecodes.EV_ABS, [])):
                init_val = int(absinfo.value)
                self.axes[(dev.path, idx)] = AxisState(
                    dev_node=dev_node,
                    index=idx,
                    code=int(code),
                    name=resolve_axis_name(int(code)),
                    hw_min=int(absinfo.min),
                    hw_max=int(absinfo.max),
                    hw_flat=int(absinfo.flat),
                    hw_fuzz=int(absinfo.fuzz),
                    rest_value=init_val,
                    current_value=init_val,
                    obs_min=init_val,
                    obs_max=init_val,
                )

            active_keys = set(dev.active_keys())
            for idx, code in enumerate(caps.get(ecodes.EV_KEY, [])):
                is_down = code in active_keys
                self.buttons[(dev.path, idx)] = ButtonState(
                    dev_node=dev_node,
                    index=idx,
                    code=int(code),
                    name=resolve_button_name(int(code)),
                    is_pressed=is_down,
                    press_count=1 if is_down else 0,
                )

    def _init_joydev(self) -> None:
        for jdev in self.joydev_devices:
            dev_node = os.path.basename(jdev.path)
            for idx, code in enumerate(jdev.axis_codes):
                self.axes[(jdev.path, idx)] = AxisState(
                    dev_node=dev_node,
                    index=idx,
                    code=code,
                    name=resolve_axis_name(code),
                    hw_min=JS_RAW_MIN,
                    hw_max=JS_RAW_MAX,
                    hw_flat=0,
                    hw_fuzz=0,
                    rest_value=0,
                    current_value=0,
                    obs_min=0,
                    obs_max=0,
                )

            for idx, code in enumerate(jdev.button_codes):
                self.buttons[(jdev.path, idx)] = ButtonState(
                    dev_node=dev_node,
                    index=idx,
                    code=code,
                    name=resolve_button_name(code),
                    is_pressed=False,
                    press_count=0,
                )

            # Drain initial synthetic state burst (JS_EVENT_INIT) emitted upon open().
            for ts_ms, val, ev_type, number in jdev.read_events():
                is_init = bool(ev_type & JS_EVENT_INIT)
                base_type = ev_type & ~JS_EVENT_INIT
                if base_type == JS_EVENT_AXIS and (jdev.path, number) in self.axes:
                    axis = self.axes[(jdev.path, number)]
                    if is_init:
                        axis.rest_value = val
                        axis.current_value = val
                        axis.obs_min = val
                        axis.obs_max = val
                    else:
                        axis.update(val, count_event=True)
                elif base_type == JS_EVENT_BUTTON and (jdev.path, number) in self.buttons:
                    btn = self.buttons[(jdev.path, number)]
                    btn.is_pressed = bool(val)
                    if not is_init and val:
                        btn.press_count += 1

    def reset_all_baselines(self) -> None:
        for axis in self.axes.values():
            axis.reset_baseline()
        self.status_banner = (
            f"[{datetime.now().strftime('%H:%M:%S')}] Rest baseline set to current positions."
        )

    def reset_all_minmax(self) -> None:
        for axis in self.axes.values():
            axis.reset_minmax()
        self.status_banner = (
            f"[{datetime.now().strftime('%H:%M:%S')}] Observed Min/Max history cleared."
        )

    def handle_evdev_event(self, dev: InputDevice, event: evdev.InputEvent) -> bool:
        ts_str = datetime.fromtimestamp(event.timestamp()).strftime("%H:%M:%S.%f")[:-3]
        dev_prefix = f"[{os.path.basename(dev.path)}] " if self.multi_device else ""

        if event.type == ecodes.EV_ABS:
            target_axis: Optional[AxisState] = None
            for (dpath, _), ax in self.axes.items():
                if dpath == dev.path and ax.code == event.code:
                    target_axis = ax
                    break
            if target_axis is None:
                new_idx = sum(1 for (dp, _) in self.axes if dp == dev.path)
                target_axis = AxisState(
                    dev_node=os.path.basename(dev.path),
                    index=new_idx,
                    code=int(event.code),
                    name=resolve_axis_name(int(event.code)),
                    hw_min=int(event.value),
                    hw_max=int(event.value),
                    hw_flat=0,
                    hw_fuzz=0,
                    rest_value=int(event.value),
                    current_value=int(event.value),
                    obs_min=int(event.value),
                    obs_max=int(event.value),
                )
                self.axes[(dev.path, new_idx)] = target_axis

            target_axis.update(int(event.value), count_event=True)
            if self.mode == "stream":
                mode_label, pct_str, _ = target_axis.classify_polarity_and_ratio()
                print(
                    f"[{ts_str}] {dev_prefix}AXIS #{target_axis.index:<2d} "
                    f"(code={target_axis.code:<2d} {target_axis.name:<12}) "
                    f"raw={target_axis.current_value:<7d} rest={target_axis.rest_value:<7d} "
                    f"obs=[{target_axis.obs_min}..{target_axis.obs_max}] {pct_str} ({mode_label})"
                )
            return False

        if event.type == ecodes.EV_KEY and event.value in (0, 1):
            target_btn: Optional[ButtonState] = None
            for (dpath, _), bt in self.buttons.items():
                if dpath == dev.path and bt.code == event.code:
                    target_btn = bt
                    break
            if target_btn is None:
                new_idx = sum(1 for (dp, _) in self.buttons if dp == dev.path)
                target_btn = ButtonState(
                    dev_node=os.path.basename(dev.path),
                    index=new_idx,
                    code=int(event.code),
                    name=resolve_button_name(int(event.code)),
                )
                self.buttons[(dev.path, new_idx)] = target_btn

            return self._record_button_transition(
                target_btn, bool(event.value == 1), ts_str, dev_prefix
            )

        return False

    def handle_joydev_events(self, jdev: JoydevReader) -> Tuple[bool, bool]:
        """Returns (any_event, force_immediate_render)."""
        any_event = False
        force_render = False
        dev_prefix = f"[{os.path.basename(jdev.path)}] " if self.multi_device else ""

        for _, val, ev_type, number in jdev.read_events():
            is_init = bool(ev_type & JS_EVENT_INIT)
            base_type = ev_type & ~JS_EVENT_INIT
            ts_str = datetime.now().strftime("%H:%M:%S.%f")[:-3]

            if base_type == JS_EVENT_AXIS and (jdev.path, number) in self.axes:
                axis = self.axes[(jdev.path, number)]
                if is_init:
                    axis.rest_value = val
                    axis.update(val, count_event=False)
                else:
                    axis.update(val, count_event=True)
                    any_event = True
                    if self.mode == "stream":
                        mode_label, pct_str, _ = axis.classify_polarity_and_ratio()
                        print(
                            f"[{ts_str}] {dev_prefix}AXIS #{axis.index:<2d} "
                            f"(code={axis.code:<2d} {axis.name:<12}) "
                            f"raw={axis.current_value:<7d} rest={axis.rest_value:<7d} "
                            f"obs=[{axis.obs_min}..{axis.obs_max}] {pct_str} ({mode_label})"
                        )

            elif base_type == JS_EVENT_BUTTON and (jdev.path, number) in self.buttons:
                btn = self.buttons[(jdev.path, number)]
                if is_init:
                    btn.is_pressed = bool(val)
                else:
                    any_event = True
                    if self._record_button_transition(btn, bool(val), ts_str, dev_prefix):
                        force_render = True

        return any_event, force_render

    def _record_button_transition(
        self, btn: ButtonState, is_down: bool, ts_str: str, dev_prefix: str
    ) -> bool:
        btn.is_pressed = is_down
        btn.last_changed_ts = time.time()
        if is_down:
            btn.press_count += 1

        state_text = "PRESSED (1)" if is_down else "RELEASED(0)"
        log_line = (
            f"[{ts_str}] {dev_prefix}Btn #{btn.index:<2d} "
            f"(evdev={btn.code:<3d} | {btn.name:<20}) -> {state_text}"
        )
        self.recent_events.appendleft(log_line)

        if self.mode == "stream":
            print(f"[{ts_str}] {dev_prefix}BUTTON #{btn.index:<2d} (evdev={btn.code:<3d} {btn.name:<20}) -> {state_text}")
        return True

    def save_snapshot(self, output_path: str) -> str:
        payload = {
            "captured_at": datetime.now().isoformat(timespec="seconds"),
            "backend": self.backend_name,
            "devices": [],
            "axes": [],
            "buttons_observed": [],
        }

        if self.backend_name == "evdev":
            for dev in self.evdev_devices:
                sys_info = self.sysfs_map.get(dev.path)
                payload["devices"].append(
                    {
                        "path": dev.path,
                        "name": dev.name,
                        "phys": dev.phys,
                        "vendor_id": f"{dev.info.vendor:04x}",
                        "product_id": f"{dev.info.product:04x}",
                        "js_nodes": sys_info.js_nodes if sys_info else [],
                    }
                )
        else:
            for jdev in self.joydev_devices:
                s_info = jdev.sys_info
                payload["devices"].append(
                    {
                        "path": jdev.path,
                        "event_path": s_info.dev_path if s_info else None,
                        "name": jdev.name,
                        "vendor_id": s_info.vendor_id if s_info else "unknown",
                        "product_id": s_info.product_id if s_info else "unknown",
                    }
                )

        for axis in sorted(self.axes.values(), key=lambda a: (a.dev_node, a.index)):
            mode_label, _, _ = axis.classify_polarity_and_ratio()
            payload["axes"].append(
                {
                    "device": axis.dev_node,
                    "axis_index": axis.index,
                    "evdev_code": axis.code,
                    "axis_name": axis.name,
                    "hw_min": axis.hw_min,
                    "hw_max": axis.hw_max,
                    "hw_center": axis.hw_center,
                    "rest_value": axis.rest_value,
                    "observed_min": axis.obs_min,
                    "observed_max": axis.obs_max,
                    "inferred_mode": mode_label,
                    "event_count": axis.event_count,
                }
            )

        for btn in sorted(self.buttons.values(), key=lambda b: (b.dev_node, b.index)):
            if btn.press_count > 0 or btn.is_pressed:
                payload["buttons_observed"].append(
                    {
                        "device": btn.dev_node,
                        "button_index": btn.index,
                        "evdev_code": btn.code,
                        "button_name": btn.name,
                        "press_count": btn.press_count,
                    }
                )

        abs_out = os.path.abspath(output_path)
        os.makedirs(os.path.dirname(abs_out), exist_ok=True)
        with open(abs_out, "w", encoding="utf-8") as fp:
            json.dump(payload, fp, indent=2, ensure_ascii=True)

        self.status_banner = (
            f"[{datetime.now().strftime('%H:%M:%S')}] Snapshot saved to: {abs_out}"
        )
        return abs_out

    def render_dashboard(self) -> None:
        lines: List[str] = []
        lines.append("=" * 110)
        lines.append(
            f"PXN V9 Gen2 HID Input Monitor | Backend: {self.backend_name.upper()}"
        )
        lines.append("-" * 110)

        if self.backend_name == "evdev":
            for dev in self.evdev_devices:
                sys_info = self.sysfs_map.get(dev.path)
                js_str = ",".join(sys_info.js_nodes) if (sys_info and sys_info.js_nodes) else "none"
                lines.append(
                    f"Device : {dev.path} (js: {js_str}) | Name: {dev.name} | "
                    f"VID:PID={dev.info.vendor:04x}:{dev.info.product:04x}"
                )
        else:
            for jdev in self.joydev_devices:
                s_info = jdev.sys_info
                ev_str = s_info.dev_path if s_info else "unknown"
                vid_pid = f"{s_info.vendor_id}:{s_info.product_id}" if s_info else "unknown"
                lines.append(
                    f"Device : {jdev.path} (event: {ev_str}) | Name: {jdev.name} | "
                    f"VID:PID={vid_pid} |Axes={jdev.num_axes}, Buttons={jdev.num_buttons}|"
                )

        if self.fallback_note:
            lines.append(f"Notice : {self.fallback_note}")

        lines.append(
            "Keys   : [b] Set Rest Baseline  [c] Clear Obs Min/Max  "
            "[s] Save JSON Snapshot  [q / Ctrl+C] Quit & Summary"
        )
        lines.append(f"Status : {self.status_banner}")
        lines.append("=" * 110)

        # Section 1: Axes Table
        lines.append(
            f"{'Idx(Code)':<11} {'Kernel Name':<13} {'Current':>8} {'Rest(Init)':>10} "
            f"{'Obs Min':>8} {'Obs Max':>8} {'HW Range':>16} {'Est. Ratio':>10} {'Visual / Polarity'}"
        )
        lines.append("-" * 110)

        if not self.axes:
            lines.append("  (No axes reported by this device)")
        else:
            for axis in sorted(self.axes.values(), key=lambda a: (a.dev_node, a.index)):
                mode_label, pct_str, bar = axis.classify_polarity_and_ratio()
                moved_flag = "*" if axis.event_count > 0 else " "
                id_col = f"{moved_flag}#{axis.index:<2d}({axis.code:>2d})"
                hw_range = f"[{axis.hw_min}..{axis.hw_max}]"
                lines.append(
                    f"{id_col:<11} {axis.name:<13} {axis.current_value:>8d} "
                    f"{axis.rest_value:>10d} {axis.obs_min:>8d} {axis.obs_max:>8d} "
                    f"{hw_range:>16} {pct_str:>10} {bar} {mode_label}"
                )

        lines.append("-" * 110)

        # Section 2: Active / Held Buttons (H-Shifter gears stay HELD while engaged)
        held_buttons = [
            b for b in sorted(self.buttons.values(), key=lambda x: (x.dev_node, x.index))
            if b.is_pressed
        ]
        lines.append(
            f"Active / Held Buttons ({len(held_buttons)}) "
            "[6-Speed H-Shifter gear stays HELD here while engaged in 1st-6th or R]:"
        )
        if held_buttons:
            for btn in held_buttons:
                dev_tag = f"[{btn.dev_node}] " if self.multi_device else ""
                lines.append(
                    f"  >> {dev_tag}Btn #{btn.index:<2d} | evdev Code {btn.code:<3d} | {btn.name:<22} [HELD]"
                )
        else:
            lines.append("  (None - Neutral / No buttons pressed)")

        lines.append("-" * 110)

        # Section 3: Recent Button Transitions
        lines.append("Recent Button & Shifter Events (Latest first):")
        if self.recent_events:
            for entry in self.recent_events:
                lines.append(f"  {entry}")
        else:
            lines.append("  (Press any wheel button, paddle shifter, or shift into gear)")

        lines.append("=" * 110)

        output = "\033[H" + "\n".join(f"{line}\033[K" for line in lines) + "\033[J"
        sys.stdout.write(output)
        sys.stdout.flush()

    def print_final_summary(self) -> None:
        print("\n" + "=" * 110)
        print(f"Final PXN V9 Gen2 Signal Mapping Summary (Backend: {self.backend_name})")
        print("=" * 110)

        print("\n[1] Axis Mapping & Raw Range Summary:")
        print(
            f"{'Moved':<6} {'Axis Idx':<9} {'evdev Code':<11} {'Name':<14} "
            f"{'Rest(Init)':>10} {'Obs Min':>9} {'Obs Max':>9} {'HW Range':>16}  {'Polarity'}"
        )
        print("-" * 110)
        for axis in sorted(self.axes.values(), key=lambda a: (a.dev_node, a.index)):
            mode_label, _, _ = axis.classify_polarity_and_ratio()
            moved = "YES" if axis.event_count > 0 else "no"
            hw_str = f"[{axis.hw_min}..{axis.hw_max}]"
            print(
                f"{moved:<6} #{axis.index:<8d} {axis.code:<11d} {axis.name:<14} "
                f"{axis.rest_value:>10d} {axis.obs_min:>9d} {axis.obs_max:>9d} "
                f"{hw_str:>16}  {mode_label}"
            )

        print("\n[2] Observed Buttons, Paddles & H-Shifter Gears (Pressed >= 1 time):")
        observed_btns = [
            b for b in sorted(self.buttons.values(), key=lambda x: (x.dev_node, x.index))
            if b.press_count > 0
        ]
        if not observed_btns:
            print("  No button presses were recorded during this session.")
        else:
            print(f"{'Btn Idx':<10} {'evdev Code':<12} {'Kernel Name':<24} {'Press Count':>12}")
            print("-" * 64)
            for btn in observed_btns:
                print(
                    f"#{btn.index:<9d} {btn.code:<12d} {btn.name:<24} {btn.press_count:>12d}"
                )
        print("=" * 110)


def open_controller_backend(
    args: argparse.Namespace,
) -> Tuple[str, List[InputDevice], List[JoydevReader], Dict[str, SysfsDeviceInfo], str]:
    """Resolves device path(s) and opens either evdev or joydev backend."""
    while True:
        all_sysfs = scan_sysfs_input_devices()
        sysfs_by_event = {item.dev_path: item for item in all_sysfs}
        sysfs_by_js: Dict[str, SysfsDeviceInfo] = {}
        for item in all_sysfs:
            for jnode in item.js_nodes:
                sysfs_by_js[jnode] = item

        # Explicit device path passed via --device
        if args.device:
            paths = [p.strip() for p in args.device.split(",") if p.strip()]
            missing = [p for p in paths if not os.path.exists(p)]
            if missing:
                print(f"[ERROR] Device path does not exist: {', '.join(missing)}")
                print_device_inventory(all_sysfs)
                sys.exit(1)

            denied = [p for p in paths if not os.access(p, os.R_OK)]
            if denied:
                infos = [sysfs_by_event[p] for p in denied if p in sysfs_by_event]
                if infos:
                    print_permission_guidance(infos)
                else:
                    print(f"[ERROR] Permission denied for: {', '.join(denied)}")
                sys.exit(1)

            if all(os.path.basename(p).startswith("js") for p in paths):
                jdevs = [JoydevReader(p, sysfs_by_js.get(p)) for p in paths]
                return "joydev", [], jdevs, sysfs_by_event, ""
            edevs = [InputDevice(p) for p in paths]
            return "evdev", edevs, [], sysfs_by_event, ""

        primaries = [d for d in all_sysfs if d.is_primary_controller]
        if primaries:
            ev_readable = [d for d in primaries if d.event_readable]
            js_readable = [d for d in primaries if d.js_readable]

            if args.backend in ("auto", "evdev") and ev_readable:
                edevs = [InputDevice(d.dev_path) for d in ev_readable]
                return "evdev", edevs, [], sysfs_by_event, ""

            if args.backend == "evdev" and not ev_readable:
                print_permission_guidance(primaries)
                sys.exit(1)

            if args.backend in ("auto", "joydev") and js_readable:
                jdevs: List[JoydevReader] = []
                for info in js_readable:
                    for jpath in info.js_nodes:
                        if os.access(jpath, os.R_OK):
                            jdevs.append(JoydevReader(jpath, info))
                note = ""
                if args.backend == "auto" and not ev_readable:
                    note = (
                        f"Using {jdevs[0].path} (-32767..32767) because {primaries[0].dev_path} "
                        "requires 'input' group or sudo."
                    )
                return "joydev", [], jdevs, sysfs_by_event, note

            print_permission_guidance(primaries)
            sys.exit(1)

        if not args.wait:
            print_no_controller_guidance(all_sysfs)
            sys.exit(1)

        sys.stdout.write(
            "\r[WAITING] Waiting for PXN V9 Gen2 USB connection... (Press Ctrl+C to cancel)"
        )
        sys.stdout.flush()
        time.sleep(1.0)


def parse_args() -> argparse.Namespace:
    default_snapshot = os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "wheel_mapping_snapshot.json",
    )
    parser = argparse.ArgumentParser(
        description="PXN V9 Gen2 USB HID Signal Mapping and Monitoring Utility"
    )
    parser.add_argument(
        "-d",
        "--device",
        type=str,
        default=None,
        help="Specific /dev/input/eventX or /dev/input/jsX path to open.",
    )
    parser.add_argument(
        "-b",
        "--backend",
        choices=("auto", "evdev", "joydev"),
        default="auto",
        help="Input backend: 'auto' (evdev if permitted, else joydev), 'evdev', or 'joydev'.",
    )
    parser.add_argument(
        "-l",
        "--list",
        action="store_true",
        help="List all detected /dev/input/event* and /dev/input/js* devices and exit.",
    )
    parser.add_argument(
        "-m",
        "--mode",
        choices=("dashboard", "stream"),
        default="dashboard",
        help="Output mode: 'dashboard' (live table) or 'stream' (scrolling event log).",
    )
    parser.add_argument(
        "-w",
        "--wait",
        action="store_true",
        help="Wait until a controller/wheel USB device is plugged in.",
    )
    parser.add_argument(
        "-s",
        "--save-path",
        type=str,
        default=default_snapshot,
        help=f"JSON snapshot file path when pressing 's' (default: {default_snapshot}).",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()

    if args.list:
        print_device_inventory(scan_sysfs_input_devices())
        return

    backend, ev_devs, js_devs, sysfs_map, fallback_note = open_controller_backend(args)
    monitor = WheelInputMonitor(
        backend_name=backend,
        evdev_devices=ev_devs,
        joydev_devices=js_devs,
        sysfs_map=sysfs_map,
        mode=args.mode,
        fallback_note=fallback_note,
    )

    selector = selectors.DefaultSelector()
    if backend == "evdev":
        for edev in ev_devs:
            selector.register(edev, selectors.EVENT_READ, data=("evdev", edev))
    else:
        for jdev in js_devs:
            selector.register(jdev, selectors.EVENT_READ, data=("joydev", jdev))

    if sys.stdin.isatty():
        selector.register(sys.stdin, selectors.EVENT_READ, data=("stdin", None))

    if args.mode == "dashboard":
        sys.stdout.write("\033[2J\033[H")
        sys.stdout.flush()
        monitor.render_dashboard()
    else:
        print("=" * 96)
        print(
            f"Streaming HID events via {backend} "
            "(Keys: [b]=baseline, [c]=clear min/max, [s]=save JSON, [q]=quit)"
        )
        if fallback_note:
            print(f"Notice: {fallback_note}")
        print("=" * 96)

    last_render_time = time.monotonic()
    dirty = False
    render_interval_sec = 1.0 / 30.0

    try:
        with RawTerminalGuard():
            running = True
            while running:
                ready = selector.select(timeout=0.05)
                force_render = False

                for key, _ in ready:
                    kind, obj = key.data
                    if kind == "stdin":
                        ch = sys.stdin.read(1).lower()
                        if ch == "q":
                            running = False
                            break
                        if ch == "b":
                            monitor.reset_all_baselines()
                            force_render = True
                        elif ch == "c":
                            monitor.reset_all_minmax()
                            force_render = True
                        elif ch == "s":
                            saved = monitor.save_snapshot(args.save_path)
                            if args.mode == "stream":
                                print(f"[SAVED] Snapshot written to {saved}")
                            force_render = True

                    elif kind == "evdev":
                        edev = obj
                        try:
                            for ev in edev.read():
                                dirty = True
                                if monitor.handle_evdev_event(edev, ev):
                                    force_render = True
                        except BlockingIOError:
                            pass
                        except OSError as exc:
                            print(f"\n[DISCONNECTED] Device {edev.path} disconnected: {exc}")
                            running = False
                            break

                    elif kind == "joydev":
                        jdev = obj
                        try:
                            got_ev, immediate = monitor.handle_joydev_events(jdev)
                            if got_ev:
                                dirty = True
                            if immediate:
                                force_render = True
                        except OSError as exc:
                            print(f"\n[DISCONNECTED] Device {jdev.path} disconnected: {exc}")
                            running = False
                            break

                now = time.monotonic()
                if args.mode == "dashboard" and (
                    force_render or (dirty and (now - last_render_time) >= render_interval_sec)
                ):
                    monitor.render_dashboard()
                    last_render_time = now
                    dirty = False

    except KeyboardInterrupt:
        pass
    finally:
        selector.close()
        for edev in ev_devs:
            try:
                edev.close()
            except OSError:
                pass
        for jdev in js_devs:
            jdev.close()
        monitor.print_final_summary()


if __name__ == "__main__":
    main()
