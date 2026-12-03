#!/usr/bin/env python3
"""
PXN V9 Gen2 Steering Wheel & Pedal Reader and Signal Normalizer.

Reads raw signed 16-bit Linux joydev (/dev/input/js*) events for:
  - Steering (Axis #0, ABS_X) : -32767 (Left) .. 0 (Center) .. +32767 (Right)
  - Throttle (Axis #2, ABS_Z) : -32767 (Released) .. +32767 (Full Press)
  - Brake    (Axis #5, ABS_RZ): -32767 (Released) .. +32767 (Full Press)

Outputs integer control commands scaled for embedded MCU / RTOS consumption:
  - steer_cmd    : -1000 .. +1000 (unit: 0.1%, -100.0% Left to +100.0% Right)
  - throttle_cmd :     0 ..  1000 (unit: 0.1%,    0.0% to 100.0%)
  - brake_cmd    :     0 ..  1000 (unit: 0.1%,    0.0% to 100.0%)
"""

from __future__ import annotations

import array
from dataclasses import dataclass
import fcntl
import glob
import json
import os
import struct
from typing import Dict, Optional

JSIOCGAXES = 0x80016A11
JSIOCGBUTTONS = 0x80016A12
JSIOCGNAME_64 = 0x80406A13

JS_EVENT_BUTTON = 0x01
JS_EVENT_AXIS = 0x02
JS_EVENT_INIT = 0x80

JS_RAW_MIN = -32767
JS_RAW_MAX = 32767
JS_RAW_SPAN = JS_RAW_MAX - JS_RAW_MIN  # 65534


@dataclass
class InputConfig:
    device: str = "/dev/input/js0"
    vendor_id: str = "36e6"
    product_id: str = "4001"
    steering_axis: int = 0
    throttle_axis: int = 2
    brake_axis: int = 5
    invert_steering: bool = False
    invert_throttle: bool = False
    invert_brake: bool = False
    steering_deadzone_pct: float = 2.0
    pedal_bottom_deadzone_pct: float = 2.0
    pedal_top_deadzone_pct: float = 1.0
    brake_override_enabled: bool = True
    brake_override_threshold_permille: int = 50

    @classmethod
    def from_json(cls, config_path: str) -> "InputConfig":
        with open(config_path, "r", encoding="utf-8") as fp:
            raw = json.load(fp)
        inp = raw.get("input", {})
        saf = raw.get("safety", {})
        return cls(
            device=str(inp.get("device", "/dev/input/js0")),
            vendor_id=str(inp.get("vendor_id", "36e6")).lower(),
            product_id=str(inp.get("product_id", "4001")).lower(),
            steering_axis=int(inp.get("steering_axis", 0)),
            throttle_axis=int(inp.get("throttle_axis", 2)),
            brake_axis=int(inp.get("brake_axis", 5)),
            invert_steering=bool(inp.get("invert_steering", False)),
            invert_throttle=bool(inp.get("invert_throttle", False)),
            invert_brake=bool(inp.get("invert_brake", False)),
            steering_deadzone_pct=float(inp.get("steering_deadzone_pct", 2.0)),
            pedal_bottom_deadzone_pct=float(inp.get("pedal_bottom_deadzone_pct", 2.0)),
            pedal_top_deadzone_pct=float(inp.get("pedal_top_deadzone_pct", 1.0)),
            brake_override_enabled=bool(saf.get("brake_override_enabled", True)),
            brake_override_threshold_permille=int(
                saf.get("brake_override_threshold_permille", 50)
            ),
        )


@dataclass
class ControlCommand:
    """Normalized driving command ready for CAN serialization."""

    raw_steering: int
    raw_throttle: int
    raw_brake: int
    steer_permille: int       # -1000 .. +1000
    throttle_permille: int    # 0 .. 1000 (after brake override / estop)
    brake_permille: int       # 0 .. 1000
    connected: bool = True
    brake_override_active: bool = False
    estop_active: bool = False

    @property
    def steer_pct(self) -> float:
        return self.steer_permille / 10.0

    @property
    def throttle_pct(self) -> float:
        return self.throttle_permille / 10.0

    @property
    def brake_pct(self) -> float:
        return self.brake_permille / 10.0


def normalize_bipolar_axis(
    raw_value: int,
    center_offset: int = 0,
    deadzone_pct: float = 2.0,
    invert: bool = False,
) -> int:
    """
    Maps signed raw steering [-32767..+32767] to [-1000..+1000] with smooth deadzone.
    """
    shifted = raw_value - center_offset
    if invert:
        shifted = -shifted

    # Clamp normalized ratio to [-1.0, +1.0]
    ratio = max(-1.0, min(1.0, shifted / float(JS_RAW_MAX)))
    dz = max(0.0, min(0.45, deadzone_pct / 100.0))

    abs_ratio = abs(ratio)
    if abs_ratio <= dz:
        return 0

    scaled = (abs_ratio - dz) / (1.0 - dz)
    signed_scaled = scaled if ratio > 0.0 else -scaled
    return int(round(max(-1.0, min(1.0, signed_scaled)) * 1000.0))


def normalize_unipolar_pedal(
    raw_value: int,
    bottom_deadzone_pct: float = 2.0,
    top_deadzone_pct: float = 1.0,
    invert: bool = False,
) -> int:
    """
    Maps raw joydev pedal [-32767 (rest) .. +32767 (full)] to [0..1000].
    """
    clamped = max(JS_RAW_MIN, min(JS_RAW_MAX, raw_value))
    ratio = (clamped - JS_RAW_MIN) / float(JS_RAW_SPAN)  # 0.0 .. 1.0
    if invert:
        ratio = 1.0 - ratio

    low = max(0.0, min(0.45, bottom_deadzone_pct / 100.0))
    high = 1.0 - max(0.0, min(0.45, top_deadzone_pct / 100.0))
    if high <= low:
        high = low + 0.01

    if ratio <= low:
        return 0
    if ratio >= high:
        return 1000

    scaled = (ratio - low) / (high - low)
    return int(round(max(0.0, min(1.0, scaled)) * 1000.0))


def compute_control_command(
    raw_steering: int,
    raw_throttle: int,
    raw_brake: int,
    cfg: InputConfig,
    steering_center_offset: int = 0,
    connected: bool = True,
    estop_active: bool = False,
) -> ControlCommand:
    """Computes normalized command and applies safety interlocks (E-Stop, Brake Override)."""
    if not connected:
        return ControlCommand(
            raw_steering=raw_steering,
            raw_throttle=raw_throttle,
            raw_brake=raw_brake,
            steer_permille=0,
            throttle_permille=0,
            brake_permille=1000,
            connected=False,
            brake_override_active=False,
            estop_active=estop_active,
        )

    steer = normalize_bipolar_axis(
        raw_steering,
        center_offset=steering_center_offset,
        deadzone_pct=cfg.steering_deadzone_pct,
        invert=cfg.invert_steering,
    )
    throttle = normalize_unipolar_pedal(
        raw_throttle,
        bottom_deadzone_pct=cfg.pedal_bottom_deadzone_pct,
        top_deadzone_pct=cfg.pedal_top_deadzone_pct,
        invert=cfg.invert_throttle,
    )
    brake = normalize_unipolar_pedal(
        raw_brake,
        bottom_deadzone_pct=cfg.pedal_bottom_deadzone_pct,
        top_deadzone_pct=cfg.pedal_top_deadzone_pct,
        invert=cfg.invert_brake,
    )

    bos_active = False
    if estop_active:
        throttle = 0
        brake = 1000
    elif cfg.brake_override_enabled and brake >= cfg.brake_override_threshold_permille:
        if throttle > 0:
            bos_active = True
        throttle = 0

    return ControlCommand(
        raw_steering=raw_steering,
        raw_throttle=raw_throttle,
        raw_brake=raw_brake,
        steer_permille=steer,
        throttle_permille=throttle,
        brake_permille=brake,
        connected=True,
        brake_override_active=bos_active,
        estop_active=estop_active,
    )


def resolve_joydev_path(preferred_path: str, vendor_id: str, product_id: str) -> str:
    """Finds matching PXN V9 Gen2 /dev/input/js* node or falls back to preferred_path."""
    if os.path.exists(preferred_path):
        return preferred_path

    for sys_js in sorted(glob.glob("/sys/class/input/js*")):
        dev_dir = os.path.join(sys_js, "device")
        try:
            with open(os.path.join(dev_dir, "id", "vendor"), "r", encoding="utf-8") as fv:
                vid = fv.read().strip().lower()
            with open(os.path.join(dev_dir, "id", "product"), "r", encoding="utf-8") as fp:
                pid = fp.read().strip().lower()
            if vid == vendor_id.lower() and pid == product_id.lower():
                candidate = f"/dev/input/{os.path.basename(sys_js)}"
                if os.path.exists(candidate):
                    return candidate
        except OSError:
            continue

    return preferred_path


class WheelInputReader:
    """Non-blocking joydev reader maintaining latest steering, throttle, and brake state."""

    def __init__(self, cfg: InputConfig) -> None:
        self.cfg = cfg
        self.dev_path = resolve_joydev_path(cfg.device, cfg.vendor_id, cfg.product_id)
        self.fd: int = -1
        self.device_name: str = "Unknown"
        self.num_axes: int = 0
        self.num_buttons: int = 0
        self.steering_center_offset: int = 0
        self.estop_active: bool = False

        # Safe rest defaults: centered steering (0), released pedals (-32767)
        self._raw_axes: Dict[int, int] = {
            cfg.steering_axis: 0,
            cfg.throttle_axis: JS_RAW_MIN,
            cfg.brake_axis: JS_RAW_MIN,
        }
        self._connected: bool = False

    @property
    def connected(self) -> bool:
        return self._connected

    def open(self) -> None:
        self.dev_path = resolve_joydev_path(
            self.cfg.device, self.cfg.vendor_id, self.cfg.product_id
        )
        self.fd = os.open(self.dev_path, os.O_RDONLY | os.O_NONBLOCK)
        self._connected = True

        name_buf = array.array("B", [0] * 64)
        try:
            fcntl.ioctl(self.fd, JSIOCGNAME_64, name_buf)
            self.device_name = (
                name_buf.tobytes().split(b"\x00", 1)[0].decode("utf-8", "replace")
            )
        except OSError:
            self.device_name = "PXN V9 Gen2"

        axes_buf = array.array("B", [0])
        btns_buf = array.array("B", [0])
        try:
            fcntl.ioctl(self.fd, JSIOCGAXES, axes_buf)
            fcntl.ioctl(self.fd, JSIOCGBUTTONS, btns_buf)
            self.num_axes = int(axes_buf[0])
            self.num_buttons = int(btns_buf[0])
        except OSError:
            pass

        # Drain initial synthetic events emitted on open()
        self.poll()

    def fileno(self) -> int:
        return self.fd

    def calibrate_center(self) -> int:
        """Sets current raw steering position as the 0% center point."""
        self.steering_center_offset = self._raw_axes.get(self.cfg.steering_axis, 0)
        return self.steering_center_offset

    def toggle_estop(self) -> bool:
        self.estop_active = not self.estop_active
        return self.estop_active

    def poll(self) -> bool:
        """Drains all pending kernel events. Returns True if any tracked axis changed."""
        if not self._connected or self.fd < 0:
            return False

        updated = False
        while True:
            try:
                raw = os.read(self.fd, 8)
                if len(raw) < 8:
                    break
                _, value, ev_type, number = struct.unpack("IhBB", raw)
                is_init = bool(ev_type & JS_EVENT_INIT)
                base_type = ev_type & ~JS_EVENT_INIT
                if base_type == JS_EVENT_AXIS:
                    # Linux joydev emits synthetic -32767 on JS_EVENT_INIT before
                    # PXN V9 Gen2 sends its first steering report; keep center (0)
                    # until a real steering movement arrives.
                    if (
                        is_init
                        and number == self.cfg.steering_axis
                        and abs(int(value)) >= 32700
                    ):
                        continue
                    prev = self._raw_axes.get(number)
                    self._raw_axes[number] = int(value)
                    if number in (
                        self.cfg.steering_axis,
                        self.cfg.throttle_axis,
                        self.cfg.brake_axis,
                    ) and prev != value:
                        updated = True
            except BlockingIOError:
                break
            except OSError:
                self._connected = False
                self.close()
                raise

        return updated

    def get_command(self) -> ControlCommand:
        return compute_control_command(
            raw_steering=self._raw_axes.get(self.cfg.steering_axis, 0),
            raw_throttle=self._raw_axes.get(self.cfg.throttle_axis, JS_RAW_MIN),
            raw_brake=self._raw_axes.get(self.cfg.brake_axis, JS_RAW_MIN),
            cfg=self.cfg,
            steering_center_offset=self.steering_center_offset,
            connected=self._connected,
            estop_active=self.estop_active,
        )

    def close(self) -> None:
        self._connected = False
        if self.fd >= 0:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = -1
