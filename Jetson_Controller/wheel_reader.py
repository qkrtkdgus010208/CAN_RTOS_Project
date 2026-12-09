#!/usr/bin/env python3
"""
PXN V9 Gen2 Steering Wheel & Pedal Reader and Signal Normalizer.

Reads signed 16-bit Linux joydev (/dev/input/js*) events for:
  - Steering (Axis #0, ABS_X) : -32767 (Left) .. 0 (Center) .. +32767 (Right)
  - Throttle (Axis #2, ABS_Z) : -32767 (Released) .. +32767 (Full Press)
  - Brake    (Axis #5, ABS_RZ): -32767 (Released) .. +32767 (Full Press)

Outputs integer commands scaled for embedded MCU / RTOS consumption:
  - steer_permille    : -1000 .. +1000 (unit: 0.1%)
  - throttle_permille :     0 ..  1000 (unit: 0.1%)
  - brake_permille    :     0 ..  1000 (unit: 0.1%)
"""

from __future__ import annotations

import array
from dataclasses import dataclass
import fcntl
import glob
import os
import struct
from typing import Dict

from config import InputConfig

JSIOCGAXES = 0x80016A11
JSIOCGBUTTONS = 0x80016A12
JSIOCGNAME_64 = 0x80406A13

JS_EVENT_BUTTON = 0x01
JS_EVENT_AXIS = 0x02
JS_EVENT_INIT = 0x80
JS_EVENT_STRUCT = struct.Struct("IhBB")
JS_EVENT_SIZE = JS_EVENT_STRUCT.size
JS_READ_BATCH_BYTES = JS_EVENT_SIZE * 32

JS_RAW_MIN = -32767
JS_RAW_MAX = 32767
JS_RAW_SPAN = float(JS_RAW_MAX - JS_RAW_MIN)


@dataclass(slots=True)
class ControlCommand:
    """Normalized driving command ready for 3-channel USB serialization."""

    raw_steering: int
    raw_throttle: int
    raw_brake: int
    steer_permille: int       # -1000 .. +1000
    throttle_permille: int    # 0 .. 1000 (after brake override / estop)
    brake_permille: int       # 0 .. 1000
    connected: bool = True
    brake_override_active: bool = False
    estop_active: bool = False
    speed_mode_req: bool = False  # Driver request for closed-loop speed mode

    @property
    def steer_pct(self) -> float:
        return self.steer_permille / 10.0

    @property
    def throttle_pct(self) -> float:
        return self.throttle_permille / 10.0

    @property
    def brake_pct(self) -> float:
        return self.brake_permille / 10.0


def _clamp_f(value: float, lo: float, hi: float) -> float:
    return lo if value < lo else hi if value > hi else value


def normalize_bipolar_axis(
    raw_value: int,
    center_offset: int = 0,
    deadzone_pct: float = 2.0,
    invert: bool = False,
) -> int:
    """Maps signed raw steering [-32767..+32767] to [-1000..+1000] with deadzone."""
    shifted = raw_value - center_offset
    if invert:
        shifted = -shifted

    ratio = _clamp_f(shifted / float(JS_RAW_MAX), -1.0, 1.0)
    dz = _clamp_f(deadzone_pct / 100.0, 0.0, 0.45)

    abs_ratio = abs(ratio)
    if abs_ratio <= dz:
        return 0

    scaled = _clamp_f((abs_ratio - dz) / (1.0 - dz), 0.0, 1.0)
    return int(round((scaled if ratio > 0.0 else -scaled) * 1000.0))


def normalize_unipolar_pedal(
    raw_value: int,
    bottom_deadzone_pct: float = 2.0,
    top_deadzone_pct: float = 1.0,
    invert: bool = False,
) -> int:
    """Maps raw joydev pedal [-32767 (rest) .. +32767 (full)] to [0..1000]."""
    clamped = max(JS_RAW_MIN, min(JS_RAW_MAX, raw_value))
    ratio = (clamped - JS_RAW_MIN) / JS_RAW_SPAN
    if invert:
        ratio = 1.0 - ratio

    low = _clamp_f(bottom_deadzone_pct / 100.0, 0.0, 0.45)
    high = 1.0 - _clamp_f(top_deadzone_pct / 100.0, 0.0, 0.45)
    if high <= low:
        high = low + 0.01

    if ratio <= low:
        return 0
    if ratio >= high:
        return 1000

    scaled = _clamp_f((ratio - low) / (high - low), 0.0, 1.0)
    return int(round(scaled * 1000.0))


def compute_control_command(
    raw_steering: int,
    raw_throttle: int,
    raw_brake: int,
    cfg: InputConfig,
    steering_center_offset: int = 0,
    connected: bool = True,
    estop_active: bool = False,
    speed_mode_req: bool = False,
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
            speed_mode_req=speed_mode_req,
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
        bos_active = throttle > 0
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
        speed_mode_req=speed_mode_req,
    )


def resolve_joydev_path(preferred_path: str, vendor_id: str, product_id: str) -> str:
    """Finds matching PXN V9 Gen2 /dev/input/js* node or falls back to preferred_path."""
    if os.path.exists(preferred_path):
        return preferred_path

    target_vid = vendor_id.lower()
    target_pid = product_id.lower()
    for sys_js in sorted(glob.glob("/sys/class/input/js*")):
        id_dir = os.path.join(sys_js, "device", "id")
        try:
            with open(os.path.join(id_dir, "vendor"), "r", encoding="utf-8") as fv:
                vid = fv.read().strip().lower()
            with open(os.path.join(id_dir, "product"), "r", encoding="utf-8") as fp:
                pid = fp.read().strip().lower()
            if vid == target_vid and pid == target_pid:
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
        self.speed_mode_req: bool = False

        self._tracked_axes = (cfg.steering_axis, cfg.throttle_axis, cfg.brake_axis)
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
        self._query_device_metadata()
        self.poll()

    def _query_device_metadata(self) -> None:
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

    def fileno(self) -> int:
        return self.fd

    def calibrate_center(self) -> int:
        """Sets current raw steering position as the 0% center point."""
        self.steering_center_offset = self._raw_axes.get(self.cfg.steering_axis, 0)
        return self.steering_center_offset

    def toggle_estop(self) -> bool:
        self.estop_active = not self.estop_active
        return self.estop_active

    def toggle_speed_mode(self) -> bool:
        """Flips the closed-loop speed-mode request (the ECUs switch only at standstill)."""
        self.speed_mode_req = not self.speed_mode_req
        return self.speed_mode_req

    def poll(self) -> bool:
        """Drains all pending kernel events in batches. Returns True if a tracked axis or the mode button changed."""
        if not self._connected or self.fd < 0:
            return False

        updated = False
        steer_axis = self.cfg.steering_axis
        tracked = self._tracked_axes

        while True:
            try:
                chunk = os.read(self.fd, JS_READ_BATCH_BYTES)
                usable_len = (len(chunk) // JS_EVENT_SIZE) * JS_EVENT_SIZE
                if usable_len == 0:
                    break
                for _, value, ev_type, number in JS_EVENT_STRUCT.iter_unpack(
                    memoryview(chunk)[:usable_len]
                ):
                    if ev_type == JS_EVENT_BUTTON:  # real press/release only, not INIT state
                        if number == self.cfg.mode_button and value == 1:
                            self.toggle_speed_mode()
                            updated = True
                        continue
                    if (ev_type & ~JS_EVENT_INIT) != JS_EVENT_AXIS:
                        continue
                    # Linux joydev emits synthetic -32767 on JS_EVENT_INIT before
                    # PXN V9 Gen2 sends its first steering report; keep center (0).
                    if (ev_type & JS_EVENT_INIT) and number == steer_axis and abs(value) >= 32700:
                        continue
                    prev = self._raw_axes.get(number)
                    self._raw_axes[number] = value
                    if number in tracked and prev != value:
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
            speed_mode_req=self.speed_mode_req,
        )

    def close(self) -> None:
        self._connected = False
        if self.fd >= 0:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = -1
