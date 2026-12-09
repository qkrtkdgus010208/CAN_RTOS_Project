#!/usr/bin/env python3
"""
Binary 'T' telemetry (Input_Controller -> Jetson) and the localhost UDP link to the
instrument-cluster gauge (gauge_app.py).

Serial frame (same 6-byte layout as the control channels, see can_proto.h):
  [0xAA] ['T'] [val_lo] [val_hi] [field_id] [checksum]
Byte 4 is the field ID (not a sequence counter). Each 50 ms cycle sends every field in
ascending ID order; TLM_FIELD_ECU is last and commits the snapshot.

UDP datagram: one compact JSON object per committed snapshot (see encode_udp()).
CSV log: one row per committed snapshot (see TelemetryCsvLogger, drive_controller.py --csv).
Stdlib only: imported by drive_controller.py, fake_telemetry.py and gauge_app.py.
"""

from __future__ import annotations

from dataclasses import dataclass
import csv
import json
import math
import socket
import time
from typing import Any, Dict, Optional

SOF_BYTE = 0xAA
CHECKSUM_SALT = 0x5A
PACKET_SIZE = 6
CH_TELEMETRY = ord("T")  # 0x54, STM32 -> Jetson only

TLM_FIELD_RPM_X10 = 0
TLM_FIELD_PWM_PCT = 1
TLM_FIELD_STEER = 2
TLM_FIELD_ACCEL = 3
TLM_FIELD_BRAKE = 4
TLM_FIELD_TARGET_RPM_X10 = 5
TLM_FIELD_ECU = 6
TLM_FIELD_COUNT = 7

TLM_FLAG_MOTOR_ENABLE = 0x01
TLM_FLAG_MOTOR_FB_FRESH = 0x02
TLM_FLAG_HW_ESTOP = 0x04
TLM_FLAG_JETSON_ESTOP = 0x08
TLM_FLAG_SPEED_MODE = 0x10
TLM_FLAG_STALL_FAULT = 0x20

# Mirrors EcuState_t / can_proto_ecu_state_name() in can_proto.h
ECU_OFF, ECU_RUN, ECU_ESTOP, ECU_WAIT_RESTART, ECU_FAULT = range(5)
ECU_STATE_NAMES = ("OFF", "RUN", "E-STOP", "WAIT_RESTART", "FAULT")

UDP_PROTOCOL_VERSION = 1
DEFAULT_UDP_HOST = "127.0.0.1"
DEFAULT_UDP_PORT = 47800


def ecu_state_name(state: int) -> str:
    return ECU_STATE_NAMES[state] if 0 <= state < len(ECU_STATE_NAMES) else "UNK"


def _checksum(frame: bytes) -> int:
    return (frame[0] ^ frame[1] ^ frame[2] ^ frame[3] ^ frame[4] ^ CHECKSUM_SALT) & 0xFF


def pack_telemetry_frame(field_id: int, value: int) -> bytes:
    """Builds one 'T' frame exactly as Input_Controller's put_telemetry_frame() does."""
    raw = int(max(-32768, min(32767, int(value)))) & 0xFFFF
    head = bytes((SOF_BYTE, CH_TELEMETRY, raw & 0xFF, raw >> 8, field_id & 0xFF))
    return head + bytes((_checksum(head + b"\x00"),))


def decode_telemetry_frame(frame: bytes) -> Optional[tuple[int, int]]:
    """Returns (field_id, signed int16 value) if frame is a valid 'T' frame, else None."""
    if len(frame) != PACKET_SIZE or frame[0] != SOF_BYTE or frame[1] != CH_TELEMETRY:
        return None
    if frame[5] != _checksum(frame):
        return None
    value = frame[2] | (frame[3] << 8)
    if value >= 0x8000:
        value -= 0x10000
    return frame[4], value


def pack_telemetry_cycle(
    rpm_x10: int, pwm_pct: int, steer: int, accel: int, brake: int, ecu_state: int, flags: int,
    target_rpm_x10: int = 0,
) -> bytes:
    """Full cycle of frames in firmware order (used by tests and fake sources)."""
    ecu_val = (ecu_state & 0xFF) | ((flags & 0xFF) << 8)
    if ecu_val >= 0x8000:
        ecu_val -= 0x10000
    values = (rpm_x10, pwm_pct, steer, accel, brake, target_rpm_x10, ecu_val)
    return b"".join(pack_telemetry_frame(fid, v) for fid, v in enumerate(values))


@dataclass(frozen=True)
class TelemetrySnapshot:
    rpm: float = 0.0          # Signed encoder output-shaft RPM (negative = reverse)
    pwm_pct: int = 0
    steer_permille: int = 0
    accel_permille: int = 0
    brake_permille: int = 0
    target_rpm: float = 0.0   # Closed-loop target RPM (0 in open loop)
    ecu_state: int = ECU_OFF
    flags: int = 0
    mono: float = 0.0         # time.monotonic() when committed

    @property
    def ecu_name(self) -> str:
        return ecu_state_name(self.ecu_state)

    @property
    def motor_enable(self) -> bool:
        return bool(self.flags & TLM_FLAG_MOTOR_ENABLE)

    @property
    def motor_fb_fresh(self) -> bool:
        return bool(self.flags & TLM_FLAG_MOTOR_FB_FRESH)

    @property
    def hw_estop(self) -> bool:
        return bool(self.flags & TLM_FLAG_HW_ESTOP)

    @property
    def jetson_estop(self) -> bool:
        return bool(self.flags & TLM_FLAG_JETSON_ESTOP)

    @property
    def speed_mode(self) -> bool:
        """True if Motor_Controller runs the closed-loop PI speed controller."""
        return bool(self.flags & TLM_FLAG_SPEED_MODE)

    @property
    def stall_fault(self) -> bool:
        """True if Motor_Controller cut the motor for a stall / encoder fault."""
        return bool(self.flags & TLM_FLAG_STALL_FAULT)


class TelemetryAssembler:
    """Accumulates 'T' fields; the ECU field commits a TelemetrySnapshot."""

    def __init__(self) -> None:
        self._fields: Dict[int, int] = {}
        self.latest: Optional[TelemetrySnapshot] = None
        self.frame_count = 0

    def feed(self, field_id: int, value: int, now_mono: Optional[float] = None) -> Optional[TelemetrySnapshot]:
        self.frame_count += 1
        if field_id != TLM_FIELD_ECU:
            if 0 <= field_id < TLM_FIELD_COUNT:
                self._fields[field_id] = value
            return None

        raw = value & 0xFFFF
        prev = self.latest or TelemetrySnapshot()
        f = self._fields
        snap = TelemetrySnapshot(
            rpm=f[TLM_FIELD_RPM_X10] / 10.0 if TLM_FIELD_RPM_X10 in f else prev.rpm,
            pwm_pct=f.get(TLM_FIELD_PWM_PCT, prev.pwm_pct),
            steer_permille=f.get(TLM_FIELD_STEER, prev.steer_permille),
            accel_permille=f.get(TLM_FIELD_ACCEL, prev.accel_permille),
            brake_permille=f.get(TLM_FIELD_BRAKE, prev.brake_permille),
            target_rpm=(f[TLM_FIELD_TARGET_RPM_X10] / 10.0
                        if TLM_FIELD_TARGET_RPM_X10 in f else prev.target_rpm),
            ecu_state=raw & 0xFF,
            flags=raw >> 8,
            mono=time.monotonic() if now_mono is None else now_mono,
        )
        self._fields = {}
        self.latest = snap
        return snap


def rpm_to_kmh(rpm: float, wheel_diameter_mm: float, final_drive_ratio: float = 1.0) -> float:
    """Signed vehicle speed from encoder output-shaft RPM."""
    if wheel_diameter_mm <= 0.0 or final_drive_ratio <= 0.0:
        return 0.0
    wheel_rpm = rpm / final_drive_ratio
    return wheel_rpm * math.pi * (wheel_diameter_mm / 1_000_000.0) * 60.0


def encode_udp(snap: TelemetrySnapshot, kmh: float, seq: int = 0) -> bytes:
    msg = {
        "v": UDP_PROTOCOL_VERSION,
        "seq": seq & 0xFFFFFFFF,
        "rpm": round(snap.rpm, 1),
        "kmh": round(kmh, 2),
        "pwm": snap.pwm_pct,
        "steer": snap.steer_permille,
        "accel": snap.accel_permille,
        "brake": snap.brake_permille,
        "target_rpm": round(snap.target_rpm, 1),
        "speed_mode": snap.speed_mode,
        "stall_fault": snap.stall_fault,
        "ecu_state": snap.ecu_state,
        "ecu": snap.ecu_name,
        "motor_en": snap.motor_enable,
        "motor_fresh": snap.motor_fb_fresh,
        "hw_estop": snap.hw_estop,
        "jetson_estop": snap.jetson_estop,
    }
    return json.dumps(msg, separators=(",", ":")).encode("ascii")


def decode_udp(data: bytes) -> Optional[Dict[str, Any]]:
    """Parses a gauge datagram; returns None for anything malformed or of another version."""
    try:
        msg = json.loads(data.decode("ascii"))
    except (UnicodeDecodeError, ValueError):
        return None
    if not isinstance(msg, dict) or msg.get("v") != UDP_PROTOCOL_VERSION:
        return None
    try:
        return {
            "seq": int(msg.get("seq", 0)),
            "rpm": float(msg["rpm"]),
            "kmh": float(msg["kmh"]),
            "pwm": int(msg.get("pwm", 0)),
            "steer": int(msg.get("steer", 0)),
            "accel": int(msg.get("accel", 0)),
            "brake": int(msg.get("brake", 0)),
            "target_rpm": float(msg.get("target_rpm", 0.0)),
            "speed_mode": bool(msg.get("speed_mode", False)),
            "stall_fault": bool(msg.get("stall_fault", False)),
            "ecu_state": int(msg.get("ecu_state", ECU_OFF)),
            "ecu": str(msg.get("ecu", "UNK")),
            "motor_en": bool(msg.get("motor_en", False)),
            "motor_fresh": bool(msg.get("motor_fresh", False)),
            "hw_estop": bool(msg.get("hw_estop", False)),
            "jetson_estop": bool(msg.get("jetson_estop", False)),
        }
    except (KeyError, TypeError, ValueError):
        return None


class TelemetryUdpPublisher:
    """Fire-and-forget localhost UDP sender; never blocks or raises into the control loop."""

    def __init__(
        self,
        host: str = DEFAULT_UDP_HOST,
        port: int = DEFAULT_UDP_PORT,
        wheel_diameter_mm: float = 65.0,
        final_drive_ratio: float = 1.0,
    ) -> None:
        self.addr = (host, int(port))
        self.wheel_diameter_mm = wheel_diameter_mm
        self.final_drive_ratio = final_drive_ratio
        self.sent = 0
        self.errors = 0
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setblocking(False)

    def send(self, snap: TelemetrySnapshot) -> None:
        kmh = rpm_to_kmh(snap.rpm, self.wheel_diameter_mm, self.final_drive_ratio)
        try:
            self._sock.sendto(encode_udp(snap, kmh, self.sent), self.addr)
            self.sent += 1
        except OSError:
            self.errors += 1

    def close(self) -> None:
        self._sock.close()


class TelemetryCsvLogger:
    """Appends one CSV row per committed snapshot; never raises into the control loop.

    t_s is seconds since the first logged snapshot (from snapshot monotonic time), so
    rows stay evenly spaced at the 20 Hz telemetry rate regardless of wall-clock jumps.
    """

    COLUMNS = (
        "t_s", "ecu", "motor_en", "motor_fresh", "hw_estop", "jetson_estop",
        "speed_mode", "stall_fault", "steer", "accel", "brake", "pwm_pct", "target_rpm", "rpm", "kmh",
        "profile",
    )
    FLUSH_EVERY = 20  # rows (~1 s at 20 Hz): bounded data loss if the process is killed

    def __init__(self, path: str, wheel_diameter_mm: float = 65.0,
                 final_drive_ratio: float = 1.0) -> None:
        self.path = path
        self.wheel_diameter_mm = wheel_diameter_mm
        self.final_drive_ratio = final_drive_ratio
        self.rows = 0
        self.errors = 0
        self._t0: Optional[float] = None
        self._file = open(path, "w", newline="", encoding="ascii")
        self._writer = csv.writer(self._file)
        self._writer.writerow(self.COLUMNS)
        self._file.flush()

    def write(self, snap: TelemetrySnapshot, label: str = "") -> None:
        if self._file.closed:
            return
        if self._t0 is None:
            self._t0 = snap.mono
        kmh = rpm_to_kmh(snap.rpm, self.wheel_diameter_mm, self.final_drive_ratio)
        try:
            self._writer.writerow((
                f"{snap.mono - self._t0:.3f}", snap.ecu_name,
                int(snap.motor_enable), int(snap.motor_fb_fresh),
                int(snap.hw_estop), int(snap.jetson_estop), int(snap.speed_mode),
                int(snap.stall_fault),
                snap.steer_permille, snap.accel_permille, snap.brake_permille,
                snap.pwm_pct, f"{snap.target_rpm:.1f}", f"{snap.rpm:.1f}", f"{kmh:.3f}",
                label,
            ))
            self.rows += 1
            if self.rows % self.FLUSH_EVERY == 0:
                self._file.flush()
        except (OSError, ValueError):
            self.errors += 1

    def close(self) -> None:
        if not self._file.closed:
            try:
                self._file.close()
            except OSError:
                self.errors += 1
