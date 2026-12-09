#!/usr/bin/env python3
"""
3-Channel Separated USB Serial Protocol for Jetson -> Input_Controller STM32 (RTOS).

Each control channel is transmitted as an independent 6-byte frame over USB CDC UART
(115200 8N1):
  Byte 0    : 0xAA  (Start-of-Frame sync byte)
  Byte 1    : uint8 channel_type
                'W' (0x57) = Wheel / Steering  (-1000 .. +1000 permille)
                'A' (0x41) = Accel / Throttle  (    0 ..  1000 permille)
                'B' (0x42) = Brake             (    0 ..  1000 permille)
                'S' (0x53) = System Safety     (flags & optional ECU commands)
  Byte 2..3 : int16 value (Little-Endian)
  Byte 4    : uint8 seq   (Per-channel rolling counter 0..255)
  Byte 5    : uint8 crc   (XOR checksum: B0 ^ B1 ^ B2 ^ B3 ^ B4 ^ 0x5A)
"""

from __future__ import annotations

from dataclasses import dataclass
import glob
import os
import struct
import termios
import time
from typing import Dict, List, Optional, Tuple

from telemetry import (
    ECU_OFF,
    TelemetryAssembler,
    TelemetrySnapshot,
    decode_telemetry_frame,
)
from wheel_reader import ControlCommand

SOF_BYTE = 0xAA
CHECKSUM_SALT = 0x5A
PACKET_SIZE = 6

CH_WHEEL = ord("W")   # 0x57
CH_ACCEL = ord("A")   # 0x41
CH_BRAKE = ord("B")   # 0x42
CH_SYSTEM = ord("S")  # 0x53

VALID_CHANNELS = (CH_WHEEL, CH_ACCEL, CH_BRAKE, CH_SYSTEM)  # Jetson -> STM32 only
TELEMETRY_STATE_MAX_AGE_SEC = 1.0
RX_TEXT_MAX_LEN = 512

SYS_FLAG_WHEEL_CONNECTED = 0x01
SYS_FLAG_JETSON_ESTOP = 0x02
SYS_FLAG_SPEED_MODE_REQ = 0x04  # level: request closed-loop speed mode (granted at standstill)
SYS_CMD_PWR_ON = 0x10
SYS_CMD_PWR_OFF = 0x20
SYS_CMD_RESTART = 0x40

PACKET_STRUCT = struct.Struct("<BBhBB")
ACTIVE_ECU_STATE_TAGS = ("st=RUN", "st=WAIT_RESTART", "st=E-STOP", "st=FAULT")

BAUDRATE_MAP = {
    9600: termios.B9600,
    19200: termios.B19200,
    38400: termios.B38400,
    57600: termios.B57600,
    115200: termios.B115200,
    230400: termios.B230400,
}


@dataclass(frozen=True, slots=True)
class DecodedSerialPacket:
    channel: str
    value: int
    seq: int


def compute_checksum(sof: int, channel: int, val_lo: int, val_hi: int, seq: int) -> int:
    return (sof ^ channel ^ val_lo ^ val_hi ^ seq ^ CHECKSUM_SALT) & 0xFF


def build_system_flags(cmd: ControlCommand, cmd_bits: int = 0) -> int:
    """Builds the System ('S') channel bitmask from ControlCommand + optional command bits."""
    flags = cmd_bits
    if cmd.connected:
        flags |= SYS_FLAG_WHEEL_CONNECTED
    if cmd.estop_active:
        flags |= SYS_FLAG_JETSON_ESTOP
    if cmd.speed_mode_req:
        flags |= SYS_FLAG_SPEED_MODE_REQ
    return flags


def pack_channel_packet(channel: int, value: int, seq: int) -> bytes:
    """Packs a single channel ('W', 'A', 'B', or 'S') into a 6-byte UART frame."""
    if channel not in VALID_CHANNELS:
        raise ValueError(f"Unsupported channel byte: 0x{channel:02X}")
    clamped = max(-32768, min(32767, int(value)))
    val_u16 = clamped & 0xFFFF
    seq_u8 = int(seq) & 0xFF
    chk = compute_checksum(SOF_BYTE, channel, val_u16 & 0xFF, (val_u16 >> 8) & 0xFF, seq_u8)
    return PACKET_STRUCT.pack(SOF_BYTE, channel, clamped, seq_u8, chk)


def unpack_channel_packet(packet: bytes) -> DecodedSerialPacket:
    """Validates and unpacks a 6-byte UART frame."""
    if len(packet) != PACKET_SIZE:
        raise ValueError(f"Expected {PACKET_SIZE} bytes, got {len(packet)}")
    sof, channel, value, seq, chk = PACKET_STRUCT.unpack(packet)
    if sof != SOF_BYTE:
        raise ValueError(f"Invalid SOF byte: 0x{sof:02X}")
    if channel not in VALID_CHANNELS:
        raise ValueError(f"Invalid channel byte: 0x{channel:02X}")
    expected = compute_checksum(sof, channel, packet[2], packet[3], seq)
    if chk != expected:
        raise ValueError(f"Checksum mismatch: got 0x{chk:02X}, expected 0x{expected:02X}")
    return DecodedSerialPacket(channel=chr(channel), value=value, seq=seq)


def format_hex_packet(packet: bytes) -> str:
    return " ".join(f"{b:02X}" for b in packet)


class RxStreamDemux:
    """
    Splits the Input_Controller UART stream into ASCII log lines and binary 'T' frames.

    Log text is pure ASCII so it never contains 0xAA. A 0xAA byte therefore starts a
    frame candidate; if the 6 bytes are not a valid 'T' frame only that byte is dropped
    and parsing resynchronizes on the next byte.
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self._text = bytearray()

    def feed(self, data: bytes) -> Tuple[List[str], List[Tuple[int, int]]]:
        self._buf.extend(data)
        lines: List[str] = []
        frames: List[Tuple[int, int]] = []
        buf = self._buf

        while buf:
            if buf[0] == SOF_BYTE:
                if len(buf) < PACKET_SIZE:
                    break  # wait for the rest of the frame
                decoded = decode_telemetry_frame(bytes(buf[:PACKET_SIZE]))
                if decoded is not None:
                    frames.append(decoded)
                    del buf[:PACKET_SIZE]
                else:
                    del buf[0]
                continue

            nl = buf.find(b"\n")
            sof = buf.find(SOF_BYTE)
            if nl >= 0 and (sof < 0 or nl < sof):
                self._text.extend(buf[:nl])
                del buf[: nl + 1]
                text = self._text.decode("utf-8", "replace").strip()
                self._text.clear()
                if text:
                    lines.append(text)
            else:
                end = sof if sof >= 0 else len(buf)
                self._text.extend(buf[:end])
                del buf[:end]

            if len(self._text) > RX_TEXT_MAX_LEN:
                self._text.clear()

        return lines, frames


def resolve_serial_port(preferred_port: str, stlink_serial: str = "") -> str:
    """Resolves Input_Controller /dev/ttyACM* port by ST-LINK serial ID if available."""
    if stlink_serial:
        for candidate in sorted(glob.glob(f"/dev/serial/by-id/*{stlink_serial}*")):
            if os.path.exists(candidate):
                return os.path.realpath(candidate)
    return preferred_port


class UsbSerialSplitSender:
    """
    Zero-dependency POSIX UART transceiver sending Wheel ('W'), Accel ('A'),
    and Brake ('B') as 3 separated frames to Input_Controller STM32.
    """

    def __init__(
        self,
        port: str = "/dev/ttyACM0",
        baudrate: int = 115200,
        stlink_serial: str = "",
        keepalive_sec: float = 0.04,
        min_interval_sec: float = 0.010,
        dry_run: bool = False,
    ) -> None:
        self.preferred_port = port
        self.stlink_serial = stlink_serial
        self.port = resolve_serial_port(port, stlink_serial)
        self.baudrate = baudrate
        self.keepalive_sec = max(0.02, keepalive_sec)
        self.min_interval_sec = max(0.002, min_interval_sec)
        self.dry_run = dry_run

        self.fd: int = -1
        self.seq: Dict[int, int] = {ch: 0 for ch in VALID_CHANNELS}
        self.tx_counts: Dict[int, int] = {ch: 0 for ch in VALID_CHANNELS}
        self.last_packets: Dict[int, bytes] = {
            ch: b"\x00" * PACKET_SIZE for ch in VALID_CHANNELS
        }
        self._last_sent_val: Dict[int, Optional[int]] = {ch: None for ch in VALID_CHANNELS}
        self._last_sent_mono: Dict[int, float] = {ch: 0.0 for ch in VALID_CHANNELS}

        self.tx_errors: int = 0
        self.last_error: str = ""
        self._rx_demux = RxStreamDemux()
        self._tlm = TelemetryAssembler()
        self._new_snapshot: Optional[TelemetrySnapshot] = None
        self.last_ecu_line: str = "(waiting for Input STM32 telemetry...)"

    @property
    def total_tx_count(self) -> int:
        return sum(self.tx_counts.values())

    @property
    def latest_telemetry(self) -> Optional[TelemetrySnapshot]:
        return self._tlm.latest

    @latest_telemetry.setter
    def latest_telemetry(self, snap: Optional[TelemetrySnapshot]) -> None:
        self._tlm.latest = snap

    def take_new_telemetry(self) -> Optional[TelemetrySnapshot]:
        """Returns the newest snapshot committed since the last call, else None."""
        snap, self._new_snapshot = self._new_snapshot, None
        return snap

    @property
    def is_ecu_powered(self) -> bool:
        """True if Input_Controller reports ignition ON (binary telemetry, else text log)."""
        snap = self._tlm.latest
        if snap is not None and (time.monotonic() - snap.mono) <= TELEMETRY_STATE_MAX_AGE_SEC:
            return snap.ecu_state != ECU_OFF
        return any(tag in self.last_ecu_line for tag in ACTIVE_ECU_STATE_TAGS)

    def feed_rx_bytes(self, data: bytes) -> Optional[str]:
        """Demuxes raw UART RX bytes; returns the newest text line, if any."""
        lines, frames = self._rx_demux.feed(data)
        for field_id, value in frames:
            snap = self._tlm.feed(field_id, value)
            if snap is not None:
                self._new_snapshot = snap
        if lines:
            self.last_ecu_line = lines[-1]
            return lines[-1]
        return None

    def fileno(self) -> int:
        return self.fd

    def open(self) -> None:
        if self.dry_run:
            return
        self.port = resolve_serial_port(self.preferred_port, self.stlink_serial)
        baud_const = BAUDRATE_MAP.get(self.baudrate)
        if baud_const is None:
            raise ValueError(f"Unsupported baudrate: {self.baudrate}")

        fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0
            attrs[1] = 0
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0
            attrs[4] = baud_const
            attrs[5] = baud_const
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            termios.tcflush(fd, termios.TCIOFLUSH)
        except Exception:
            os.close(fd)
            raise
        self.fd = fd

    def _should_send(
        self, channel: int, value: int, now_mono: float, keepalive_sec: float, force: bool
    ) -> bool:
        last_val = self._last_sent_val[channel]
        if force or last_val is None:
            return True
        dt = now_mono - self._last_sent_mono[channel]
        if last_val != value and dt >= self.min_interval_sec:
            return True
        return dt >= keepalive_sec

    def send_single_channel(self, channel: int, value: int, now_mono: float) -> bytes:
        """Serializes and writes ONE individual channel frame ('W', 'A', 'B', or 'S')."""
        s = self.seq[channel]
        pkt = pack_channel_packet(channel, value, s)
        self.seq[channel] = (s + 1) & 0xFF
        self.last_packets[channel] = pkt
        self._last_sent_val[channel] = int(value)
        self._last_sent_mono[channel] = now_mono

        if self.dry_run:
            self.tx_counts[channel] += 1
            return pkt

        if self.fd < 0:
            raise RuntimeError("UsbSerialSplitSender is not open")

        try:
            written = os.write(self.fd, pkt)
            if written == PACKET_SIZE:
                self.tx_counts[channel] += 1
                self.last_error = ""
            else:
                self.tx_errors += 1
                self.last_error = f"Partial UART write ({written}/{PACKET_SIZE})"
        except OSError as exc:
            self.tx_errors += 1
            self.last_error = str(exc)
        return pkt

    def send_split_channels(
        self, cmd: ControlCommand, now_mono: float, force_all: bool = False
    ) -> Tuple[bool, bool, bool]:
        """
        Evaluates Wheel, Accel, and Brake independently:
        transmits each channel on value change or when its keepalive interval elapses.
        """
        steer = max(-1000, min(1000, int(cmd.steer_permille)))
        accel = max(0, min(1000, int(cmd.throttle_permille)))
        brake = max(0, min(1000, int(cmd.brake_permille)))
        sys_flags = build_system_flags(cmd)

        sent_w = False
        sent_a = False
        sent_b = False

        if self._should_send(CH_WHEEL, steer, now_mono, self.keepalive_sec, force_all):
            self.send_single_channel(CH_WHEEL, steer, now_mono)
            sent_w = True

        if self._should_send(CH_ACCEL, accel, now_mono, self.keepalive_sec, force_all):
            self.send_single_channel(CH_ACCEL, accel, now_mono)
            sent_a = True

        if self._should_send(CH_BRAKE, brake, now_mono, self.keepalive_sec, force_all):
            self.send_single_channel(CH_BRAKE, brake, now_mono)
            sent_b = True

        if self._should_send(
            CH_SYSTEM, sys_flags, now_mono, self.keepalive_sec * 2.0, force_all
        ):
            self.send_single_channel(CH_SYSTEM, sys_flags, now_mono)

        return sent_w, sent_a, sent_b

    def send_ecu_power_toggle(self, cmd: ControlCommand, now_mono: float) -> bool:
        """Sends ECU Power OFF if currently powered, else Power ON. Returns True if ON sent."""
        turn_on = not self.is_ecu_powered
        cmd_bit = SYS_CMD_PWR_ON if turn_on else SYS_CMD_PWR_OFF
        self.send_single_channel(CH_SYSTEM, build_system_flags(cmd, cmd_bit), now_mono)
        return turn_on

    def send_ecu_restart(self, cmd: ControlCommand, now_mono: float) -> None:
        """Sends ECU Restart command (equivalent to physical BTN1 after E-Stop release)."""
        self.send_single_channel(
            CH_SYSTEM, build_system_flags(cmd, SYS_CMD_RESTART), now_mono
        )

    def poll_rx_lines(self) -> Optional[str]:
        """
        Reads the Input_Controller UART stream: text status lines are returned (newest),
        binary 'T' telemetry is assembled (see take_new_telemetry()).
        """
        if self.dry_run or self.fd < 0:
            return None
        latest_line: Optional[str] = None
        while True:
            try:
                chunk = os.read(self.fd, 256)
                if not chunk:
                    break
                line = self.feed_rx_bytes(chunk)
                if line is not None:
                    latest_line = line
            except BlockingIOError:
                break
            except OSError as exc:
                self.last_error = f"UART RX error: {exc}"
                break
        return latest_line

    def send_safe_stop_burst(self, count: int = 3) -> None:
        """Sends separated System=ESTOP, Accel=0, Brake=1000, Wheel=0 frames on exit."""
        if self.dry_run or self.fd < 0:
            return
        for _ in range(count):
            try:
                self.send_single_channel(CH_SYSTEM, SYS_FLAG_JETSON_ESTOP, 0.0)
                self.send_single_channel(CH_ACCEL, 0, 0.0)
                self.send_single_channel(CH_BRAKE, 1000, 0.0)
                self.send_single_channel(CH_WHEEL, 0, 0.0)
            except Exception:
                break

    def close(self) -> None:
        if self.fd >= 0:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = -1
