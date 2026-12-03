#!/usr/bin/env python3
"""
3-Channel Separated USB Serial Protocol for Jetson -> Input Control STM32 (RTOS).

Instead of bundling steering, throttle, and brake into a single combined packet,
each control channel is serialized and transmitted as its own independent 6-byte
frame over USB CDC UART (115200 8N1):

  Byte 0    : 0xAA  (Start-of-Frame sync byte)
  Byte 1    : uint8 channel_type
                'W' (0x57) = Wheel / Steering  (-1000 .. +1000 permille)
                'A' (0x41) = Accel / Throttle  (    0 ..  1000 permille)
                'B' (0x42) = Brake             (    0 ..  1000 permille)
                'S' (0x53) = System Safety     (bit0=connected, bit1=estop)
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
from typing import Dict, Optional, Tuple

from wheel_reader import ControlCommand

SOF_BYTE = 0xAA
CHECKSUM_SALT = 0x5A
PACKET_SIZE = 6

CH_WHEEL = ord("W")   # 0x57
CH_ACCEL = ord("A")   # 0x41
CH_BRAKE = ord("B")   # 0x42
CH_SYSTEM = ord("S")  # 0x53

VALID_CHANNELS = (CH_WHEEL, CH_ACCEL, CH_BRAKE, CH_SYSTEM)

SYS_FLAG_WHEEL_CONNECTED = 0x01
SYS_FLAG_JETSON_ESTOP = 0x02
SYS_CMD_PWR_ON = 0x10
SYS_CMD_PWR_OFF = 0x20
SYS_CMD_RESTART = 0x40

PACKET_STRUCT = struct.Struct("<BBhBB")

BAUDRATE_MAP = {
    9600: termios.B9600,
    19200: termios.B19200,
    38400: termios.B38400,
    57600: termios.B57600,
    115200: termios.B115200,
    230400: termios.B230400,
}


@dataclass
class DecodedSerialPacket:
    channel: str
    value: int
    seq: int


def compute_checksum(sof: int, channel: int, val_lo: int, val_hi: int, seq: int) -> int:
    return (sof ^ channel ^ val_lo ^ val_hi ^ seq ^ CHECKSUM_SALT) & 0xFF


def pack_channel_packet(channel: int, value: int, seq: int) -> bytes:
    """Packs a single channel ('W', 'A', 'B', or 'S') into a 6-byte UART frame."""
    if channel not in VALID_CHANNELS:
        raise ValueError(f"Unsupported channel byte: 0x{channel:02X}")
    clamped = max(-32768, min(32767, int(value)))
    raw_val = struct.pack("<h", clamped)
    seq_u8 = int(seq) & 0xFF
    chk = compute_checksum(SOF_BYTE, channel, raw_val[0], raw_val[1], seq_u8)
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


def resolve_serial_port(preferred_port: str, stlink_serial: str = "") -> str:
    """Resolves Input STM32 /dev/ttyACM* port by ST-LINK serial ID if available."""
    if stlink_serial:
        matches = sorted(
            glob.glob(f"/dev/serial/by-id/*{stlink_serial}*")
        )
        for candidate in matches:
            if os.path.exists(candidate):
                return os.path.realpath(candidate)
    return preferred_port


class UsbSerialSplitSender:
    """
    Zero-dependency POSIX UART transceiver sending Wheel ('W'), Accel ('A'),
    and Brake ('B') as 3 separated frames to the Input Control STM32.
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
        self.seq: Dict[int, int] = {
            CH_WHEEL: 0,
            CH_ACCEL: 0,
            CH_BRAKE: 0,
            CH_SYSTEM: 0,
        }
        self.tx_counts: Dict[int, int] = {
            CH_WHEEL: 0,
            CH_ACCEL: 0,
            CH_BRAKE: 0,
            CH_SYSTEM: 0,
        }
        self.last_packets: Dict[int, bytes] = {
            CH_WHEEL: b"\x00" * PACKET_SIZE,
            CH_ACCEL: b"\x00" * PACKET_SIZE,
            CH_BRAKE: b"\x00" * PACKET_SIZE,
            CH_SYSTEM: b"\x00" * PACKET_SIZE,
        }
        self._last_sent_val: Dict[int, Optional[int]] = {
            CH_WHEEL: None,
            CH_ACCEL: None,
            CH_BRAKE: None,
            CH_SYSTEM: None,
        }
        self._last_sent_mono: Dict[int, float] = {
            CH_WHEEL: 0.0,
            CH_ACCEL: 0.0,
            CH_BRAKE: 0.0,
            CH_SYSTEM: 0.0,
        }
        self.tx_errors: int = 0
        self.last_error: str = ""
        self._rx_buf: bytearray = bytearray()
        self.last_ecu_line: str = "(waiting for Input STM32 telemetry...)"

    @property
    def total_tx_count(self) -> int:
        return sum(self.tx_counts.values())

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
            attrs[0] = 0  # iflag: raw
            attrs[1] = 0  # oflag: raw
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL  # 8N1, no hw flow
            attrs[3] = 0  # lflag: non-canonical, no echo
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
        sends each channel separately immediately on value change OR when its
        individual keepalive interval elapses.
        """
        steer = max(-1000, min(1000, int(cmd.steer_permille)))
        accel = max(0, min(1000, int(cmd.throttle_permille)))
        brake = max(0, min(1000, int(cmd.brake_permille)))
        sys_flags = (SYS_FLAG_WHEEL_CONNECTED if cmd.connected else 0) | (
            SYS_FLAG_JETSON_ESTOP if cmd.estop_active else 0
        )

        sent_w = False
        sent_a = False
        sent_b = False

        def _should_send(ch: int, val: int, ka: float) -> bool:
            if force_all or self._last_sent_val[ch] is None:
                return True
            dt = now_mono - self._last_sent_mono[ch]
            if self._last_sent_val[ch] != val and dt >= self.min_interval_sec:
                return True
            return dt >= ka

        if _should_send(CH_WHEEL, steer, self.keepalive_sec):
            self.send_single_channel(CH_WHEEL, steer, now_mono)
            sent_w = True

        if _should_send(CH_ACCEL, accel, self.keepalive_sec):
            self.send_single_channel(CH_ACCEL, accel, now_mono)
            sent_a = True

        if _should_send(CH_BRAKE, brake, self.keepalive_sec):
            self.send_single_channel(CH_BRAKE, brake, now_mono)
            sent_b = True

        if _should_send(CH_SYSTEM, sys_flags, self.keepalive_sec * 2.0):
            self.send_single_channel(CH_SYSTEM, sys_flags, now_mono)

        return sent_w, sent_a, sent_b

    def poll_rx_lines(self) -> Optional[str]:
        """Reads status lines printed by Input STM32 over the same USB CDC UART."""
        if self.dry_run or self.fd < 0:
            return None
        latest_line: Optional[str] = None
        while True:
            try:
                chunk = os.read(self.fd, 256)
                if not chunk:
                    break
                self._rx_buf.extend(chunk)
                while b"\n" in self._rx_buf:
                    raw_line, _, rest = self._rx_buf.partition(b"\n")
                    self._rx_buf = bytearray(rest)
                    text = raw_line.decode("utf-8", "replace").strip()
                    if text:
                        self.last_ecu_line = text
                        latest_line = text
                if len(self._rx_buf) > 512:
                    self._rx_buf.clear()
            except BlockingIOError:
                break
            except OSError as exc:
                self.last_error = f"UART RX error: {exc}"
                break
        return latest_line

    def send_safe_stop_burst(self, count: int = 3) -> None:
        """Sends separated Accel=0, Brake=1000, Wheel=0, System=ESTOP frames on exit."""
        if self.dry_run or self.fd < 0:
            return
        now = 0.0
        for _ in range(count):
            try:
                self.send_single_channel(CH_SYSTEM, SYS_FLAG_JETSON_ESTOP, now)
                self.send_single_channel(CH_ACCEL, 0, now)
                self.send_single_channel(CH_BRAKE, 1000, now)
                self.send_single_channel(CH_WHEEL, 0, now)
            except Exception:
                break

    def close(self) -> None:
        if self.fd >= 0:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = -1
