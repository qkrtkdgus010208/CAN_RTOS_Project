#!/usr/bin/env python3
"""
CAN Frame Protocol Serializer & Native Linux SocketCAN Sender for Jetson -> STM32 RTOS.

Standard 11-bit CAN ID: 0x100 (default, configurable)
DLC: 8 bytes, Little-Endian (matches ARM Cortex-M / STM32 native byte order)

Byte Layout:
  Byte 0..1 : int16_t  steer_permille    (-1000 .. +1000, unit: 0.1%)
  Byte 2..3 : uint16_t throttle_permille (    0 ..  1000, unit: 0.1%)
  Byte 4..5 : uint16_t brake_permille    (    0 ..  1000, unit: 0.1%)
  Byte 6    : uint8_t  status_flags
                bit 0 (0x01) : WHEEL_CONNECTED (1=OK, 0=Disconnected Fail-safe)
                bit 1 (0x02) : BRAKE_OVERRIDE  (1=Throttle cut by brake)
                bit 2 (0x04) : ESTOP_ACTIVE    (1=Emergency Stop engaged)
  Byte 7    : uint8_t  alive_counter     (0 .. 255 rolling counter)
"""

from __future__ import annotations

from dataclasses import dataclass
import socket
import struct
from typing import Optional

from wheel_reader import ControlCommand

# Payload struct: Little-Endian int16, uint16, uint16, uint8, uint8 (8 bytes total)
PAYLOAD_STRUCT = struct.Struct("<hHHBB")

# Linux SocketCAN struct can_frame: uint32 can_id, uint8 can_dlc, 3 pad bytes, 8-byte data
SOCKETCAN_FRAME_STRUCT = struct.Struct("=IB3x8s")
CAN_EFF_FLAG = 0x80000000

FLAG_WHEEL_CONNECTED = 0x01
FLAG_BRAKE_OVERRIDE = 0x02
FLAG_ESTOP_ACTIVE = 0x04


@dataclass
class DecodedCanDriveFrame:
    steer_permille: int
    throttle_permille: int
    brake_permille: int
    flags: int
    alive_counter: int

    @property
    def connected(self) -> bool:
        return bool(self.flags & FLAG_WHEEL_CONNECTED)

    @property
    def brake_override(self) -> bool:
        return bool(self.flags & FLAG_BRAKE_OVERRIDE)

    @property
    def estop(self) -> bool:
        return bool(self.flags & FLAG_ESTOP_ACTIVE)


def build_status_flags(cmd: ControlCommand) -> int:
    flags = 0
    if cmd.connected:
        flags |= FLAG_WHEEL_CONNECTED
    if cmd.brake_override_active:
        flags |= FLAG_BRAKE_OVERRIDE
    if cmd.estop_active:
        flags |= FLAG_ESTOP_ACTIVE
    return flags


def pack_drive_payload(cmd: ControlCommand, alive_counter: int) -> bytes:
    """Packs ControlCommand + rolling counter into an 8-byte CAN data payload."""
    steer = max(-1000, min(1000, int(cmd.steer_permille)))
    throttle = max(0, min(1000, int(cmd.throttle_permille)))
    brake = max(0, min(1000, int(cmd.brake_permille)))
    flags = build_status_flags(cmd)
    cnt = int(alive_counter) & 0xFF
    return PAYLOAD_STRUCT.pack(steer, throttle, brake, flags, cnt)


def unpack_drive_payload(payload: bytes) -> DecodedCanDriveFrame:
    """Unpacks an 8-byte CAN data payload back into structured fields."""
    if len(payload) != 8:
        raise ValueError(f"Expected 8-byte payload, got {len(payload)} bytes")
    steer, throttle, brake, flags, cnt = PAYLOAD_STRUCT.unpack(payload)
    return DecodedCanDriveFrame(
        steer_permille=steer,
        throttle_permille=throttle,
        brake_permille=brake,
        flags=flags,
        alive_counter=cnt,
    )


def format_hex_bytes(payload: bytes) -> str:
    return " ".join(f"{b:02X}" for b in payload)


class SocketCanSender:
    """Zero-dependency Linux SocketCAN transmitter using standard library AF_CAN."""

    def __init__(self, interface: str = "can0", can_id: int = 0x100, dry_run: bool = False) -> None:
        self.interface = interface
        self.can_id = can_id
        self.dry_run = dry_run
        self.sock: Optional[socket.socket] = None
        self.alive_counter: int = 0
        self.tx_count: int = 0
        self.tx_errors: int = 0
        self.last_error: str = ""

    def open(self) -> None:
        if self.dry_run:
            return
        sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            sock.bind((self.interface,))
            sock.settimeout(0.02)
        except OSError:
            sock.close()
            raise
        self.sock = sock

    def send_command(self, cmd: ControlCommand) -> bytes:
        payload = pack_drive_payload(cmd, self.alive_counter)
        self.alive_counter = (self.alive_counter + 1) & 0xFF

        if self.dry_run:
            self.tx_count += 1
            return payload

        if self.sock is None:
            raise RuntimeError("SocketCanSender is not open")

        arb_id = self.can_id
        if arb_id > 0x7FF:
            arb_id |= CAN_EFF_FLAG

        frame = SOCKETCAN_FRAME_STRUCT.pack(arb_id, 8, payload)
        try:
            self.sock.send(frame)
            self.tx_count += 1
            self.last_error = ""
        except OSError as exc:
            self.tx_errors += 1
            self.last_error = str(exc)
        return payload

    def send_safe_stop_burst(self, count: int = 3) -> None:
        """Transmits immediate zero-throttle full-brake frames upon exit or disconnect."""
        stop_cmd = ControlCommand(
            raw_steering=0,
            raw_throttle=-32767,
            raw_brake=32767,
            steer_permille=0,
            throttle_permille=0,
            brake_permille=1000,
            connected=False,
            brake_override_active=False,
            estop_active=True,
        )
        for _ in range(count):
            try:
                self.send_command(stop_cmd)
            except Exception:
                break

    def close(self) -> None:
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
