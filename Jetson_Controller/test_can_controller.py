#!/usr/bin/env python3
"""Unit tests for PXN V9 Gen2 normalization, safety interlocks, and CAN framing."""

from __future__ import annotations

import os
import unittest

from can_protocol import (
    FLAG_BRAKE_OVERRIDE,
    FLAG_ESTOP_ACTIVE,
    FLAG_WHEEL_CONNECTED,
    pack_drive_payload,
    unpack_drive_payload,
)
from wheel_reader import (
    InputConfig,
    compute_control_command,
    normalize_bipolar_axis,
    normalize_unipolar_pedal,
)


class ControllerProtocolTests(unittest.TestCase):
    def setUp(self) -> None:
        cfg_path = os.path.join(
            os.path.dirname(os.path.abspath(__file__)), "controller_config.json"
        )
        self.cfg = InputConfig.from_json(cfg_path)

    def test_config_axes_match_pxn_v9_gen2(self) -> None:
        self.assertEqual(self.cfg.steering_axis, 0)
        self.assertEqual(self.cfg.throttle_axis, 2)
        self.assertEqual(self.cfg.brake_axis, 5)

    def test_steering_deadzone_and_full_scale(self) -> None:
        self.assertEqual(normalize_bipolar_axis(0, deadzone_pct=2.0), 0)
        self.assertEqual(normalize_bipolar_axis(300, deadzone_pct=2.0), 0)
        self.assertEqual(normalize_bipolar_axis(-300, deadzone_pct=2.0), 0)
        self.assertEqual(normalize_bipolar_axis(-32767, deadzone_pct=2.0), -1000)
        self.assertEqual(normalize_bipolar_axis(32767, deadzone_pct=2.0), 1000)

    def test_pedal_normalization_bounds(self) -> None:
        self.assertEqual(normalize_unipolar_pedal(-32767), 0)
        self.assertEqual(normalize_unipolar_pedal(-32000), 0)  # inside 2% bottom deadzone
        self.assertEqual(normalize_unipolar_pedal(32767), 1000)
        mid = normalize_unipolar_pedal(0, bottom_deadzone_pct=0.0, top_deadzone_pct=0.0)
        self.assertEqual(mid, 500)

    def test_brake_override_cuts_throttle(self) -> None:
        cmd = compute_control_command(
            raw_steering=0,
            raw_throttle=32767,  # 100% throttle pressed
            raw_brake=0,         # ~50% brake pressed (>= 5% threshold)
            cfg=self.cfg,
        )
        self.assertEqual(cmd.throttle_permille, 0)
        self.assertGreater(cmd.brake_permille, 400)
        self.assertTrue(cmd.brake_override_active)

    def test_disconnect_failsafe_forces_full_brake(self) -> None:
        cmd = compute_control_command(
            raw_steering=15000,
            raw_throttle=32767,
            raw_brake=-32767,
            cfg=self.cfg,
            connected=False,
        )
        self.assertEqual(cmd.steer_permille, 0)
        self.assertEqual(cmd.throttle_permille, 0)
        self.assertEqual(cmd.brake_permille, 1000)
        self.assertFalse(cmd.connected)

    def test_can_payload_roundtrip_little_endian(self) -> None:
        cmd = compute_control_command(
            raw_steering=-32767,
            raw_throttle=32767,
            raw_brake=-32767,
            cfg=self.cfg,
        )
        payload = pack_drive_payload(cmd, alive_counter=42)
        self.assertEqual(len(payload), 8)
        # -1000 in int16 little-endian is 0xFC18 -> [0x18, 0xFC]
        self.assertEqual(payload[0:2], b"\x18\xfc")
        # +1000 in uint16 little-endian is 0x03E8 -> [0xE8, 0x03]
        self.assertEqual(payload[2:4], b"\xe8\x03")
        # 0 brake -> [0x00, 0x00]
        self.assertEqual(payload[4:6], b"\x00\x00")

        decoded = unpack_drive_payload(payload)
        self.assertEqual(decoded.steer_permille, -1000)
        self.assertEqual(decoded.throttle_permille, 1000)
        self.assertEqual(decoded.brake_permille, 0)
        self.assertEqual(decoded.flags, FLAG_WHEEL_CONNECTED)
        self.assertFalse(decoded.brake_override)
        self.assertFalse(decoded.estop)
        self.assertEqual(decoded.alive_counter, 42)


if __name__ == "__main__":
    unittest.main()
