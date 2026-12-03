#!/usr/bin/env python3
"""Unified unit tests for Jetson_Controller (config, wheel normalization, safety, USB protocol)."""

from __future__ import annotations

import os
import unittest

from config import AppConfig
from serial_protocol import (
    CH_ACCEL,
    CH_BRAKE,
    CH_SYSTEM,
    CH_WHEEL,
    SYS_CMD_PWR_OFF,
    SYS_CMD_PWR_ON,
    SYS_FLAG_JETSON_ESTOP,
    SYS_FLAG_WHEEL_CONNECTED,
    UsbSerialSplitSender,
    build_system_flags,
    pack_channel_packet,
    unpack_channel_packet,
)
from wheel_reader import (
    ControlCommand,
    compute_control_command,
    normalize_bipolar_axis,
    normalize_unipolar_pedal,
)


class TestJetsonController(unittest.TestCase):
    def setUp(self) -> None:
        cfg_path = os.path.join(
            os.path.dirname(os.path.abspath(__file__)), "controller_config.json"
        )
        self.app_cfg = AppConfig.from_json(cfg_path)
        self.cfg = self.app_cfg.input

    def test_config_axes_and_serial_loaded(self) -> None:
        self.assertEqual(self.cfg.steering_axis, 0)
        self.assertEqual(self.cfg.throttle_axis, 2)
        self.assertEqual(self.cfg.brake_axis, 5)
        self.assertEqual(self.app_cfg.serial.baudrate, 115200)
        self.assertTrue(bool(self.app_cfg.serial.stlink_serial))

    def test_steering_deadzone_and_full_scale(self) -> None:
        self.assertEqual(normalize_bipolar_axis(0, deadzone_pct=2.0), 0)
        self.assertEqual(normalize_bipolar_axis(300, deadzone_pct=2.0), 0)
        self.assertEqual(normalize_bipolar_axis(-300, deadzone_pct=2.0), 0)
        self.assertEqual(normalize_bipolar_axis(-32767, deadzone_pct=2.0), -1000)
        self.assertEqual(normalize_bipolar_axis(32767, deadzone_pct=2.0), 1000)

    def test_pedal_normalization_bounds(self) -> None:
        self.assertEqual(normalize_unipolar_pedal(-32767), 0)
        self.assertEqual(normalize_unipolar_pedal(-32000), 0)
        self.assertEqual(normalize_unipolar_pedal(32767), 1000)
        self.assertEqual(
            normalize_unipolar_pedal(0, bottom_deadzone_pct=0.0, top_deadzone_pct=0.0),
            500,
        )

    def test_brake_override_cuts_throttle(self) -> None:
        cmd = compute_control_command(
            raw_steering=0,
            raw_throttle=32767,
            raw_brake=0,
            cfg=self.cfg,
        )
        self.assertEqual(cmd.throttle_permille, 0)
        self.assertGreater(cmd.brake_permille, 400)
        self.assertTrue(cmd.brake_override_active)

    def test_estop_and_disconnect_failsafe(self) -> None:
        cmd_estop = compute_control_command(
            raw_steering=15000,
            raw_throttle=32767,
            raw_brake=-32767,
            cfg=self.cfg,
            estop_active=True,
        )
        self.assertEqual(cmd_estop.throttle_permille, 0)
        self.assertEqual(cmd_estop.brake_permille, 1000)
        self.assertTrue(cmd_estop.estop_active)

        cmd_disc = compute_control_command(
            raw_steering=15000,
            raw_throttle=32767,
            raw_brake=-32767,
            cfg=self.cfg,
            connected=False,
        )
        self.assertEqual((cmd_disc.steer_permille, cmd_disc.throttle_permille, cmd_disc.brake_permille), (0, 0, 1000))
        self.assertFalse(cmd_disc.connected)

    def test_pack_unpack_channels_and_checksum(self) -> None:
        for val in (-1000, -345, 0, 512, 1000):
            pkt = pack_channel_packet(CH_WHEEL, val, seq=42)
            self.assertEqual(len(pkt), 6)
            dec = unpack_channel_packet(pkt)
            self.assertEqual((dec.channel, dec.value, dec.seq), ("W", val, 42))

        dec_a = unpack_channel_packet(pack_channel_packet(CH_ACCEL, 750, seq=7))
        dec_b = unpack_channel_packet(pack_channel_packet(CH_BRAKE, 250, seq=8))
        self.assertEqual((dec_a.channel, dec_a.value, dec_a.seq), ("A", 750, 7))
        self.assertEqual((dec_b.channel, dec_b.value, dec_b.seq), ("B", 250, 8))

        corrupted = bytearray(pack_channel_packet(CH_WHEEL, -500, seq=1))
        corrupted[2] ^= 0x01
        with self.assertRaises(ValueError):
            unpack_channel_packet(bytes(corrupted))

    def test_independent_channel_triggers(self) -> None:
        sender = UsbSerialSplitSender(dry_run=True, keepalive_sec=1.0, min_interval_sec=0.01)
        cmd0 = ControlCommand(0, -32767, -32767, 0, 0, 0)
        self.assertEqual(sender.send_split_channels(cmd0, now_mono=1.0, force_all=True), (True, True, True))

        cmd_w = ControlCommand(10000, -32767, -32767, 300, 0, 0)
        self.assertEqual(sender.send_split_channels(cmd_w, now_mono=1.02), (True, False, False))

        cmd_a = ControlCommand(10000, 0, -32767, 300, 500, 0)
        self.assertEqual(sender.send_split_channels(cmd_a, now_mono=1.04), (False, True, False))

        cmd_b = ControlCommand(10000, -32767, 0, 300, 500, 600)
        self.assertEqual(sender.send_split_channels(cmd_b, now_mono=1.06), (False, False, True))

    def test_system_flags_and_ecu_power_toggle(self) -> None:
        sender = UsbSerialSplitSender(dry_run=True)
        cmd = ControlCommand(0, -32767, -32767, 0, 0, 0, connected=True, estop_active=False)
        self.assertEqual(build_system_flags(cmd), SYS_FLAG_WHEEL_CONNECTED)
        self.assertEqual(
            build_system_flags(cmd, SYS_CMD_PWR_ON),
            SYS_FLAG_WHEEL_CONNECTED | SYS_CMD_PWR_ON,
        )

        sender.last_ecu_line = "[INPUT_ECU] st=OFF en=0"
        self.assertFalse(sender.is_ecu_powered)
        self.assertTrue(sender.send_ecu_power_toggle(cmd, now_mono=1.0))
        dec_on = unpack_channel_packet(sender.last_packets[CH_SYSTEM])
        self.assertEqual(dec_on.value, SYS_FLAG_WHEEL_CONNECTED | SYS_CMD_PWR_ON)

        sender.last_ecu_line = "[INPUT_ECU] st=FAULT en=0"
        self.assertTrue(sender.is_ecu_powered)
        self.assertFalse(sender.send_ecu_power_toggle(cmd, now_mono=1.1))
        dec_off = unpack_channel_packet(sender.last_packets[CH_SYSTEM])
        self.assertEqual(dec_off.value, SYS_FLAG_WHEEL_CONNECTED | SYS_CMD_PWR_OFF)

        cmd_estop = ControlCommand(0, -32767, 32767, 0, 0, 1000, connected=True, estop_active=True)
        self.assertEqual(
            build_system_flags(cmd_estop),
            SYS_FLAG_WHEEL_CONNECTED | SYS_FLAG_JETSON_ESTOP,
        )


if __name__ == "__main__":
    unittest.main()
