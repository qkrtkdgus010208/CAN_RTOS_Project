#!/usr/bin/env python3
"""Unit tests for the 3-channel separated USB serial protocol."""

import unittest

from serial_protocol import (
    CH_ACCEL,
    CH_BRAKE,
    CH_SYSTEM,
    CH_WHEEL,
    UsbSerialSplitSender,
    pack_channel_packet,
    unpack_channel_packet,
)
from wheel_reader import ControlCommand


class TestSerialSplitProtocol(unittest.TestCase):
    def test_pack_unpack_wheel_negative_positive(self) -> None:
        for val in (-1000, -345, 0, 512, 1000):
            pkt = pack_channel_packet(CH_WHEEL, val, seq=42)
            self.assertEqual(len(pkt), 6)
            dec = unpack_channel_packet(pkt)
            self.assertEqual(dec.channel, "W")
            self.assertEqual(dec.value, val)
            self.assertEqual(dec.seq, 42)

    def test_pack_unpack_accel_and_brake(self) -> None:
        pkt_a = pack_channel_packet(CH_ACCEL, 750, seq=7)
        pkt_b = pack_channel_packet(CH_BRAKE, 250, seq=8)
        dec_a = unpack_channel_packet(pkt_a)
        dec_b = unpack_channel_packet(pkt_b)
        self.assertEqual((dec_a.channel, dec_a.value, dec_a.seq), ("A", 750, 7))
        self.assertEqual((dec_b.channel, dec_b.value, dec_b.seq), ("B", 250, 8))

    def test_checksum_corruption_detected(self) -> None:
        pkt = bytearray(pack_channel_packet(CH_WHEEL, -500, seq=1))
        pkt[2] ^= 0x01
        with self.assertRaises(ValueError):
            unpack_channel_packet(bytes(pkt))

    def test_independent_channel_triggers(self) -> None:
        sender = UsbSerialSplitSender(dry_run=True, keepalive_sec=1.0, min_interval_sec=0.01)
        cmd0 = ControlCommand(0, -32767, -32767, 0, 0, 0)
        sw, sa, sb = sender.send_split_channels(cmd0, now_mono=1.0, force_all=True)
        self.assertTrue(sw and sa and sb)

        # Move ONLY wheel after 20ms -> ONLY Wheel ('W') packet is sent!
        cmd_wheel_only = ControlCommand(10000, -32767, -32767, 300, 0, 0)
        sw, sa, sb = sender.send_split_channels(cmd_wheel_only, now_mono=1.02)
        self.assertEqual((sw, sa, sb), (True, False, False))

        # Press ONLY accel after another 20ms -> ONLY Accel ('A') packet is sent!
        cmd_accel_only = ControlCommand(10000, 0, -32767, 300, 500, 0)
        sw, sa, sb = sender.send_split_channels(cmd_accel_only, now_mono=1.04)
        self.assertEqual((sw, sa, sb), (False, True, False))

        # Press ONLY brake after another 20ms -> ONLY Brake ('B') packet is sent!
        cmd_brake_only = ControlCommand(10000, -32767, 0, 300, 500, 600)
        sw, sa, sb = sender.send_split_channels(cmd_brake_only, now_mono=1.06)
        self.assertEqual((sw, sa, sb), (False, False, True))


if __name__ == "__main__":
    unittest.main()
