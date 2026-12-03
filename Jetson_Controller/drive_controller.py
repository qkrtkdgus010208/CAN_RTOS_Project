#!/usr/bin/env python3
"""
Jetson PXN V9 Gen2 -> Input Control STM32 (RTOS) 3-Channel Split USB Controller.

Reads Steering (#0), Accel (#2), and Brake (#5) from /dev/input/js0 and sends
each signal SEPARATELY over USB CDC UART (115200 8N1) to the Input Control STM32:
  - 'W' packet : Wheel / Steering (-1000 .. +1000)
  - 'A' packet : Accel / Throttle (    0 ..  1000)
  - 'B' packet : Brake            (    0 ..  1000)

Input Control STM32 (FreeRTOS) gates/forwards these signals onto the CAN bus
(PA11/PA12, 500 kbps) according to its ECU state (OFF / RUN / E-STOP / WAIT_RESTART)
to the Motor Control STM32 (FreeRTOS).
"""

from __future__ import annotations

import argparse
import json
import os
import selectors
import sys
import termios
import time
import tty
from typing import Optional, Tuple

from serial_protocol import (
    CH_ACCEL,
    CH_BRAKE,
    CH_SYSTEM,
    CH_WHEEL,
    SYS_CMD_PWR_OFF,
    SYS_CMD_PWR_ON,
    SYS_CMD_RESTART,
    SYS_FLAG_JETSON_ESTOP,
    SYS_FLAG_WHEEL_CONNECTED,
    UsbSerialSplitSender,
    format_hex_packet,
)
from wheel_reader import ControlCommand, InputConfig, WheelInputReader


class TerminalKeyGuard:
    """Enables non-blocking single-key shortcuts without pressing Enter."""

    def __init__(self) -> None:
        self.fd: Optional[int] = None
        self.old_attr: Optional[list] = None

    def __enter__(self) -> "TerminalKeyGuard":
        if sys.stdin.isatty():
            try:
                self.fd = sys.stdin.fileno()
                self.old_attr = termios.tcgetattr(self.fd)
                tty.setcbreak(self.fd)
            except termios.error:
                self.fd = None
                self.old_attr = None
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        if self.fd is not None and self.old_attr is not None:
            try:
                termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_attr)
            except termios.error:
                pass


def render_steering_bar(steer_permille: int, width_half: int = 15) -> str:
    steps = int(round((abs(steer_permille) / 1000.0) * width_half))
    steps = max(0, min(width_half, steps))
    if steer_permille < 0:
        left = ("-" * (width_half - steps)) + ("<" * steps)
        right = "-" * width_half
    elif steer_permille > 0:
        left = "-" * width_half
        right = (">" * steps) + ("-" * (width_half - steps))
    else:
        left = "-" * width_half
        right = "-" * width_half
    return f"[{left}|{right}]"


def render_pedal_bar(permille: int, width: int = 31) -> str:
    filled = int(round((max(0, min(1000, permille)) / 1000.0) * width))
    return "[" + ("#" * filled) + ("-" * (width - filled)) + "]"


def load_serial_settings(config_path: str) -> Tuple[str, str, int, float, float]:
    with open(config_path, "r", encoding="utf-8") as fp:
        raw = json.load(fp)
    ser_cfg = raw.get("serial", {})
    port = str(ser_cfg.get("port", "/dev/ttyACM0"))
    stlink_serial = str(ser_cfg.get("stlink_serial", ""))
    baudrate = int(ser_cfg.get("baudrate", 115200))
    keepalive_hz = float(ser_cfg.get("keepalive_hz", 25.0))
    max_channel_hz = float(ser_cfg.get("max_channel_hz", 100.0))
    return port, stlink_serial, baudrate, keepalive_hz, max_channel_hz


def parse_args() -> argparse.Namespace:
    default_cfg = os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "controller_config.json"
    )
    parser = argparse.ArgumentParser(
        description="PXN V9 Gen2 -> Input STM32 (3-Channel Split USB) -> Motor STM32 (CAN)"
    )
    parser.add_argument(
        "-c",
        "--config",
        type=str,
        default=default_cfg,
        help=f"Path to JSON config (default: {default_cfg})",
    )
    parser.add_argument(
        "-p",
        "--port",
        type=str,
        default=None,
        help="Override Input STM32 serial port (e.g., /dev/ttyACM0)",
    )
    parser.add_argument(
        "--baud",
        type=int,
        default=None,
        help="Override UART baudrate (default: 115200)",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Preview 3 separated channel packets without opening USB serial",
    )
    parser.add_argument(
        "--stream",
        action="store_true",
        help="Print scrolling lines instead of interactive dashboard",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="Optional run duration in seconds (0 = run until quit)",
    )
    return parser.parse_args()


def render_dashboard(
    reader: WheelInputReader,
    sender: UsbSerialSplitSender,
    cmd: ControlCommand,
    link_banner: str,
    user_notice: str,
) -> None:
    lines = []
    lines.append("=" * 100)
    mode_tag = "DRY-RUN PREVIEW" if sender.dry_run else f"LIVE USB 3-CH SPLIT ({sender.port})"
    lines.append(
        f"Jetson Wheel/Pedals -> Input STM32 (USB Split) -> Motor STM32 (CAN) | {mode_tag}"
    )
    lines.append("-" * 100)
    lines.append(
        f"Wheel    : {reader.dev_path} ({reader.device_name}) | "
        f"Steer=#{reader.cfg.steering_axis}, Accel=#{reader.cfg.throttle_axis}, Brake=#{reader.cfg.brake_axis}"
    )
    lines.append(f"USB Link : {link_banner}")
    lines.append(
        "Keys     : [SPACE] E-Stop  [p] Toggle ECU Power  [r] ECU Restart  [b] Center Wheel  [q] Quit"
    )
    if user_notice:
        lines.append(f"Notice   : {user_notice}")
    lines.append("=" * 100)

    badges = []
    if cmd.estop_active:
        badges.append("!! JETSON E-STOP ACTIVE (ACCEL=0, BRAKE=100%) !!")
    if cmd.brake_override_active:
        badges.append("[BRAKE OVERRIDE: ACCEL CUT]")
    if not cmd.connected:
        badges.append("!! WHEEL DISCONNECTED (FAIL-SAFE) !!")
    safety_str = "  ".join(badges) if badges else "READY (Turn Ignition ON via Input STM32 BTN0 or [p] to enable CAN/Wheel/Motor)"
    lines.append(f"Safety   : {safety_str}")
    lines.append("-" * 100)

    lines.append(
        f"{'Channel':<15} {'Raw js0':>8} {'Command':>9} {'Percent':>9}  {'Visual Gauge':<33} {'Separated USB Packet'}"
    )
    lines.append("-" * 100)
    w_hex = format_hex_packet(sender.last_packets[CH_WHEEL])
    a_hex = format_hex_packet(sender.last_packets[CH_ACCEL])
    b_hex = format_hex_packet(sender.last_packets[CH_BRAKE])

    lines.append(
        f"{'1. Wheel (W)':<15} {cmd.raw_steering:>8d} {cmd.steer_permille:>+9d} "
        f"{cmd.steer_pct:>+8.1f}%  {render_steering_bar(cmd.steer_permille):<33} "
        f"[{w_hex}] (#{sender.tx_counts[CH_WHEEL]})"
    )
    lines.append(
        f"{'2. Accel (A)':<15} {cmd.raw_throttle:>8d} {cmd.throttle_permille:>9d} "
        f"{cmd.throttle_pct:>8.1f}%  {render_pedal_bar(cmd.throttle_permille):<33} "
        f"[{a_hex}] (#{sender.tx_counts[CH_ACCEL]})"
    )
    lines.append(
        f"{'3. Brake (B)':<15} {cmd.raw_brake:>8d} {cmd.brake_permille:>9d} "
        f"{cmd.brake_pct:>8.1f}%  {render_pedal_bar(cmd.brake_permille):<33} "
        f"[{b_hex}] (#{sender.tx_counts[CH_BRAKE]})"
    )
    lines.append("-" * 100)
    lines.append(f"Input ECU: {sender.last_ecu_line}")
    if sender.last_error:
        lines.append(f"UART Err : {sender.last_error} (total errs={sender.tx_errors})")
    lines.append("=" * 100)

    sys.stdout.write("\033[H" + "\n".join(f"{line}\033[K" for line in lines) + "\033[J")
    sys.stdout.flush()


def main() -> None:
    args = parse_args()

    if not os.path.exists(args.config):
        print(f"[ERROR] Config file not found: {args.config}", file=sys.stderr)
        sys.exit(1)

    input_cfg = InputConfig.from_json(args.config)
    cfg_port, cfg_stlink, cfg_baud, cfg_ka_hz, cfg_max_hz = load_serial_settings(
        args.config
    )

    port = args.port or cfg_port
    stlink_serial = "" if args.port else cfg_stlink
    baud = args.baud if args.baud is not None else cfg_baud

    reader = WheelInputReader(input_cfg)
    try:
        reader.open()
    except OSError as exc:
        print(
            f"[ERROR] Failed to open PXN V9 Gen2 device ({reader.dev_path}): {exc}\n"
            "Check USB connection with 'ls -la /dev/input/js*'.",
            file=sys.stderr,
        )
        sys.exit(1)

    sender = UsbSerialSplitSender(
        port=port,
        baudrate=baud,
        stlink_serial=stlink_serial,
        keepalive_sec=1.0 / max(1.0, cfg_ka_hz),
        min_interval_sec=1.0 / max(10.0, cfg_max_hz),
        dry_run=args.dry_run,
    )

    user_notice = ""
    if sender.dry_run:
        link_banner = f"Preview only (--dry-run) | Target={sender.port} @ {baud} bps"
    else:
        try:
            sender.open()
            link_banner = f"{sender.port} OPEN @ {baud} 8N1 (3-Channel Split: 'W' / 'A' / 'B')"
        except OSError as exc:
            sender.dry_run = True
            link_banner = f"Serial open failed ({exc}) -> Running in PREVIEW mode"

    selector = selectors.DefaultSelector()
    selector.register(reader, selectors.EVENT_READ, data="wheel")
    if not sender.dry_run and sender.fileno() >= 0:
        selector.register(sender, selectors.EVENT_READ, data="ecu_rx")
    if sys.stdin.isatty() and not args.stream:
        selector.register(sys.stdin, selectors.EVENT_READ, data="stdin")

    if not args.stream and sys.stdout.isatty():
        sys.stdout.write("\033[2J\033[H")
        sys.stdout.flush()

    start_mono = time.monotonic()
    next_ui_mono = start_mono
    ui_period = 1.0 / 25.0

    # Send initial separated frames on startup
    sender.send_split_channels(reader.get_command(), start_mono, force_all=True)

    try:
        with TerminalKeyGuard():
            running = True
            while running:
                now = time.monotonic()
                if args.duration > 0.0 and (now - start_mono) >= args.duration:
                    break

                events = selector.select(timeout=0.010)
                for key, _ in events:
                    if key.data == "wheel":
                        try:
                            reader.poll()
                        except OSError as exc:
                            user_notice = f"Wheel USB disconnected ({exc})! Sending Fail-safe stop."
                            sender.send_safe_stop_burst(count=4)
                            running = False
                            break
                    elif key.data == "ecu_rx":
                        line = sender.poll_rx_lines()
                        if line and args.stream:
                            print(f"  <- {line}", flush=True)
                    elif key.data == "stdin":
                        ch = sys.stdin.read(1)
                        if ch in ("q", "Q"):
                            running = False
                            break
                        if ch == " ":
                            engaged = reader.toggle_estop()
                            user_notice = (
                                "JETSON E-STOP ENGAGED"
                                if engaged
                                else "Jetson E-Stop released."
                            )
                        elif ch in ("b", "B"):
                            offset = reader.calibrate_center()
                            user_notice = f"Steering center calibrated (raw offset={offset})."
                        elif ch in ("p", "P"):
                            cur_cmd = reader.get_command()
                            base_sys = (SYS_FLAG_WHEEL_CONNECTED if cur_cmd.connected else 0) | (
                                SYS_FLAG_JETSON_ESTOP if cur_cmd.estop_active else 0
                            )
                            want_off = any(
                                tag in sender.last_ecu_line
                                for tag in ("st=RUN", "st=WAIT_RESTART", "st=E-STOP", "st=FAULT")
                            )
                            cmd_bit = SYS_CMD_PWR_OFF if want_off else SYS_CMD_PWR_ON
                            sender.send_single_channel(CH_SYSTEM, base_sys | cmd_bit, time.monotonic())
                            user_notice = f"Sent ECU Power {'OFF' if want_off else 'ON'} command."
                        elif ch in ("r", "R"):
                            cur_cmd = reader.get_command()
                            base_sys = (SYS_FLAG_WHEEL_CONNECTED if cur_cmd.connected else 0) | (
                                SYS_FLAG_JETSON_ESTOP if cur_cmd.estop_active else 0
                            )
                            sender.send_single_channel(CH_SYSTEM, base_sys | SYS_CMD_RESTART, time.monotonic())
                            user_notice = "Sent ECU Restart command."

                now = time.monotonic()
                cmd = reader.get_command()
                sent_w, sent_a, sent_b = sender.send_split_channels(cmd, now)

                if args.stream and (sent_w or sent_a or sent_b):
                    parts = []
                    if sent_w:
                        parts.append(
                            f"W={cmd.steer_permille:+5d} [{format_hex_packet(sender.last_packets[CH_WHEEL])}]"
                        )
                    if sent_a:
                        parts.append(
                            f"A={cmd.throttle_permille:4d} [{format_hex_packet(sender.last_packets[CH_ACCEL])}]"
                        )
                    if sent_b:
                        parts.append(
                            f"B={cmd.brake_permille:4d} [{format_hex_packet(sender.last_packets[CH_BRAKE])}]"
                        )
                    print("TX -> " + " | ".join(parts), flush=True)

                if not args.stream and sys.stdout.isatty() and now >= next_ui_mono:
                    render_dashboard(
                        reader=reader,
                        sender=sender,
                        cmd=cmd,
                        link_banner=link_banner,
                        user_notice=user_notice,
                    )
                    next_ui_mono = now + ui_period

    except KeyboardInterrupt:
        pass
    finally:
        selector.close()
        if not sender.dry_run:
            sender.send_safe_stop_burst(count=3)
        sender.close()
        reader.close()
        print("\n[STOPPED] Safe stop channel packets sent and controller closed cleanly.")


if __name__ == "__main__":
    main()
