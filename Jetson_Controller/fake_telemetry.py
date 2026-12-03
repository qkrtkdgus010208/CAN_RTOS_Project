#!/usr/bin/env python3
"""
Hardware-free telemetry source for the gauge (gauge_app.py).

Sends the same UDP JSON datagrams drive_controller.py forwards from Input_Controller,
so the gauge can be tested without wheel, STM32 boards or motor.

  python3 fake_telemetry.py                      # 'drive' scenario at 20 Hz
  python3 fake_telemetry.py --scenario estop     # cycles OFF/RUN/E-STOP/WAIT/FAULT/link-lost
  python3 fake_telemetry.py --scenario dropout   # 2 s on / 1 s silent -> NO SIGNAL
"""

from __future__ import annotations

import argparse
import math
import os
import time

from config import DashboardConfig
from telemetry import (
    ECU_ESTOP,
    ECU_FAULT,
    ECU_OFF,
    ECU_RUN,
    ECU_WAIT_RESTART,
    TLM_FLAG_HW_ESTOP,
    TLM_FLAG_JETSON_ESTOP,
    TLM_FLAG_MOTOR_ENABLE,
    TLM_FLAG_MOTOR_FB_FRESH,
    TelemetrySnapshot,
    TelemetryUdpPublisher,
)

RUN_FLAGS = TLM_FLAG_MOTOR_ENABLE | TLM_FLAG_MOTOR_FB_FRESH
DRIVE_PERIOD_SEC = 20.0


def _lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * max(0.0, min(1.0, t))


def drive_profile(t: float, max_rpm: float) -> TelemetrySnapshot:
    """20 s loop: accelerate, cruise, coast, brake, reverse, idle; sine steering."""
    p = t % DRIVE_PERIOD_SEC
    top = max_rpm * 0.85
    if p < 4.0:
        rpm, accel, brake = _lerp(0, top, p / 4.0), 800, 0
    elif p < 8.0:
        rpm, accel, brake = top * (0.95 + 0.05 * math.sin(p * 3.0)), 450, 0
    elif p < 11.0:
        rpm, accel, brake = _lerp(top, top * 0.6, (p - 8.0) / 3.0), 0, 0
    elif p < 13.0:
        rpm, accel, brake = _lerp(top * 0.6, 0, (p - 11.0) / 2.0), 0, 750
    elif p < 17.0:
        rpm, accel, brake = -max_rpm * 0.3 * math.sin(math.pi * (p - 13.0) / 4.0), 300, 0
    else:
        rpm, accel, brake = 0.0, 0, 0
    pwm = int(round(100.0 * rpm / max_rpm)) if max_rpm > 0 else 0
    steer = int(700 * math.sin(2.0 * math.pi * t / 7.0))
    return TelemetrySnapshot(
        rpm=round(rpm, 1), pwm_pct=max(-100, min(100, pwm)), steer_permille=steer,
        accel_permille=accel, brake_permille=brake, ecu_state=ECU_RUN, flags=RUN_FLAGS,
    )


def estop_profile(t: float, max_rpm: float) -> TelemetrySnapshot:
    """Cycles through every ECU state (3 s each), incl. RUN with motor link lost."""
    phase = int(t // 3.0) % 6
    if phase == 0:
        return TelemetrySnapshot(ecu_state=ECU_OFF, brake_permille=0)
    if phase == 1:
        snap = drive_profile(2.0 + (t % 3.0), max_rpm)
        return snap
    if phase == 2:
        return TelemetrySnapshot(ecu_state=ECU_ESTOP, brake_permille=1000,
                                 flags=TLM_FLAG_HW_ESTOP | TLM_FLAG_MOTOR_FB_FRESH)
    if phase == 3:
        return TelemetrySnapshot(ecu_state=ECU_WAIT_RESTART, flags=TLM_FLAG_MOTOR_FB_FRESH)
    if phase == 4:
        return TelemetrySnapshot(ecu_state=ECU_FAULT, brake_permille=1000,
                                 flags=TLM_FLAG_JETSON_ESTOP | TLM_FLAG_MOTOR_FB_FRESH)
    return TelemetrySnapshot(ecu_state=ECU_RUN, flags=TLM_FLAG_MOTOR_ENABLE)  # link lost


def main() -> None:
    here = os.path.dirname(os.path.abspath(__file__))
    parser = argparse.ArgumentParser(description="Fake telemetry UDP source for gauge_app.py")
    parser.add_argument("-c", "--config", default=os.path.join(here, "controller_config.json"))
    parser.add_argument("--scenario", choices=("drive", "estop", "dropout"), default="drive")
    parser.add_argument("--host", default=None)
    parser.add_argument("--port", type=int, default=None)
    parser.add_argument("--hz", type=float, default=20.0, help="Send rate (firmware: 20 Hz)")
    parser.add_argument("--duration", type=float, default=0.0, help="Seconds (0 = forever)")
    args = parser.parse_args()

    dash = DashboardConfig.from_json(args.config) if os.path.exists(args.config) else DashboardConfig()
    pub = TelemetryUdpPublisher(
        host=args.host or dash.udp_host,
        port=args.port if args.port is not None else dash.udp_port,
        wheel_diameter_mm=dash.wheel_diameter_mm,
        final_drive_ratio=dash.final_drive_ratio,
    )
    period = 1.0 / max(1.0, args.hz)
    print(f"[FAKE] scenario={args.scenario} -> udp://{pub.addr[0]}:{pub.addr[1]} @ {args.hz:.0f} Hz "
          "(Ctrl+C to stop)")

    start = time.monotonic()
    next_tick = start
    last_print = -1
    try:
        while True:
            now = time.monotonic()
            t = now - start
            if args.duration > 0.0 and t >= args.duration:
                break

            if args.scenario == "estop":
                snap = estop_profile(t, dash.max_rpm)
            else:
                snap = drive_profile(t, dash.max_rpm)

            silent = args.scenario == "dropout" and (t % 3.0) >= 2.0
            if not silent:
                pub.send(snap)

            if int(t) != last_print:
                last_print = int(t)
                state = "(silent)" if silent else f"{snap.ecu_name:<12} rpm={snap.rpm:+7.1f}"
                print(f"  t={t:5.1f}s {state}", flush=True)

            next_tick += period
            time.sleep(max(0.0, next_tick - time.monotonic()))
    except KeyboardInterrupt:
        pass
    finally:
        pub.close()
        print(f"[FAKE] sent {pub.sent} datagrams")


if __name__ == "__main__":
    main()
