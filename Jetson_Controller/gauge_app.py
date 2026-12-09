#!/usr/bin/env python3
"""
Instrument-cluster gauge for the Jetson monitor (PySide6 + QML, separate process).

Receives telemetry JSON datagrams from drive_controller.py (or fake_telemetry.py) on
localhost UDP and renders a speedometer, pedal bars, steering angle and ECU state.
Shows "NO SIGNAL" when no datagram arrived for dashboard.stale_timeout_ms.

  python3 gauge_app.py                 # windowed
  python3 gauge_app.py --fullscreen    # kiosk mode (Esc/Q quits, F toggles fullscreen)
  DISPLAY=:0 python3 gauge_app.py --fullscreen   # from an SSH session
"""

from __future__ import annotations

import argparse
import os
import signal
import sys
import time

try:
    from PySide6.QtCore import Property, QObject, QTimer, QUrl, Qt, Signal, Slot
    from PySide6.QtGui import QGuiApplication
    from PySide6.QtNetwork import QHostAddress, QUdpSocket
    from PySide6.QtQml import QQmlApplicationEngine
    from PySide6.QtQuick import QQuickWindow
except ImportError:
    print(
        "[ERROR] PySide6 is not installed. Install it with:\n"
        "    python3 -m pip install --user PySide6",
        file=sys.stderr,
    )
    sys.exit(1)

from config import DashboardConfig
from telemetry import ECU_OFF, decode_udp, rpm_to_kmh

HERE = os.path.dirname(os.path.abspath(__file__))
STALE_CHECK_MS = 100


class GaugeBackend(QObject):
    """Bridges UDP telemetry to QML properties (single 'changed' notifier)."""

    changed = Signal()

    def __init__(self, dash: DashboardConfig, units: str) -> None:
        super().__init__()
        self._dash = dash
        self._units = units
        self._stale_sec = max(0.05, dash.stale_timeout_ms / 1000.0)
        self._last_rx = 0.0
        self._signal_ok = False
        self._rx_count = 0
        self._d = {
            "rpm": 0.0, "kmh": 0.0, "pwm": 0, "steer": 0, "accel": 0, "brake": 0,
            "ecu_state": ECU_OFF, "ecu": "OFF", "motor_en": False, "motor_fresh": False,
            "hw_estop": False, "jetson_estop": False, "speed_mode": False, "target_rpm": 0.0,
            "stall_fault": False,
        }

        self._sock = QUdpSocket(self)
        self._sock.readyRead.connect(self._on_ready_read)

        self._timer = QTimer(self)
        self._timer.setInterval(STALE_CHECK_MS)
        self._timer.timeout.connect(self._check_stale)
        self._timer.start()

    def bind(self, host: str, port: int) -> bool:
        return self._sock.bind(QHostAddress(host), port)

    @property
    def socket_error(self) -> str:
        return self._sock.errorString()

    @Slot()
    def _on_ready_read(self) -> None:
        latest = None
        while self._sock.hasPendingDatagrams():
            msg = decode_udp(bytes(self._sock.receiveDatagram().data()))
            if msg is not None:
                latest = msg
        if latest is None:
            return
        # Recompute speed with the gauge's own config so both ends agree on scale
        latest["kmh"] = rpm_to_kmh(
            latest["rpm"], self._dash.wheel_diameter_mm, self._dash.final_drive_ratio
        )
        self._d = latest
        self._last_rx = time.monotonic()
        self._rx_count += 1
        self._signal_ok = True
        self.changed.emit()

    @Slot()
    def _check_stale(self) -> None:
        ok = self._last_rx > 0.0 and (time.monotonic() - self._last_rx) <= self._stale_sec
        if ok != self._signal_ok:
            self._signal_ok = ok
            self.changed.emit()

    # ---- QML-visible read-only properties ----
    rpm = Property(float, lambda s: float(s._d["rpm"]), notify=changed)
    kmh = Property(float, lambda s: float(s._d["kmh"]), notify=changed)
    pwm = Property(int, lambda s: int(s._d["pwm"]), notify=changed)
    steer = Property(int, lambda s: int(s._d["steer"]), notify=changed)
    accel = Property(int, lambda s: int(s._d["accel"]), notify=changed)
    brake = Property(int, lambda s: int(s._d["brake"]), notify=changed)
    ecuState = Property(int, lambda s: int(s._d["ecu_state"]), notify=changed)
    ecuName = Property(str, lambda s: str(s._d["ecu"]), notify=changed)
    motorEnable = Property(bool, lambda s: bool(s._d["motor_en"]), notify=changed)
    motorFresh = Property(bool, lambda s: bool(s._d["motor_fresh"]), notify=changed)
    hwEstop = Property(bool, lambda s: bool(s._d["hw_estop"]), notify=changed)
    jetsonEstop = Property(bool, lambda s: bool(s._d["jetson_estop"]), notify=changed)
    speedMode = Property(bool, lambda s: bool(s._d["speed_mode"]), notify=changed)
    targetRpm = Property(float, lambda s: float(s._d["target_rpm"]), notify=changed)
    stallFault = Property(bool, lambda s: bool(s._d["stall_fault"]), notify=changed)
    signalOk = Property(bool, lambda s: s._signal_ok, notify=changed)
    rxCount = Property(int, lambda s: s._rx_count, notify=changed)
    maxKmh = Property(float, lambda s: float(s._dash.max_kmh), constant=True)
    maxRpm = Property(float, lambda s: float(s._dash.max_rpm), constant=True)
    units = Property(str, lambda s: s._units, constant=True)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Jetson instrument-cluster gauge (PySide6/QML)")
    parser.add_argument("-c", "--config", default=os.path.join(HERE, "controller_config.json"),
                        help="JSON config (uses the 'dashboard' section)")
    parser.add_argument("--host", default=None, help="UDP bind address override")
    parser.add_argument("--port", type=int, default=None, help="UDP port override")
    parser.add_argument("--fullscreen", action="store_true", help="Start fullscreen, hide cursor")
    parser.add_argument("--units", choices=("kmh", "rpm"), default="kmh",
                        help="Main dial unit (the other one is shown below it)")
    parser.add_argument("--screenshot", default=None, metavar="PNG",
                        help="Save a screenshot after --screenshot-delay ms and exit (testing)")
    parser.add_argument("--screenshot-delay", type=int, default=1500)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    dash = DashboardConfig.from_json(args.config) if os.path.exists(args.config) else DashboardConfig()
    host = args.host or dash.udp_host
    port = args.port if args.port is not None else dash.udp_port

    app = QGuiApplication(sys.argv)
    app.setApplicationName("Jetson Gauge")
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    # Let Python see SIGINT while the Qt loop runs
    sigint_pump = QTimer()
    sigint_pump.start(200)
    sigint_pump.timeout.connect(lambda: None)

    backend = GaugeBackend(dash, args.units)
    if not backend.bind(host, port):
        print(f"[ERROR] Cannot bind UDP {host}:{port}: {backend.socket_error}", file=sys.stderr)
        return 1

    engine = QQmlApplicationEngine()
    engine.rootContext().setContextProperty("gauge", backend)
    engine.load(QUrl.fromLocalFile(os.path.join(HERE, "qml", "Main.qml")))
    if not engine.rootObjects():
        print("[ERROR] Failed to load qml/Main.qml", file=sys.stderr)
        return 1

    win = engine.rootObjects()[0]
    if not isinstance(win, QQuickWindow):
        print("[ERROR] qml/Main.qml root is not a Window", file=sys.stderr)
        return 1
    if args.fullscreen:
        win.showFullScreen()
        app.setOverrideCursor(Qt.BlankCursor)
    else:
        win.show()

    print(f"[GAUGE] Listening on udp://{host}:{port} (NO SIGNAL after {dash.stale_timeout_ms} ms)")

    if args.screenshot:
        def _grab() -> None:
            try:
                ok = win.grabWindow().save(args.screenshot)
                print(f"[GAUGE] Screenshot {'saved to' if ok else 'FAILED:'} {args.screenshot}")
            finally:
                app.quit()
        QTimer.singleShot(max(100, args.screenshot_delay), _grab)

    rc = app.exec()
    # Tear down QML before the backend so bindings never see a null 'gauge'
    del engine
    return rc


if __name__ == "__main__":
    sys.exit(main())
