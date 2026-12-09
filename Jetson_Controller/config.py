#!/usr/bin/env python3
"""Typed configuration models and JSON loader for Jetson_Controller."""

from __future__ import annotations

from dataclasses import dataclass
import json
from typing import Any, Dict


@dataclass(frozen=True)
class InputConfig:
    """PXN V9 Gen2 joydev mapping, deadzone, and longitudinal safety settings."""

    device: str = "/dev/input/js0"
    vendor_id: str = "36e6"
    product_id: str = "4001"
    steering_axis: int = 0
    throttle_axis: int = 2
    brake_axis: int = 5
    mode_button: int = 12   # Wheel button toggling open-loop / closed-loop speed mode (-1 = none)
    invert_steering: bool = False
    invert_throttle: bool = False
    invert_brake: bool = False
    steering_deadzone_pct: float = 2.0
    pedal_bottom_deadzone_pct: float = 2.0
    pedal_top_deadzone_pct: float = 1.0
    brake_override_enabled: bool = True
    brake_override_threshold_permille: int = 50

    @classmethod
    def from_dict(cls, raw: Dict[str, Any]) -> "InputConfig":
        inp = raw.get("input", {})
        saf = raw.get("safety", {})
        return cls(
            device=str(inp.get("device", "/dev/input/js0")),
            vendor_id=str(inp.get("vendor_id", "36e6")).lower(),
            product_id=str(inp.get("product_id", "4001")).lower(),
            steering_axis=int(inp.get("steering_axis", 0)),
            throttle_axis=int(inp.get("throttle_axis", 2)),
            brake_axis=int(inp.get("brake_axis", 5)),
            mode_button=int(inp.get("mode_button", 12)),
            invert_steering=bool(inp.get("invert_steering", False)),
            invert_throttle=bool(inp.get("invert_throttle", False)),
            invert_brake=bool(inp.get("invert_brake", False)),
            steering_deadzone_pct=float(inp.get("steering_deadzone_pct", 2.0)),
            pedal_bottom_deadzone_pct=float(inp.get("pedal_bottom_deadzone_pct", 2.0)),
            pedal_top_deadzone_pct=float(inp.get("pedal_top_deadzone_pct", 1.0)),
            brake_override_enabled=bool(saf.get("brake_override_enabled", True)),
            brake_override_threshold_permille=int(
                saf.get("brake_override_threshold_permille", 50)
            ),
        )

    @classmethod
    def from_json(cls, config_path: str) -> "InputConfig":
        with open(config_path, "r", encoding="utf-8") as fp:
            return cls.from_dict(json.load(fp))


@dataclass(frozen=True)
class SerialConfig:
    """USB CDC UART link settings for Jetson -> Input_Controller STM32."""

    port: str = "/dev/ttyACM0"
    stlink_serial: str = ""
    baudrate: int = 115200
    keepalive_hz: float = 25.0
    max_channel_hz: float = 100.0

    @classmethod
    def from_dict(cls, raw: Dict[str, Any]) -> "SerialConfig":
        ser = raw.get("serial", {})
        return cls(
            port=str(ser.get("port", "/dev/ttyACM0")),
            stlink_serial=str(ser.get("stlink_serial", "")),
            baudrate=int(ser.get("baudrate", 115200)),
            keepalive_hz=float(ser.get("keepalive_hz", 25.0)),
            max_channel_hz=float(ser.get("max_channel_hz", 100.0)),
        )


@dataclass(frozen=True)
class DashboardConfig:
    """Telemetry UDP link and instrument-cluster gauge settings."""

    udp_host: str = "127.0.0.1"
    udp_port: int = 47800
    wheel_diameter_mm: float = 65.0
    final_drive_ratio: float = 1.0
    max_rpm: float = 300.0
    max_kmh: float = 5.0
    stale_timeout_ms: int = 500

    @classmethod
    def from_dict(cls, raw: Dict[str, Any]) -> "DashboardConfig":
        d = raw.get("dashboard", {})
        return cls(
            udp_host=str(d.get("udp_host", "127.0.0.1")),
            udp_port=int(d.get("udp_port", 47800)),
            wheel_diameter_mm=float(d.get("wheel_diameter_mm", 65.0)),
            final_drive_ratio=float(d.get("final_drive_ratio", 1.0)),
            max_rpm=float(d.get("max_rpm", 300.0)),
            max_kmh=float(d.get("max_kmh", 5.0)),
            stale_timeout_ms=int(d.get("stale_timeout_ms", 500)),
        )

    @classmethod
    def from_json(cls, config_path: str) -> "DashboardConfig":
        with open(config_path, "r", encoding="utf-8") as fp:
            return cls.from_dict(json.load(fp))


@dataclass(frozen=True)
class AppConfig:
    """Top-level configuration parsed once from controller_config.json."""

    input: InputConfig
    serial: SerialConfig
    dashboard: DashboardConfig = DashboardConfig()

    @classmethod
    def from_json(cls, config_path: str) -> "AppConfig":
        with open(config_path, "r", encoding="utf-8") as fp:
            raw = json.load(fp)
        return cls(
            input=InputConfig.from_dict(raw),
            serial=SerialConfig.from_dict(raw),
            dashboard=DashboardConfig.from_dict(raw),
        )
