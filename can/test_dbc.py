#!/usr/bin/env python3
"""
Checks can_rtos.dbc against the firmware's can_proto.h.

The firmware header is compiled on the host with gcc; a tiny C program fills each
CAN payload struct with known values and prints the raw bytes. Those bytes are
then decoded with the DBC signal definitions and compared with the values put in.

Runs with the standard library only (needs gcc). If `cantools` is installed it is
also used to load the DBC and decode the same bytes.

    python3 can/test_dbc.py
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
DBC_PATH = os.path.join(HERE, "can_rtos.dbc")
HEADERS = [
    os.path.join(ROOT, "Input_Controller", "Core", "Inc", "can_proto.h"),
    os.path.join(ROOT, "Motor_Controller", "Core", "Inc", "can_proto.h"),
]

# (frame id, C struct, {C field: value}, {DBC signal: expected physical value})
CASES = [
    (0x050, "CanEcuStatusPayload_t",
     {"ecu_state": "ECU_ESTOP", "motor_enable": 0, "flags": "ECU_FLAG_HW_ESTOP_ACTIVE | ECU_FLAG_JETSON_ESTOP", "alive_cnt": 201},
     {"EcuState": 2, "MotorEnable": 0, "JetsonLinkOk": 0, "HwEstopActive": 1, "JetsonEstop": 1, "AliveCnt": 201}),
    (0x050, "CanEcuStatusPayload_t",
     {"ecu_state": "ECU_RUN", "motor_enable": 1, "flags": "ECU_FLAG_JETSON_LINK_OK", "alive_cnt": 7},
     {"EcuState": 1, "MotorEnable": 1, "JetsonLinkOk": 1, "HwEstopActive": 0, "JetsonEstop": 0,
      "SpeedMode": 0, "AliveCnt": 7}),
    (0x050, "CanEcuStatusPayload_t",
     {"ecu_state": "ECU_RUN", "motor_enable": 1, "flags": "ECU_FLAG_JETSON_LINK_OK | ECU_FLAG_SPEED_MODE", "alive_cnt": 8},
     {"EcuState": 1, "MotorEnable": 1, "JetsonLinkOk": 1, "HwEstopActive": 0, "JetsonEstop": 0,
      "SpeedMode": 1, "AliveCnt": 8}),
    (0x102, "CanWheelPayload_t",
     {"steer_permille": -1000, "flags": "CAN_CTRL_FLAG_MOTOR_ENABLE", "seq": 255},
     {"SteerPct": -100.0, "MotorEnable": 1, "Seq": 255}),
    (0x102, "CanWheelPayload_t",
     {"steer_permille": 325, "flags": 0, "seq": 3},
     {"SteerPct": 32.5, "MotorEnable": 0, "Seq": 3}),
    (0x103, "CanAccelPayload_t",
     {"accel_permille": 640, "flags": "CAN_CTRL_FLAG_MOTOR_ENABLE", "seq": 42},
     {"AccelPct": 64.0, "MotorEnable": 1, "Seq": 42}),
    (0x101, "CanBrakePayload_t",
     {"brake_permille": 1000, "flags": "CAN_BRAKE_FLAG_EMERGENCY", "seq": 9},
     {"BrakePct": 100.0, "Emergency": 1, "Seq": 9}),
    (0x200, "CanMotorFeedbackPayload_t",
     {"rpm_x10": -2143, "pwm_pct": -64, "steer_pct": 33, "servo_us": 1850, "flags": 0, "target_rpm_div2": 0},
     {"Rpm": -214.3, "PwmPct": -64, "SteerPct": 33, "ServoUs": 1850, "SpeedModeActive": 0, "StallFault": 0, "TargetRpm": 0}),
    (0x200, "CanMotorFeedbackPayload_t",
     {"rpm_x10": 0, "pwm_pct": 0, "steer_pct": 0, "servo_us": 1850,
      "flags": "MOTOR_FB_FLAG_SPEED_MODE | MOTOR_FB_FLAG_STALL_FAULT", "target_rpm_div2": 60},
     {"Rpm": 0.0, "PwmPct": 0, "SteerPct": 0, "ServoUs": 1850, "SpeedModeActive": 1, "StallFault": 1, "TargetRpm": 120}),
    (0x200, "CanMotorFeedbackPayload_t",
     {"rpm_x10": 2997, "pwm_pct": 100, "steer_pct": -100, "servo_us": 2300,
      "flags": "MOTOR_FB_FLAG_SPEED_MODE", "target_rpm_div2": 150},
     {"Rpm": 299.7, "PwmPct": 100, "SteerPct": -100, "ServoUs": 2300, "SpeedModeActive": 1, "StallFault": 0, "TargetRpm": 300}),
]


def parse_dbc(path):
    """Minimal parser for the BO_/SG_ lines this project uses (little-endian only)."""
    msgs = {}
    cur = None
    bo = re.compile(r"^BO_ (\d+) (\w+): (\d+) (\w+)")
    sg = re.compile(r"^\s*SG_ (\w+) : (\d+)\|(\d+)@([01])([+-]) \(([-\d.eE]+),([-\d.eE]+)\)")
    with open(path, encoding="utf-8") as f:
        for line in f:
            m = bo.match(line)
            if m:
                cur = {"name": m.group(2), "dlc": int(m.group(3)), "signals": {}}
                msgs[int(m.group(1))] = cur
                continue
            m = sg.match(line)
            if m and cur is not None:
                name, start, length, order, sign, factor, offset = m.groups()
                if order != "1":
                    raise ValueError(f"{name}: only little-endian (@1) is supported here")
                cur["signals"][name] = (int(start), int(length), sign == "-", float(factor), float(offset))
            elif not line.strip():
                cur = None
    return msgs


def decode(sigdef, data):
    start, length, signed, factor, offset = sigdef
    raw = (int.from_bytes(data, "little") >> start) & ((1 << length) - 1)
    if signed and raw & (1 << (length - 1)):
        raw -= 1 << length
    value = raw * factor + offset
    return round(value, 6) if factor != 1 else int(value)


def build_c_program(header):
    body = []
    for idx, (_, struct, fields, _) in enumerate(CASES):
        body.append(f"  {{ {struct} p; memset(&p, 0, sizeof p);")
        for k, v in fields.items():
            body.append(f"    p.{k} = {v};")
        body.append(f'    printf("{idx} %u", (unsigned)sizeof p); dump(&p, sizeof p); }}')
    return (
        "#include <stdio.h>\n#include <string.h>\n"
        f'#include "{header}"\n'
        "static void dump(const void *v, size_t n){const unsigned char *b=v;"
        'for(size_t i=0;i<n;i++)printf(" %02x",b[i]);printf("\\n");}\n'
        "int main(void){\n" + "\n".join(body) + "\n  return 0;\n}\n"
    )


def struct_bytes(header):
    """Returns {case index: bytes} produced by the real firmware structs."""
    gcc = shutil.which("gcc") or shutil.which("cc")
    if not gcc:
        raise unittest.SkipTest("no host C compiler")
    with tempfile.TemporaryDirectory() as tmp:
        src = os.path.join(tmp, "dump.c")
        exe = os.path.join(tmp, "dump")
        with open(src, "w") as f:
            f.write(build_c_program(header))
        subprocess.run([gcc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-o", exe, src], check=True)
        out = subprocess.run([exe], check=True, capture_output=True, text=True).stdout
    result = {}
    for line in out.splitlines():
        parts = line.split()
        idx, size = int(parts[0]), int(parts[1])
        data = bytes(int(x, 16) for x in parts[2:])
        assert len(data) == size
        result[idx] = data
    return result


class TestDbcMatchesFirmware(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.msgs = parse_dbc(DBC_PATH)
        cls.frames = struct_bytes(HEADERS[0])

    def test_headers_identical(self):
        with open(HEADERS[0], "rb") as a, open(HEADERS[1], "rb") as b:
            self.assertEqual(a.read(), b.read(), "can_proto.h differs between boards")

    def test_message_ids_and_dlc(self):
        for idx, (fid, struct, _, _) in enumerate(CASES):
            with self.subTest(frame=hex(fid)):
                self.assertIn(fid, self.msgs)
                self.assertEqual(self.msgs[fid]["dlc"], len(self.frames[idx]), f"DLC vs sizeof({struct})")

    def test_signals_decode_firmware_bytes(self):
        for idx, (fid, _, _, expected) in enumerate(CASES):
            sigs = self.msgs[fid]["signals"]
            data = self.frames[idx]
            for name, want in expected.items():
                with self.subTest(frame=hex(fid), signal=name, data=data.hex(" ")):
                    self.assertIn(name, sigs)
                    self.assertAlmostEqual(decode(sigs[name], data), want, places=6)

    def test_cantools_if_available(self):
        try:
            import cantools  # noqa: F401
        except ImportError:
            self.skipTest("cantools not installed (pip install --user cantools)")
        db = cantools.database.load_file(DBC_PATH)
        for idx, (fid, _, _, expected) in enumerate(CASES):
            decoded = db.decode_message(fid, self.frames[idx], decode_choices=False)
            for name, want in expected.items():
                with self.subTest(frame=hex(fid), signal=name):
                    self.assertAlmostEqual(float(decoded[name]), want, places=6)


if __name__ == "__main__":
    sys.exit(unittest.main(verbosity=2))
