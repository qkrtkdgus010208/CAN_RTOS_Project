# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## System overview

Three cooperating programs form a drive-by-wire chain for a small RC-style vehicle:

```
PXN V9 wheel/pedals ─(joydev /dev/input/js0)─▶ Jetson_Controller (Python, runs on this Jetson)
   ─(USB CDC UART 115200 8N1, 6-byte 'W'/'A'/'B'/'S' packets)─▶ Input_Controller (STM32F103RB + FreeRTOS)
   ─(CAN 500 kbps, PA11/PA12)─▶ Motor_Controller (STM32F103RB + FreeRTOS) ─▶ steering servo + L298N DC motor
   ◀─ 0x200 motor feedback (RPM/PWM/servo) back over CAN
```

Each subdirectory has a Korean README with pinmaps, task tables and state/LED tables; consult it before changing hardware-facing behavior. Wiring diagrams are the `*_배선도.png` files.

## Commands

Firmware (both boards share the same hand-written Makefile; only `TARGET` and `STLINK_SERIAL` differ):

```bash
make -C Input_Controller -j4          # builds build/Input_Controller.{elf,bin}
make -C Input_Controller flash        # st-flash to the board with that ST-LINK serial
make -C Motor_Controller -j4
make -C Motor_Controller flash
make -C <board> clean
```

- Toolchain: uses `/home/aidl/toolchain/bin/arm-none-eabi-*` if present, otherwise `arm-none-eabi-*` on PATH (override with `TOOLCHAIN_DIR=`).
- Two Nucleo boards are attached at once; flashing is disambiguated by ST-LINK serial (Input `0669FF504857788667213946`, Motor `066AFF504857788667213632`). The Jetson side also uses the Input board's ST-LINK serial (`controller_config.json` → `serial.stlink_serial`) to auto-find its `/dev/ttyACM*` port.
- Builds use `-Wall -Wextra`; keep them warning-free.

Jetson controller (stdlib only, no pip dependencies):

```bash
cd Jetson_Controller
python3 drive_controller.py              # live dashboard; keys: p ignition, r restart, SPACE Jetson E-Stop, b recenter, q quit
python3 drive_controller.py --dry-run    # no serial port, preview packets
python3 drive_controller.py --stream     # line log instead of dashboard
python3 -m unittest test_controller.py -v
python3 -m unittest test_controller.TestJetsonController.test_brake_override_cuts_throttle -v   # single test
python3 gauge_app.py [--fullscreen]      # PySide6 instrument cluster (only this needs PySide6)
python3 fake_telemetry.py --scenario drive|estop|dropout   # hardware-free gauge data
```

Tests must be run from inside `Jetson_Controller/` (modules import each other as top-level modules).

## Architecture notes

### Shared protocol — keep in sync
`Core/Inc/can_proto.h` exists in **both** firmware projects and must stay byte-identical (it is currently identical; check with `diff`). It defines both the USB serial packet format and the CAN IDs/payload structs (`0x050` ECU status, `0x101` steer, `0x102` accel, `0x103` brake, `0x200` feedback) plus `EcuState_t`. `Jetson_Controller/serial_protocol.py` is the Python mirror of the serial half (SOF `0xAA`, checksum = XOR of bytes 0..4 ^ `0x5A`, system flag bits). The reverse direction reuses the same 6-byte frame as channel `'T'` (Input → Jetson binary telemetry, 20 Hz, byte 4 = field ID `TLM_FIELD_*` instead of seq, `TLM_FIELD_ECU` last commits the snapshot); it is interleaved with the ASCII `[INPUT_ECU]` log lines and split by `RxStreamDemux` in `serial_protocol.py`, decoded in `telemetry.py`, and forwarded as JSON over localhost UDP to the PySide6 gauge (`gauge_app.py`). Any protocol change touches all three. `uart_log.{c,h}` is likewise duplicated identically across both boards.

### Firmware structure
- Not STM32CubeMX-regenerable: `main.c` has no `USER CODE` markers and the build is a custom Makefile, not the CubeIDE `Debug/` build. The `.ioc`/`.cproject` files are reference only — do not regenerate code from them.
- Native FreeRTOS API (`xTaskCreate`, `xQueue*`), not CMSIS-RTOS. The Makefile compiles only `list.c`, `queue.c`, `tasks.c`, ARM_CM3 `port.c` and `heap_4.c`; enabling timers/event groups/stream buffers requires adding those sources. `configUSE_TIMERS=0`, heap 9 KB, stack overflow check mode 2.
- Pattern on both boards: `main.c` does clock/peripheral init then hands off to `InputController_RTOS_InitAndStart()` / `MotorController_RTOS_InitAndStart()`, which creates queues and tasks. ISRs (UART RXNE, CAN RX) only push into FreeRTOS queues with `xQueueSendFromISR`; tasks do all processing.
- Clock is 64 MHz HSI-PLL (PCLK1 32 MHz) — CAN bit timing depends on this.

### Safety model (spread across both boards)
- `Input_Controller` owns the ECU state machine (`OFF → RUN ↔ ESTOP → WAIT_RESTART → RUN`, `FAULT` on E-Stop NC/NO wiring mismatch). In `OFF`, the CAN bus is completely silent; on ON→OFF it flushes its TX queue and sends one shutdown burst (emergency brake, accel 0, status OFF). Steering (`0x101`) passes through in any ignition-ON state; accel/brake only in `RUN`.
- `Motor_Controller` enforces it independently: a 300 ms CAN watchdog and `ECU_OFF` both lock all actuators (motor stopped, servo held, trim keys ignored, `0x200` feedback suppressed). Motor drive is only allowed in `RUN`. Board button B1 is a local E-Stop. NMI/HardFault/MemManage/BusFault/UsageFault handlers (`stm32f1xx_it.c`) call `fault_safe_halt` to cut the motor.
- The Jetson side adds its own fail-safes (brake override cuts throttle, wheel disconnect → E-Stop) in `wheel_reader.py`.
Preserve these redundant interlocks when refactoring; do not let one layer rely on another for safety.

### Motor dynamics
`motor_actuators.c` implements vehicle-like longitudinal behavior (accel target speed, engine-brake coast-down on release, brake-proportional deceleration, PWM ramp) and servo slew-rate limiting in a 50 Hz `DriveControlTask`. Recent commits tune these ramp rates.

## Conventions
- Commit messages: Conventional-commit prefix with Korean description (e.g. `feat: 모터 가감속 및 PWM 램프 응답 속도 완화`, `refactor: ...`).
- READMEs are written in Korean; update the relevant README tables (tasks, CAN behavior, pinmap) when behavior changes.
