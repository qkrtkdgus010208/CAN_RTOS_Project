# Motor_Controller

뒷바퀴 엔코더 DC 모터(`L298N`)와 앞바퀴 조향 서보모터를 **FreeRTOS + CAN(`PA11/PA12`, 500 kbps)** 으로 제어하는 펌웨어(`NUCLEO-F103RB`)입니다.

---

## 1. 핀맵 (참조: `Motor_Controller_배선도.png`)

| 부품 단자 | 연결할 곳 |
|---|---|
| CAN 트랜시버 RX / TX | `PA11` (`CAN_RX`) / `PA12` (`CAN_TX`) |
| 서보 신호 (주황/노랑) | `D12` = `PA6` (`TIM3_CH1`, 50 Hz) |
| 서보 V+ / GND | LM2596 OUT+ (5.0 V) / OUT- |
| L298N ENA | `D10` = `PB6` (`TIM4_CH1`, 2 kHz PWM) |
| L298N IN1 / IN2 | `A5` = `PC0` / `A4` = `PC1` |
| L298N +5V / GND | Nucleo `5V` (`5V-EN` 점퍼 제거 시) / 공통 `GND` |
| 엔코더 A / B | `A0` = `PA0` / `A1` = `PA1` (`TIM2`) |

---

## 2. 모듈 구조 (`Core/`)

| 파일 | 역할 |
|---|---|
| `Core/Inc/can_proto.h` | `Input_Controller`와 동일한 공용 CAN 프로토콜, `EcuState_t`, 상태명 헬퍼 |
| `Core/Inc/motor_actuators.h`, `Core/Src/motor_actuators.c` | 조향 서보 PWM(`TIM3`) 슬루율 제어, 실차 종방향 가감속(엔진 브레이크·브레이크 오버라이드), `L298N` PWM(`TIM4`) 램프, `TIM2` 엔코더 RPM 계산 |
| `Core/Inc/motor_can.h`, `Core/Src/motor_can.c` | `CAN1`(500 kbps) 초기화, RX FIFO0 인터럽트 큐 적재, `0x200` 모터 피드백 송신 |
| `Core/Inc/uart_log.h`, `Core/Src/uart_log.c` | FreeRTOS 뮤텍스 기반 `USART2` 텔레메트리 로거 |
| `Core/Inc/motor_controller.h`, `Core/Src/motor_controller.c` | 시동/워치독 인터록, B1 로컬 E-Stop, UART 트림 키 및 3개 FreeRTOS 태스크 조율 |
| `Core/Src/main.c`, `Core/Src/stm32f1xx_it.c` | 클럭·타이머(`TIM2/3/4`)·GPIO·USART2 초기화 및 폴트 시 즉시 모터 차단(`fault_safe_halt`) |

### FreeRTOS 태스크 구성
1. `CanRxDispatchTask` (Priority 3, event): `0x050`, `0x101`, `0x102`, `0x103` CAN 프레임 수신 및 시동 상태별 분배
2. `DriveControlTask` (Priority 3, 20 ms / 50 Hz): B1 로컬 비상정지, UART 트림(`,`, `.`, `c`, `x`), CAN 워치독(300 ms), 종방향 주행 동역학 및 서보 슬루율 제어
3. `EncoderFeedbackTask` (Priority 2, 100 ms): `TIM2` RPM 계측, 시동 ON 시 `0x200` 피드백 송신, `LD2` 상태 점멸, 400 ms 주기 `[MOTOR_ECU]` 로그 출력

---

## 3. CAN 통신 및 안전 동작 요약

- **시동 전 (`ECU_OFF` 또는 CAN 300 ms 타임아웃)**: `0x200` 피드백 송신 중단, 구동 모터 즉시 정지, 앞바퀴 조향 서보 현재 위치 고정(수신된 `0x101`/`0x102`/`0x103` 및 트림 키 무시)
- **`0x050` (`ECU_STATUS`)**: `Input_Controller` 시동/상태 수신 (`OFF` 시 전체 잠금, `RUN` 외 상태에서 구동 모터 즉시 정지)
- **`0x101` (`WHEEL_STEER`)**: **시동 ON 상태(`ecu_state != OFF`)에서만 앞바퀴 서보 모터 조향**
- **`0x102` (`PEDAL_ACCEL`)**: `RUN` 상태에서 악셀 답력에 따라 목표 속도까지 가속, 떼면 엔진 브레이크로 자연 감속
- **`0x103` (`PEDAL_BRAKE`)**: 브레이크 답력에 비례하여 급감속 제동 (비상 플래그 수신 시 즉시 정지)
- **`0x200` (`MOTOR_FEEDBACK`)**: 시동 ON 및 CAN 링크 정상 시 100 ms마다 엔코더 RPM·PWM·서보 펄스 역전송

---

## 4. 빌드 및 플래싱

```bash
make -C /home/aidl/CAN_RTOS_Project/Motor_Controller -j4
make -C /home/aidl/CAN_RTOS_Project/Motor_Controller flash
```

*(직접 플래싱 시: `st-flash --reset --serial 066AFF504857788667213632 write /home/aidl/CAN_RTOS_Project/Motor_Controller/build/Motor_Controller.bin 0x08000000`)*
