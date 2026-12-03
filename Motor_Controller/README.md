# Motor_Controller

뒷바퀴 엔코더 DC 모터(L298N)와 앞바퀴 조향 서보모터를 **FreeRTOS + CAN(`PA11/PA12`, 500 kbps)** 으로 제어하는 펌웨어 (`NUCLEO-F103RB`).

## 핀맵 (그림: Motor_Controller_배선도.png)

| 부품 단자 | 연결할 곳 |
|---|---|
| CAN 트랜시버 RX / TX | `PA11` (`CAN_RX`) / `PA12` (`CAN_TX`) |
| 서보 신호 (주황/노랑) | `D12` = `PA6` (`TIM3_CH1`, 50 Hz) |
| 서보 V+ / GND | LM2596 OUT+ (5.0 V) / OUT- |
| L298N ENA | `D10` = `PB6` (`TIM4_CH1`, 2 kHz PWM) |
| L298N IN1 / IN2 | `A5` = `PC0` / `A4` = `PC1` |
| L298N +5V / GND | Nucleo `5V` (`5V-EN` 점퍼 제거 시) / 공통 `GND` |
| 엔코더 A / B | `A0` = `PA0` / `A1` = `PA1` (`TIM2`) |

## FreeRTOS 및 CAN 동작 요약

- **시동 전 (`OFF` 또는 CAN 미수신)**: 모든 CAN 피드백(`0x200`) 송신 중단, 앞바퀴 조향 서보 및 뒷바퀴 구동 모터 미동작
- **`0x050` (`ECU_STATUS`)**: `Input_Controller` 시동/상태 수신 (`OFF` 시 서보 고정·모터 정지, `RUN`이 아니면 뒷바퀴 구동 모터 즉시 정지)
- **`0x101` (`WHEEL_STEER`)**: **시동이 켜진 상태(`ecu_state != OFF`: `RUN`/`E-STOP`/`WAIT_RESTART`/`FAULT`)에서만 앞바퀴 서보 모터 조향**
- **`0x102` (`PEDAL_ACCEL`)**: `RUN` 상태에서 엑셀을 밟고 있으면 목표 속도까지 가속, 떼면 자연 감속(엔진 브레이크)
- **`0x103` (`PEDAL_BRAKE`)**: 브레이크 답력에 비례하여 급감속 정지
- **`0x200` (`MOTOR_FEEDBACK`)**: 시동 ON 및 CAN 링크 정상 상태에서 실측 엔코더 RPM 및 PWM·서보 펄스 상태를 100ms마다 CAN으로 역전송

## 빌드 및 플래싱

```bash
make -C /home/aidl/CAN_RTOS_Project/Motor_Controller -j4
st-flash --reset --serial 066AFF504857788667213632 write \
  /home/aidl/CAN_RTOS_Project/Motor_Controller/build/Motor_Controller.bin 0x08000000
```
