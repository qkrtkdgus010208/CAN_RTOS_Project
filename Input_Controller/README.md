# Input_Controller

입력 처리용 `NUCLEO-F103RB`의 버튼, 상태 LED, 비상정지 처리 및 **Jetson USB 3채널 분리 수신 → CAN 송신** FreeRTOS 펌웨어.

## 핀맵 (그림: Input_Controller_배선도.png)

| 부품 | 접점 | LED(+) (330 ohm 직렬) |
|---|---|---|
| CAN 트랜시버 RX / TX | `PA11` (`CAN_RX`) / `PA12` (`CAN_TX`) | |
| BTN0 빨강 (전원/시동) | `A3` = `PB0` | `D6` = `PB10` |
| BTN1 초록 (정상/재시작) | `A2` = `PA4` | `D4` = `PB5` |
| BTN2 파랑 (오류 표시) | `A5` = `PC0` | `D15` = `PB8` |
| 비상정지 NC / NO | `D7` = `PA8` / `D8` = `PA9` | |

## 상태 및 CAN 송출 동작

| 상태 | 빨강 | 초록 | 파랑 | CAN 통신 (`0x050`/`0x200`) | 휠(`0x101`) | 엑셀·브레이크(`0x102`/`0x103`) |
|---|---|---|---|---|---|---|
| 시동 꺼짐 (`OFF`) | 꺼짐 | 꺼짐 | 꺼짐* | **중단 (시동 전 무통신)** | **차단 (시동 전 미동작)** | 차단 (모터 정지) |
| 정상 (`RUN`) | 켜짐 | 켜짐 | 꺼짐 | **활성 (20Hz / 10Hz)** | **동작** | **정상 송출 (모터 구동)** |
| 비상정지 (`E-STOP`) | 켜짐 | 꺼짐 | 느린 깜빡임 | **활성 (시동 ON 유지)** | **동작 (시동 ON 유지)** | 즉시 정지 명령 송출 후 차단 |
| 재시작 대기 (`WAIT_RESTART`) | 켜짐 | 깜빡임 | 꺼짐 | **활성 (시동 ON 유지)** | **동작 (시동 ON 유지)** | 차단 (`BTN1` 입력 대기) |
| 배선 이상 (`FAULT`) | 켜짐 | 꺼짐 | 빠른 깜빡임 | **활성 (시동 ON 유지)** | **동작 (시동 ON 유지)** | 차단 |

## 빌드 및 플래싱

```bash
make -C /home/aidl/CAN_RTOS_Project/Input_Controller -j4
st-flash --reset --serial 0669FF504857788667213946 write \
  /home/aidl/CAN_RTOS_Project/Input_Controller/build/Input_Controller.bin 0x08000000
```
