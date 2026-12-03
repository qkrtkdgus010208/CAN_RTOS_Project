# Input_Controller

입력 처리용 `NUCLEO-F103RB`의 전원/재시작 버튼, 상태 LED, 이중 접점 비상정지(NC/NO) 처리 및 **Jetson USB 3채널 분리 수신 → 시동 연동 CAN 송신** FreeRTOS 펌웨어입니다.

---

## 1. 핀맵 (참조: `Input_Controller_배선도.png`)

| 부품 | 접점 | LED(+) (330 ohm 직렬) |
|---|---|---|
| CAN 트랜시버 RX / TX | `PA11` (`CAN_RX`) / `PA12` (`CAN_TX`) | |
| BTN0 빨강 (전원/시동) | `A3` = `PB0` | `D6` = `PB10` |
| BTN1 초록 (정상/재시작) | `A2` = `PA4` | `D4` = `PB5` |
| BTN2 파랑 (오류 표시) | `A5` = `PC0` | `D15` = `PB8` |
| 비상정지 NC / NO | `D7` = `PA8` / `D8` = `PA9` | |

---

## 2. 모듈 구조 (`Core/`)

| 파일 | 역할 |
|---|---|
| `Core/Inc/can_proto.h` | USB 3채널 분리 패킷, 역방향 `'T'` 텔레메트리 필드, STM32-to-STM32 CAN 공용 프로토콜, `EcuState_t`, 체크섬/상태명 헬퍼 |
| `Core/Inc/safety_io.h`, `Core/Src/safety_io.c` | `BTN0`~`BTN2` 디바운싱, 비상정지 `NC`/`NO` 배선 단선·단락 판정, 3색 LED + `LD2` 패턴 제어 |
| `Core/Inc/can_bus.h`, `Core/Src/can_bus.c` | `CAN1`(500 kbps) 초기화, TX 큐/메일박스 펌프, 미응답 메일박스 복구, `0x050`/`0x101`~`0x103` 송신 및 `0x200` 피드백 수신(수신 시각 기록, 300 ms 신선도 판정) |
| `Core/Inc/uart_log.h`, `Core/Src/uart_log.c` | FreeRTOS 뮤텍스 기반 `USART2` 텍스트 로그(`UartLog_Printf`) 및 바이너리 원자 송신(`UartLog_WriteBytes`) |
| `Core/Inc/input_controller.h`, `Core/Src/input_controller.c` | ECU 상태머신, USB 슬라이딩 윈도우 파서 및 4개 FreeRTOS 태스크 조율 |
| `Core/Src/main.c`, `Core/Src/stm32f1xx_it.c` | 클럭(64 MHz / PCLK1 32 MHz)·GPIO·USART2 초기화 및 Lock-free RXNE/CAN 인터럽트 |

### FreeRTOS 태스크 구성
1. `SafetyInputTask` (Priority 3, 10 ms): 버튼·비상정지 폴링, ECU 상태 전이, LED 갱신, `0x050` 하트비트(20 Hz) 및 USB 타임아웃(500 ms) 감시
2. `CanTxTask` (Priority 3, event): CAN TX 큐 처리, 버스 미응답 복구 및 `ECU_OFF` 시 잔여 메일박스 abort
3. `SerialBridgeTask` (Priority 2, event): USB `'W'`/`'A'`/`'B'`/`'S'` 6바이트 패킷 복원 및 시동/상태별 CAN 전달
4. `TelemetryTask` (Priority 1, 50 ms): 바이너리 `'T'` 텔레메트리 6필드(RPM×10 부호 유지, PWM, 조향, 악셀, 브레이크, ECU 상태·플래그)를 20 Hz로 송신, 400 ms마다 `[INPUT_ECU]` 텍스트 상태 줄 출력(`m_rpm=±123.4`, `0x200` 끊김 시 `(no 0x200)`) — 패킷 형식은 `Jetson_Controller/README.md` 참고

---

## 3. 상태 및 CAN 통신 동작

| 상태 | 빨강 | 초록 | 파랑 | CAN 통신 (`0x050`/`0x200`) | 휠(`0x101`) | 엑셀·브레이크(`0x102`/`0x103`) |
|---|---|---|---|---|---|---|
| 시동 꺼짐 (`OFF`) | 꺼짐 | 꺼짐 | 꺼짐* | **중단 (시동 전 무통신)** | **차단 (시동 전 미동작)** | 차단 (모터 정지) |
| 정상 (`RUN`) | 켜짐 | 켜짐 | 꺼짐 | **활성 (20 Hz / 10 Hz)** | **동작** | **정상 송출 (모터 구동)** |
| 비상정지 (`E-STOP`) | 켜짐 | 꺼짐 | 느린 깜빡임 | **활성 (시동 ON 유지)** | **동작 (시동 ON 유지)** | 즉시 정지 명령 송출 후 차단 |
| 재시작 대기 (`WAIT_RESTART`) | 켜짐 | 깜빡임 | 꺼짐 | **활성 (시동 ON 유지)** | **동작 (시동 ON 유지)** | 차단 (`BTN1` 입력 대기) |
| 배선 이상 (`FAULT`) | 켜짐 | 꺼짐 | 빠른 깜빡임 | **활성 (시동 ON 유지)** | **동작 (시동 ON 유지)** | 차단 |

- `ON → OFF` 전환 시에는 기존 송신 큐를 비우고 종료 신호(`0x103` 비상 브레이크, `0x102=0`, `0x050=OFF`)를 1회 전송한 뒤 CAN 버스를 즉시 무통신 상태로 유지합니다.

---

## 4. 빌드 및 플래싱

```bash
make -C /home/aidl/CAN_RTOS_Project/Input_Controller -j4
make -C /home/aidl/CAN_RTOS_Project/Input_Controller flash
```

*(직접 플래싱 시: `st-flash --reset --serial 0669FF504857788667213946 write /home/aidl/CAN_RTOS_Project/Input_Controller/build/Input_Controller.bin 0x08000000`)*
