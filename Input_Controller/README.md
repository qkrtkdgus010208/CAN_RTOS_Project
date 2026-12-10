# Input_Controller

> **`NUCLEO-F103RB` + FreeRTOS 기반 입력·안전 게이트 ECU 펌웨어**  
> 물리 시동/재시작/진단 버튼, 3색 상태 LED, 이중 접점 비상정지(NC/NO) 진단, **Jetson USB 3채널 분리 수신 → 시동 연동 CAN 2.0A(500 kbps) 송신**, 및 역방향 바이너리 `'T'` 텔레메트리(20 Hz) 중계를 담당합니다.

<p align="center">
  <img src="images/input_ecu_hardware.jpg" alt="Input_Controller 하드웨어 구성 예시" width="90%" />
</p>

---

## 1. 핵심 역할 및 설계 특징

- **시동 연동 CAN 게이트(Ignition Gate)**: 시동이 꺼진 `ECU_OFF` 상태에서는 종료 프레임 1회 송신 후 모든 CAN 송신을 중단하고 잔여 메일박스를 Abort하여 버스 무통신 및 액추에이터 잠금 상태를 유지합니다.
- **이중 접점 비상정지(NC/NO) 실시간 진단**: 단순 누름 감지뿐 아니라 배선 단선(`SW_FAULT_OPEN`) 및 단락(`SW_FAULT_SHORT`)을 판별하며, NC 접점 개방 시 0 ms 지연으로 즉시 구동을 차단합니다.
- **래치(Latch) 안전 복귀**: 비상정지 발생 시 스위치를 물리적으로 되돌린 뒤에도 `BTN1`(초록) 또는 Jetson 원격 재시작 명령(`'r'`)을 입력해야만 `ECU_RUN`으로 복귀합니다.
- **Lock-free USB 3채널 브리지**: `USART2_IRQHandler`에서 `SR`/`DR` 레지스터를 직접 읽어 128-바이트 FreeRTOS 큐로 전달하고, 6바이트 슬라이딩 윈도우 파서로 `'W'`/`'A'`/`'B'`/`'S'` 프레임을 복원합니다.
- **주행 모드(개루프/폐루프 PI) 승인**: Jetson이 `'S'` 채널 `0x04`(`SPEED_MODE_REQ`)로 폐루프를 요청하면, `ECU_RUN`·Jetson 링크 정상·**정지 상태**(`0x200` PWM 0, |RPM| < 5, 악셀 0)일 때만 승인해 `0x050` `flags` bit3(`ECU_FLAG_SPEED_MODE`)으로 알립니다. `RUN` 이탈·모터 차단·링크 끊김 시 즉시 개루프로 복귀합니다.
- **USB 링크 타임아웃 & CAN 미응답 복구**: 주행 중 Jetson USB 입력이 **500 ms** 이상 끊기면 비상 제동 프레임(`0x103 = 0`, `0x101 = 1000 + EMERGENCY`)을 송신 큐 맨 앞(`xQueueSendToFront`)으로 급송하며, CAN 버스 무응답 시 3 ms 대기 후 메일박스를 자동 Abort하여 RTOS 정지를 방지합니다.

---

## 2. 하드웨어 배선도 및 핀맵

<p align="center">
  <img src="Input_Controller_배선도.png" alt="Input_Controller 배선도" width="95%" />
</p>

| 부품 / 기능 | 접점 / 신호 핀 | STM32 핀 | LED(+) (330 Ω 직렬) | 비고 |
|---|---|---|---|---|
| **CAN1 트랜시버** | `CAN_RX` / `CAN_TX` | `PA11` / `PA12` | — | 500 kbps (`PA11` 내부 Pull-up, 120 Ω 종단) |
| **BTN0 빨강 (전원/시동)** | `A3` | `PB0` | `D6` (`PB10`) | Active-LOW (내부 Pull-up, 20 ms 디바운스) |
| **BTN1 초록 (정상/재시작)** | `A2` | `PA4` | `D4` (`PB5`) | 비상정지 해제 후 래치 복귀 |
| **BTN2 파랑 (진단/오류)** | `A5` | `PC0` | `D15` (`PB8`) | 버튼 입력 로그 확인 / 파랑 LED 오류 표시 |
| **비상정지 NC / NO** | `D7` / `D8` | `PA8` / `PA9` | — | 이중 접점 상보 입력 (내부 Pull-up) |
| **보드 상태 LED** | `LD2` | `PA5` | 내장 LED | 켜짐 = 모터 구동 허용(`motor_enable`) |
| **USB CDC UART2** | `USART2_TX` / `RX` | `PA2` / `PA3` | — | ST-LINK VCP (`115200 8N1`), Jetson 연결 |

---

## 3. 이중 접점 비상정지(NC/NO) 배선 진단 원리

단일 접점 스위치는 선이 끊어지거나 단락되어도 정상 상태와 구분하기 어렵습니다. `Input_Controller`는 평소 닫힘(`NC`, `PA8`)과 평소 열림(`NO`, `PA9`) 접점을 함께 읽어 4가지 물리 상태를 실시간 판별합니다.

<p align="center">
  <img src="images/estop_dual_contact_logic.png" alt="이중 접점 비상정지 진단 원리" width="95%" />
</p>

- **즉시 차단 + 채터링 필터 결합**: `SafetyIO_IsEstopActive()`는 `nc_contact_open() || (s_sw_stable != SW_NORMAL)`로 동작합니다. 접점 바운스 억제를 위해 `ESTOP_SETTLE_MS = 30 ms` 안정화 필터를 적용하되, **NC 접점이 열리는 순간만큼은 0 ms 지연으로 즉시 비상정지**로 판정합니다.

---

## 4. ECU 상태머신 · LED 패턴 · CAN 송출 정책

<p align="center">
  <img src="images/input_state_machine_leds.png" alt="Input_Controller ECU 상태머신 및 LED 매트릭스" width="95%" />
</p>

> 위 다이어그램 하단의 CAN ID 표기는 리팩터링 이전 기준이며, 최신 펌웨어(`can_proto.h`)는 아래 표와 같이 **`0x101` 브레이크 · `0x102` 조향 · `0x103` 악셀** 순서를 사용합니다.

| 상태 (`EcuState_t`) | 빨강 (`PB10`) | 초록 (`PB5`) | 파랑 (`PB8`) | 보드 `LD2` | CAN (`0x050`/`0x200`) | 휠 (`0x102`) | 브레이크·악셀 (`0x101`/`0x103`) |
|---|---|---|---|---|---|---|---|
| **시동 꺼짐 (`OFF`)** | 꺼짐 | 꺼짐 | 꺼짐* | 꺼짐 | **중단 (무통신)** | **차단 (잠금)** | **차단 (정지)** |
| **정상 주행 (`RUN`)** | 켜짐 | 켜짐 | 꺼짐 | **켜짐** | **활성 (20 Hz / 10 Hz)** | **동작** | **정상 송출** |
| **비상정지 (`E-STOP`)** | 켜짐 | 꺼짐 | 느린 점멸 (`500 ms`) | 꺼짐 | **활성 (시동 ON 유지)** | **동작 유지** | 즉시 비상정지 후 차단 |
| **재시작 대기 (`WAIT_RESTART`)** | 켜짐 | 느린 점멸 (`500 ms`) | 꺼짐 | 꺼짐 | **활성 (시동 ON 유지)** | **동작 유지** | 차단 (`BTN1` / `'r'` 대기) |
| **배선 이상 (`FAULT`)** | 켜짐 | 꺼짐 | 빠른 점멸 (`120 ms`) | 꺼짐 | **활성 (시동 ON 유지)** | **동작 유지** | 차단 (배선 점검 필요) |

> \* `OFF` 상태에서도 비상정지 스위치가 눌려 있거나 배선 단선·단락이 감지되면 파랑 LED가 점멸하여 사전에 이상을 알립니다.
>
> **판정 우선순위 (`decide_state`)**: `ECU_OFF` > `ECU_FAULT` > `ECU_ESTOP` > `ECU_WAIT_RESTART` > `ECU_RUN`

### 시동 `ON → OFF` 안전 종료 시퀀스
1. 캐시된 입력 값(`W`/`A`/`B`)과 모터 피드백을 초기화하고, 대기 중인 `s_canTxQueue`를 비웁니다(`CanBus_FlushTxQueue()`).
2. 종료 신호 3종(`0x103 = 0`, `0x101 = 1000 + EMERGENCY`, `0x050 = ECU_OFF`)을 1회 전송합니다.
3. 이후 `CanTxTask`가 유휴 상태에서 잔여 TX 메일박스를 Abort하며, 재시동 전까지 CAN 버스를 완전 무통신 상태로 유지합니다.

### 원격 제어 및 시리얼 디버그 입력
- **Jetson `'S'` 패킷 원격 명령**: `0x10`(시동 ON), `0x20`(시동 OFF), `0x40`(재시작), `0x04`(폐루프 PI 요청) 비트를 `SafetyInputTask`에서 물리 버튼과 동일한 안전 규칙으로 처리합니다.
- **단일 키 시리얼 테스트 폴백**: 6바이트 바이너리 패킷이 아닌 일반 시리얼 터미널에서 `p`/`P`(시동 토글), `r`/`R`(재시작) 키를 입력해 단독 테스트할 수 있습니다.

---

## 5. FreeRTOS 아키텍처 및 모듈 구조

### 시스템 및 커널 설정
- **MCU 클럭**: HSI + PLL = **64 MHz** (`APB1 PCLK1 = 32 MHz`)
- **CAN1 비트 타이밍**: `Prescaler = 4` (`1 TQ = 125 ns`), `Sync 1 + BS1 12 + BS2 3 = 16 TQ` → **500 kbps**, Sampling Point **81.25 %**, `TransmitFifoPriority = ENABLE`
- **FreeRTOS 커널**: Preemptive 스케줄링, Tick **1000 Hz (1 ms)**, `heap_4` **9 KB** (`20 KB SRAM` 최적화), `configCHECK_FOR_STACK_OVERFLOW = 2`, `configUSE_MALLOC_FAILED_HOOK = 1`
- **NVIC 인터럽트 우선순위**: `NVIC_PRIORITYGROUP_4`, `CAN1 TX/RX0 = 5`, `USART2 = 6` (`configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5` 준수)

<p align="center">
  <img src="images/input_rtos_architecture.png" alt="Input_Controller FreeRTOS 아키텍처" width="95%" />
</p>

> 위 다이어그램은 초기 버전 기준이며, 최신 펌웨어의 정확한 태스크 주기(`TelemetryTask` 50 ms / 400 ms)와 CAN ID(`0x101` 브레이크 · `0x102` 조향 · `0x103` 악셀)는 아래 표를 따릅니다.

### FreeRTOS 태스크 구성

| 태스크명 | 우선순위 | 주기 / 트리거 | 스택 | 주요 역할 |
|---|---:|---|---:|---|
| `SafetyInputTask` (`SafetyIn`) | **3 (최고)** | 10 ms (`vTaskDelayUntil`) | 256 W | 버튼·비상정지 폴링, ECU 상태 전이, 주행 모드 승인(정지 시), 3색 LED+`LD2` 갱신, `0x050` 하트비트(50 ms / 상태·모드 변화 시 즉시), USB 500 ms 타임아웃 감시 |
| `CanTxTask` (`CanTx`) | **3 (최고)** | Event (`s_canTxQueue`, 100 ms 유휴) | 256 W | 24-슬롯 CAN TX 큐 펌핑, 3 ms 미응답 시 메일박스 Abort, `ECU_OFF` 시 잔여 송신 취소 |
| `SerialBridgeTask` (`UsbSplit`) | **2** | Event (`s_uartRxQueue`) | 256 W | USB `'W'`/`'A'`/`'B'`/`'S'` 6바이트 슬라이딩 윈도우 복원·체크섬 검증 및 상태별 CAN 라우팅 |
| `TelemetryTask` (`Telemetry`) | **1** | 50 ms (`vTaskDelayUntil`) | 256 W | 바이너리 `'T'` 텔레메트리 **7필드**(42 B: `RPM_X10`, `PWM_PCT`, `STEER`, `ACCEL`, `BRAKE`, `TARGET_RPM_X10`, `ECU`) 20 Hz 송신, 400 ms마다 `[INPUT_ECU]` 텍스트 상태 줄 출력 (`UartLog` 뮤텍스 보호) |

### 소스 모듈 구조 (`Core/`)

| 파일 | 역할 |
|---|---|
| `Core/Inc/can_proto.h` | USB 3채널 분리 패킷, 역방향 `'T'` 텔레메트리(7필드), STM32-to-STM32 CAN 공용 프로토콜, `EcuState_t`, 체크섬·상태명 헬퍼 (`Motor_Controller`와 동일) |
| `Core/Inc/safety_io.h`, `Core/Src/safety_io.c` | `BTN0`~`BTN2` 20 ms 디바운싱, 비상정지 `NC`/`NO` 단선·단락 판정(30 ms 안정화), 3색 LED + `LD2` 점멸 제어 |
| `Core/Inc/can_bus.h`, `Core/Src/can_bus.c` | `CAN1`(500 kbps, 81.25% SP) 초기화, TX 큐(일반 Back / 긴급 Front), 메일박스 복구, `0x050`/`0x101`~`0x103` 송신 및 `0x200` RX 콜백(300 ms 신선도 판정) |
| `Core/Inc/uart_log.h`, `Core/Src/uart_log.c` | FreeRTOS 뮤텍스 기반 스레드 안전 `USART2` 텍스트 로그(`UartLog_Printf`) 및 바이너리 원자 송신(`UartLog_WriteBytes`) |
| `Core/Inc/input_controller.h`, `Core/Src/input_controller.c` | ECU 상태머신, USB 슬라이딩 윈도우 파서, 4개 FreeRTOS 태스크 및 스택 오버플로/힙 부족 안전 훅 |
| `Core/Src/main.c`, `Core/Src/stm32f1xx_it.c`, `Core/Src/stm32f1xx_hal_msp.c` | 클럭(64 MHz)·GPIO·USART2·CAN1 MSP 초기화 및 Lock-free RXNE/CAN 인터럽트 |

---

## 6. 통신 인터페이스 & 텔레메트리 로그

### 수신(USB UART) → 송신(CAN1) 매핑

| USB 수신 채널 | 값 범위 | CAN 송신 ID | 전달 조건 |
|---|---|---|---|
| `'B'` (`0x42`) | `0 .. 1000` (브레이크 0.1%) | `0x101` (`PEDAL_BRAKE`) | `ECU_RUN` (비상 시 `1000 + EMERGENCY` 큐 맨 앞 강제 급송) |
| `'W'` (`0x57`) | `-1000 .. +1000` (조향 0.1%) | `0x102` (`WHEEL_STEER`) | 시동 ON (`s_state != ECU_OFF`) |
| `'A'` (`0x41`) | `0 .. 1000` (악셀 0.1%) | `0x103` (`PEDAL_ACCEL`) | `ECU_RUN` && Jetson E-Stop 미활성 (비상 시 `0` 강제 급송) |
| `'S'` (`0x53`) | 상태/명령 비트마스크 | `0x050` (`ECU_STATUS`) | 상태·모드 변화 즉시 + 시동 ON 시 50 ms(20 Hz) 주기 송신 |

### UART2 출력: 바이너리 `'T'` 텔레메트리 (50 ms) + 텍스트 로그 (400 ms)

같은 `USART2`로 두 스트림이 뮤텍스 보호 하에 교차 출력됩니다. 50 ms마다 6바이트 `'T'` 프레임 7개(42 B, `TLM_FIELD_ECU`가 스냅샷 확정)를 보내고, 400 ms마다 아래 텍스트 줄을 출력합니다. 텍스트에는 `0xAA`가 없으므로 Jetson의 `RxStreamDemux`가 둘을 분리합니다. 필드 정의는 [`Jetson_Controller/README.md`](../Jetson_Controller/README.md#역방향-텔레메트리-t-input_controller--jetson)를 참고하세요.

```text
[INPUT_ECU] st=RUN en=1 mode=PI | W=+325 A=640 B=0 | CAN ack=1482 err=0 m_rpm=+190.0 m_pwm=41%
```
- `st`: 현재 ECU 상태 (`OFF` / `RUN` / `E-STOP` / `WAIT_RESTART` / `FAULT`)
- `en`: 모터 구동 최종 허용 여부 (`1` = 허용, `0` = 차단)
- `mode`: 승인된 주행 모드 (`OPEN` = 개루프, `PI` = 폐루프 속도 제어)
- `CAN ack / err`: 물리 CAN ACK 완료 수 / 버스 미응답(Abort) 카운트
- `m_rpm / m_pwm`: `Motor_Controller`로부터 `0x200`으로 역전송된 실시간 엔코더 RPM(부호 유지, 소수 1자리) 및 PWM 듀티. `0x200`이 300 ms 이상 끊기면 줄 끝에 `(no 0x200)`이 붙습니다.

---

## 7. 빌드 및 플래싱

`arm-none-eabi-gcc` 툴체인과 `st-flash`(`stlink-tools`)가 설치된 환경에서 빌드 및 플래싱합니다.

```bash
# 1. 펌웨어 빌드 (.elf / .bin 생성)
make -C Input_Controller -j4

# 2. ST-LINK 플래싱 (Makefile 기본 시리얼: 0669FF504857788667213946)
make -C Input_Controller flash

# 다른 보드 시리얼을 사용하는 경우
make -C Input_Controller flash STLINK_SERIAL=<YOUR_STLINK_SERIAL>

# 빌드 산출물 정리
make -C Input_Controller clean
```

> 직접 `st-flash` 실행 예시:
> ```bash
> st-flash --reset --serial 0669FF504857788667213946 write Input_Controller/build/Input_Controller.bin 0x08000000
> ```
