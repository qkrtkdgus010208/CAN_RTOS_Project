# CAN_RTOS_Project

> **Jetson + Dual STM32F103RB (FreeRTOS) + CAN Bus (500 kbps) 기반 분산 Drive-by-Wire 주행 제어 시스템**  
> 레이싱 휠·페달(`PXN V9 Gen2`) 입력을 Jetson에서 3채널 분리 USB 패킷으로 전송하고, `Input_Controller` ECU가 시동·이중접점 비상정지(NC/NO) 안전 게이트를 거쳐 CAN 버스로 `Motor_Controller` ECU에 전달함으로써 앞바퀴 조향 서보와 뒷바퀴 엔코더 DC 모터를 실시간으로 제어합니다.

<p align="center">
  <img src="docs/images/hero_system_overview.jpg" alt="CAN_RTOS_Project 전체 하드웨어 테스트벤치 구성도" width="94%" />
</p>

---

## 1. 전체 시스템 아키텍처

본 프로젝트는 실제 차량의 분산 ECU 구조를 축소 구현한 **3-노드(Jetson ↔ Input ECU ↔ Motor ECU) 실시간 제어 시스템**입니다. 각 노드는 독립된 역할을 수행하며, 시동 상태(`ECU_OFF`/`ECU_RUN`)와 다중 안전 인터록이 전체 통신과 구동을 일관되게 통제합니다.

<p align="center">
  <img src="docs/images/system_architecture.png" alt="CAN_RTOS_Project 전체 시스템 아키텍처" width="98%" />
</p>

### 핵심 설계 포인트
- **시동 연동 CAN 게이트 (`Ignition-Gated CAN`)**: 시동 OFF 상태에서는 `Input_Controller`가 모든 CAN 송신을 중단하고 잔여 메일박스를 Abort하여 버스 무통신 및 액추에이터 잠금을 보장합니다.
- **채널 분리 비동기 전송**: 휠(`W`), 악셀(`A`), 브레이크(`B`), 시스템(`S`)을 독립 프레임으로 분리해 변화된 채널만 최소 10 ms 지연으로 즉각 반영하고, 유휴 시 25 Hz Keepalive를 유지합니다.
- **실차형 종방향 주행 동역학 & 슬루율 보호**: `Motor_Controller` 내부 50 Hz 제어 루프에서 가속(약 3.0 s), 엔진 브레이크 자연 감속(약 5.0 s), 비례 제동/급제동(약 0.4 s) 및 서보·PWM 슬루율을 연산합니다.
- **실시간 폐루프 텔레메트리**: `Motor_Controller`가 `TIM2` 엔코더 RPM과 실제 PWM 듀티를 `CAN 0x200`으로 역전송하고, `Input_Controller`가 이를 취합해 바이너리 `'T'` 텔레메트리(20 Hz)로 Jetson에 보내면, 터미널 대시보드와 PySide6 계기판(`gauge_app.py`)에 실시간으로 표시합니다.

---

## 2. 서브시스템 구성 (폴더별 상세 문서)

각 폴더의 상세 배선도, 태스크 구조, 시뮬레이션 그래프, 프로토콜 및 빌드 가이드는 아래 개별 README에서 확인할 수 있습니다.

| 모듈 (상세 README) | 플랫폼 / OS | 핵심 역할 | 주요 인터페이스 |
|---|---|---|---|
| [**`Jetson_Controller`**](Jetson_Controller/README.md) | Jetson / Linux<br>Python 3 (표준 라이브러리) | `PXN V9 Gen2` 입력 정규화, 데드존·BOS 인터록, 3채널 분리 USB 송신, 25 Hz 실시간 대시보드 | USB HID (`/dev/input/js0`)<br>USB UART (`115200 8N1`) |
| [**`Input_Controller`**](Input_Controller/README.md) | `NUCLEO-F103RB`<br>FreeRTOS (4 Tasks) | 물리 시동(`BTN0`)·재시작(`BTN1`)·3색 LED, 이중접점 비상정지(NC/NO) 진단, USB→CAN 브리지 & 시동 게이트 | USB CDC UART2 (`PA2/PA3`)<br>CAN1 (`PA11/PA12`, 500 kbps) |
| [**`Motor_Controller`**](Motor_Controller/README.md) | `NUCLEO-F103RB`<br>FreeRTOS (3 Tasks) | 앞바퀴 조향 서보(`TIM3`), 뒷바퀴 `L298N` DC 모터(`TIM4`), 실차 가감속 동역학, `TIM2` 엔코더 RPM 피드백 | CAN1 (`PA11/PA12`, 500 kbps)<br>TIM2 / TIM3 / TIM4 |

### 서브시스템별 시각 요약

<table>
  <tr>
    <td align="center" width="33%">
      <a href="Jetson_Controller/README.md">
        <img src="Jetson_Controller/images/jetson_cockpit_hardware.jpg" alt="Jetson_Controller" width="100%" /><br/>
        <b>1. Jetson_Controller</b>
      </a><br/>
      <sub>휠·페달 입력 정규화 & 3채널 USB 송신</sub>
    </td>
    <td align="center" width="33%">
      <a href="Input_Controller/README.md">
        <img src="Input_Controller/images/input_ecu_hardware.jpg" alt="Input_Controller" width="100%" /><br/>
        <b>2. Input_Controller</b>
      </a><br/>
      <sub>시동·이중접점 E-Stop·LED 안전 게이트</sub>
    </td>
    <td align="center" width="33%">
      <a href="Motor_Controller/README.md">
        <img src="Motor_Controller/images/motor_ecu_hardware.jpg" alt="Motor_Controller" width="100%" /><br/>
        <b>3. Motor_Controller</b>
      </a><br/>
      <sub>조향 서보·L298N 구동·엔코더 피드백</sub>
    </td>
  </tr>
</table>

---

## 3. CAN 2.0A 통신 프로토콜 요약 (500 kbps)

두 STM32 보드는 동일한 공용 헤더(`Core/Inc/can_proto.h`)를 공유하며, Standard 11-bit ID의 하드웨어 중재 우선순위에 따라 안전 상태 프레임(`0x050`)이 모든 제어 프레임보다 우선 전송됩니다.

<p align="center">
  <img src="docs/images/can_protocol_map.png" alt="STM32 CAN 2.0A 통신 프로토콜 맵" width="98%" />
</p>

### CAN 데이터베이스 (`can/can_rtos.dbc`)

모든 CAN 메시지·신호(ID, 비트 위치, 부호, 배율, 단위, 주기, `EcuState` 값 정의)를 표준 DBC 형식으로 정의했습니다. SavvyCAN, CANoe, Python `cantools` 등에서 그대로 불러와 버스를 해석할 수 있습니다.

| ID | 메시지 | 송신 → 수신 | DLC | 송신 방식 | 주기 | 수신 타임아웃 | 신호 |
|---|---|---|---:|---|---|---|---|
| `0x050` | `ECU_STATUS` | Input → Motor | 4 | 주기 + 이벤트 | 50 ms, 상태·모드 변화 시 즉시 | 300 ms | `EcuState`, `MotorEnable`, `JetsonLinkOk`, `HwEstopActive`, `JetsonEstop`, `SpeedMode`, `AliveCnt` |
| `0x101` | `PEDAL_BRAKE` | Input → Motor | 4 | 주기 + 이벤트 | 40 ms, 변화 시 (최소 10 ms 간격) | 300 ms | `BrakePct` (0.1 %), `Emergency`, `Seq` |
| `0x102` | `WHEEL_STEER` | Input → Motor | 4 | 주기 + 이벤트 | 40 ms, 변화 시 (최소 10 ms 간격) | 300 ms | `SteerPct` (0.1 %, 부호), `MotorEnable`, `Seq` |
| `0x103` | `PEDAL_ACCEL` | Input → Motor | 4 | 주기 + 이벤트 | 40 ms, 변화 시 (최소 10 ms 간격) | 300 ms | `AccelPct` (0.1 %), `MotorEnable`, `Seq` |
| `0x200` | `MOTOR_FEEDBACK` | Motor → Input | 8 | 주기 | 100 ms | 300 ms | `Rpm` (0.1 rpm, 부호), `PwmPct`, `SteerPct`, `ServoUs`, `SpeedModeActive`, `StallFault`, `TargetRpm` (2 rpm) |

- 0x101~0x103의 40 ms 주기는 Jetson의 유지 신호(`keepalive_hz` 25 Hz)이고, 10 ms 최소 간격은 `max_channel_hz` 100 Hz입니다. Input은 받은 USB 패킷을 그대로 CAN 프레임으로 바꿔 보냅니다.
- 수신 타임아웃: Motor는 명령 프레임이 300 ms 동안 없으면 모터를 정지하고 서보를 고정합니다(CAN 워치독). Input은 0x200이 300 ms 동안 없으면 모터 연결 끊김으로 표시합니다.
- DBC에서는 `GenMsgSendType`, `GenMsgCycleTime`, `GenMsgDelayTime`(최소 간격), `RxTimeoutMs`(수신 타임아웃) 속성으로 정의했습니다.

`python3 can/test_dbc.py`는 펌웨어 헤더(`can_proto.h`)를 호스트 gcc로 컴파일해 만든 실제 페이로드 바이트를 DBC 정의로 디코딩하여 일치하는지 검증합니다(표준 라이브러리만 사용, `cantools`가 설치되어 있으면 함께 검증). 헤더를 바꾸면 DBC도 함께 갱신하세요.

> Jetson ↔ `Input_Controller` 간 6바이트 USB 분리 프레임(`'W'`/`'A'`/`'B'`/`'S'`) 상세 구조는 [`Jetson_Controller/README.md`](Jetson_Controller/README.md#3-usb-3채널-분리-패킷-프로토콜-115200-8n1)를 참고하세요.

---

## 4. 4단계 다중 안전(Fail-Safe) 방어 아키텍처

단일 지점 장애(USB 끊김, 페달 오조작, 비상정지 배선 단선/단락, CAN 단절, MCU HardFault)가 발생하더라도 차량 구동부가 폭주하지 않도록 4개 계층에 독립적인 안전 장치를 배치했습니다.

<p align="center">
  <img src="docs/images/safety_fail_safe_layers.png" alt="4단계 다중 안전 방어 아키텍처" width="98%" />
</p>

---

## 5. 실시간 주행 화면 및 배선도 미리보기

<p align="center">
  <img src="Jetson_Controller/images/dashboard_preview.png" alt="Jetson_Controller 실시간 터미널 대시보드" width="92%" />
</p>

<table>
  <tr>
    <td align="center" width="50%">
      <a href="Input_Controller/README.md">
        <img src="Input_Controller/Input_Controller_배선도.png" alt="Input_Controller 배선도" width="100%" /><br/>
        <sub><b>Input_Controller 배선도</b> (버튼 · LED · 이중접점 E-Stop)</sub>
      </a>
    </td>
    <td align="center" width="50%">
      <a href="Motor_Controller/README.md">
        <img src="Motor_Controller/Motor_Controller_배선도.png" alt="Motor_Controller 배선도" width="100%" /><br/>
        <sub><b>Motor_Controller 배선도</b> (서보 · L298N · LM2596 · 엔코더)</sub>
      </a>
    </td>
  </tr>
</table>

---

## 6. 주요 하드웨어 구성 (BOM)

| 분류 | 부품 / 모델 | 수량 | 용도 |
|---|---|---:|---|
| **호스트 제어기** | NVIDIA Jetson (또는 Linux PC) | 1 | 휠 입력 처리, USB 3채널 송신, 대시보드 |
| **입력 장치** | `PXN V9 Gen2` 레이싱 휠 & 페달 | 1 | 조향(`#0`), 악셀(`#2`), 브레이크(`#5`) |
| **마이크로컨트롤러** | ST `NUCLEO-F103RB` (STM32F103RBT6) | 2 | `Input_Controller` ECU / `Motor_Controller` ECU |
| **CAN 통신** | CAN 트랜시버 모듈 (3.3 V 호환, 120 Ω 종단) | 2 | 두 STM32 간 500 kbps 차동 통신 (`PA11/PA12`) |
| **안전 입력/표시** | 비상정지 스위치(NC+NO), 버튼 3종, LED 3종 + 330 Ω | 1식 | 시동·재시작·비상정지·배선 진단·상태 표시 |
| **구동 & 조향** | `L298N` 드라이버, `JGA25-370` 엔코더 모터, 조향 서보 | 각 1 | 뒷바퀴 구동·RPM 계측, 앞바퀴 조향 |
| **전원부** | 8.0 V 파워서플라이 (≈ 2 A 제한), `LM2596` 강압 모듈 (5.0 V) | 각 1 | 구동부 8 V 공급, 서보 독립 5.0 V 공급 |

---

## 7. 빠른 시작 가이드 (빌드 · 플래싱 · 실행)

### 1) STM32 펌웨어 빌드 및 플래싱
```bash
# Input_Controller 빌드 & 플래싱
make -C Input_Controller -j4
make -C Input_Controller flash

# Motor_Controller 빌드 & 플래싱
make -C Motor_Controller -j4
make -C Motor_Controller flash
```
> 보드의 ST-LINK 시리얼 번호가 다를 경우 `STLINK_SERIAL=<시리얼>`을 인자로 넘겨 플래싱합니다.

### 2) Jetson 단위 테스트 및 주행 컨트롤러 실행
```bash
# 하드웨어 없이 정규화·안전 인터록·패킷 프로토콜 단위 테스트
cd Jetson_Controller
python3 -m unittest test_controller.py -v

# 실제 주행 컨트롤러 실행 (ST-LINK 시리얼 기반 포트 자동 탐색)
python3 drive_controller.py

# 시리얼 포트 없이 패킷 미리보기 모드
python3 drive_controller.py --dry-run
```

### 3) 안전한 시동 및 주행 절차
1. **전원 및 배선 확인**: `Motor_Controller`의 공통 GND, LM2596 5.0 V 출력, CAN H/L 연결과 비상정지 스위치 해제 상태를 확인합니다.
2. **시동 인가 (`OFF → RUN`)**: `Input_Controller`의 빨강 버튼(`BTN0`)을 누르거나 Jetson 대시보드에서 `p` 키를 누릅니다. 빨강·초록 LED와 보드 `LD2`가 켜지면 주행 준비 완료입니다.
3. **주행 및 비상정지 테스트**: 휠·악셀·브레이크 조작 시 대시보드의 `[INPUT_ECU]` 라인에서 `CAN ack` 증가 및 `m_rpm`/`m_pwm` 피드백을 확인합니다.
4. **비상정지 복귀**: 물리 비상정지 스위치를 눌렀다가 돌려서 푼 뒤(`WAIT_RESTART`, 초록 LED 점멸), `BTN1`(초록 버튼) 또는 `r` 키를 눌러 정상 주행으로 복귀합니다.

---

## 8. 디렉토리 구조

```text
CAN_RTOS_Project/
├── README.md                              # 프로젝트 전체 문서 (현재 파일)
├── docs/images/                           # 전체 아키텍처·CAN 프로토콜·안전 계층 이미지
├── Jetson_Controller/                     # Python 3 레이싱 휠 → USB 3채널 컨트롤러
│   ├── README.md                          # Jetson 컨트롤러 상세 문서
│   ├── drive_controller.py                # selectors 기반 메인 이벤트 루프
│   ├── wheel_reader.py                    # joydev 정규화 · 데드존 · BOS · 페일세이프
│   ├── serial_protocol.py                 # 6바이트 분리 패킷 · POSIX UART · 자동 탐색
│   ├── dashboard.py                       # 25 Hz 실시간 TUI 대시보드 & 키 가드
│   ├── config.py & controller_config.json # 설정 모델 및 JSON 설정
│   ├── test_controller.py                 # 통합 단위 테스트
│   └── images/                            # 정규화 곡선 · 패킷 구조 · 대시보드 이미지
├── Input_Controller/                      # STM32F103RB FreeRTOS 입력·안전 ECU
│   ├── README.md                          # Input ECU 상세 문서
│   ├── Input_Controller_배선도.png         # 하드웨어 배선도
│   ├── Makefile                           # arm-none-eabi-gcc 빌드 & st-flash 타겟
│   ├── Core/{Inc,Src}/                    # input_controller, safety_io, can_bus, can_proto, uart_log
│   └── images/                            # 상태머신 · RTOS 구조 · 이중접점 진단 이미지
└── Motor_Controller/                      # STM32F103RB FreeRTOS 구동·조향 ECU
    ├── README.md                          # Motor ECU 상세 문서
    ├── Motor_Controller_배선도.png         # 하드웨어 배선도
    ├── Makefile                           # arm-none-eabi-gcc 빌드 & st-flash 타겟
    ├── Core/{Inc,Src}/                    # motor_controller, motor_actuators, motor_can, can_proto, uart_log
    └── images/                            # RTOS 파이프라인 · 동역학 · 서보 매핑 이미지
```
