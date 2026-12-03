# Jetson_Controller

레이싱 휠(`PXN V9 Gen2`)과 페달 입력을 읽어 **휠(`W`), 악셀(`A`), 브레이크(`B`), 시스템(`S`) 독립 패킷**으로 분리한 뒤 USB CDC UART(`115200 8N1`)로 `Input_Controller`(FreeRTOS STM32)에 전달하는 Jetson 제어기입니다. (주행 컨트롤러는 외부 라이브러리 의존성 없음, 계기판만 `PySide6` 필요)

---

## 1. 전체 시스템 아키텍처

```text
[PXN V9 Gen2 휠·페달] ──(USB /dev/input/js0)──▶ [Jetson_Controller]
   │
   └──(USB UART 115200 8N1: 'W' / 'A' / 'B' / 'S' 6바이트 분리 패킷)
          │
          ▼
   [Input_Controller (STM32F103RB + FreeRTOS)]
    · BTN0(시동), BTN1(재시작), 비상정지(NC/NO), 상태 LED 3종
    · 시동 OFF(ECU_OFF): 모든 CAN 통신 차단
    · 시동 ON: 휠(0x101) 동작 / RUN 상태에서 엑셀·브레이크(0x102/0x103) 전달
          │
          ════(CAN 500 kbps: PA11=CAN_RX, PA12=CAN_TX)════▶
                                                           │
                                                           ▼
                                    [Motor_Controller (STM32F103RB + FreeRTOS)]
                                     · 0x050 (ECU 상태)  → 시동 인가 / 모터 허용 / 비상 차단
                                     · 0x101 (휠 신호)   → 시동 ON 시 앞바퀴 조향 서보 구동 (PA6)
                                     · 0x102 (악셀 신호) → 가속 및 릴리즈 시 엔진 브레이크 감속
                                     · 0x103 (브레이크)  → 급감속 제동 및 비상 즉시 정지
                                     · 0x200 (피드백)    → 시동 ON 시 엔코더 RPM·PWM 역전송

[Input_Controller] ──(같은 USB UART: 텍스트 로그 + 바이너리 'T' 텔레메트리 20 Hz)──▶ [drive_controller.py]
   └──(UDP 127.0.0.1:47800, JSON)──▶ [gauge_app.py 계기판 (PySide6 + QML, 별도 프로세스)]
```

---

## 2. 모듈 구조

| 파일 | 역할 |
|---|---|
| `drive_controller.py` | 메인 이벤트 루프 진입점 (`selectors` 기반 논블로킹 휠·UART·키보드 처리) |
| `config.py` | `controller_config.json` 단일 로드용 타입 설정 모델 (`AppConfig`, `InputConfig`, `SerialConfig`, `DashboardConfig`) |
| `wheel_reader.py` | Linux `joydev` 배치 읽기, 데드존·정규화, 브레이크 오버라이드/E-Stop/연결끊김 페일세이프 |
| `serial_protocol.py` | 6바이트 3채널 분리 UART 프로토콜 직렬화/체크섬, ST-LINK 시리얼 기반 포트 자동 탐색, ECU 전원/재시작 제어 |
| `dashboard.py` | 실시간 터미널 대시보드 렌더링 및 논블로킹 단축키 가드 (`TerminalKeyGuard`) |
| `telemetry.py` | 바이너리 `'T'` 텔레메트리 디코딩·스냅샷 조립, RPM→km/h 환산, 계기판 UDP(JSON) 인코딩/송신 (stdlib) |
| `gauge_app.py`, `qml/` | 자동차 계기판 GUI (`PySide6` + QML): 속도계, 페달 바, 조향, ECU 상태, NO SIGNAL |
| `fake_telemetry.py` | 하드웨어 없이 계기판을 시험하는 가짜 텔레메트리 UDP 송신기 |
| `controller_config.json` | 휠/페달 축 매핑, 데드존, 브레이크 오버라이드, UART/ST-LINK 시리얼, 계기판(`dashboard`) 설정 |
| `test_controller.py` | 설정·정규화·안전 인터록·UART 패킷/채널 분리·텔레메트리 파싱/UDP 통합 단위 테스트 |

---

## 3. USB 3채널 분리 패킷 형식 (`115200 8N1`)

```text
[0] 0xAA  | [1] channel ('W'|'A'|'B'|'S') | [2..3] int16 value (LE) | [4] seq | [5] XOR checksum
checksum = B0 ^ B1 ^ B2 ^ B3 ^ B4 ^ 0x5A
```

- `W` (`0x57`): 조향 `-1000 .. +1000` (0.1% 단위)
- `A` (`0x41`): 악셀 `0 .. 1000`
- `B` (`0x42`): 브레이크 `0 .. 1000`
- `S` (`0x53`): 시스템 상태/명령 비트마스크 (`0x01` 휠 연결, `0x02` Jetson E-Stop, `0x10` 시동 ON, `0x20` 시동 OFF, `0x40` 재시작)

### 역방향 텔레메트리 `'T'` (`Input_Controller → Jetson`)

같은 6바이트 형식을 쓰며, `[4]` 바이트는 seq 대신 **필드 ID**입니다. 50 ms마다 필드 0~5를 한 번에 보내고(36 B, 텍스트 줄 사이에 끼지 않게 UART 뮤텍스로 보호), 마지막 `ECU` 필드가 스냅샷을 확정합니다. 텍스트 로그(`[INPUT_ECU] ...`)는 400 ms마다 그대로 출력되며, 텍스트에는 `0xAA`가 없으므로 `RxStreamDemux`가 두 스트림을 분리합니다.

| ID | 필드 | 값 |
|---|---|---|
| 0 | `RPM_X10` | 엔코더 출력축 RPM ×10 (**부호 유지**, 음수 = 후진) |
| 1 | `PWM_PCT` | 모터 PWM `-100 .. +100` % |
| 2 | `STEER` | 실제 CAN으로 전달된 조향 permille |
| 3 | `ACCEL` | 게이팅 후 악셀 permille |
| 4 | `BRAKE` | 게이팅 후 브레이크 permille |
| 5 | `ECU` | 하위 바이트 = `EcuState_t`, 상위 바이트 = 플래그 (`0x01` 모터 허용, `0x02` `0x200` 수신 정상(300 ms 이내), `0x04` HW E-Stop, `0x08` Jetson E-Stop) |

`0x200`이 300 ms 이상 끊기면 RPM/PWM은 0으로 보내고 `0x02` 플래그를 내립니다(계기판에 `MOTOR LINK LOST` 표시).

---

## 4. 실행 및 테스트 방법

### 주행 컨트롤러 실행
```bash
cd /home/aidl/CAN_RTOS_Project/Jetson_Controller
python3 drive_controller.py
```

- **실행 단축키**: `p` 시동 ON/OFF 토글 · `r` E-Stop 해제 후 재시작 · `SPACE` Jetson E-Stop 토글 · `b` 핸들 센터 보정 · `q` 종료
- **실행 옵션**:
  - `--dry-run` : 시리얼 포트 없이 패킷 미리보기
  - `--stream` : 대시보드 대신 송수신 로그 라인 출력
  - `-p /dev/ttyACM1` : 시리얼 포트 수동 지정

### 계기판 (`gauge_app.py`)

**설치** (최초 1회, 계기판에만 필요):
```bash
python3 -m pip install --user PySide6
```

**실행** — `drive_controller.py`와 별도 터미널/프로세스로 띄웁니다. 순서는 상관없습니다.
```bash
cd /home/aidl/CAN_RTOS_Project/Jetson_Controller
python3 gauge_app.py                  # 창 모드 (모니터 앞 터미널)
python3 gauge_app.py --fullscreen     # 전체화면 (커서 숨김)
python3 gauge_app.py --units rpm      # 큰 눈금을 RPM으로 (km/h는 아래 작은 글씨)
```
- 단축키: `Esc`/`Q` 종료 · `F` 전체화면 전환
- `drive_controller.py`는 기본으로 UDP 전달을 켭니다 (`--no-udp`로 끄기).

**SSH 접속 상태에서 Jetson 모니터에 띄우기 (`DISPLAY=:0`)**

SSH 세션의 `DISPLAY`는 보통 `localhost:10.0`(X11 포워딩)이라, 그대로 실행하면 내 PC로 창이 뜹니다. Jetson에 연결된 모니터에 띄우려면 로컬 디스플레이를 지정합니다.
```bash
DISPLAY=:0 python3 gauge_app.py --fullscreen
```
- 디스플레이 번호 확인: `ls /tmp/.X11-unix/` (`X0` → `:0`, `X1` → `:1`) 또는 `who`. GDM 자동 로그인 환경에서는 `:1`인 경우가 있습니다(현재 이 Jetson은 `:1`, 2560×1440).
- 권한 오류(`Authorization required`, `could not connect to display`)가 나면 같은 사용자 세션의 인증 파일을 지정합니다.
  ```bash
  DISPLAY=:0 XAUTHORITY=/run/user/$(id -u)/gdm/Xauthority python3 gauge_app.py --fullscreen
  ```
  또는 모니터 앞 터미널에서 한 번: `xhost +SI:localuser:$USER`
- SSH를 끊어도 유지하려면: `nohup env DISPLAY=:0 python3 gauge_app.py --fullscreen >/tmp/gauge.log 2>&1 &`

**화면 구성**: 가운데 원형 속도계(km/h, 후진 시 주황 `R` + 음수 RPM), 왼쪽 브레이크(빨강)/악셀(초록) 바, 오른쪽 조향 핸들 아이콘·각도와 모터 PWM, 위쪽 ECU 상태 배지(`RUN` 초록, `E-STOP` 빨강 점멸, `WAIT_RESTART` 노랑, `FAULT` 주황, `OFF` 회색)와 `MOTOR EN`/`HW E-STOP`/`JETSON E-STOP` 경고등. 텔레메트리가 **500 ms 이상 끊기면 화면이 어두워지고 `NO SIGNAL`** 이 표시됩니다.

### 하드웨어 없이 계기판 시험
```bash
python3 fake_telemetry.py                     # drive: 가속→순항→감속→제동→후진, 조향 사인파
python3 fake_telemetry.py --scenario estop    # OFF/RUN/E-STOP/WAIT_RESTART/FAULT/MOTOR LINK LOST 3초씩 순환
python3 fake_telemetry.py --scenario dropout  # 2초 송신 / 1초 끊김 반복 → NO SIGNAL 확인
```
화면 없이 스크린샷으로 확인: `QT_QPA_PLATFORM=offscreen python3 gauge_app.py --screenshot out.png --screenshot-delay 3000`

### 계기판 설정 (`controller_config.json` → `dashboard`)

| 키 | 기본값 | 설명 |
|---|---|---|
| `udp_host` / `udp_port` | `127.0.0.1` / `47800` | 텔레메트리 UDP 주소 (송신·수신 공통) |
| `wheel_diameter_mm` | `65.0` | **바퀴 지름 (실측값으로 수정)** — km/h 환산에 사용 |
| `final_drive_ratio` | `1.0` | 엔코더 출력축 → 바퀴 사이 추가 감속비 (모터 내장 9.6:1은 펌웨어에서 이미 반영) |
| `max_rpm` / `max_kmh` | `300` / `5.0` | 속도계 눈금 최대값 (`--units rpm` / 기본 km/h) |
| `stale_timeout_ms` | `500` | 이 시간 이상 수신이 없으면 `NO SIGNAL` |

`km/h = RPM / final_drive_ratio × π × wheel_diameter_mm / 1,000,000 × 60`

### 단위 테스트
```bash
cd /home/aidl/CAN_RTOS_Project/Jetson_Controller
python3 -m unittest test_controller.py -v
```

### STM32 펌웨어 빌드 및 플래싱
```bash
make -C /home/aidl/CAN_RTOS_Project/Input_Controller -j4 && make -C /home/aidl/CAN_RTOS_Project/Input_Controller flash
make -C /home/aidl/CAN_RTOS_Project/Motor_Controller -j4 && make -C /home/aidl/CAN_RTOS_Project/Motor_Controller flash
```
