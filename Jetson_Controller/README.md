# Jetson_Controller

> **외부 라이브러리 의존성 없는(Zero-Dependency) Python 3 레이싱 휠·페달 → USB 3채널 분리 컨트롤러** (계기판 `gauge_app.py`만 `PySide6` 필요)  
> `PXN V9 Gen2` 레이싱 휠과 페달의 Linux `joydev`(`/dev/input/js0`) 이벤트를 논블로킹으로 읽어 **휠(`W`), 악셀(`A`), 브레이크(`B`), 시스템(`S`) 독립 6바이트 패킷**으로 직렬화한 뒤 USB CDC UART(`115200 8N1`)로 `Input_Controller`(STM32 FreeRTOS)에 전송합니다.

<p align="center">
  <img src="images/jetson_cockpit_hardware.jpg" alt="Jetson_Controller 하드웨어 및 데스크 구성 예시" width="90%" />
</p>

---

## 1. 핵심 기능 및 설계 특징

- **Zero-Dependency 순수 표준 라이브러리**: `os`, `fcntl`, `termios`, `selectors`, `struct`, `json`만으로 구현되어 Jetson/Linux 환경에서 별도 `pip` 패키지(`pyserial`, `pygame` 등) 설치 없이 즉시 실행됩니다.
- **이벤트 기반 논블로킹 멀티플렉싱 (`selectors`)**: 휠 입력(`js0`), STM32 텔레메트리 수신(`ttyACM*`), 키보드 단축키(`stdin`)를 단일 이벤트 루프(10 ms 타임아웃)에서 처리하며 25 Hz 실시간 TUI 대시보드를 렌더링합니다.
- **하드웨어 자동 탐색**:
  - 휠 장치: `/sys/class/input/js*`의 USB VID/PID(`36e6:4001`, PXN V9 Gen2) 자동 매칭
  - 시리얼 포트: `/dev/serial/by-id/*<stlink_serial>*`를 통해 `Input_Controller` ST-LINK 포트를 자동 식별 (포트 번호 변경에 강건)
- **다중 소프트웨어 안전 인터록**:
  - **Brake Override System (BOS)**: 브레이크 ≥ `50‰` (`5.0%`) 시 악셀 명령을 즉시 `0‰`로 강제 차단
  - **USB 휠 단절 페일세이프**: `js0` 읽기 오류(`OSError`) 발생 시 `ESTOP + Accel=0 + Brake=1000 + Wheel=0` 안전 정지 버스트 4회 전송 후 종료
  - **안전 종료 버스트**: 정상 종료(`q`) 또는 `Ctrl+C` 시에도 안전 정지 버스트 3회 전송
- **바이너리 텔레메트리 → 계기판**: `Input_Controller`가 같은 USB UART로 보내는 `'T'` 텔레메트리(20 Hz)를 텍스트 로그와 분리(`RxStreamDemux`)·디코딩(`telemetry.py`)한 뒤, localhost UDP(JSON)로 별도 프로세스인 PySide6 계기판(`gauge_app.py`)에 전달합니다.

```text
[Input_Controller] ──(같은 USB UART: 텍스트 로그 + 바이너리 'T' 텔레메트리 20 Hz)──▶ [drive_controller.py]
   └──(UDP 127.0.0.1:47800, JSON)──▶ [gauge_app.py 계기판 (PySide6 + QML, 별도 프로세스)]
```

---

## 2. 입력 신호 정규화 · 데드존 · Brake Override (BOS)

`wheel_reader.py`는 Linux `joydev`의 16-bit signed 원시 값(`-32767 .. +32767`)을 임베디드 MCU가 부동소수점 연산 없이 처리할 수 있는 정수 퍼밀(`‰`, 0.1% 단위) 명령으로 변환합니다. 또한 연결 직후 Linux `joydev`가 합성 발행하는 초기 `JS_EVENT_INIT` 극단값(`±32767`)으로 인한 오조향을 필터링합니다.

<p align="center">
  <img src="images/signal_normalization_curves.png" alt="PXN V9 Gen2 입력 신호 정규화 및 Brake Override 특성 곡선" width="95%" />
</p>

| 채널 | `joydev` 축 | 원시 범위 | 출력 범위 | 기본 데드존 / 보정 |
|---|---|---|---|---|
| **조향 휠 (`W`)** | Axis `#0` (`ABS_X`) | `-32767` (좌) ~ `+32767` (우) | `-1000 .. +1000 ‰` | 중앙 데드존 `±2.0%`, `[b]` 키로 실시간 센터 오프셋 보정 |
| **악셀 페달 (`A`)** | Axis `#2` (`ABS_Z`) | `-32767` (해제) ~ `+32767` (풀) | `0 .. 1000 ‰` | 하단 `2.0%` / 상단 `1.0%` 데드존, 브레이크 ≥ `50‰` 시 `0` 강제 |
| **브레이크 (`B`)** | Axis `#5` (`ABS_RZ`) | `-32767` (해제) ~ `+32767` (풀) | `0 .. 1000 ‰` | 하단 `2.0%` / 상단 `1.0%` 데드존, E-Stop/단절 시 `1000` 강제 |

---

## 3. USB 3채널 분리 패킷 프로토콜 (`115200 8N1`)

단일 통합 패킷 대신 채널별 6바이트 독립 프레임을 사용하여, **변화된 채널만 최소 10 ms 간격(최대 100 Hz)으로 즉시 전송**하고 정지/유지 시에는 **40 ms 주기(25 Hz) Keepalive**로 `Input_Controller`의 500 ms 링크 감시를 충족합니다.

<p align="center">
  <img src="images/usb_split_packet_format.png" alt="USB 3채널 분리 패킷 프로토콜 구조" width="95%" />
</p>

### 시스템 채널 (`'S'`, `0x53`) 비트마스크 정의

| 비트 | 16진수 | 심볼 | 의미 |
|---|---:|---|---|
| bit 0 | `0x01` | `SYS_FLAG_WHEEL_CONNECTED` | PXN V9 Gen2 USB 정상 연결 상태 |
| bit 1 | `0x02` | `SYS_FLAG_JETSON_ESTOP` | Jetson 소프트웨어 비상정지 활성 (`SPACE` 토글) |
| bit 2 | `0x04` | `SYS_FLAG_SPEED_MODE_REQ` | 폐루프(PI) 속도 모드 요청 (핸들 MODE 버튼 / `m` 토글). 레벨 신호이며 ECU가 **정지 상태에서만** 전환 |
| bit 4 | `0x10` | `SYS_CMD_PWR_ON` | 원격 시동 ON 요청 (`p` 키) |
| bit 5 | `0x20` | `SYS_CMD_PWR_OFF` | 원격 시동 OFF 요청 (`p` 키) |
| bit 6 | `0x40` | `SYS_CMD_RESTART` | 비상정지 해제 후 원격 재시작 요청 (`r` 키) |

### 역방향 텔레메트리 `'T'` (`Input_Controller → Jetson`)

같은 6바이트 형식을 쓰며, `[4]` 바이트는 seq 대신 **필드 ID**입니다. 50 ms마다 필드 0~6을 한 번에 보내고(42 B, 텍스트 줄 사이에 끼지 않게 UART 뮤텍스로 보호), 마지막 `ECU` 필드가 스냅샷을 확정합니다. 텍스트 로그(`[INPUT_ECU] ...`)는 400 ms마다 그대로 출력되며, 텍스트에는 `0xAA`가 없으므로 `RxStreamDemux`가 두 스트림을 분리합니다.

| ID | 필드 | 값 |
|---|---|---|
| 0 | `RPM_X10` | 엔코더 출력축 RPM ×10 (**부호 유지**, 음수 = 후진) |
| 1 | `PWM_PCT` | 모터 PWM `-100 .. +100` % |
| 2 | `STEER` | 실제 CAN으로 전달된 조향 permille |
| 3 | `ACCEL` | 게이팅 후 악셀 permille |
| 4 | `BRAKE` | 게이팅 후 브레이크 permille |
| 5 | `TARGET_RPM_X10` | 폐루프 목표 RPM ×10 (개루프·정지 시 0, `0x200`의 2 RPM 단위) |
| 6 | `ECU` | 하위 바이트 = `EcuState_t`, 상위 바이트 = 플래그 (`0x01` 모터 허용, `0x02` `0x200` 수신 정상(300 ms 이내), `0x04` HW E-Stop, `0x08` Jetson E-Stop, `0x10` Motor ECU가 실제 폐루프 동작 중, `0x20` 걸림/엔코더 고장으로 모터 차단) |

`0x200`이 300 ms 이상 끊기면 RPM/PWM은 0으로 보내고 `0x02` 플래그를 내립니다(계기판에 `MOTOR LINK LOST` 표시).

---

## 4. 실시간 터미널 대시보드 미리보기

`drive_controller.py`를 TTY 환경에서 실행하면 `dashboard.py`가 25 Hz 주기로 조향·악셀·브레이크 바 게이지, 16진수 패킷 바이트, 채널별 송신 카운터 및 `Input_Controller`로부터 역수신된 `[INPUT_ECU]` 텔레메트리(CAN 통계·모터 RPM/PWM)를 한 화면에 표시합니다.

<p align="center">
  <img src="images/dashboard_preview.png" alt="Jetson_Controller 실시간 터미널 대시보드 화면" width="95%" />
</p>

### 실시간 단축키 (`TerminalKeyGuard`, Enter 입력 불필요)

| 키 | 동작 |
|---|---|
| `p` / `P` | `Input_Controller` 시동 **ON / OFF 토글** (최신 텔레메트리 상태 기반 자동 판별) |
| `r` / `R` | 물리 E-Stop 해제 후 **ECU 재시작** (보드 `BTN1` 초록 버튼과 동일) |
| `SPACE` | **Jetson E-Stop 토글** (활성 시 `Accel = 0`, `Brake = 1000‰`, `SYS_FLAG_JETSON_ESTOP` 송신) |
| `m` / `M` (또는 핸들 **MODE** 버튼, `input.mode_button` = `12`) | **주행 모드 요청 토글** (개루프 ↔ 폐루프 PI). 대시보드 `Drive` 줄에 요청/실제 모드 표시, 정지·악셀 해제 상태에서 전환 |
| `b` / `B` | 현재 핸들 위치를 **조향 0% 중앙점으로 즉시 보정** |
| `q` / `Q` | 안전 정지 버스트 3회 전송 후 깔끔하게 종료 |

---

## 5. 모듈 및 설정 파일 구조

| 파일 | 역할 |
|---|---|
| `drive_controller.py` | 메인 진입점 — CLI 인자 파싱, `selectors` 논블로킹 이벤트 루프, 안전 종료 처리 |
| `config.py` | `controller_config.json` 단일 로드용 불변 데이터클래스 (`AppConfig`, `InputConfig`, `SerialConfig`, `DashboardConfig`) |
| `wheel_reader.py` | Linux `joydev` 배치 읽기(32 이벤트 단위), 데드존·정규화, BOS/E-Stop/연결끊김 페일세이프, VID/PID 자동 탐색 |
| `serial_protocol.py` | 6바이트 분리 패킷 직렬화/역직렬화/체크섬, POSIX `termios` UART 드라이버, ST-LINK 시리얼 포트 자동 탐색, 텍스트/`'T'` 수신 스트림 분리(`RxStreamDemux`) |
| `dashboard.py` | 25 Hz TUI 대시보드 렌더링 및 `tty.setcbreak` 기반 논블로킹 키보드 가드(`TerminalKeyGuard`) |
| `telemetry.py` | 바이너리 `'T'` 텔레메트리 디코딩·스냅샷 조립, RPM→km/h 환산, 계기판 UDP(JSON) 인코딩/송신, CSV 주행 로그(`TelemetryCsvLogger`) (stdlib) |
| `plot_log.py` | `--csv` 주행 로그 그래프화 (`matplotlib`): 페달·PWM 듀티·엔코더 RPM 시간축 정렬, 비-`RUN` 구간 음영 |
| `gauge_app.py`, `qml/` | 자동차 계기판 GUI (`PySide6` + QML): 속도계, 페달 바, 조향, ECU 상태, NO SIGNAL |
| `fake_telemetry.py` | 하드웨어 없이 계기판을 시험하는 가짜 텔레메트리 UDP 송신기 |
| `controller_config.json` | 휠/페달 축 매핑, 반전 여부, 데드존, BOS 임계값, ST-LINK 시리얼·보드레이트·Keepalive 주기, 계기판(`dashboard`) 설정 |
| `test_controller.py` | 설정 로딩·정규화·BOS·E-Stop·연결끊김·패킷 체크섬·독립 채널 트리거·원격 시동 토글·텔레메트리 파싱/UDP 통합 단위 테스트 |

### 주요 설정 (`controller_config.json`)
```json
{
  "input": {
    "device": "/dev/input/js0",
    "vendor_id": "36e6",
    "product_id": "4001",
    "steering_axis": 0, "throttle_axis": 2, "brake_axis": 5,
    "mode_button": 12,
    "steering_deadzone_pct": 2.0,
    "pedal_bottom_deadzone_pct": 2.0,
    "pedal_top_deadzone_pct": 1.0
  },
  "safety": {
    "brake_override_enabled": true,
    "brake_override_threshold_permille": 50
  },
  "serial": {
    "port": "/dev/ttyACM0",
    "stlink_serial": "0669FF504857788667213946",
    "baudrate": 115200,
    "keepalive_hz": 25.0,
    "max_channel_hz": 100.0
  },
  "dashboard": {
    "udp_host": "127.0.0.1", "udp_port": 47800,
    "wheel_diameter_mm": 65.0, "final_drive_ratio": 1.0,
    "max_rpm": 400.0, "max_kmh": 5.0,
    "stale_timeout_ms": 500
  }
}
```

---

## 6. 실행 및 테스트 방법

### 주행 컨트롤러 실행
```bash
cd Jetson_Controller
python3 drive_controller.py
```

#### CLI 옵션
| 옵션 | 설명 |
|---|---|
| `-c`, `--config <PATH>` | 사용자 지정 JSON 설정 파일 경로 |
| `-p`, `--port <DEV>` | 시리얼 포트 수동 지정 (예: `-p /dev/ttyACM1`, 지정 시 ST-LINK 자동 탐색 우회) |
| `--baud <BPS>` | UART 보드레이트 재정의 (기본값 `115200`) |
| `--dry-run` | 시리얼 포트를 열지 않고 3채널 분리 패킷만 미리보기 |
| `--stream` | 대시보드 대신 송수신 16진수 패킷 및 `[INPUT_ECU]` 수신 로그를 스트림 출력 |
| `--duration <SEC>` | 지정 시간(초) 동안 실행 후 자동 안전 종료 (`0` = 무제한) |
| `--no-udp` | 계기판(`gauge_app.py`)으로의 텔레메트리 UDP 전달 끄기 (기본: 켜짐) |
| `--profile step` | **자동 계단 입력 시험**: 악셀·브레이크를 정해진 순서로 자동 입력(조향은 수동). `OPEN` → `PI` 블록마다 `30 % / 60 % / 100 %`를 6 s씩, 사이에 브레이크 30 % 1.5 s + 정지 2.5 s. `--csv` 자동 적용, 완료 후 자동 종료 |
| `--profile-repeat N` | `OPEN`+`PI` 블록 쌍을 N회 번갈아 반복 (기본 1, 1회 약 70 s) |
| `--csv [PATH]` | 수신한 텔레메트리 스냅샷(20 Hz)을 CSV로 기록. 경로 생략 시 `logs/drive_YYYYmmdd_HHMMSS.csv` (`logs/`는 git 제외) |

### 주행 로그(CSV) 기록 및 그래프

```bash
python3 drive_controller.py --csv                        # logs/drive_20261209_140000.csv 자동 생성
python3 plot_log.py logs/drive_20261209_140000.csv       # 같은 이름의 .png 저장 (pedal / PWM / RPM 3단)
python3 plot_log.py logs/drive_20261209_140000.csv --t0 5 --t1 15 --show   # 5~15초 확대, 창으로 보기
python3 compare_profile.py logs/drive_20261209_165137.csv   # --profile 로그: 단계별 개루프/폐루프 겹친 그래프 + 지표 표
python3 series_summary.py "8V 전=logs/a.csv" "9V 전=logs/b.csv" ...   # 조건별(전압·윤활) 여러 --profile 로그 → 정상 상태 RPM·PWM 막대 비교 (logs/series_summary.png)
```

**개루프 vs 폐루프 비교 시험 (통제 조건)**: 바퀴를 띄우고 전압을 고정한 뒤 `python3 drive_controller.py --profile step --profile-repeat 2` → `p`로 시동. 시동이 RUN이 되면 자동으로 시작하며, 모드 전환은 정지 상태에서 Motor ECU가 실제로 전환된 것을 확인한 뒤 진행합니다. `SPACE`(Jetson E-Stop), 실제 브레이크 페달(≥ 10 %), 휠 분리, ECU가 RUN을 벗어나거나 텔레메트리가 0.5 s 이상 끊기면 **즉시 중단**하고 운전자에게 제어를 돌려준 뒤 안전 정지합니다.

CSV 열: `t_s`(첫 행 기준 초), `ecu`, `motor_en`, `motor_fresh`, `hw_estop`, `jetson_estop`, `speed_mode`(1 = 폐루프), `stall_fault`(1 = 걸림/엔코더 고장 차단), `steer`/`accel`/`brake`(‰), `pwm_pct`(부호 = 방향), `target_rpm`(폐루프 목표), `rpm`(엔코더 부호 그대로), `kmh`, `profile`(시험 구간 이름, 예: `PI-accel60`). 그래프에서 폐루프 구간은 PWM 축에 파란 띠, 목표 RPM은 RPM 축에 검은 점선으로 표시됩니다. 약 1초(20행)마다 디스크에 flush하며, 쓰기 오류가 나도 제어 루프는 멈추지 않습니다. `plot_log.py`만 `matplotlib`이 필요합니다.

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

**화면 구성**: 가운데 원형 속도계(km/h, 후진 시 주황 `R` + 음수 RPM), 왼쪽 브레이크(빨강)/악셀(초록) 바, 오른쪽 조향 핸들 아이콘·각도와 모터 PWM, 위쪽 ECU 상태 배지(`RUN` 초록, `E-STOP` 빨강 점멸, `WAIT_RESTART` 노랑, `FAULT` 주황, `OFF` 회색)와 `MOTOR EN`/`HW E-STOP`/`JETSON E-STOP` 경고등, 주행 모드 표시등(`OPEN LOOP` 회색 / `PI SPEED` 파랑, 폐루프일 때 속도계 아래에 `tgt` 목표 RPM). 텔레메트리가 **500 ms 이상 끊기면 화면이 어두워지고 `NO SIGNAL`** 이 표시됩니다.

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
| `max_rpm` / `max_kmh` | `400` / `5.0` | 속도계 눈금 최대값 (`--units rpm` / 기본 km/h) |
| `stale_timeout_ms` | `500` | 이 시간 이상 수신이 없으면 `NO SIGNAL` |

`km/h = RPM / final_drive_ratio × π × wheel_diameter_mm / 1,000,000 × 60`

### 단위 테스트 실행
하드웨어(휠·STM32)가 연결되어 있지 않은 개발 PC에서도 모든 로직과 프로토콜을 검증할 수 있습니다.
```bash
cd Jetson_Controller
python3 -m unittest test_controller.py -v
```
