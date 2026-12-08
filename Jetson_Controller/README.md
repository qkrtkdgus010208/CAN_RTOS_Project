# Jetson_Controller

> **외부 라이브러리 의존성 없는(Zero-Dependency) Python 3 레이싱 휠·페달 → USB 3채널 분리 컨트롤러**  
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
| bit 4 | `0x10` | `SYS_CMD_PWR_ON` | 원격 시동 ON 요청 (`p` 키) |
| bit 5 | `0x20` | `SYS_CMD_PWR_OFF` | 원격 시동 OFF 요청 (`p` 키) |
| bit 6 | `0x40` | `SYS_CMD_RESTART` | 비상정지 해제 후 원격 재시작 요청 (`r` 키) |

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
| `b` / `B` | 현재 핸들 위치를 **조향 0% 중앙점으로 즉시 보정** |
| `q` / `Q` | 안전 정지 버스트 3회 전송 후 깔끔하게 종료 |

---

## 5. 모듈 및 설정 파일 구조

| 파일 | 역할 |
|---|---|
| `drive_controller.py` | 메인 진입점 — CLI 인자 파싱, `selectors` 논블로킹 이벤트 루프, 안전 종료 처리 |
| `config.py` | `controller_config.json` 단일 로드용 불변 데이터클래스 (`AppConfig`, `InputConfig`, `SerialConfig`) |
| `wheel_reader.py` | Linux `joydev` 배치 읽기(32 이벤트 단위), 데드존·정규화, BOS/E-Stop/연결끊김 페일세이프, VID/PID 자동 탐색 |
| `serial_protocol.py` | 6바이트 분리 패킷 직렬화/역직렬화/체크섬, POSIX `termios` UART 드라이버, ST-LINK 시리얼 포트 자동 탐색 |
| `dashboard.py` | 25 Hz TUI 대시보드 렌더링 및 `tty.setcbreak` 기반 논블로킹 키보드 가드(`TerminalKeyGuard`) |
| `controller_config.json` | 휠/페달 축 매핑, 반전 여부, 데드존, BOS 임계값, ST-LINK 시리얼·보드레이트·Keepalive 주기 설정 |
| `test_controller.py` | 설정 로딩·정규화·BOS·E-Stop·연결끊김·패킷 체크섬·독립 채널 트리거·원격 시동 토글 통합 단위 테스트 |

### 주요 설정 (`controller_config.json`)
```json
{
  "input": {
    "device": "/dev/input/js0",
    "vendor_id": "36e6",
    "product_id": "4001",
    "steering_axis": 0, "throttle_axis": 2, "brake_axis": 5,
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

### 단위 테스트 실행
하드웨어(휠·STM32)가 연결되어 있지 않은 개발 PC에서도 모든 로직과 프로토콜을 검증할 수 있습니다.
```bash
cd Jetson_Controller
python3 -m unittest test_controller.py -v
```
