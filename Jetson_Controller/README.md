# Jetson_Controller

레이싱 휠(`PXN V9 Gen2`)과 페달 입력을 읽어 **휠(`W`), 악셀(`A`), 브레이크(`B`), 시스템(`S`) 독립 패킷**으로 분리한 뒤 USB CDC UART(`115200 8N1`)로 `Input_Controller`(FreeRTOS STM32)에 전달하는 Jetson 제어기입니다. (외부 라이브러리 의존성 없음)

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
```

---

## 2. 모듈 구조

| 파일 | 역할 |
|---|---|
| `drive_controller.py` | 메인 이벤트 루프 진입점 (`selectors` 기반 논블로킹 휠·UART·키보드 처리) |
| `config.py` | `controller_config.json` 단일 로드용 타입 설정 모델 (`AppConfig`, `InputConfig`, `SerialConfig`) |
| `wheel_reader.py` | Linux `joydev` 배치 읽기, 데드존·정규화, 브레이크 오버라이드/E-Stop/연결끊김 페일세이프 |
| `serial_protocol.py` | 6바이트 3채널 분리 UART 프로토콜 직렬화/체크섬, ST-LINK 시리얼 기반 포트 자동 탐색, ECU 전원/재시작 제어 |
| `dashboard.py` | 실시간 터미널 대시보드 렌더링 및 논블로킹 단축키 가드 (`TerminalKeyGuard`) |
| `controller_config.json` | 휠/페달 축 매핑, 데드존, 브레이크 오버라이드, UART/ST-LINK 시리얼 설정 |
| `test_controller.py` | 설정·정규화·안전 인터록·UART 패킷/채널 분리 통합 단위 테스트 |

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
