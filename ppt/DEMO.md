# 시연 가이드 (노트북에서 SSH로 Jetson 조작)

노트북에서 SSH로 Jetson에 접속해 조작하고, 계기판은 **Jetson에 연결된 모니터**(`DISPLAY=:1`)에 띄웁니다.

## 0. 준비

1. Jetson 전원을 켜고 **바탕화면까지 로그인**합니다. 계기판을 Jetson 모니터에 띄우려면 화면 세션이 있어야 합니다.
2. USB 3개를 연결합니다: Input 보드, Motor 보드, PXN 핸들.
3. DC 서플라이를 8 V(또는 9 V)로 켜고, 비상정지 버튼이 풀려 있는지 확인합니다.
4. 노트북에서 접속합니다. 장소가 바뀌면 IP가 바뀔 수 있으니, Jetson 화면의 터미널에서 `hostname -I`로 먼저 확인하세요.
   ```bash
   ssh aidl@<Jetson IP>
   ```

## 1. 실행

SSH 창을 **두 개** 엽니다.

**SSH 창 1: 계기판 (Jetson 모니터에 표시)**
```bash
cd ~/CAN_RTOS_Project/Jetson_Controller
DISPLAY=:1 python3 gauge_app.py --fullscreen --units rpm
```
- `DISPLAY=:1`을 빼면 `ssh -X`로 접속했을 때 노트북 쪽으로 창이 뜨는데, QML 그래픽이라 매우 느리거나 실패합니다. 항상 붙이세요.
- SSH 창 하나로 하려면 백그라운드로 띄웁니다.
  ```bash
  DISPLAY=:1 nohup python3 gauge_app.py --fullscreen --units rpm > /tmp/gauge.log 2>&1 &
  ```
  끌 때는 `pkill -f gauge_app.py`

**SSH 창 2: 주행 프로그램 (대시보드)**
```bash
cd ~/CAN_RTOS_Project/Jetson_Controller
python3 drive_controller.py            # 주행 기록도 남기려면 --csv
```
- 키 입력은 이 SSH 창에서 받습니다. 창을 클릭해서 포커스를 둔 상태로 조작하세요.
- 창이 작으면 대시보드가 깨지므로 SSH 창을 넉넉하게 키우세요. 그래도 깨지면 `python3 drive_controller.py --stream`(한 줄씩 출력)을 쓰세요.

## 2. 조작 키 (SSH 창 2)

| 키 | 동작 |
|---|---|
| `p` | 시동 ON/OFF (Input 보드 빨간 버튼과 같음) |
| `r` | 비상정지 후 재시작 (초록 버튼과 같음) |
| `SPACE` | Jetson 비상정지 |
| `m` | 개루프 ↔ 폐루프(PI) 전환. 핸들 MODE 버튼과 같고, **정지 상태에서만** 바뀜 |
| `b` | 조향 중심 재설정 |
| `q` | 종료 |

## 3. 시연 순서 예시

1. `p` 시동 → 계기판이 RUN으로 바뀜
2. 핸들·악셀로 주행 → 조향과 RPM 표시
3. 정지한 뒤 `m` → 계기판 OPEN LOOP 표시가 **PI SPEED**로 바뀜 → 다시 주행
4. **비상정지 버튼** → ESTOP → 버튼을 풀어도 **WAIT_RESTART**(래치) → `r` 또는 초록 버튼 → RUN
5. `p` → 시동 OFF (CAN 송신 중단)

## 4. 자동 비교 시험 (바퀴를 띄운 상태에서만, 약 70초)

```bash
python3 drive_controller.py --profile step --profile-repeat 1   # 시작 후 p로 시동
python3 compare_profile.py logs/drive_<날짜_시간>.csv            # 비교 그래프 생성
DISPLAY=:1 eog logs/drive_<날짜_시간>_compare.png                # Jetson 모니터에 열기
```
그래프를 노트북으로 가져오려면 **노트북 터미널**에서 실행합니다.
```bash
scp aidl@<Jetson IP>:~/CAN_RTOS_Project/Jetson_Controller/logs/*_compare.png .
```

## 5. 하드웨어 없이 계기판만 보여 줄 때

```bash
DISPLAY=:1 nohup python3 gauge_app.py --fullscreen > /tmp/gauge.log 2>&1 &
python3 fake_telemetry.py --scenario drive      # estop, dropout 시나리오도 있음
```

## 6. 문제가 생기면

| 증상 | 확인 |
|---|---|
| 시리얼 포트 오류 | `ls /dev/ttyACM*`로 보드가 보이는지 확인, USB 다시 꽂기 |
| 핸들 인식 안 됨 | `ls /dev/input/js0` 확인, 핸들 USB 다시 꽂기 |
| 계기판이 안 뜸 | Jetson이 바탕화면까지 로그인돼 있는지, `DISPLAY=:1`을 붙였는지 확인. 오류는 `cat /tmp/gauge.log` |
| 계기판에 NO SIGNAL | `drive_controller.py`가 실행 중인지 확인 |
| 시동이 안 켜짐 | 비상정지 버튼이 풀려 있는지, LED가 FAULT(빠른 깜빡임)인지 확인 |
| SSH가 끊김 | 다시 접속 → `pkill -f drive_controller.py`(남아 있을 경우) → 다시 실행. 시동 상태는 보드가 유지하므로 바로 이어서 조작 가능 |
| 펌웨어 다시 올리기 | `cd ~/CAN_RTOS_Project && make -C Input_Controller flash && make -C Motor_Controller flash` |

SSH가 끊겨도 안전합니다. 주행 프로그램이 멈춰 USB 명령이 500 ms 동안 끊기면 Input 보드가 악셀 0, 브레이크 최대를 보내 차를 세웁니다. CAN까지 끊기면 Motor 보드가 300 ms 뒤 스스로 정지합니다.

## 7. 끄기

1. SSH 창 2에서 `q`, 계기판은 `pkill -f gauge_app.py`
2. DC 서플라이 끄기
3. Jetson 종료: `sudo shutdown -h now` (비밀번호 입력)
