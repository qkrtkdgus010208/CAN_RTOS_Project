# Jetson PXN V9 Gen2 → Input_Controller (FreeRTOS) → Motor_Controller (FreeRTOS)

레이싱 휠(`PXN V9 Gen2`)과 페달 입력을 **휠(`W`), 악셀(`A`), 브레이크(`B`) 3개 독립 패킷으로 분리**하여 USB 시리얼로 **Input_Controller(FreeRTOS)** 에 전달하고, **CAN 통신(`PA11/PA12`, 500 kbps)** 으로 **Motor_Controller(FreeRTOS)** 를 구동하는 통합 시스템입니다.

---

## 1. 전체 아키텍처

```text
[PXN V9 Gen2 휠·페달] ──(USB /dev/input/js0)──▶ [Jetson]
   │
   └──(USB UART 115200 8N1: 'W' / 'A' / 'B' 3채널 분리 송신)
          │
          ▼
   [인풋 제어 STM32 - Input_Controller (FreeRTOS)]
    · BTN0(시동), BTN1(재시작), 비상정지(NC/NO), 상태 LED 3종
    · 시동 OFF 상태에서는 모든 CAN 통신 차단 / 시동 ON 후 휠(0x101) 동작, RUN 상태에서 엑셀·브레이크 전달
          │
          ════(CAN 500 kbps: PA11=CAN_RX, PA12=CAN_TX)════▶
                                                           │
                                                           ▼
                                    [모터 제어 STM32 - Motor_Controller (FreeRTOS)]
                                     · 0x050 (ECU 상태)  → 시동 인가 / 모터 허용 / 비상 차단
                                     · 0x101 (휠 신호)   → 시동 ON 상태에서 앞바퀴 조향 서보 구동 (PA6)
                                     · 0x102 (악셀 신호) → 밟으면 가속, 떼면 자연 감속 (PB6/PC0/PC1)
                                     · 0x103 (브레이크)  → 뒷바퀴 모터 급감속 제동
                                     · 0x200 (피드백)    → 시동 ON 상태에서 엔코더 RPM·PWM 역전송 (PA0/PA1)
```

---

## 2. 실행 및 빌드/플래싱 방법

### A. 실시간 휠·페달 주행 컨트롤러 실행 (Jetson)
```bash
cd /home/aidl/CAN_RTOS_Project/Jetson_Controller
python3 drive_controller.py
```

### B. 두 STM32 펌웨어 빌드 및 플래싱
```bash
# 1) Input_Controller 빌드 및 플래싱
make -C /home/aidl/CAN_RTOS_Project/Input_Controller -j4
st-flash --reset --serial 0669FF504857788667213946 write \
  /home/aidl/CAN_RTOS_Project/Input_Controller/build/Input_Controller.bin 0x08000000

# 2) Motor_Controller 빌드 및 플래싱
make -C /home/aidl/CAN_RTOS_Project/Motor_Controller -j4
st-flash --reset --serial 066AFF504857788667213632 write \
  /home/aidl/CAN_RTOS_Project/Motor_Controller/build/Motor_Controller.bin 0x08000000
```
