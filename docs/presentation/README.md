# 발표·포트폴리오 자료

모든 이미지는 `python3 docs/presentation/make_assets.py`로 다시 만들 수 있습니다. 코드 이미지는 실제 소스를 발췌한 것이고, 생략한 부분은 `...`로 표시했습니다. 펌웨어를 바꾸면 스크립트 안의 발췌도 함께 고쳐 주세요. 실험 그래프는 `docs/experiment/figures/`에 있습니다.

## 추천 슬라이드 구성

| # | 슬라이드 | 자료 | 말할 포인트 |
|---|---|---|---|
| 1 | 프로젝트 개요 | `diagrams/d02_architecture.png`, 하드웨어 사진, 배선도 | 핸들 → Jetson → Input ECU → CAN → Motor ECU |
| 2 | RTOS 구조 | `tables/t01_rtos_tasks.png` | Task 7개, 우선순위 원칙 (안전·제어 3 > 통신 2 > 보고 1) |
| 3 | 스케줄러 설정 | `tables/t02_rtos_config.png` | 선점형, 1 ms 틱, vTaskDelayUntil로 주기 고정 |
| 4 | 부팅 순서 | `code/c01_rtos_startup.png` | main은 하드웨어만, Task 생성 후 스케줄러에 넘김 |
| 5 | ISR과 Task 분리 | `code/c02_isr_to_queue.png` | ISR은 큐에 넣기만 → 인터럽트 짧게, 처리는 Task |
| 6 | 50 Hz 제어 Task | `code/c03_periodic_task.png` | 매 주기 안전 판단(워치독, 허가)이 먼저, 그다음 구동 |
| 7 | CAN 메시지 | `tables/t03_can_messages.png` | ID = 우선순위 (상태 0x050이 가장 높음) |
| 8 | 페이로드 구조 | `tables/t04_can_layout.png`, `code/c05_can_message.png`, `tables/t08_can_signals.png` | 구조체 하나를 두 보드가 공유, DBC로 검증 |
| 9 | CAN 설정 | `code/c04_can_init.png`, `tables/t07_bus_load.png` | 500 kbps 비트 타이밍 계산, 버스 부하 2~6 % |
| 10 | 상태 머신 | `diagrams/d01_fsm.png`, `tables/t05_fsm_states.png` | 판정 우선순위, 재시작 래치 |
| 11 | FSM 코드 | `code/c06_fsm.png` | decide_state 6줄 = 상태 우선순위 |
| 12 | 안전 설계 | `tables/t06_safety_layers.png`, `code/c08_safety_stop.png` | 계층마다 독립 보호, 모든 정지는 한 함수로 |
| 13 | 개루프 문제 | `../experiment/figures/01_openloop_first_drive.png` | 같은 듀티에도 출발 여부가 날마다 다름 |
| 14 | PI 제어 | `code/c07_pi_control.png` | 피드포워드 + P + I, 안티와인드업, 출발 kick |
| 15 | 실험 결과 | `../experiment/figures/07_series_summary.png`, `09`, `10` | 개루프는 듀티 고정 → 속도 변동, PI는 속도 고정 → 듀티 조절 |
| 16 | 한계와 개선 | 텍스트 | 1회 측정, 바퀴 띄움, 악셀/브레이크 ID 순서, 오버슈트 |

## 알아 둘 점

- CAN ID는 "상태 > 멈춤 > 방향 > 가속 > 모니터링" 순서입니다(0x050 상태, 0x101 브레이크, 0x102 조향, 0x103 악셀, 0x200 피드백). 처음에는 입력 순서(조향, 악셀, 브레이크)로 붙였다가 우선순위 원칙에 맞게 재배치했습니다.
- 버스 부하는 코드에 정해진 주기로 계산한 값입니다. 실측하려면 Jetson의 `can0`에 트랜시버를 추가로 연결해야 합니다.
