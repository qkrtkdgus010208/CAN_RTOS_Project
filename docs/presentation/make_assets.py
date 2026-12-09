#!/usr/bin/env python3
"""Render the presentation tables, code snippets and FSM diagram as PNG.

  python3 docs/presentation/make_assets.py      # -> docs/presentation/{tables,code,diagrams}/*.png

Code snippets are excerpts of the real sources (trimmed parts are marked with "...");
re-run after changing the firmware so the slides stay in sync. Needs matplotlib.
"""
import os
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

OUT = os.path.dirname(os.path.abspath(__file__))
SANS = None
for f in font_manager.fontManager.ttflist:
    if "NotoSansCJK-Regular" in f.fname:
        SANS = f.name
        break
if SANS:
    plt.rcParams["font.family"] = SANS
MONO = "DejaVu Sans Mono"

HEAD_BG = "#2b3a4a"
ZEBRA = "#f6f7f9"
HL = "#fff1e8"
TEXT = "#222222"
MUTED = "#555555"


def save(fig, sub, name):
    d = os.path.join(OUT, sub)
    os.makedirs(d, exist_ok=True)
    p = os.path.join(d, name)
    fig.savefig(p, dpi=170, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    print("  ", os.path.relpath(p, OUT))


# ----------------------------------------------------------------------------- tables
def table(name, title, note, header, rows, widths, hl_cols=(), hl_rows=(), fs=12, row_h=0.42, w=12):
    fig, ax = plt.subplots(figsize=(w, 0.9 + row_h * (len(rows) + 1)))
    ax.axis("off")
    t = ax.table(cellText=rows, colLabels=header, loc="upper center", cellLoc="center", colWidths=widths)
    t.auto_set_font_size(False)
    t.set_fontsize(fs)
    t.scale(1, 2.0)
    tall = {r + 1 for r, row in enumerate(rows) if any("\n" in str(v) for v in row)}
    for (r, c), cell in t.get_celld().items():
        cell.set_edgecolor("#d0d0d0")
        txt = cell.get_text()
        if r in tall:
            cell.set_height(cell.get_height() * 1.6)
        if r == 0:
            cell.set_facecolor(HEAD_BG)
            txt.set_color("white")
            txt.set_fontweight("bold")
        elif c in hl_cols or (r - 1) in hl_rows:
            cell.set_facecolor(HL)
        elif r % 2 == 0:
            cell.set_facecolor(ZEBRA)
    ax.set_title(title, fontsize=15, fontweight="bold", pad=26 if note else 10)
    if note:
        ax.text(0.5, 1.0, note, transform=ax.transAxes, ha="center", va="bottom", fontsize=10.5, color=MUTED)
    fig.tight_layout()
    save(fig, "tables", name)


def make_tables():
    table("t01_rtos_tasks.png", "FreeRTOS Task 구성 (두 ECU)",
          "우선순위 숫자가 클수록 높음 · 선점형 스케줄러 · 같은 우선순위는 1 ms 틱마다 번갈아 실행",
          ["ECU", "Task", "우선순위", "실행 방식", "하는 일"],
          [["Input", "SafetyIn", "3", "10 ms 주기", "비상정지·시동·재시작 버튼 읽기 → ECU 상태(FSM) 결정"],
           ["Input", "CanTx", "3", "큐 대기 + 50 ms", "CAN 송신 큐 처리, 0x050 하트비트, Jetson 링크 감시"],
           ["Input", "UsbSplit", "2", "큐 대기", "Jetson USB 패킷 해석 → 0x101~0x103 생성"],
           ["Input", "Telemetry", "1", "50 ms 주기", "Jetson으로 상태 보고 ('T' 바이너리 20 Hz)"],
           ["Motor", "CanRx", "3", "큐 대기", "CAN 수신 메시지 해석 → 명령 값 갱신"],
           ["Motor", "DriveCtl", "3", "20 ms 주기 (50 Hz)", "엔코더 샘플 · 안전 인터록 · 가감속/PI · 서보"],
           ["Motor", "EncDiag", "2", "100 ms 주기", "0x200 피드백 송신, 진단 로그"]],
          [0.08, 0.12, 0.09, 0.17, 0.54], hl_cols=(2,))

    table("t02_rtos_config.png", "FreeRTOS 설정과 그 이유", None,
          ["항목", "설정", "이유"],
          [["스케줄러", "선점형 (configUSE_PREEMPTION=1)", "비상정지·제어 Task가 낮은 Task를 즉시 끊고 실행"],
           ["틱", "1 kHz (1 ms)", "10 / 20 / 50 / 100 ms 주기를 정확히 표현"],
           ["우선순위 수", "5 (사용 1~3)", "안전·제어 3 > 통신 2 > 보고 1"],
           ["주기 실행", "vTaskDelayUntil", "실행 시간과 관계없이 주기 고정 (지터 누적 없음)"],
           ["ISR → Task", "xQueueSendFromISR", "인터럽트는 큐에 넣기만, 처리는 Task에서 (ISR 짧게)"],
           ["힙", "9 KB, heap_4", "Task·큐 생성은 시작할 때 한 번만"],
           ["스택 검사", "configCHECK_FOR_STACK_OVERFLOW=2", "넘치면 훅에서 모터 차단 후 정지"],
           ["Task 스택", "각 256 word (1 KB)", "모든 Task 동일, 검사로 여유 확인"]],
          [0.15, 0.33, 0.52])

    table("t03_can_messages.png", "CAN 메시지 (500 kbps, 11-bit 표준 ID)",
          "ID가 작을수록 중재에서 이김 = 우선순위 높음 (상태 > 멈춤 > 방향 > 가속 > 모니터링) · 정의: can_proto.h · can/can_rtos.dbc",
          ["ID", "이름", "송신 → 수신", "DLC", "송신 방식", "주기", "수신 타임아웃", "내용"],
          [["0x050", "ECU_STATUS", "Input → Motor", "4", "주기 + 이벤트", "50 ms\n+ 상태 변화 즉시", "300 ms", "ECU 상태, 모터 허가,\n비상정지·모드, 하트비트"],
           ["0x101", "PEDAL_BRAKE", "Input → Motor", "4", "주기 + 이벤트", "40 ms\n+ 변화 시 (≥10 ms)", "300 ms", "브레이크 0~1000 ‰,\n긴급 플래그"],
           ["0x102", "WHEEL_STEER", "Input → Motor", "4", "주기 + 이벤트", "40 ms\n+ 변화 시 (≥10 ms)", "300 ms", "조향 −1000~+1000 ‰"],
           ["0x103", "PEDAL_ACCEL", "Input → Motor", "4", "주기 + 이벤트", "40 ms\n+ 변화 시 (≥10 ms)", "300 ms", "악셀 0~1000 ‰, 모터 허가"],
           ["0x200", "MOTOR_FEEDBACK", "Motor → Input", "8", "주기", "100 ms", "300 ms", "RPM, PWM, 조향, 서보,\n모드·고장, 목표 RPM"]],
          [0.07, 0.13, 0.12, 0.05, 0.11, 0.15, 0.1, 0.27], hl_cols=(4, 5, 6), fs=11.5, row_h=0.6, w=14)

    table("t08_can_signals.png", "CAN 신호 정의 (DBC, Intel 바이트 순서)",
          "물리값 = 원시값 × Factor + Offset · 비트 위치는 리틀 엔디언(Intel) 기준 · can/can_rtos.dbc",
          ["ID", "신호", "시작 비트", "길이", "부호", "Factor", "범위", "단위"],
          [["0x050", "EcuState", "0", "8", "unsigned", "1", "0~4 (OFF…FAULT)", "-"],
           ["0x050", "MotorEnable", "8", "8", "unsigned", "1", "0~1", "-"],
           ["0x050", "JetsonLinkOk / HwEstop / JetsonEstop / SpeedMode", "16~19", "1 each", "unsigned", "1", "0~1", "-"],
           ["0x050", "AliveCnt", "24", "8", "unsigned", "1", "0~255", "-"],
           ["0x101", "BrakePct / Emergency / Seq", "0 / 16 / 24", "16 / 1 / 8", "unsigned", "0.1 / 1 / 1", "0~100 / 0~1 / 0~255", "%"],
           ["0x102", "SteerPct / MotorEnable / Seq", "0 / 16 / 24", "16 / 1 / 8", "signed", "0.1 / 1 / 1", "−100~100 / 0~1 / 0~255", "%"],
           ["0x103", "AccelPct / MotorEnable / Seq", "0 / 16 / 24", "16 / 1 / 8", "unsigned", "0.1 / 1 / 1", "0~100 / 0~1 / 0~255", "%"],
           ["0x200", "Rpm", "0", "16", "signed", "0.1", "−3276.8~3276.7", "rpm"],
           ["0x200", "PwmPct / SteerPct", "16 / 24", "8 / 8", "signed", "1", "−100~100", "%"],
           ["0x200", "ServoUs", "32", "16", "unsigned", "1", "0~65535", "µs"],
           ["0x200", "SpeedModeActive / StallFault", "48 / 49", "1 / 1", "unsigned", "1", "0~1", "-"],
           ["0x200", "TargetRpm", "56", "8", "unsigned", "2", "0~510", "rpm"]],
          [0.07, 0.3, 0.1, 0.09, 0.09, 0.09, 0.17, 0.06], fs=10.5, w=15)

    byte_layout()

    table("t05_fsm_states.png", "ECU 상태 (Input_Controller가 결정, 0x050으로 Motor에 전달)",
          "판정 순서: OFF → FAULT → ESTOP → WAIT_RESTART → RUN (위가 우선) · decide_state()",
          ["상태", "들어가는 조건", "모터", "조향", "CAN", "LED / 나가는 방법"],
          [["OFF", "시동 꺼짐", "잠금", "잠금", "완전 침묵", "빨간 버튼(BTN0) 또는 p"],
           ["FAULT", "비상정지 NC/NO 접점 불일치 (배선 고장)", "정지", "동작", "송신", "배선 복구"],
           ["ESTOP", "비상정지 눌림 (HW) 또는 Jetson E-Stop", "정지", "동작", "송신", "비상정지 해제"],
           ["WAIT_RESTART", "비상정지 해제됨, 래치 유지", "정지", "동작", "송신", "초록 버튼(BTN1) 또는 r"],
           ["RUN", "정상", "동작", "동작", "송신", "-"]],
          [0.14, 0.33, 0.08, 0.08, 0.11, 0.26], hl_rows=(3,))

    table("t06_safety_layers.png", "계층별 독립 안전 기능 (한 계층이 고장 나도 다른 계층이 멈춘다)", None,
          ["계층", "보호 기능", "감지 → 동작"],
          [["Jetson", "브레이크 오버라이드", "브레이크 밟음 → 악셀 0으로 송신"],
           ["Jetson", "핸들 연결 감시", "핸들 USB 끊김 → Jetson E-Stop"],
           ["Input ECU", "비상정지 이중 접점 (NC+NO)", "눌림 → ESTOP, 불일치 → FAULT"],
           ["Input ECU", "재시작 래치", "해제돼도 재시작 버튼 전까지 정지 (WAIT_RESTART)"],
           ["Input ECU", "Jetson 링크 감시", "USB 500 ms 무응답 → 주행 명령 차단"],
           ["Input ECU", "시동 OFF 처리", "긴급 브레이크·악셀 0·OFF 송신 후 CAN 침묵"],
           ["Motor ECU", "CAN 워치독", "300 ms 수신 없음 → 모터 정지·서보 고정"],
           ["Motor ECU", "로컬 비상정지", "보드 B1 버튼 → 모터 차단"],
           ["Motor ECU", "걸림 / 엔코더 고장", "듀티 ≥ 60 %인데 2 s 회전 없음 → 차단"],
           ["Motor ECU", "Fault 핸들러", "HardFault·스택 오버플로 → 모터 차단 후 정지"]],
          [0.14, 0.32, 0.54])

    table("t07_bus_load.png", "CAN 버스 부하 계산 (500 kbps)",
          "프레임 길이 = 47 + 8×DLC 비트 + 최악 비트 스터핑 → 4 B ≈ 95 bit, 8 B ≈ 135 bit · 일반 설계 목표 30~40 % 이하",
          ["상황", "프레임/초", "비트/초", "버스 부하"],
          [["정지 (유지 신호 25 Hz × 3 + 0x050 20 Hz + 0x200 10 Hz)", "105", "≈ 10,400", "≈ 2 %"],
           ["최악 (입력 3개 모두 100 Hz + 0x050 + 0x200)", "330", "≈ 31,800", "≈ 6.4 %"]],
          [0.52, 0.14, 0.17, 0.17], hl_cols=(3,))


def byte_layout():
    msgs = [("0x050 ECU_STATUS", [("ecu_state", 1, "v"), ("motor_enable", 1, "v"), ("flags", 1, "f"), ("alive_cnt", 1, "c")]),
            ("0x101 PEDAL_BRAKE", [("brake_permille  uint16", 2, "v"), ("flags", 1, "f"), ("seq", 1, "c")]),
            ("0x102 WHEEL_STEER", [("steer_permille  int16", 2, "v"), ("flags", 1, "f"), ("seq", 1, "c")]),
            ("0x103 PEDAL_ACCEL", [("accel_permille  uint16", 2, "v"), ("flags", 1, "f"), ("seq", 1, "c")]),
            ("0x200 MOTOR_FEEDBACK", [("rpm_x10  int16", 2, "v"), ("pwm_pct", 1, "v"), ("steer_pct", 1, "v"),
                                      ("servo_us  uint16", 2, "v"), ("flags", 1, "f"), ("target_rpm / 2", 1, "v")])]
    colors = {"v": "#dbe9fb", "f": "#fde3d3", "c": "#e6e6e6"}
    cw, rh, x0 = 1.5, 0.75, 2.6
    fig, ax = plt.subplots(figsize=(14.5, 6.2))
    ax.set_xlim(0, x0 + 8 * cw + 0.2)
    ax.set_ylim(len(msgs) * rh + 1.9, -0.2)
    ax.axis("off")
    ax.text((x0 + 8 * cw) / 2 + 0.6, 0.15, "CAN 페이로드 바이트 배치 (packed 구조체, 리틀 엔디언)", ha="center",
            va="center", fontsize=15, fontweight="bold")
    ax.text((x0 + 8 * cw) / 2 + 0.6, 0.62, "구조체를 그대로 memcpy해서 송신 · 수신 측도 같은 구조체로 해석 · "
            "can/test_dbc.py가 DBC와 일치 검증", ha="center", va="center", fontsize=10.5, color=MUTED)
    for b in range(8):
        ax.text(x0 + b * cw + cw / 2, 1.1, f"Byte {b}", ha="center", va="center", fontsize=11,
                fontweight="bold", color=TEXT)
    for r, (name, fields) in enumerate(msgs):
        y = 1.4 + r * rh
        ax.text(x0 - 0.15, y + rh / 2, name, ha="right", va="center", fontsize=11, fontweight="bold")
        b = 0
        for label, span, kind in fields:
            ax.add_patch(plt.Rectangle((x0 + b * cw + 0.03, y + 0.05), span * cw - 0.06, rh - 0.1,
                                       fc=colors[kind], ec="white", lw=2))
            ax.text(x0 + (b + span / 2) * cw, y + rh / 2, label, ha="center", va="center", fontsize=10.5)
            b += span
        for k in range(b, 8):
            ax.add_patch(plt.Rectangle((x0 + k * cw + 0.03, y + 0.05), cw - 0.06, rh - 0.1, fc="none",
                                       ec="#dddddd", lw=1, ls=":"))
    ly = 1.4 + len(msgs) * rh + 0.3
    for k, (kind, lab) in enumerate((("v", "값"), ("f", "플래그 비트 (모터 허가, 긴급, 모드, 고장 …)"),
                                     ("c", "순번 / 하트비트 카운터 (누락·멈춤 감지)"))):
        xx = x0 + (0.0, 1.4, 6.9)[k]
        ax.add_patch(plt.Rectangle((xx, ly - 0.15), 0.35, 0.3, fc=colors[kind], ec="none"))
        ax.text(xx + 0.5, ly, lab, va="center", fontsize=10.5)
    save(fig, "tables", "t04_can_layout.png")


# ----------------------------------------------------------------------------- code
KW = {"static", "void", "for", "if", "else", "return", "while", "switch", "case", "break", "continue",
      "typedef", "struct", "const", "volatile", "sizeof"}
TYPES = {"bool", "int", "uint8_t", "uint16_t", "int16_t", "int8_t", "int32_t", "uint32_t", "TickType_t",
         "BaseType_t", "CanMsg_t", "EcuState_t", "CAN_RxHeaderTypeDef", "CAN_HandleTypeDef",
         "CAN_FilterTypeDef", "CanAccelPayload_t", "CanMotorFeedbackPayload_t"}
TOKEN = re.compile(r"(/\*.*?\*/|//.*$)|(\"[^\"]*\")|(\b0x[0-9A-Fa-f]+U?\b|\b\d+U?\b)|([A-Za-z_]\w*)(?=\s*\()|([A-Za-z_]\w*)|(.)")
C_COMMENT, C_KW, C_TYPE, C_NUM, C_FN, C_TXT = "#6a8759", "#0b4fa8", "#2f7d8c", "#b35c00", "#7a3e9d", "#222222"


def code(name, title, caption, src, hl=()):
    lines = src.strip("\n").split("\n")
    fs = 11.5
    cw = 0.602 * fs / 72           # inch per char
    lh = 1.45 * fs / 72            # inch per line
    width_ch = max(len(l) for l in lines) + 6
    W = max(width_ch * cw, 7.5)
    H = len(lines) * lh + 1.35
    fig = plt.figure(figsize=(W, H))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, W / cw)
    ax.set_ylim(H / lh, 0)
    ax.axis("off")
    top = 1.05 / lh
    ax.add_patch(plt.Rectangle((0.6, top - 0.5), W / cw - 1.2, len(lines) + 0.4, color="#fafafa",
                               ec="#dddddd", lw=1))
    ax.text(1.0, 0.25, title, fontsize=14, fontweight="bold", va="top", family=SANS, color=TEXT)
    ax.text(1.0, 1.45, caption, fontsize=10, va="top", family=SANS, color=MUTED)
    for i, line in enumerate(lines):
        y = top + i + 0.1
        if i + 1 in hl:
            ax.add_patch(plt.Rectangle((0.8, y - 0.5), W / cw - 1.6, 1.0, color=HL, lw=0))
        ax.text(1.2, y, f"{i + 1:>2}", fontsize=fs - 2, family=MONO, color="#aaaaaa", va="center")
        x = 4.5
        for m in TOKEN.finditer(line):
            tok = m.group(0)
            if m.group(1):
                col = C_COMMENT
            elif m.group(2) or m.group(3):
                col = C_NUM
            elif m.group(4):
                col = C_KW if tok in KW else C_FN
            elif m.group(5):
                col = C_KW if tok in KW else C_TYPE if tok in TYPES else C_TXT
            else:
                col = C_TXT
            if tok.strip():
                ax.text(x, y, tok, fontsize=fs, family=MONO, color=col, va="center",
                        fontweight="bold" if col == C_KW else "normal")
            x += len(tok)
    save(fig, "code", name)


def make_code():
    code("c01_rtos_startup.png", "① 부팅: main → 하드웨어 초기화 → Task 생성 → 스케줄러 시작",
         "Motor_Controller/Core/Src/main.c, Input_Controller/Core/Src/input_controller.c (Input 쪽 발췌)", r'''
int main(void)                               /* main.c */
{
  HAL_Init();
  SystemClock_Config();                      /* 64 MHz, PCLK1 32 MHz (CAN) */
  MX_GPIO_Init();  MX_TIM2_Init();  ...  MX_USART2_UART_Init();
  InputController_RTOS_InitAndStart();       /* never returns */
}

void InputController_RTOS_InitAndStart(void)
{
  ...
  s_uartRxQueue = xQueueCreate(UART_RX_QUEUE_LEN, sizeof(uint8_t));
  CanBus_Init();                             /* 500 kbps, filter, TX queue */
  __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);

  (void)xTaskCreate(SafetyInputTask,  "SafetyIn",  256U, NULL, 3U, NULL);
  (void)xTaskCreate(CanTxTask,        "CanTx",     256U, NULL, 3U, NULL);
  (void)xTaskCreate(SerialBridgeTask, "UsbSplit",  256U, NULL, 2U, NULL);
  (void)xTaskCreate(TelemetryTask,    "Telemetry", 256U, NULL, 1U, NULL);

  vTaskStartScheduler();
}''', hl=(16, 17, 18, 19, 21))

    code("c02_isr_to_queue.png", "② ISR은 큐에 넣기만, 처리는 Task에서",
         "Motor_Controller/Core/Src/motor_can.c, motor_controller.c (발췌)", r'''
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)   /* ISR */
{
  ...
  if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_hdr, rx_data) == HAL_OK)
  {
    CanMsg_t m = {0};
    m.std_id = (uint16_t)rx_hdr.StdId;
    memcpy(m.data, rx_data, m.dlc);
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    (void)xQueueSendFromISR(s_canRxQueue, &m, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
  }
}

static void CanRxDispatchTask(void *argument)                     /* Task, prio 3 */
{
  for (;;)
  {
    if (!MotorCan_Receive(&msg, portMAX_DELAY)) continue;          /* sleeps until a frame */
    switch (msg.std_id)
    {
      case CAN_ID_ECU_STATUS:  ...  break;
      case CAN_ID_WHEEL_STEER: ...  break;
      case CAN_ID_PEDAL_ACCEL: ...  break;
''', hl=(10, 11, 19))

    code("c03_periodic_task.png", "③ 50 Hz 제어 Task: 매 주기 안전 판단이 먼저, 그다음 구동",
         "Motor_Controller/Core/Src/motor_controller.c — DriveControlTask (발췌)", r'''
static void DriveControlTask(void *argument)
{
  TickType_t last_wake = xTaskGetTickCount();
  for (;;)
  {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));  /* 20 ms */

    MotorActuators_SampleEncoder(now_ms - last_enc_ms);   /* 0) encoder RPM */
    if (btn == 0U && btn_prev == 1U) { s_local_estop = true; ... }  /* 1) B1 */

    /* 4) Safety interlock: CAN watchdog + Input ECU RUN enable */
    if (!is_can_link_alive(now_tick))                     /* > 300 ms silent */
    {
      enter_ignition_off_state();
    }
    else if (!s_ecu_motor_enable || s_local_estop)
    {
      stop_drive_and_clear_accel();
    }
    else
    {
      MotorActuators_StepDrive(s_accel_permille, s_brake_permille);
    }
    MotorActuators_StepServo();                           /* 5) servo slew */
  }
}''', hl=(6, 12, 13, 14, 15, 16, 17, 18))

    code("c04_can_init.png", "④ CAN 초기화: 비트 타이밍과 수신 필터",
         "Input_Controller/Core/Src/can_bus.c — 32 MHz / (4 × 16 TQ) = 500 kbps, 샘플 포인트 (1+12)/16 = 81.25 %", r'''
hcan1.Instance                  = CAN1;
hcan1.Init.Prescaler            = 4;     /* 32 MHz PCLK1 / (4 * 16 TQ) = 500 kbps */
hcan1.Init.Mode                 = CAN_MODE_NORMAL;
hcan1.Init.SyncJumpWidth        = CAN_SJW_1TQ;
hcan1.Init.TimeSeg1             = CAN_BS1_12TQ;   /* sample point (1+12)/16 = 81.25 % */
hcan1.Init.TimeSeg2             = CAN_BS2_3TQ;
hcan1.Init.AutoBusOff           = ENABLE;   /* recover from bus-off by itself */
hcan1.Init.AutoRetransmission   = ENABLE;   /* resend if no ACK / lost arbitration */
hcan1.Init.TransmitFifoPriority = ENABLE;   /* send in request order */
HAL_CAN_Init(&hcan1);

CAN_FilterTypeDef filter = {0};             /* mask 0 = accept all std IDs */
filter.FilterMode           = CAN_FILTERMODE_IDMASK;
filter.FilterScale          = CAN_FILTERSCALE_32BIT;
filter.FilterFIFOAssignment = CAN_RX_FIFO0;
filter.FilterActivation     = ENABLE;
HAL_CAN_ConfigFilter(&hcan1, &filter);

HAL_CAN_Start(&hcan1);
HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_TX_MAILBOX_EMPTY);
''', hl=(2, 5, 6))

    code("c05_can_message.png", "⑤ CAN 메시지 정의와 송신: 구조체 하나를 두 보드가 공유",
         "can_proto.h (두 보드 바이트 단위 동일) · Input_Controller/Core/Src/can_bus.c", r'''
#define CAN_ID_PEDAL_ACCEL  0x103U          /* can_proto.h */

typedef struct __attribute__((packed))
{
  uint16_t accel_permille;  /* 0 .. 1000 */
  uint8_t  flags;           /* bit0: CAN_CTRL_FLAG_MOTOR_ENABLE */
  uint8_t  seq;             /* Rolling sequence 0..255 */
} CanAccelPayload_t;        /* 4 bytes */

void CanBus_SendAccel(uint16_t accel_permille, bool motor_enable, uint8_t seq, bool urgent)
{
  CanMsg_t m = {0};
  CanAccelPayload_t p = {
    .accel_permille = accel_permille,
    .flags          = motor_enable ? CAN_CTRL_FLAG_MOTOR_ENABLE : 0U,
    .seq            = seq,
  };
  m.std_id = CAN_ID_PEDAL_ACCEL;
  m.dlc    = sizeof(p);
  memcpy(m.data, &p, sizeof(p));
  enqueue_msg(&m, urgent);                  /* CanTx Task sends it */
}''', hl=(3, 19, 20))

    code("c06_fsm.png", "⑥ ECU 상태 머신: 우선순위 판정 + 재시작 래치",
         "Input_Controller/Core/Src/input_controller.c (발췌)", r'''
static EcuState_t decide_state(void)
{
  if (!s_powered)                  return ECU_OFF;
  if (SafetyIO_IsSwitchFault())    return ECU_FAULT;
  if (SafetyIO_IsEstopActive())    return ECU_ESTOP;
  if (s_latched)                   return ECU_WAIT_RESTART;
  return ECU_RUN;
}

/* SafetyInputTask, every 10 ms */
if (s_powered && SafetyIO_IsEstopActive())
{
  s_latched = true;                              /* remember the E-Stop */
}

/* restart button (BTN1 or Jetson 'r') */
if (((scmd & SERIAL_SYS_CMD_RESTART) != 0U) && s_powered && s_latched)
{
  if (!SafetyIO_IsEstopActive() && SafetyIO_IsEstopRawNormal())
  {
    s_latched = false;                           /* only when the switch is really back */
  }
}''', hl=(3, 4, 5, 6, 7, 13, 21))

    code("c07_pi_control.png", "⑦ 폐루프 PI: 피드포워드 + P + I, 안티와인드업",
         "Motor_Controller/Core/Src/motor_actuators.c — speed_pi_step (핵심 발췌, 단위: milli-%)", r'''
int32_t err = target_rpm_x10 - meas;                       /* error */

if (s_was_stalled && !stalled) s_pi_i_mpct = 0;            /* break-away: drop stuck I */

int32_t ff_mpct = PI_FF_BIAS_PCT * 1000 + (PI_FF_MPCT_PER_RPM * target_rpm_x10) / 10;
int32_t p_mpct  = (PI_KP_X1000 * err) / 10;
int32_t i_next  = s_pi_i_mpct + (PI_KI_X1000 * err * 20) / 10000;   /* dt = 20 ms */
/* clamp i_next to +-PI_I_LIMIT_PCT */

int32_t u_mpct  = ff_mpct + p_mpct + i_next;

/* Conditional integration: freeze I while it would push further into saturation */
bool sat_hi = (u_mpct > max_mpct) && (err > 0);
bool sat_lo = (u_mpct < 0) && (err < 0);
if (!sat_hi && !sat_lo) s_pi_i_mpct = i_next;

int u = clampi((u_mpct + 500) / 1000, 0, MOTOR_PWM_MAX_PERCENT);
if (stalled && s_kick_ticks < KICK_MAX_TICKS)                     /* 80 % kick */
  return (u > KICK_PCT) ? u : KICK_PCT;
''', hl=(5, 6, 7, 10, 15))

    code("c08_safety_stop.png", "⑧ 모든 안전 경로는 한 함수로 모인다",
         "Motor_Controller/Core/Src/motor_actuators.c · 워치독, ECU OFF, B1, 걸림 보호가 모두 호출", r'''
void MotorActuators_ImmediateStop(void)
{
  s_speed_x10 = 0;          /* virtual speed */
  s_out_pct   = 0;          /* PWM duty */
  pi_reset();               /* integrator, kick, target */
  motor_hw_write(0);        /* L298N off now, not after a ramp */
}

/* Stall / encoder-fault guard (both modes) */
if (s_out_pct >= STALL_FAULT_PCT && no_motion)        /* >= 60 % but no counts */
{
  if (++s_fault_ticks >= STALL_FAULT_TICKS)           /* 2 s */
  {
    s_stall_fault = true;                             /* latched until accel released */
    MotorActuators_ImmediateStop();
    return;
  }
}''', hl=(2, 16))


# ----------------------------------------------------------------------------- FSM diagram
def make_fsm():
    fig, ax = plt.subplots(figsize=(12, 6.4))
    ax.set_xlim(0, 12)
    ax.set_ylim(0, 6.4)
    ax.axis("off")
    S = {"OFF": (1.4, 3.6), "RUN": (5.0, 3.6), "ESTOP": (9.2, 3.6),
         "WAIT_RESTART": (7.1, 0.9), "FAULT": (9.2, 5.7)}
    col = {"OFF": "#9e9e9e", "RUN": "#2e7d32", "ESTOP": "#c62828", "WAIT_RESTART": "#ef6c00", "FAULT": "#6a1b9a"}
    desc = {"OFF": "CAN 침묵 · 구동 잠금", "RUN": "주행 가능", "ESTOP": "모터 정지 · 조향 가능",
            "WAIT_RESTART": "모터 정지 · 래치", "FAULT": "배선 고장 · 모터 정지"}
    for k, (x, y) in S.items():
        ax.add_patch(FancyBboxPatch((x - 1.05, y - 0.45), 2.1, 0.9, boxstyle="round,pad=0.05,rounding_size=0.2",
                                    fc=col[k], ec="none"))
        ax.text(x, y + 0.1, k, ha="center", va="center", color="white", fontsize=13, fontweight="bold")
        ax.text(x, y - 0.22, desc[k], ha="center", va="center", color="white", fontsize=9)

    def arrow(a, b, label, rad=0.0, lx=0, ly=0, color="#333333"):
        (x1, y1), (x2, y2) = a, b
        ax.add_patch(FancyArrowPatch((x1, y1), (x2, y2), arrowstyle="-|>", mutation_scale=18,
                                     connectionstyle=f"arc3,rad={rad}", color=color, lw=1.8,
                                     shrinkA=4, shrinkB=4))
        ax.text((x1 + x2) / 2 + lx, (y1 + y2) / 2 + ly, label, ha="center", va="center", fontsize=10,
                color=TEXT, bbox=dict(fc="white", ec="none", pad=1.5))

    arrow((2.45, 3.75), (3.95, 3.75), "시동 ON\n(빨간 버튼 / p)", rad=0, ly=0.45)
    arrow((3.95, 3.45), (2.45, 3.45), "시동 OFF", rad=0, ly=-0.3)
    arrow((6.05, 3.6), (8.15, 3.6), "비상정지 눌림\n(HW 버튼 / Jetson E-Stop)", ly=0.45)
    arrow((9.2, 3.15), (8.0, 1.35), "비상정지 해제", rad=-0.2, lx=0.75, ly=0.1)
    arrow((6.2, 1.35), (5.0, 3.15), "재시작\n(초록 버튼 / r)", rad=-0.2, lx=-0.85, ly=-0.1)
    arrow((7.1, 1.35), (8.6, 3.15), "다시 눌림", rad=-0.25, lx=-0.35, ly=0.35, color="#888888")
    arrow((6.0, 4.05), (8.15, 5.6), "NC/NO 불일치", rad=-0.15, lx=-0.4, ly=0.25, color="#6a1b9a")
    ax.text(1.4, 5.75, "모든 상태 → OFF : 시동 OFF\n판정 우선순위\nOFF > FAULT > ESTOP > WAIT_RESTART > RUN",
            ha="center", va="center", fontsize=10, color=MUTED,
            bbox=dict(fc="#f6f7f9", ec="#dddddd", boxstyle="round,pad=0.5"))
    ax.text(6.0, 6.25, "Input_Controller ECU 상태 머신", ha="center", fontsize=15, fontweight="bold")
    save(fig, "diagrams", "d01_fsm.png")


def make_architecture():
    fig, ax = plt.subplots(figsize=(16, 9.6))
    ax.set_xlim(0, 16.4)
    ax.set_ylim(0, 10)
    ax.axis("off")
    C = {"pc": ("#e3eefc", "#257de0"), "ecu": ("#e6f4ea", "#2e7d32"), "io": ("#fff1e8", "#e8711c"),
         "pw": ("#fdeaea", "#c62828"), "can": ("#f1f1f1", "#616161")}

    def box(x, y, w, h, title, sub, kind, tfs=13):
        fc, ec = C[kind]
        ax.add_patch(FancyBboxPatch((x - w / 2, y - h / 2), w, h, boxstyle="round,pad=0.04,rounding_size=0.15",
                                    fc=fc, ec=ec, lw=2))
        if sub:
            ax.text(x, y + h / 2 - 0.3, title, ha="center", va="center", fontsize=tfs, fontweight="bold")
            ax.text(x, y - 0.12, sub, ha="center", va="center", fontsize=10, color="#333", linespacing=1.5)
        else:
            ax.text(x, y, title, ha="center", va="center", fontsize=tfs, fontweight="bold")

    def arr(p1, p2, label="", color="#333", lx=0, ly=0, both=False, ls="-", rad=0.0, fs=10, ha="center"):
        ax.add_patch(FancyArrowPatch(p1, p2, arrowstyle="<|-|>" if both else "-|>", mutation_scale=16,
                                     color=color, lw=1.8, ls=ls, connectionstyle=f"arc3,rad={rad}",
                                     shrinkA=2, shrinkB=2))
        if label:
            ax.text((p1[0] + p2[0]) / 2 + lx, (p1[1] + p2[1]) / 2 + ly, label, ha=ha, va="center",
                    fontsize=fs, color=color if color != "#333" else TEXT,
                    bbox=dict(fc="white", ec="none", pad=1.2), linespacing=1.4)

    ax.text(8.2, 9.65, "시스템 구조: 핸들 → Jetson → Input ECU ─CAN─ Motor ECU → 모터·서보", ha="center",
            fontsize=16, fontweight="bold")
    # row 1: PC side
    box(1.7, 7.8, 2.8, 1.2, "PXN V9", "핸들 · 페달 · MODE 버튼", "io")
    box(7.0, 7.8, 6.0, 1.7, "Jetson Orin Nano  (Python)",
        "입력 읽기 · 패킷 송신 · 대시보드 · CSV 로그 · 자동 시험\n안전: 브레이크 오버라이드 · 핸들 연결 감시 · E-Stop 키", "pc")
    box(13.9, 7.8, 3.6, 1.2, "계기판", "PySide6 / QML", "pc")
    arr((3.1, 7.8), (4.0, 7.8), "USB\njoydev", ly=0.55)
    arr((10.0, 7.8), (12.1, 7.8), "UDP JSON\n20 Hz", ly=0.55)
    # row 2: ECUs + CAN
    box(2.9, 4.9, 5.2, 2.2, "Input ECU",
        "STM32F103RB + FreeRTOS (Task 4)\nECU 상태 머신 · 비상정지 NC/NO 감시\n시동(빨강) · 재시작(초록) 버튼", "ecu")
    box(13.6, 4.9, 5.2, 2.2, "Motor ECU",
        "STM32F103RB + FreeRTOS (Task 3)\n50 Hz 구동 · 개루프 / PI 속도 제어\n300 ms CAN 워치독 · B1 비상정지", "ecu")
    box(6.35, 4.9, 1.3, 0.8, "트랜시버 A", None, "can", tfs=10)
    box(10.15, 4.9, 1.3, 0.8, "트랜시버 B", None, "can", tfs=10)
    for dy in (0.09, -0.09):
        ax.plot([7.0, 9.5], [4.9 + dy, 4.9 + dy], color="#424242", lw=3)
    ax.text(8.25, 5.35, "CAN 500 kbps", ha="center", fontsize=12, fontweight="bold")
    ax.text(8.25, 4.35, "→ 0x050 상태 · 0x101~0x103 브레이크/조향/악셀\n← 0x200 RPM·PWM·모드 피드백",
            ha="center", va="top", fontsize=9.5, color="#333", linespacing=1.5)
    ax.plot([5.5, 5.7], [4.9, 4.9], color="#424242", lw=2.5)
    ax.plot([10.8, 11.0], [4.9, 4.9], color="#424242", lw=2.5)
    # Jetson <-> Input
    arr((5.2, 6.95), (3.6, 6.0), "USB CDC 115200\n↓ 'W/A/B/S' 명령 6바이트\n↑ 'T' 텔레메트리 20 Hz",
        both=True, lx=-1.7, ly=0.0, ha="center")
    # row 3: actuators and power
    box(1.7, 1.5, 2.6, 1.1, "DC 서플라이", "8 ~ 9 V", "pw")
    box(5.1, 1.5, 2.4, 1.1, "LM2596", "강압 5 V", "pw")
    box(9.0, 1.5, 2.4, 1.1, "L298N", "모터 드라이버", "io")
    box(12.4, 1.5, 2.6, 1.1, "DC 모터", "엔코더 11 PPR · 감속 9.6", "io")
    box(15.3, 1.5, 1.8, 1.1, "조향 서보", "", "io")
    arr((12.2, 3.8), (9.4, 2.05), "TIM4 PWM 2 kHz", lx=0.3, ly=0.2)
    arr((10.2, 1.5), (11.1, 1.5))
    arr((12.9, 2.05), (13.2, 3.8), "엔코더 A/B\n(TIM2)", lx=0.45, ly=-0.1, fs=9.5)
    arr((15.0, 3.8), (15.3, 2.05), "TIM3\n50 Hz", lx=0.5, fs=9.5)
    pw = "#c62828"
    arr((3.0, 1.5), (3.9, 1.5), color=pw)
    ax.plot([1.7, 1.7, 9.0], [0.95, 0.45, 0.45], color=pw, lw=1.6)
    arr((9.0, 0.45), (9.0, 0.95), color=pw)
    ax.text(5.6, 0.25, "모터 전원 8~9 V", ha="center", fontsize=9.5, color=pw)
    ax.plot([5.1, 5.1, 15.3], [0.95, 0.7, 0.7], color=pw, lw=1.6, ls="--")
    arr((15.3, 0.7), (15.3, 0.95), color=pw)
    ax.text(13.6, 0.5, "서보 전원 5 V", ha="center", fontsize=9.5, color=pw)
    # legend
    for k, (kind, lab) in enumerate((("pc", "Jetson / PC"), ("ecu", "STM32 ECU"), ("can", "CAN"),
                                     ("io", "입출력 장치"), ("pw", "전원"))):
        fc, ec = C[kind]
        ax.add_patch(plt.Rectangle((0.4 + k * 2.2, 9.0), 0.3, 0.25, fc=fc, ec=ec, lw=1.5))
        ax.text(0.8 + k * 2.2, 9.12, lab, va="center", fontsize=10)
    save(fig, "diagrams", "d02_architecture.png")


if __name__ == "__main__":
    print("tables:")
    make_tables()
    print("code:")
    make_code()
    print("diagrams:")
    make_fsm()
    make_architecture()
