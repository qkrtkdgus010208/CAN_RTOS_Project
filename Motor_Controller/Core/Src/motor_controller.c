/**
  ******************************************************************************
  * @file    motor_controller.c
  * @brief   FreeRTOS CAN-Controlled Servo Steering & Rear Motor Drive (Motor_Controller)
  *
  *  [FreeRTOS Tasks]
  *   1. CanRxDispatchTask  (Prio 3, event): Reads CAN frames by ID:
  *        - 0x050 (ECU_STATUS)  -> Ignition gate, motor enable / immediate E-Stop cut
  *        - 0x101 (WHEEL_STEER) -> Updates front steering servo only when ignition ON (ECU != OFF)
  *        - 0x102 (PEDAL_ACCEL) -> Sets accel input (raises motor speed in RUN)
  *        - 0x103 (PEDAL_BRAKE) -> Sets brake input (lowers motor speed)
  *   2. DriveControlTask   (Prio 3, 20ms) : Real-car pedal physics, PWM ramp,
  *                                          Servo slew, and 300ms CAN watchdog
  *   3. EncoderFeedbackTask(Prio 2, 100ms): TIM2 RPM measurement, CAN 0x200 TX,
  *                                          LD2 status LED, UART2 telemetry
  ******************************************************************************
  */
#include "motor_controller.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>

extern CAN_HandleTypeDef  hcan1;
extern TIM_HandleTypeDef  htim2;    /* Encoder */
extern TIM_HandleTypeDef  htim3;    /* Servo 50Hz */
extern TIM_HandleTypeDef  htim4;    /* Motor PWM 2kHz */
extern UART_HandleTypeDef huart2;

#define PWM_ARR                 999
#define RAMP_STEP_PCT           6
#define CONTROL_PERIOD_MS       20U
#define ENCODER_PERIOD_MS       100U

/* ---------- Shared Control State ---------- */
static volatile uint8_t    s_ecu_state        = 0U;
static volatile bool       s_ecu_motor_enable = false;
static volatile bool       s_local_estop      = false;

static volatile int16_t    s_steer_permille   = 0;      /* -1000 .. +1000 */
static volatile int        s_trim_offset_us   = 0;
static volatile int        s_target_us        = SERVO_CENTER_US;
static volatile int        s_pulse_us         = SERVO_CENTER_US;

static volatile uint16_t   s_accel_permille   = 0U;     /* 0 .. 1000 */
static volatile uint16_t   s_brake_permille   = 0U;     /* 0 .. 1000 */
static volatile int32_t    s_speed_x10        = 0;      /* 0 .. 10000 (0..100.0%) */
static volatile int        s_out_pct          = 0;      /* Applied PWM % */

static volatile int32_t    s_rpm_x10          = 0;
static uint16_t            s_last_enc_cnt     = 0U;

static volatile TickType_t s_last_can_tick    = 0;
static volatile bool       s_can_ever_rx      = false;
static volatile bool       s_can_started      = false;

static volatile uint32_t   s_rx_stat_cnt      = 0U;
static volatile uint32_t   s_rx_wheel_cnt     = 0U;
static volatile uint32_t   s_rx_accel_cnt     = 0U;
static volatile uint32_t   s_rx_brake_cnt     = 0U;
static volatile uint32_t   s_can_tx_ack_cnt   = 0U;

/* ---------- FreeRTOS Sync / IPC Objects ---------- */
static QueueHandle_t     s_canRxQueue  = NULL;
static QueueHandle_t     s_uartRxQueue = NULL;
static SemaphoreHandle_t s_uartTxMutex = NULL;

static const char * const s_ecu_names[] = {
  "OFF", "RUN", "ESTOP", "WAIT_RST", "FAULT"
};

/* ========================================================================== */
/* Low-Level Hardware Helpers                                                 */
/* ========================================================================== */

static int clampi(int v, int lo, int hi)
{
  return (v < lo) ? lo : (v > hi) ? hi : v;
}

static int approach(int now, int target, int step)
{
  if (now < target) return (now + step > target) ? target : now + step;
  if (now > target) return (now - step < target) ? target : now - step;
  return now;
}

static void uart_write_raw(const char *buf, int len)
{
  for (int i = 0; i < len; i++)
  {
    uint32_t guard = 80000U;
    while (((USART2->SR & USART_SR_TXE) == 0U) && (--guard > 0U)) {}
    USART2->DR = (uint8_t)buf[i];
  }
}

static void uprintf(const char *fmt, ...)
{
  static char s_fmt_buf[200];

  if (s_uartTxMutex != NULL && xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
  {
    if (xSemaphoreTake(s_uartTxMutex, pdMS_TO_TICKS(40)) != pdTRUE)
    {
      return;
    }
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(s_fmt_buf, sizeof(s_fmt_buf), fmt, ap);
    va_end(ap);
    if (n > 0)
    {
      if (n >= (int)sizeof(s_fmt_buf)) n = (int)sizeof(s_fmt_buf) - 1;
      uart_write_raw(s_fmt_buf, n);
    }
    xSemaphoreGive(s_uartTxMutex);
  }
  else
  {
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(s_fmt_buf, sizeof(s_fmt_buf), fmt, ap);
    va_end(ap);
    if (n > 0)
    {
      if (n >= (int)sizeof(s_fmt_buf)) n = (int)sizeof(s_fmt_buf) - 1;
      uart_write_raw(s_fmt_buf, n);
    }
  }
}

static void servo_hw_write(int pulse_us)
{
  int clamped = clampi(pulse_us, SERVO_ABS_MIN_US, SERVO_ABS_MAX_US);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, (uint32_t)clamped);
}

static int compute_servo_us_from_permille(int steer_permille, int trim_us)
{
  int sp  = clampi(steer_permille, -1000, 1000);
  int end = (sp < 0) ? SERVO_LEFT_US : SERVO_RIGHT_US;
  int us  = SERVO_CENTER_US + ((end - SERVO_CENTER_US) * abs(sp)) / 1000 + trim_us;
  return clampi(us, SERVO_ABS_MIN_US, SERVO_ABS_MAX_US);
}

static void motor_hw_write(int pct)
{
  int clamped = clampi(pct, -100, 100);
  uint32_t ccr = (uint32_t)abs(clamped) * (PWM_ARR + 1) / 100U;
  int dir = MOTOR_DIR_INVERT ? -clamped : clamped;

  HAL_GPIO_WritePin(
      MOTOR1_IN1_GPIO_Port, MOTOR1_IN1_Pin, (dir > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(
      MOTOR1_IN2_GPIO_Port, MOTOR1_IN2_Pin, (dir < 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, ccr);
}

static void motor_immediate_stop(void)
{
  s_speed_x10      = 0;
  s_accel_permille = 0U;
  s_out_pct        = 0;
  motor_hw_write(0);
}

static int speed_permille_to_pwm_pct(int speed_permille)
{
  if (speed_permille < 15)
  {
    return 0;
  }
  int span = MOTOR_PWM_MAX_PERCENT - MOTOR_PWM_MIN_PERCENT;
  int pct  = MOTOR_PWM_MIN_PERCENT + (span * (speed_permille - 15)) / 985;
  return clampi(pct, MOTOR_PWM_MIN_PERCENT, MOTOR_PWM_MAX_PERCENT);
}

static int ramp_motor(int out, int target)
{
  if (out == target) return out;
  if (out == 0)
  {
    return (target > 0) ? MOTOR_PWM_MIN_PERCENT : -MOTOR_PWM_MIN_PERCENT;
  }

  int sign = (out > 0) ? 1 : -1;
  int mag  = abs(out);
  int goal = (target * sign > 0) ? abs(target) : 0;

  mag = approach(mag, goal, RAMP_STEP_PCT);
  if (mag < MOTOR_PWM_MIN_PERCENT) mag = 0;
  return sign * mag;
}

static void sample_encoder_speed(uint32_t dt_ms)
{
  if (dt_ms == 0U) return;
  uint16_t c = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
  int32_t  d = (int16_t)(uint16_t)(c - s_last_enc_cnt);
  s_last_enc_cnt = c;
  s_rpm_x10 = (int32_t)((int64_t)d * 6000000LL / ((int64_t)dt_ms * ENC_COUNTS_PER_REV_X10));
}

static bool is_can_link_alive(TickType_t now_tick)
{
  if (!s_can_ever_rx) return false;
  return (now_tick - s_last_can_tick) <= pdMS_TO_TICKS(CAN_WATCHDOG_TIMEOUT_MS);
}

/* ========================================================================== */
/* CAN1 Init & Feedback TX                                                    */
/* ========================================================================== */

static bool can_try_start_hw(void)
{
  if (s_can_started) return true;

  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 4;                 /* 32 MHz / (4 * 16 TQ) = 500 kbps */
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_13TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = ENABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = ENABLE;

  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    return false;
  }

  CAN_FilterTypeDef filter = {0};
  filter.FilterBank = 0;
  filter.FilterMode = CAN_FILTERMODE_IDMASK;
  filter.FilterScale = CAN_FILTERSCALE_32BIT;
  filter.FilterIdHigh = 0x0000U;
  filter.FilterIdLow = 0x0000U;
  filter.FilterMaskIdHigh = 0x0000U;
  filter.FilterMaskIdLow = 0x0000U;
  filter.FilterFIFOAssignment = CAN_RX_FIFO0;
  filter.FilterActivation = ENABLE;
  filter.SlaveStartFilterBank = 14;

  if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK)
  {
    return false;
  }

  if (HAL_CAN_Start(&hcan1) != HAL_OK)
  {
    return false;
  }

  (void)HAL_CAN_ActivateNotification(
      &hcan1,
      CAN_IT_RX_FIFO0_MSG_PENDING |
      CAN_IT_TX_MAILBOX_EMPTY);

  s_can_started = true;
  return true;
}

static void send_can_motor_feedback(void)
{
  if (!s_can_started) return;

  if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U)
  {
    (void)HAL_CAN_AbortTxRequest(
        &hcan1, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
  }

  CanMotorFeedbackPayload_t fb = {0};
  int32_t r = s_rpm_x10;
  if (r >  32767) r =  32767;
  if (r < -32768) r = -32768;
  fb.rpm_x10   = (int16_t)r;
  fb.pwm_pct   = (int8_t)s_out_pct;
  fb.steer_pct = (int8_t)(s_steer_permille / 10);
  fb.servo_us  = (uint16_t)s_pulse_us;

  CAN_TxHeaderTypeDef tx_hdr = {0};
  uint32_t mailbox = 0U;
  tx_hdr.StdId = CAN_ID_MOTOR_FEEDBACK;
  tx_hdr.ExtId = 0U;
  tx_hdr.IDE   = CAN_ID_STD;
  tx_hdr.RTR   = CAN_RTR_DATA;
  tx_hdr.DLC   = sizeof(fb);
  tx_hdr.TransmitGlobalTime = DISABLE;

  uint8_t buf[8] = {0};
  memcpy(buf, &fb, sizeof(fb));
  (void)HAL_CAN_AddTxMessage(&hcan1, &tx_hdr, buf, &mailbox);
}

/* ========================================================================== */
/* FreeRTOS Tasks                                                             */
/* ========================================================================== */

/**
  * @brief Task 1 (Priority 3): Immediate dispatch of incoming CAN frames
  */
static void CanRxDispatchTask(void *argument)
{
  (void)argument;
  CanMsg_t msg;

  for (;;)
  {
    if (xQueueReceive(s_canRxQueue, &msg, portMAX_DELAY) != pdTRUE)
    {
      continue;
    }

    switch (msg.std_id)
    {
      case CAN_ID_ECU_STATUS:
      {
        if (msg.dlc >= sizeof(CanEcuStatusPayload_t))
        {
          CanEcuStatusPayload_t p;
          memcpy(&p, msg.data, sizeof(p));
          s_ecu_state        = p.ecu_state;
          s_ecu_motor_enable = (p.motor_enable != 0U);
          s_rx_stat_cnt++;

          if (p.ecu_state == 0U)
          {
            /* ECU_OFF: ignition is OFF -> stop motor, hold servo, drop active CAN link */
            s_can_ever_rx    = false;
            s_brake_permille = 0U;
            motor_immediate_stop();
            s_target_us      = s_pulse_us;
          }
          else
          {
            s_last_can_tick = xTaskGetTickCount();
            s_can_ever_rx   = true;
            if (s_ecu_motor_enable)
            {
              s_local_estop = false;
            }
            else
            {
              motor_immediate_stop();
            }
          }
        }
        break;
      }

      case CAN_ID_WHEEL_STEER:
      {
        /* Wheel CAN frame -> Operate Steering Servo ONLY when ignition is ON (ecu_state != OFF) */
        if (msg.dlc >= sizeof(CanWheelPayload_t) && s_ecu_state != 0U)
        {
          CanWheelPayload_t p;
          memcpy(&p, msg.data, sizeof(p));
          int sp = clampi((int)p.steer_permille, -1000, 1000);
          s_last_can_tick  = xTaskGetTickCount();
          s_can_ever_rx    = true;
          s_steer_permille = (int16_t)sp;
          s_rx_wheel_cnt++;
          s_target_us = compute_servo_us_from_permille(sp, s_trim_offset_us);
        }
        break;
      }

      case CAN_ID_PEDAL_ACCEL:
      {
        /* Accel CAN frame -> Increases Motor Speed in DriveControlTask (only when ignition ON) */
        if (msg.dlc >= sizeof(CanAccelPayload_t) && s_ecu_state != 0U)
        {
          CanAccelPayload_t p;
          memcpy(&p, msg.data, sizeof(p));
          uint16_t a = (p.accel_permille > 1000U) ? 1000U : p.accel_permille;
          s_last_can_tick  = xTaskGetTickCount();
          s_can_ever_rx    = true;
          s_accel_permille = a;
          s_rx_accel_cnt++;
        }
        break;
      }

      case CAN_ID_PEDAL_BRAKE:
      {
        /* Brake CAN frame -> Decreases Motor Speed in DriveControlTask */
        if (msg.dlc >= sizeof(CanBrakePayload_t))
        {
          CanBrakePayload_t p;
          memcpy(&p, msg.data, sizeof(p));
          if ((p.flags & 0x01U) != 0U)
          {
            motor_immediate_stop();
          }
          if (s_ecu_state != 0U)
          {
            uint16_t b = (p.brake_permille > 1000U) ? 1000U : p.brake_permille;
            s_last_can_tick  = xTaskGetTickCount();
            s_can_ever_rx    = true;
            s_brake_permille = b;
            s_rx_brake_cnt++;
          }
        }
        break;
      }

      default:
        break;
    }
  }
}

/**
  * @brief Task 2 (Priority 3, 20 ms / 50 Hz): Deterministic Servo & Motor Control
  */
static void DriveControlTask(void *argument)
{
  (void)argument;
  TickType_t last_wake = xTaskGetTickCount();
  uint8_t    btn_prev  = 1U;
  uint8_t    rx_ch     = 0U;

  for (;;)
  {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
    TickType_t now_tick = xTaskGetTickCount();

    /* 1) Local Nucleo B1 blue push-button emergency stop (cuts motor only) */
    uint8_t btn = (uint8_t)HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin);
    if (btn == 0U && btn_prev == 1U)
    {
      s_local_estop = true;
      motor_immediate_stop();
      uprintf("[MOTOR_ECU] Local B1 E-STOP!\r\n");
    }
    btn_prev = btn;

    /* 2) Optional UART2 trim / stop keys (',' / '.' / 'c' / 'x') */
    while (xQueueReceive(s_uartRxQueue, &rx_ch, 0) == pdTRUE)
    {
      if (rx_ch == ',')
      {
        s_trim_offset_us = clampi(s_trim_offset_us - SERVO_FINE_US, -300, 300);
        if (s_ecu_state != 0U)
        {
          s_target_us = compute_servo_us_from_permille(s_steer_permille, s_trim_offset_us);
        }
      }
      else if (rx_ch == '.')
      {
        s_trim_offset_us = clampi(s_trim_offset_us + SERVO_FINE_US, -300, 300);
        if (s_ecu_state != 0U)
        {
          s_target_us = compute_servo_us_from_permille(s_steer_permille, s_trim_offset_us);
        }
      }
      else if (rx_ch == 'c' || rx_ch == 'C')
      {
        s_trim_offset_us = 0;
        if (s_ecu_state != 0U)
        {
          s_target_us = compute_servo_us_from_permille(s_steer_permille, 0);
        }
      }
      else if (rx_ch == ' ' || rx_ch == 'x' || rx_ch == 'X')
      {
        motor_immediate_stop();
      }
    }

    /* 3) Safety interlock: CAN watchdog + Input ECU RUN enable */
    bool can_ok = is_can_link_alive(now_tick);
    if (!can_ok)
    {
      /* CAN link silent (ignition OFF or bus loss) -> fail-safe back to ECU_OFF */
      s_ecu_state        = 0U;
      s_ecu_motor_enable = false;
      s_brake_permille   = 0U;
      s_target_us        = s_pulse_us;
      motor_immediate_stop();
    }
    else if (!s_ecu_motor_enable || s_local_estop)
    {
      motor_immediate_stop();
    }
    else
    {
      /* 4) Real-car pedal physics:
       *    - Holding Accel raises speed up toward pedal depth (0..100%)
       *    - Releasing Accel naturally slows speed down to 0 (engine brake)
       *    - Pressing Brake slows speed down much faster (Brake Override) */
      int32_t spd   = s_speed_x10;
      int32_t accel = (int32_t)s_accel_permille;
      int32_t brake = (int32_t)s_brake_permille;

      if (brake >= 20)
      {
        /* Active braking: engine brake + proportional brake force */
        int32_t dec = ENGINE_BRAKE_X10_PER_TICK + (BRAKE_DECEL_X10_PER_TICK * brake) / 1000;
        if (brake >= 850) dec += BRAKE_DECEL_X10_PER_TICK; /* Hard brake boost */
        spd = (spd > dec) ? (spd - dec) : 0;
      }
      else
      {
        int32_t target_x10 = (accel >= 20) ? (accel * 10) : 0;

        if (spd < target_x10)
        {
          /* Pressing Accel: accelerate smoothly toward pedal position */
          int32_t inc = ACCEL_BASE_X10_PER_TICK + (ACCEL_GAIN_X10_PER_TICK * accel) / 1000;
          spd += inc;
          if (spd > target_x10) spd = target_x10;
        }
        else if (spd > target_x10)
        {
          /* Released or eased Accel: natural engine-brake + drag deceleration */
          int32_t dec = ENGINE_BRAKE_X10_PER_TICK + (spd / 120);
          spd -= dec;
          if (spd < target_x10) spd = target_x10;
        }
      }

      if (spd < 0) spd = 0;
      if (spd > 10000) spd = 10000;

      s_speed_x10 = spd;
      int target_pct = speed_permille_to_pwm_pct((int)(spd / 10));
      s_out_pct = ramp_motor(s_out_pct, target_pct);
      motor_hw_write(s_out_pct);
    }

    /* 5) Slew-rate-limited Steering Servo PWM update */
    s_pulse_us = approach(s_pulse_us, s_target_us, SERVO_SLEW_US);
    servo_hw_write(s_pulse_us);
  }
}

/**
  * @brief Task 3 (Priority 2, 100 ms): Encoder RPM, CAN Feedback TX, Telemetry
  */
static void EncoderFeedbackTask(void *argument)
{
  (void)argument;
  TickType_t last_wake     = xTaskGetTickCount();
  uint32_t   last_enc_ms   = HAL_GetTick();
  uint32_t   last_led_ms   = last_enc_ms;
  uint32_t   last_retry_ms = 0U;
  uint8_t    print_div     = 0U;

  (void)can_try_start_hw();

  for (;;)
  {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(ENCODER_PERIOD_MS));
    uint32_t   now_ms   = HAL_GetTick();
    TickType_t now_tick = xTaskGetTickCount();

    if (!s_can_started && (now_ms - last_retry_ms) >= 500U)
    {
      last_retry_ms = now_ms;
      (void)can_try_start_hw();
    }

    uint32_t dt = now_ms - last_enc_ms;
    last_enc_ms = now_ms;
    sample_encoder_speed(dt);

    bool can_ok = is_can_link_alive(now_tick);
    if (can_ok && s_ecu_state != 0U)
    {
      send_can_motor_feedback();
    }

    uint32_t blink_ms = (s_out_pct != 0) ? 100U : 500U;
    if ((now_ms - last_led_ms) >= blink_ms)
    {
      last_led_ms = now_ms;
      HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    }

    if (++print_div >= 4U) /* Every 400 ms */
    {
      print_div = 0U;
      const char *st_str = (s_ecu_state < 5U) ? s_ecu_names[s_ecu_state] : "UNK";
      long rpm_abs = (long)(abs((int)s_rpm_x10) / 10);

      uprintf(
          "[MOTOR_ECU] can=%s ecu=%s en=%u | W=%+d(%4dus) | A=%u B=%u spd=%ld‰(PWM %2d%%) | rpm=%ld | rx(S=%lu W=%lu A=%lu B=%lu)\r\n",
          can_ok ? "OK" : "WAIT",
          st_str,
          s_ecu_motor_enable ? 1U : 0U,
          (int)s_steer_permille,
          s_pulse_us,
          (unsigned)s_accel_permille,
          (unsigned)s_brake_permille,
          (long)(s_speed_x10 / 10),
          s_out_pct,
          rpm_abs,
          (unsigned long)s_rx_stat_cnt,
          (unsigned long)s_rx_wheel_cnt,
          (unsigned long)s_rx_accel_cnt,
          (unsigned long)s_rx_brake_cnt);
    }
  }
}

/* ========================================================================== */
/* Interrupt Callbacks & RTOS Startup                                         */
/* ========================================================================== */

void MotorController_UartRxByteFromISR(uint8_t byte)
{
  if (s_uartRxQueue == NULL) return;
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  (void)xQueueSendFromISR(s_uartRxQueue, &byte, &xHigherPriorityTaskWoken);
  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

static void can_tx_cplt_common(void)
{
  s_can_tx_ack_cnt++;
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan)
{
  (void)hcan;
  can_tx_cplt_common();
}

void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan)
{
  (void)hcan;
  can_tx_cplt_common();
}

void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan)
{
  (void)hcan;
  can_tx_cplt_common();
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  CAN_RxHeaderTypeDef rx_hdr;
  uint8_t rx_data[8];

  if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_hdr, rx_data) == HAL_OK)
  {
    if (rx_hdr.IDE == CAN_ID_STD && s_canRxQueue != NULL)
    {
      CanMsg_t m = {0};
      m.std_id = (uint16_t)rx_hdr.StdId;
      m.dlc    = (rx_hdr.DLC > 8U) ? 8U : (uint8_t)rx_hdr.DLC;
      memcpy(m.data, rx_data, m.dlc);

      BaseType_t xHigherPriorityTaskWoken = pdFALSE;
      (void)xQueueSendFromISR(s_canRxQueue, &m, &xHigherPriorityTaskWoken);
      portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
  }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  (void)pcTaskName;
  taskDISABLE_INTERRUPTS();
  HAL_GPIO_WritePin(GPIOC, MOTOR1_IN1_Pin | MOTOR1_IN2_Pin, GPIO_PIN_RESET);
  TIM4->CCR1 = 0U;
  for (;;) {}
}

void vApplicationMallocFailedHook(void)
{
  taskDISABLE_INTERRUPTS();
  HAL_GPIO_WritePin(GPIOC, MOTOR1_IN1_Pin | MOTOR1_IN2_Pin, GPIO_PIN_RESET);
  TIM4->CCR1 = 0U;
  for (;;) {}
}

void MotorController_RTOS_InitAndStart(void)
{
  motor_immediate_stop();
  s_pulse_us  = SERVO_CENTER_US;
  s_target_us = SERVO_CENTER_US;
  servo_hw_write(SERVO_CENTER_US);

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  s_last_enc_cnt = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);

  s_canRxQueue  = xQueueCreate(24U, sizeof(CanMsg_t));
  s_uartRxQueue = xQueueCreate(32U, sizeof(uint8_t));
  s_uartTxMutex = xSemaphoreCreateMutex();

  __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);

  uprintf("\r\n=== FreeRTOS Motor/Servo Control ECU (CAN PA11/PA12 @ 500kbps) ===\r\n");
  uprintf("CAN IDs: 0x050=Status, 0x101=Wheel->Servo, 0x102=Accel->SpeedUp, 0x103=Brake->SpeedDown\r\n");

  (void)xTaskCreate(CanRxDispatchTask,   "CanRx",    256U, NULL, 3U, NULL);
  (void)xTaskCreate(DriveControlTask,    "DriveCtl", 256U, NULL, 3U, NULL);
  (void)xTaskCreate(EncoderFeedbackTask, "EncDiag",  256U, NULL, 2U, NULL);

  vTaskStartScheduler();
}
