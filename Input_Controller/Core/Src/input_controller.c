/**
  ******************************************************************************
  * @file    input_controller.c
  * @brief   FreeRTOS Input_Controller Implementation
  *
  *  [FreeRTOS Tasks]
  *   1. SafetyInputTask (Prio 3, 10ms) : Buttons, E-Stop NC/NO, LEDs, CAN 0x050
  *   2. CanTxTask       (Prio 3, event): Drains CAN TX queue to bxCAN mailboxes
  *   3. SerialBridgeTask(Prio 2, event): Parses split USB 'W'/'A'/'B'/'S' frames;
  *                                       All CAN comms require ignition ON (ECU != OFF),
  *                                       Wheel (0x101) active when ignition ON,
  *                                       Accel/Brake (0x102/0x103) gated by RUN
  *   4. TelemetryTask   (Prio 1, 400ms): Reports ECU, USB, and CAN status on UART2
  ******************************************************************************
  */
#include "input_controller.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include <stdio.h>
#include <stdarg.h>
#include <string.h>

extern CAN_HandleTypeDef  hcan1;
extern UART_HandleTypeDef huart2;

/* ---------- Button Debounce Structure ---------- */
typedef struct
{
  GPIO_TypeDef *port;
  uint16_t      pin;
  bool          raw;
  bool          down;
  uint32_t      t;
} Button_t;

static Button_t s_btn0 = { BTN0_PWR_GPIO_Port, BTN0_PWR_Pin, false, false, 0 };
static Button_t s_btn1 = { BTN1_RUN_GPIO_Port, BTN1_RUN_Pin, false, false, 0 };
static Button_t s_btn2 = { BTN2_ERR_GPIO_Port, BTN2_ERR_Pin, false, false, 0 };

/* ---------- Emergency Stop Dual-Contact Switch ---------- */
typedef enum
{
  SW_NORMAL = 0,
  SW_PRESSED,
  SW_FAULT_OPEN,
  SW_FAULT_SHORT
} Sw_t;

static Sw_t     s_sw_raw    = SW_NORMAL;
static Sw_t     s_sw_stable = SW_NORMAL;
static uint32_t s_t_sw      = 0;

/* ---------- ECU State & Shared Runtime Variables ---------- */
static volatile bool       s_powered      = false;
static volatile bool       s_latched      = false;
static volatile EcuState_t s_state        = ECU_OFF;
static volatile uint8_t    s_pending_scmd = 0U;

static volatile int16_t    s_wheel_permille = 0;
static volatile uint16_t   s_accel_permille = 0;
static volatile uint16_t   s_brake_permille = 0;
static volatile uint8_t    s_jetson_flags   = 0U;
static volatile TickType_t s_last_usb_tick  = 0;
static volatile bool       s_usb_ever_rx    = false;

static volatile uint32_t   s_rx_w_cnt       = 0;
static volatile uint32_t   s_rx_a_cnt       = 0;
static volatile uint32_t   s_rx_b_cnt       = 0;

static volatile bool       s_can_started    = false;
static volatile uint32_t   s_can_ack_cnt    = 0;
static volatile uint32_t   s_can_noack_cnt  = 0;
static volatile uint32_t   s_motor_fb_cnt   = 0;
static volatile CanMotorFeedbackPayload_t s_motor_fb = {0};

static const char * const s_state_names[] = {
  "OFF", "RUN", "E-STOP", "WAIT_RESTART", "FAULT"
};

/* ---------- FreeRTOS Sync / IPC Objects ---------- */
static QueueHandle_t     s_uartRxQueue = NULL;
static QueueHandle_t     s_canTxQueue  = NULL;
static SemaphoreHandle_t s_uartTxMutex = NULL;

/* ========================================================================== */
/* Low-Level Helpers                                                          */
/* ========================================================================== */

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
  static char s_fmt_buf[192];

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

static bool is_low(GPIO_TypeDef *port, uint16_t pin)
{
  return HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET;
}

static void led_write(GPIO_TypeDef *port, uint16_t pin, bool on)
{
  HAL_GPIO_WritePin(
      port,
      pin,
      (on == (LED_ACTIVE_HIGH != 0)) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void button_init(Button_t *b, uint32_t now)
{
  b->raw = b->down = is_low(b->port, b->pin);
  b->t   = now;
}

static bool button_pressed(Button_t *b, uint32_t now)
{
  bool r = is_low(b->port, b->pin);
  if (r != b->raw)
  {
    b->raw = r;
    b->t   = now;
  }
  if (b->raw != b->down && (now - b->t) >= DEBOUNCE_MS)
  {
    b->down = b->raw;
    return b->down;
  }
  return false;
}

static Sw_t estop_read(void)
{
  bool nc = is_low(ESTOP_NC_GPIO_Port, ESTOP_NC_Pin);
  bool no = is_low(ESTOP_NO_GPIO_Port, ESTOP_NO_Pin);

  if ( nc && !no) return SW_NORMAL;
  if (!nc &&  no) return SW_PRESSED;
  if (!nc && !no) return SW_FAULT_OPEN;
  return SW_FAULT_SHORT;
}

static void estop_poll(uint32_t now)
{
  Sw_t s = estop_read();
  if (s != s_sw_raw)
  {
    s_sw_raw = s;
    s_t_sw   = now;
  }
  if (s_sw_raw != s_sw_stable && (now - s_t_sw) >= ESTOP_SETTLE_MS)
  {
    s_sw_stable = s_sw_raw;
  }
}

static bool nc_open(void)
{
  return !is_low(ESTOP_NC_GPIO_Port, ESTOP_NC_Pin);
}

static bool sw_fault(void)
{
  return s_sw_stable == SW_FAULT_OPEN || s_sw_stable == SW_FAULT_SHORT;
}

static bool estop_active(void)
{
  return nc_open() || s_sw_stable != SW_NORMAL;
}

static bool is_jetson_link_alive(TickType_t now_tick)
{
  if (!s_usb_ever_rx) return false;
  return (now_tick - s_last_usb_tick) <= pdMS_TO_TICKS(JETSON_LINK_TIMEOUT_MS);
}

static EcuState_t decide_state(void)
{
  if (!s_powered)                            return ECU_OFF;
  if (sw_fault())                            return ECU_FAULT;
  if (nc_open() || s_sw_stable != SW_NORMAL) return ECU_ESTOP;
  if (s_latched)                             return ECU_WAIT_RESTART;
  return ECU_RUN;
}

EcuState_t InputController_GetState(void)
{
  return s_state;
}

bool InputController_SteeringEnable(void)
{
  /* Ignition must be ON (BTN0 pressed) for any CAN control; works in RUN/ESTOP/WAIT_RESTART/FAULT */
  return s_state != ECU_OFF;
}

bool InputController_MotorEnable(void)
{
  return (s_state == ECU_RUN) && ((s_jetson_flags & SERIAL_SYS_JETSON_ESTOP) == 0U);
}

static void outputs_update(uint32_t now)
{
  bool slow = ((now / 500U) & 1U) == 0U;
  bool fast = ((now / 120U) & 1U) == 0U;

  led_write(LED_RED_GPIO_Port, LED_RED_Pin, s_powered);
  led_write(
      LED_GREEN_GPIO_Port,
      LED_GREEN_Pin,
      (s_state == ECU_RUN) || (s_state == ECU_WAIT_RESTART && slow));
  led_write(
      LED_BLUE_GPIO_Port,
      LED_BLUE_Pin,
      sw_fault() ? fast : ((s_state == ECU_ESTOP || s_sw_stable == SW_PRESSED) && slow));
  led_write(LD2_GPIO_Port, LD2_Pin, InputController_MotorEnable());
}

/* ========================================================================== */
/* CAN Bus Helpers & Enqueue Functions                                        */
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

static void enqueue_can_msg(const CanMsg_t *msg, bool urgent_front)
{
  if (s_canTxQueue == NULL) return;
  if (urgent_front)
  {
    (void)xQueueSendToFront(s_canTxQueue, msg, 0);
  }
  else
  {
    (void)xQueueSendToBack(s_canTxQueue, msg, 0);
  }
}

static void send_can_ecu_status(uint8_t alive_cnt, TickType_t now_tick, bool urgent)
{
  CanMsg_t m = {0};
  CanEcuStatusPayload_t p = {0};

  uint8_t flags = 0U;
  if (is_jetson_link_alive(now_tick) && ((s_jetson_flags & SERIAL_SYS_WHEEL_CONNECTED) != 0U))
  {
    flags |= ECU_FLAG_JETSON_LINK_OK;
  }
  if (estop_active())
  {
    flags |= ECU_FLAG_HW_ESTOP_ACTIVE;
  }
  if ((s_jetson_flags & SERIAL_SYS_JETSON_ESTOP) != 0U)
  {
    flags |= ECU_FLAG_JETSON_ESTOP;
  }

  p.ecu_state    = (uint8_t)s_state;
  p.motor_enable = InputController_MotorEnable() ? 1U : 0U;
  p.flags        = flags;
  p.alive_cnt    = alive_cnt;

  m.std_id = CAN_ID_ECU_STATUS;
  m.dlc    = sizeof(p);
  memcpy(m.data, &p, sizeof(p));
  enqueue_can_msg(&m, urgent);
}

static void send_can_wheel(int16_t steer_permille, uint8_t seq)
{
  CanMsg_t m = {0};
  CanWheelPayload_t p = {0};
  p.steer_permille = steer_permille;
  p.flags          = InputController_MotorEnable() ? 1U : 0U;
  p.seq            = seq;

  m.std_id = CAN_ID_WHEEL_STEER;
  m.dlc    = sizeof(p);
  memcpy(m.data, &p, sizeof(p));
  enqueue_can_msg(&m, false);
}

static void send_can_accel(uint16_t accel_permille, uint8_t seq, bool urgent)
{
  CanMsg_t m = {0};
  CanAccelPayload_t p = {0};
  p.accel_permille = accel_permille;
  p.flags          = InputController_MotorEnable() ? 1U : 0U;
  p.seq            = seq;

  m.std_id = CAN_ID_PEDAL_ACCEL;
  m.dlc    = sizeof(p);
  memcpy(m.data, &p, sizeof(p));
  enqueue_can_msg(&m, urgent);
}

static void send_can_brake(uint16_t brake_permille, uint8_t seq, bool emergency_forced)
{
  CanMsg_t m = {0};
  CanBrakePayload_t p = {0};
  p.brake_permille = brake_permille;
  p.flags          = emergency_forced ? 1U : 0U;
  p.seq            = seq;

  m.std_id = CAN_ID_PEDAL_BRAKE;
  m.dlc    = sizeof(p);
  memcpy(m.data, &p, sizeof(p));
  enqueue_can_msg(&m, emergency_forced);
}

/* ========================================================================== */
/* FreeRTOS Tasks                                                             */
/* ========================================================================== */

/**
  * @brief Task 1 (Priority 3, 10 ms): Buttons, E-Stop safety state, LEDs, 0x050 CAN
  */
static void SafetyInputTask(void *argument)
{
  (void)argument;
  TickType_t last_wake = xTaskGetTickCount();
  uint32_t   last_hb_ms = HAL_GetTick();
  uint8_t    alive_cnt = 0U;
  bool       prev_enable = false;
  bool       usb_timeout_latched = false;

  for (;;)
  {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
    uint32_t   now_ms   = HAL_GetTick();
    TickType_t now_tick = xTaskGetTickCount();

    estop_poll(now_ms);

    /* Handle physical buttons */
    if (button_pressed(&s_btn0, now_ms))
    {
      s_powered = !s_powered;
      uprintf("[INPUT_ECU] BTN0 -> power %s\r\n", s_powered ? "ON" : "OFF");
    }

    /* Handle optional remote system commands from Jetson (never overrides HW E-Stop) */
    uint8_t scmd = s_pending_scmd;
    if (scmd != 0U)
    {
      s_pending_scmd = 0U;
      if ((scmd & SERIAL_SYS_CMD_PWR_OFF) != 0U)
      {
        s_powered = false;
      }
      else if ((scmd & SERIAL_SYS_CMD_PWR_ON) != 0U)
      {
        s_powered = true;
      }
      if (((scmd & SERIAL_SYS_CMD_RESTART) != 0U) && s_powered && s_latched)
      {
        if (!estop_active() && estop_read() == SW_NORMAL)
        {
          s_latched = false;
        }
      }
    }

    if (s_powered && estop_active())
    {
      s_latched = true;
    }

    if (button_pressed(&s_btn1, now_ms) && s_powered && s_latched)
    {
      if (estop_active() || estop_read() != SW_NORMAL)
      {
        uprintf("[INPUT_ECU] BTN1 -> release hardware E-Stop first!\r\n");
      }
      else
      {
        s_latched = false;
        uprintf("[INPUT_ECU] BTN1 -> restart OK\r\n");
      }
    }

    if (button_pressed(&s_btn2, now_ms))
    {
      uprintf("[INPUT_ECU] BTN2 pressed\r\n");
    }

    EcuState_t next_state = decide_state();
    bool state_changed = (next_state != s_state);
    s_state = next_state;

    bool cur_enable = InputController_MotorEnable();
    outputs_update(now_ms);

    /* Immediate CAN safety broadcast on any state or enable change */
    if (state_changed || (cur_enable != prev_enable))
    {
      if (s_state == ECU_OFF)
      {
        /* Entering OFF: clear cached inputs/feedback and flush queued driving frames
         * before sending the final shutdown notice so CAN goes silent immediately. */
        s_wheel_permille   = 0;
        s_accel_permille   = 0U;
        s_brake_permille   = 0U;
        s_motor_fb.rpm_x10 = 0;
        s_motor_fb.pwm_pct = 0;
        if (s_canTxQueue != NULL)
        {
          (void)xQueueReset(s_canTxQueue);
        }
        send_can_accel(0U, alive_cnt, false);
        send_can_brake(1000U, alive_cnt, true);
        send_can_ecu_status(alive_cnt++, now_tick, false);
      }
      else
      {
        send_can_ecu_status(alive_cnt++, now_tick, true);
        if (!cur_enable)
        {
          /* Force immediate zero-accel & full-brake onto CAN when leaving RUN */
          send_can_accel(0U, alive_cnt, true);
          send_can_brake(1000U, alive_cnt, true);
        }
      }
      uprintf("[INPUT_ECU] STATE=%s motor=%s\r\n",
              s_state_names[s_state],
              cur_enable ? "ENABLE" : "CUT");
      last_hb_ms = now_ms;
    }
    prev_enable = cur_enable;

    /* Check Jetson USB serial timeout during ECU_RUN */
    bool usb_ok = is_jetson_link_alive(now_tick);
    if (cur_enable && !usb_ok)
    {
      if (!usb_timeout_latched)
      {
        usb_timeout_latched = true;
        s_accel_permille = 0U;
        s_brake_permille = 1000U;
        send_can_accel(0U, alive_cnt, true);
        send_can_brake(1000U, alive_cnt, true);
      }
    }
    else
    {
      usb_timeout_latched = false;
    }

    /* Periodic 20 Hz (50 ms) CAN 0x050 heartbeat ONLY when ignition is ON */
    if ((s_state != ECU_OFF) && ((now_ms - last_hb_ms) >= ECU_STATUS_PERIOD_MS))
    {
      last_hb_ms = now_ms;
      send_can_ecu_status(alive_cnt++, now_tick, false);
    }
  }
}

/**
  * @brief Task 2 (Priority 3): Transmits queued CAN frames across 3 bxCAN mailboxes
  */
static void CanTxTask(void *argument)
{
  (void)argument;
  CanMsg_t msg;
  uint32_t last_retry_ms = 0U;

  (void)can_try_start_hw();

  for (;;)
  {
    if (xQueueReceive(s_canTxQueue, &msg, pdMS_TO_TICKS(100)) != pdTRUE)
    {
      if (s_state == ECU_OFF && s_can_started &&
          HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) < 3U)
      {
        /* Abort any un-ACKed shutdown frames once idle in ECU_OFF */
        (void)HAL_CAN_AbortTxRequest(
            &hcan1, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
      }
      if (!s_can_started && (HAL_GetTick() - last_retry_ms) >= 500U)
      {
        last_retry_ms = HAL_GetTick();
        (void)can_try_start_hw();
      }
      continue;
    }

    if (!s_can_started)
    {
      if ((HAL_GetTick() - last_retry_ms) >= 500U)
      {
        last_retry_ms = HAL_GetTick();
        (void)can_try_start_hw();
      }
      if (!s_can_started)
      {
        s_can_noack_cnt++;
        continue;
      }
    }

    /* Wait up to 3 ms if all 3 TX mailboxes are busy */
    uint8_t wait_tries = 0U;
    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U && wait_tries < 3U)
    {
      vTaskDelay(pdMS_TO_TICKS(1));
      wait_tries++;
    }

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U)
    {
      /* No CAN ACK on bus -> abort stale mailboxes so RTOS never stalls */
      (void)HAL_CAN_AbortTxRequest(
          &hcan1, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
      s_can_noack_cnt++;
    }

    CAN_TxHeaderTypeDef tx_hdr = {0};
    uint32_t mailbox = 0U;
    tx_hdr.StdId = msg.std_id;
    tx_hdr.ExtId = 0U;
    tx_hdr.IDE   = CAN_ID_STD;
    tx_hdr.RTR   = CAN_RTR_DATA;
    tx_hdr.DLC   = msg.dlc;
    tx_hdr.TransmitGlobalTime = DISABLE;

    if (HAL_CAN_AddTxMessage(&hcan1, &tx_hdr, msg.data, &mailbox) != HAL_OK)
    {
      s_can_noack_cnt++;
    }
  }
}

/**
  * @brief Task 3 (Priority 2): Sliding-window decoder for 3-channel split USB packets
  *        [0xAA] [ch='W'|'A'|'B'|'S'] [val_lo] [val_hi] [seq] [xor_chk]
  */
static bool is_valid_channel_byte(uint8_t ch)
{
  return (ch == SERIAL_CH_WHEEL) ||
         (ch == SERIAL_CH_ACCEL) ||
         (ch == SERIAL_CH_BRAKE) ||
         (ch == SERIAL_CH_SYSTEM);
}

static void SerialBridgeTask(void *argument)
{
  (void)argument;
  uint8_t win[SERIAL_PACKET_SIZE];
  uint8_t win_len = 0U;
  uint8_t rx_byte = 0U;

  for (;;)
  {
    if (xQueueReceive(s_uartRxQueue, &rx_byte, portMAX_DELAY) != pdTRUE)
    {
      continue;
    }

    /* Fast sync: discard leading non-SOF bytes */
    if (win_len == 0U && rx_byte != SERIAL_SOF_BYTE)
    {
      /* Convenience single-key debug fallback when testing via serial terminal */
      if (rx_byte == 'p' || rx_byte == 'P')
      {
        s_pending_scmd |= (s_powered ? SERIAL_SYS_CMD_PWR_OFF : SERIAL_SYS_CMD_PWR_ON);
      }
      else if (rx_byte == 'r' || rx_byte == 'R')
      {
        s_pending_scmd |= SERIAL_SYS_CMD_RESTART;
      }
      continue;
    }

    win[win_len++] = rx_byte;
    if (win_len < SERIAL_PACKET_SIZE)
    {
      continue;
    }

    uint8_t expected_chk =
        (uint8_t)(win[0] ^ win[1] ^ win[2] ^ win[3] ^ win[4] ^ SERIAL_CHECKSUM_SALT);

    if (win[0] == SERIAL_SOF_BYTE &&
        is_valid_channel_byte(win[1]) &&
        win[5] == expected_chk)
    {
      uint8_t ch  = win[1];
      int16_t val = (int16_t)((uint16_t)win[2] | ((uint16_t)win[3] << 8));
      uint8_t seq = win[4];
      win_len = 0U;

      s_last_usb_tick = xTaskGetTickCount();
      s_usb_ever_rx   = true;

      switch (ch)
      {
        case SERIAL_CH_WHEEL:
        {
          if (val < -1000) val = -1000;
          if (val >  1000) val =  1000;
          s_rx_w_cnt++;
          /* Forward Wheel steering ONLY when ignition is ON (s_state != ECU_OFF) */
          if (InputController_SteeringEnable())
          {
            s_wheel_permille = val;
            send_can_wheel(val, seq);
          }
          else
          {
            s_wheel_permille = 0;
          }
          break;
        }

        case SERIAL_CH_ACCEL:
        {
          uint16_t a = (val < 0) ? 0U : (val > 1000 ? 1000U : (uint16_t)val);
          s_rx_a_cnt++;
          if (InputController_MotorEnable())
          {
            s_accel_permille = a;
            send_can_accel(a, seq, false);
          }
          else
          {
            s_accel_permille = 0U;
          }
          break;
        }

        case SERIAL_CH_BRAKE:
        {
          uint16_t b = (val < 0) ? 0U : (val > 1000 ? 1000U : (uint16_t)val);
          s_rx_b_cnt++;
          if (InputController_MotorEnable())
          {
            s_brake_permille = b;
            send_can_brake(b, seq, false);
          }
          else
          {
            s_brake_permille = 0U;
          }
          break;
        }

        case SERIAL_CH_SYSTEM:
        {
          uint8_t sys = (uint8_t)((uint16_t)val & 0xFFU);
          uint8_t cmd_bits = sys & (SERIAL_SYS_CMD_PWR_ON | SERIAL_SYS_CMD_PWR_OFF | SERIAL_SYS_CMD_RESTART);
          if (cmd_bits != 0U)
          {
            s_pending_scmd |= cmd_bits;
          }
          s_jetson_flags = sys & (SERIAL_SYS_WHEEL_CONNECTED | SERIAL_SYS_JETSON_ESTOP);
          if (InputController_SteeringEnable() &&
              ((s_jetson_flags & SERIAL_SYS_JETSON_ESTOP) != 0U ||
               (s_jetson_flags & SERIAL_SYS_WHEEL_CONNECTED) == 0U))
          {
            s_accel_permille = 0U;
            s_brake_permille = 1000U;
            send_can_accel(0U, seq, true);
            send_can_brake(1000U, seq, true);
          }
          break;
        }

        default:
          break;
      }
    }
    else
    {
      /* Shift window by 1 byte to resync cleanly on next 0xAA */
      memmove(&win[0], &win[1], SERIAL_PACKET_SIZE - 1U);
      win_len = SERIAL_PACKET_SIZE - 1U;
      while (win_len > 0U && win[0] != SERIAL_SOF_BYTE)
      {
        memmove(&win[0], &win[1], win_len - 1U);
        win_len--;
      }
    }
  }
}

/**
  * @brief Task 4 (Priority 1, 400 ms): Periodic diagnostic telemetry to Jetson UART
  */
static void TelemetryTask(void *argument)
{
  (void)argument;
  TickType_t last_wake = xTaskGetTickCount();

  for (;;)
  {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TELEMETRY_PRINT_PERIOD_MS));

    int rpm_whole = (int)(s_motor_fb.rpm_x10 / 10);
    if (rpm_whole < 0) rpm_whole = -rpm_whole;

    uprintf(
        "[INPUT_ECU] st=%s en=%u | W=%+d A=%u B=%u | CAN ack=%lu err=%lu m_rpm=%d m_pwm=%d%%\r\n",
        s_state_names[s_state],
        InputController_MotorEnable() ? 1U : 0U,
        (int)s_wheel_permille,
        (unsigned)s_accel_permille,
        (unsigned)s_brake_permille,
        (unsigned long)s_can_ack_cnt,
        (unsigned long)s_can_noack_cnt,
        rpm_whole,
        (int)s_motor_fb.pwm_pct);
  }
}

/* ========================================================================== */
/* Interrupt Callbacks & RTOS Startup                                         */
/* ========================================================================== */

void InputController_UartRxByteFromISR(uint8_t byte)
{
  if (s_uartRxQueue == NULL) return;
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  (void)xQueueSendFromISR(s_uartRxQueue, &byte, &xHigherPriorityTaskWoken);
  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

static void can_tx_cplt_common(void)
{
  s_can_ack_cnt++;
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
    if (rx_hdr.IDE == CAN_ID_STD &&
        rx_hdr.StdId == CAN_ID_MOTOR_FEEDBACK &&
        rx_hdr.DLC >= sizeof(CanMotorFeedbackPayload_t))
    {
      CanMotorFeedbackPayload_t fb;
      memcpy(&fb, rx_data, sizeof(fb));
      s_motor_fb = fb;
      s_motor_fb_cnt++;
    }
  }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  (void)pcTaskName;
  taskDISABLE_INTERRUPTS();
  HAL_GPIO_WritePin(GPIOB, LED_GREEN_Pin | LED_RED_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
  for (;;) {}
}

void vApplicationMallocFailedHook(void)
{
  taskDISABLE_INTERRUPTS();
  for (;;) {}
}

void InputController_RTOS_InitAndStart(void)
{
  HAL_Delay(50);
  uint32_t now = HAL_GetTick();

  button_init(&s_btn0, now);
  button_init(&s_btn1, now);
  button_init(&s_btn2, now);
  s_sw_raw = s_sw_stable = estop_read();
  s_t_sw   = now;

  s_powered = false;
  s_latched = false;
  s_state   = ECU_OFF;
  outputs_update(now);

  s_uartRxQueue = xQueueCreate(128U, sizeof(uint8_t));
  s_canTxQueue  = xQueueCreate(24U, sizeof(CanMsg_t));
  s_uartTxMutex = xSemaphoreCreateMutex();

  /* Enable lock-free USART2 RXNE interrupt */
  __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);

  uprintf("\r\n=== FreeRTOS Input Control ECU (CAN PA11/PA12 @ 500kbps) ===\r\n");
  uprintf("BTN0(red)=power  BTN1(green)=restart  USB=3-ch split(W/A/B)\r\n");
  if (estop_active())
  {
    uprintf("[WARN] E-Stop is currently pressed or NC wiring is open!\r\n");
  }

  (void)xTaskCreate(SafetyInputTask,  "SafetyIn",  256U, NULL, 3U, NULL);
  (void)xTaskCreate(CanTxTask,        "CanTx",     256U, NULL, 3U, NULL);
  (void)xTaskCreate(SerialBridgeTask, "UsbSplit",  256U, NULL, 2U, NULL);
  (void)xTaskCreate(TelemetryTask,    "Telemetry", 256U, NULL, 1U, NULL);

  vTaskStartScheduler();
}
