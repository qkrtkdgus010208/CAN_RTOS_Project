/**
  ******************************************************************************
  * @file    can_bus.c
  * @brief   bxCAN 500 kbps driver, queued TX pump, and 0x200 feedback receiver
  ******************************************************************************
  */
#include "can_bus.h"
#include "main.h"
#include "task.h"
#include "queue.h"

#include <string.h>

extern CAN_HandleTypeDef hcan1;

#define CAN_TX_QUEUE_LEN            24U
#define CAN_RETRY_PERIOD_MS         500U
#define CAN_MAILBOX_WAIT_MS         3U
#define CAN_ALL_TX_MAILBOXES        (CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2)

static QueueHandle_t s_canTxQueue  = NULL;
static volatile bool s_can_started = false;
static uint32_t      s_last_retry_ms = 0U;

static volatile uint32_t s_can_ack_cnt   = 0U;
static volatile uint32_t s_can_noack_cnt = 0U;
static CanMotorFeedbackPayload_t s_motor_fb = {0};
static volatile TickType_t s_motor_fb_tick = 0;
static volatile bool       s_motor_fb_seen = false;

static void enqueue_msg(const CanMsg_t *msg, bool urgent_front)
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

void CanBus_Init(void)
{
  if (s_canTxQueue == NULL)
  {
    s_canTxQueue = xQueueCreate(CAN_TX_QUEUE_LEN, sizeof(CanMsg_t));
  }
}

bool CanBus_TryStart(void)
{
  if (s_can_started) return true;

  hcan1.Instance                  = CAN1;
  hcan1.Init.Prescaler            = 4;     /* 32 MHz PCLK1 / (4 * 16 TQ) = 500 kbps */
  hcan1.Init.Mode                 = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth        = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1             = CAN_BS1_12TQ;   /* sample point (1+12)/16 = 81.25 % */
  hcan1.Init.TimeSeg2             = CAN_BS2_3TQ;
  hcan1.Init.TimeTriggeredMode    = DISABLE;
  hcan1.Init.AutoBusOff           = ENABLE;
  hcan1.Init.AutoWakeUp           = ENABLE;
  hcan1.Init.AutoRetransmission   = ENABLE;
  hcan1.Init.ReceiveFifoLocked    = DISABLE;
  hcan1.Init.TransmitFifoPriority = ENABLE;

  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    return false;
  }

  CAN_FilterTypeDef filter = {0};
  filter.FilterBank           = 0;
  filter.FilterMode           = CAN_FILTERMODE_IDMASK;
  filter.FilterScale          = CAN_FILTERSCALE_32BIT;
  filter.FilterFIFOAssignment = CAN_RX_FIFO0;
  filter.FilterActivation     = ENABLE;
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
      CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_TX_MAILBOX_EMPTY);

  s_can_started = true;
  return true;
}

void CanBus_FlushTxQueue(void)
{
  if (s_canTxQueue != NULL)
  {
    (void)xQueueReset(s_canTxQueue);
  }
}

static bool ensure_can_ready(void)
{
  if (s_can_started) return true;
  uint32_t now_ms = HAL_GetTick();
  if ((now_ms - s_last_retry_ms) >= CAN_RETRY_PERIOD_MS)
  {
    s_last_retry_ms = now_ms;
    (void)CanBus_TryStart();
  }
  return s_can_started;
}

void CanBus_ProcessNextTx(TickType_t wait_ticks, bool abort_if_idle)
{
  CanMsg_t msg;

  if (xQueueReceive(s_canTxQueue, &msg, wait_ticks) != pdTRUE)
  {
    if (abort_if_idle && s_can_started && HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) < 3U)
    {
      (void)HAL_CAN_AbortTxRequest(&hcan1, CAN_ALL_TX_MAILBOXES);
    }
    (void)ensure_can_ready();
    return;
  }

  if (!ensure_can_ready())
  {
    s_can_noack_cnt++;
    return;
  }

  for (uint8_t tries = 0U;
       HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U && tries < CAN_MAILBOX_WAIT_MS;
       tries++)
  {
    vTaskDelay(pdMS_TO_TICKS(1));
  }

  if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U)
  {
    /* No CAN ACK on bus -> abort stale mailboxes so RTOS never stalls */
    (void)HAL_CAN_AbortTxRequest(&hcan1, CAN_ALL_TX_MAILBOXES);
    s_can_noack_cnt++;
  }

  CAN_TxHeaderTypeDef tx_hdr = {0};
  uint32_t mailbox = 0U;
  tx_hdr.StdId              = msg.std_id;
  tx_hdr.IDE                = CAN_ID_STD;
  tx_hdr.RTR                = CAN_RTR_DATA;
  tx_hdr.DLC                = msg.dlc;
  tx_hdr.TransmitGlobalTime = DISABLE;

  if (HAL_CAN_AddTxMessage(&hcan1, &tx_hdr, msg.data, &mailbox) != HAL_OK)
  {
    s_can_noack_cnt++;
  }
}

void CanBus_SendEcuStatus(
    EcuState_t state,
    bool motor_enable,
    uint8_t flags,
    uint8_t alive_cnt,
    bool urgent)
{
  CanMsg_t m = {0};
  CanEcuStatusPayload_t p = {
    .ecu_state    = (uint8_t)state,
    .motor_enable = motor_enable ? 1U : 0U,
    .flags        = flags,
    .alive_cnt    = alive_cnt,
  };
  m.std_id = CAN_ID_ECU_STATUS;
  m.dlc    = sizeof(p);
  memcpy(m.data, &p, sizeof(p));
  enqueue_msg(&m, urgent);
}

void CanBus_SendWheel(int16_t steer_permille, bool motor_enable, uint8_t seq)
{
  CanMsg_t m = {0};
  CanWheelPayload_t p = {
    .steer_permille = steer_permille,
    .flags          = motor_enable ? CAN_CTRL_FLAG_MOTOR_ENABLE : 0U,
    .seq            = seq,
  };
  m.std_id = CAN_ID_WHEEL_STEER;
  m.dlc    = sizeof(p);
  memcpy(m.data, &p, sizeof(p));
  enqueue_msg(&m, false);
}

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
  enqueue_msg(&m, urgent);
}

void CanBus_SendBrake(uint16_t brake_permille, uint8_t seq, bool emergency_forced)
{
  CanMsg_t m = {0};
  CanBrakePayload_t p = {
    .brake_permille = brake_permille,
    .flags          = emergency_forced ? CAN_BRAKE_FLAG_EMERGENCY : 0U,
    .seq            = seq,
  };
  m.std_id = CAN_ID_PEDAL_BRAKE;
  m.dlc    = sizeof(p);
  memcpy(m.data, &p, sizeof(p));
  enqueue_msg(&m, emergency_forced);
}

void CanBus_GetMotorFeedback(CanMotorFeedbackPayload_t *out)
{
  if (out == NULL) return;
  taskENTER_CRITICAL();
  *out = s_motor_fb;
  taskEXIT_CRITICAL();
}

void CanBus_ResetMotorFeedback(void)
{
  taskENTER_CRITICAL();
  memset(&s_motor_fb, 0, sizeof(s_motor_fb));
  s_motor_fb_seen = false;
  taskEXIT_CRITICAL();
}

bool CanBus_IsMotorFeedbackFresh(TickType_t now_tick)
{
  if (!s_motor_fb_seen) return false;
  return (now_tick - s_motor_fb_tick) <= pdMS_TO_TICKS(MOTOR_FB_FRESH_TIMEOUT_MS);
}

void CanBus_GetStats(uint32_t *ack_cnt, uint32_t *noack_cnt)
{
  if (ack_cnt != NULL)   *ack_cnt   = s_can_ack_cnt;
  if (noack_cnt != NULL) *noack_cnt = s_can_noack_cnt;
}

/* ---------- HAL CAN Interrupt Callbacks ---------- */

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan)
{
  (void)hcan;
  s_can_ack_cnt++;
}

void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan)
{
  (void)hcan;
  s_can_ack_cnt++;
}

void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan)
{
  (void)hcan;
  s_can_ack_cnt++;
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
      memcpy(&s_motor_fb, rx_data, sizeof(s_motor_fb));
      s_motor_fb_tick = xTaskGetTickCountFromISR();
      s_motor_fb_seen = true;
    }
  }
}
