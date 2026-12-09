/**
  ******************************************************************************
  * @file    motor_can.c
  * @brief   bxCAN 500 kbps hardware init, RX FIFO0 ISR queue, and 0x200 TX
  ******************************************************************************
  */
#include "motor_can.h"
#include "main.h"
#include "queue.h"

#include <string.h>

extern CAN_HandleTypeDef hcan1;

#define CAN_RX_QUEUE_LEN        24U
#define CAN_ALL_TX_MAILBOXES    (CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2)

static QueueHandle_t s_canRxQueue  = NULL;
static volatile bool s_can_started = false;

void MotorCan_Init(void)
{
  if (s_canRxQueue == NULL)
  {
    s_canRxQueue = xQueueCreate(CAN_RX_QUEUE_LEN, sizeof(CanMsg_t));
  }
}

bool MotorCan_IsStarted(void)
{
  return s_can_started;
}

bool MotorCan_TryStart(void)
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

  /* Only RX FIFO0 interrupt is needed on Motor_Controller */
  (void)HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

  s_can_started = true;
  return true;
}

bool MotorCan_Receive(CanMsg_t *out, TickType_t wait_ticks)
{
  if (s_canRxQueue == NULL || out == NULL) return false;
  return xQueueReceive(s_canRxQueue, out, wait_ticks) == pdTRUE;
}

void MotorCan_SendFeedback(int32_t rpm_x10, int out_pct, int16_t steer_permille, int pulse_us,
                           bool speed_mode, int32_t target_rpm_x10, bool stall_fault)
{
  if (!s_can_started) return;

  if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U)
  {
    (void)HAL_CAN_AbortTxRequest(&hcan1, CAN_ALL_TX_MAILBOXES);
  }

  if (rpm_x10 >  32767) rpm_x10 =  32767;
  if (rpm_x10 < -32768) rpm_x10 = -32768;

  int32_t tgt_div2 = target_rpm_x10 / 20;          /* rpm*10 -> rpm/2 */
  if (tgt_div2 < 0)   tgt_div2 = 0;
  if (tgt_div2 > 255) tgt_div2 = 255;

  CanMotorFeedbackPayload_t fb = {
    .rpm_x10   = (int16_t)rpm_x10,
    .pwm_pct   = (int8_t)out_pct,
    .steer_pct = (int8_t)(steer_permille / 10),
    .servo_us  = (uint16_t)pulse_us,
    .flags     = (uint8_t)((speed_mode ? MOTOR_FB_FLAG_SPEED_MODE : 0U) |
                           (stall_fault ? MOTOR_FB_FLAG_STALL_FAULT : 0U)),
    .target_rpm_div2 = (uint8_t)tgt_div2,
  };

  CAN_TxHeaderTypeDef tx_hdr = {0};
  uint32_t mailbox = 0U;
  tx_hdr.StdId              = CAN_ID_MOTOR_FEEDBACK;
  tx_hdr.IDE                = CAN_ID_STD;
  tx_hdr.RTR                = CAN_RTR_DATA;
  tx_hdr.DLC                = sizeof(fb);
  tx_hdr.TransmitGlobalTime = DISABLE;

  uint8_t buf[8] = {0};
  memcpy(buf, &fb, sizeof(fb));
  (void)HAL_CAN_AddTxMessage(&hcan1, &tx_hdr, buf, &mailbox);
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
