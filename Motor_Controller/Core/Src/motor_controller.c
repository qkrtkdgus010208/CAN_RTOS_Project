/**
  ******************************************************************************
  * @file    motor_controller.c
  * @brief   FreeRTOS Motor_Controller Coordinator & Task Implementations
  *
  *  [FreeRTOS Tasks]
  *   1. CanRxDispatchTask  (Prio 3, event): Dispatches incoming CAN frames:
  *        - 0x050 (ECU_STATUS)  -> Ignition gate, motor enable / immediate E-Stop cut
  *        - 0x101 (WHEEL_STEER) -> Steering servo update (only when ignition ON)
  *        - 0x102 (PEDAL_ACCEL) -> Accel pedal target (only when ignition ON)
  *        - 0x103 (PEDAL_BRAKE) -> Brake pedal & emergency immediate stop
  *   2. DriveControlTask   (Prio 3, 20ms) : TIM2 encoder sampling, pedal physics,
  *                                          open-loop PWM ramp or closed-loop PI speed
  *                                          control, servo slew, B1 local E-Stop, and
  *                                          300ms CAN watchdog
  *   3. EncoderFeedbackTask(Prio 2, 100ms): Ignition-gated CAN 0x200 TX, LD2 status LED,
  *                                          and UART2 telemetry
  ******************************************************************************
  */
#include "motor_controller.h"
#include "motor_actuators.h"
#include "motor_can.h"
#include "uart_log.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

extern UART_HandleTypeDef huart2;

#define CONTROL_PERIOD_MS       20U
#define ENCODER_PERIOD_MS       100U
#define CAN_RETRY_PERIOD_MS     500U
#define UART_RX_QUEUE_LEN       32U

/* ---------- Shared Control State ---------- */
static volatile EcuState_t s_ecu_state        = ECU_OFF;
static volatile bool       s_ecu_motor_enable = false;
static volatile bool       s_local_estop      = false;
static volatile bool       s_speed_mode_req   = false;  /* ECU_FLAG_SPEED_MODE from 0x050 */

static volatile uint16_t   s_accel_permille   = 0U;
static volatile uint16_t   s_brake_permille   = 0U;

static volatile TickType_t s_last_can_tick    = 0;
static volatile bool       s_can_ever_rx      = false;

static volatile uint32_t   s_rx_stat_cnt      = 0U;
static volatile uint32_t   s_rx_wheel_cnt     = 0U;
static volatile uint32_t   s_rx_accel_cnt     = 0U;
static volatile uint32_t   s_rx_brake_cnt     = 0U;

static QueueHandle_t s_uartRxQueue = NULL;

/* ========================================================================== */
/* Safety & Link Helpers                                                      */
/* ========================================================================== */

static bool is_can_link_alive(TickType_t now_tick)
{
  if (!s_can_ever_rx) return false;
  return (now_tick - s_last_can_tick) <= pdMS_TO_TICKS(CAN_WATCHDOG_TIMEOUT_MS);
}

static void stop_drive_and_clear_accel(void)
{
  s_accel_permille = 0U;
  MotorActuators_ImmediateStop();
}

static void enter_ignition_off_state(void)
{
  s_ecu_state        = ECU_OFF;
  s_ecu_motor_enable = false;
  s_speed_mode_req   = false;
  s_can_ever_rx      = false;
  s_brake_permille   = 0U;
  stop_drive_and_clear_accel();
  MotorActuators_HoldSteering();
}

static void mark_can_activity(void)
{
  s_last_can_tick = xTaskGetTickCount();
  s_can_ever_rx   = true;
}

static void handle_uart_debug_keys(void)
{
  uint8_t rx_ch = 0U;
  bool ignition_on = (s_ecu_state != ECU_OFF);

  while (xQueueReceive(s_uartRxQueue, &rx_ch, 0) == pdTRUE)
  {
    if (rx_ch == ',')
    {
      MotorActuators_AdjustTrim(-SERVO_FINE_US, ignition_on);
    }
    else if (rx_ch == '.')
    {
      MotorActuators_AdjustTrim(SERVO_FINE_US, ignition_on);
    }
    else if (rx_ch == 'c' || rx_ch == 'C')
    {
      MotorActuators_ResetTrim(ignition_on);
    }
    else if (rx_ch == ' ' || rx_ch == 'x' || rx_ch == 'X')
    {
      stop_drive_and_clear_accel();
    }
  }
}

/* ========================================================================== */
/* FreeRTOS Tasks                                                             */
/* ========================================================================== */

static void CanRxDispatchTask(void *argument)
{
  (void)argument;
  CanMsg_t msg;

  for (;;)
  {
    if (!MotorCan_Receive(&msg, portMAX_DELAY))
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
          s_rx_stat_cnt++;

          if (p.ecu_state == (uint8_t)ECU_OFF)
          {
            enter_ignition_off_state();
          }
          else
          {
            s_ecu_state        = (EcuState_t)p.ecu_state;
            s_ecu_motor_enable = (p.motor_enable != 0U);
            s_speed_mode_req   = ((p.flags & ECU_FLAG_SPEED_MODE) != 0U);
            mark_can_activity();
            if (s_ecu_motor_enable)
            {
              s_local_estop = false;
            }
            else
            {
              stop_drive_and_clear_accel();
            }
          }
        }
        break;
      }

      case CAN_ID_WHEEL_STEER:
      {
        if (msg.dlc >= sizeof(CanWheelPayload_t) && s_ecu_state != ECU_OFF)
        {
          CanWheelPayload_t p;
          memcpy(&p, msg.data, sizeof(p));
          mark_can_activity();
          s_rx_wheel_cnt++;
          MotorActuators_SetSteeringTarget(p.steer_permille);
        }
        break;
      }

      case CAN_ID_PEDAL_ACCEL:
      {
        if (msg.dlc >= sizeof(CanAccelPayload_t) && s_ecu_state != ECU_OFF)
        {
          CanAccelPayload_t p;
          memcpy(&p, msg.data, sizeof(p));
          mark_can_activity();
          s_accel_permille = (p.accel_permille > 1000U) ? 1000U : p.accel_permille;
          s_rx_accel_cnt++;
        }
        break;
      }

      case CAN_ID_PEDAL_BRAKE:
      {
        if (msg.dlc >= sizeof(CanBrakePayload_t))
        {
          CanBrakePayload_t p;
          memcpy(&p, msg.data, sizeof(p));
          if ((p.flags & CAN_BRAKE_FLAG_EMERGENCY) != 0U)
          {
            stop_drive_and_clear_accel();
          }
          if (s_ecu_state != ECU_OFF)
          {
            mark_can_activity();
            s_brake_permille = (p.brake_permille > 1000U) ? 1000U : p.brake_permille;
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

static void DriveControlTask(void *argument)
{
  (void)argument;
  TickType_t last_wake   = xTaskGetTickCount();
  uint32_t   last_enc_ms = HAL_GetTick();
  uint8_t    btn_prev    = 1U;

  for (;;)
  {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
    TickType_t now_tick = xTaskGetTickCount();
    uint32_t   now_ms   = HAL_GetTick();

    /* 0) Encoder RPM every tick: feeds both the PI loop and the 0x200 feedback */
    MotorActuators_SampleEncoder(now_ms - last_enc_ms);
    last_enc_ms = now_ms;

    /* 1) Local Nucleo B1 blue push-button emergency stop (cuts motor only) */
    uint8_t btn = (uint8_t)HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin);
    if (btn == 0U && btn_prev == 1U)
    {
      s_local_estop = true;
      stop_drive_and_clear_accel();
      UartLog_Printf("[MOTOR_ECU] Local B1 E-STOP!\r\n");
    }
    btn_prev = btn;

    /* 2) Optional UART2 trim / stop keys */
    handle_uart_debug_keys();

    /* 3) Drive mode: follow Input ECU's grant; the switch itself waits for standstill */
    (void)MotorActuators_RequestSpeedMode(s_speed_mode_req);

    /* 4) Safety interlock: CAN watchdog + Input ECU RUN enable (applies in both modes) */
    if (!is_can_link_alive(now_tick))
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

    /* 5) Slew-rate-limited Steering Servo PWM update */
    MotorActuators_StepServo();
  }
}

static void EncoderFeedbackTask(void *argument)
{
  (void)argument;
  TickType_t last_wake     = xTaskGetTickCount();
  uint32_t   last_led_ms   = HAL_GetTick();
  uint32_t   last_retry_ms = 0U;
  uint8_t    print_div     = 0U;

  (void)MotorCan_TryStart();

  for (;;)
  {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(ENCODER_PERIOD_MS));
    uint32_t   now_ms   = HAL_GetTick();
    TickType_t now_tick = xTaskGetTickCount();

    if (!MotorCan_IsStarted() && (now_ms - last_retry_ms) >= CAN_RETRY_PERIOD_MS)
    {
      last_retry_ms = now_ms;
      (void)MotorCan_TryStart();
    }

    int32_t rpm_x10 = MotorActuators_GetRpmX10();
    int32_t tgt_x10 = MotorActuators_GetTargetRpmX10();
    bool    spd_mode = MotorActuators_IsSpeedMode();
    bool    stall    = MotorActuators_IsStallFault();
    static bool stall_prev = false;
    if (stall && !stall_prev)
    {
      UartLog_Printf("[MOTOR_ECU] STALL / ENCODER FAULT: motor cut (release accel to clear)\r\n");
    }
    stall_prev = stall;
    int     out_pct = MotorActuators_GetOutPct();
    int16_t steer   = MotorActuators_GetSteerPermille();
    int     pulse   = MotorActuators_GetPulseUs();
    bool    can_ok  = is_can_link_alive(now_tick);

    if (can_ok && s_ecu_state != ECU_OFF)
    {
      MotorCan_SendFeedback(rpm_x10, out_pct, steer, pulse, spd_mode, tgt_x10, stall);
    }

    uint32_t blink_ms = (out_pct != 0) ? 100U : 500U;
    if ((now_ms - last_led_ms) >= blink_ms)
    {
      last_led_ms = now_ms;
      HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    }

    if (++print_div >= 4U) /* Every 400 ms */
    {
      print_div = 0U;
      long rpm_abs = (long)(abs((int)rpm_x10) / 10);

      UartLog_Printf(
          "[MOTOR_ECU] can=%s ecu=%s en=%u mode=%s | W=%+d(%4dus) | A=%u B=%u spd=%ld‰(PWM %2d%%) | rpm=%ld tgt=%ld | rx(S=%lu W=%lu A=%lu B=%lu)\r\n",
          can_ok ? "OK" : "WAIT",
          can_proto_ecu_state_name((uint8_t)s_ecu_state),
          s_ecu_motor_enable ? 1U : 0U,
          stall ? "STALL" : (spd_mode ? "PI" : "OPEN"),
          (int)steer,
          pulse,
          (unsigned)s_accel_permille,
          (unsigned)s_brake_permille,
          (long)(MotorActuators_GetSpeedX10() / 10),
          out_pct,
          rpm_abs,
          (long)(tgt_x10 / 10),
          (unsigned long)s_rx_stat_cnt,
          (unsigned long)s_rx_wheel_cnt,
          (unsigned long)s_rx_accel_cnt,
          (unsigned long)s_rx_brake_cnt);
    }
  }
}

/* ========================================================================== */
/* ISR Bridge, RTOS Hooks & Startup                                           */
/* ========================================================================== */

void MotorController_UartRxByteFromISR(uint8_t byte)
{
  if (s_uartRxQueue == NULL) return;
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  (void)xQueueSendFromISR(s_uartRxQueue, &byte, &xHigherPriorityTaskWoken);
  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

static void emergency_hardware_halt(void)
{
  taskDISABLE_INTERRUPTS();
  HAL_GPIO_WritePin(GPIOC, MOTOR1_IN1_Pin | MOTOR1_IN2_Pin, GPIO_PIN_RESET);
  TIM4->CCR1 = 0U;
  for (;;) {}
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  (void)pcTaskName;
  emergency_hardware_halt();
}

void vApplicationMallocFailedHook(void)
{
  emergency_hardware_halt();
}

void MotorController_RTOS_InitAndStart(void)
{
  MotorActuators_Init();
  MotorCan_Init();
  UartLog_Init();
  s_uartRxQueue = xQueueCreate(UART_RX_QUEUE_LEN, sizeof(uint8_t));

  __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);

  UartLog_Printf("\r\n=== FreeRTOS Motor/Servo Control ECU (CAN PA11/PA12 @ 500kbps) ===\r\n");
  UartLog_Printf("CAN IDs: 0x050=Status, 0x101=Wheel->Servo, 0x102=Accel->SpeedUp, 0x103=Brake->SpeedDown\r\n");

  (void)xTaskCreate(CanRxDispatchTask,   "CanRx",    256U, NULL, 3U, NULL);
  (void)xTaskCreate(DriveControlTask,    "DriveCtl", 256U, NULL, 3U, NULL);
  (void)xTaskCreate(EncoderFeedbackTask, "EncDiag",  256U, NULL, 2U, NULL);

  vTaskStartScheduler();
}
