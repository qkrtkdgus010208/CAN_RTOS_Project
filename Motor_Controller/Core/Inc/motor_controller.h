/**
  ******************************************************************************
  * @file    motor_controller.h
  * @brief   FreeRTOS CAN-Controlled Servo Steering & Rear Motor Drive (Motor_Controller)
  *
  *  [Pin Summary] (NUCLEO-F103RB)
  *   CAN_RX / CAN_TX <- PA11 / PA12 (500 kbps, to Input_Controller)
  *   Servo PWM       <- PA6  (D12, TIM3_CH1, 50 Hz)
  *   L298N ENA       <- PB6  (D10, TIM4_CH1, PWM 2 kHz)
  *   L298N IN1 / IN2 <- PC0 (A5) / PC1 (A4)
  *   Encoder A / B   -> PA0 (A0) / PA1 (A1) (TIM2)
  ******************************************************************************
  */
#ifndef MOTOR_CONTROLLER_H
#define MOTOR_CONTROLLER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "can_proto.h"
#include "motor_actuators.h"
#include <stdint.h>

#define CAN_WATCHDOG_TIMEOUT_MS     300U    /* Auto-stop if CAN silent > 300 ms */

void MotorController_RTOS_InitAndStart(void);
void MotorController_UartRxByteFromISR(uint8_t byte);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_CONTROLLER_H */
