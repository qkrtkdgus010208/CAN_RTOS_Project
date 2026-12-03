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
#include <stdint.h>
#include <stdbool.h>

/* ===================== Steering Servo Settings ===================== */
#define SERVO_CENTER_US             1850
#define SERVO_LEFT_US               1280
#define SERVO_RIGHT_US              2280
#define SERVO_ABS_MIN_US            700
#define SERVO_ABS_MAX_US            2300
#define SERVO_SLEW_US               35      /* Max us change per 20 ms tick */
#define SERVO_FINE_US               10      /* ',' / '.' fine trim step (us) */

/* ===================== Rear Drive Motor Settings =================== */
#define MOTOR_PWM_MIN_PERCENT       40      /* Minimum duty to overcome friction */
#define MOTOR_PWM_MAX_PERCENT       80      /* Max duty on 8V supply */

/* Real-car longitudinal pedal dynamics per 20 ms tick (speed_x10: 0 .. 10000)
 * - Holding Accel accelerates toward pedal target speed (up to 100%)
 * - Releasing Accel naturally decelerates via engine brake / drag to 0
 * - Pressing Brake decelerates rapidly (Brake Override) */
#define ACCEL_BASE_X10_PER_TICK     40      /* Base acceleration response */
#define ACCEL_GAIN_X10_PER_TICK     180     /* Full throttle -> 0..100% in ~0.9s */
#define ENGINE_BRAKE_X10_PER_TICK   95      /* Releasing accel -> smooth stop in ~1.5s */
#define BRAKE_DECEL_X10_PER_TICK    550     /* Active brake -> rapid stop in ~0.3s */

#define CAN_WATCHDOG_TIMEOUT_MS     300U    /* Auto-stop if CAN silent > 300 ms */

/* Encoder parameters */
#define ENC_PPR_MOTOR_SHAFT         11
#define GEAR_RATIO_X10              96
#define ENC_COUNTS_PER_REV_X10      (ENC_PPR_MOTOR_SHAFT * 4 * GEAR_RATIO_X10)

#define MOTOR_DIR_INVERT            0

/* =================================================================== */

void MotorController_RTOS_InitAndStart(void);
void MotorController_UartRxByteFromISR(uint8_t byte);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_CONTROLLER_H */
