/**
  ******************************************************************************
  * @file    motor_can.h
  * @brief   bxCAN 500 kbps receiver queue and 0x200 feedback TX for Motor_Controller
  ******************************************************************************
  */
#ifndef MOTOR_CAN_H
#define MOTOR_CAN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "can_proto.h"
#include "FreeRTOS.h"
#include <stdbool.h>
#include <stdint.h>

void MotorCan_Init(void);
bool MotorCan_TryStart(void);
bool MotorCan_IsStarted(void);
bool MotorCan_Receive(CanMsg_t *out, TickType_t wait_ticks);
void MotorCan_SendFeedback(int32_t rpm_x10, int out_pct, int16_t steer_permille, int pulse_us,
                           bool speed_mode, int32_t target_rpm_x10, bool stall_fault);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_CAN_H */
