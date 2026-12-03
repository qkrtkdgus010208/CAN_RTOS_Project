/**
  ******************************************************************************
  * @file    can_bus.h
  * @brief   bxCAN 500 kbps transport, TX queue, and protocol builders for Input_Controller
  ******************************************************************************
  */
#ifndef CAN_BUS_H
#define CAN_BUS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "can_proto.h"
#include "FreeRTOS.h"
#include <stdbool.h>
#include <stdint.h>

#define MOTOR_FB_FRESH_TIMEOUT_MS   300U    /* 0x200 arrives every 100 ms; 3 missed = stale */

void CanBus_Init(void);
bool CanBus_TryStart(void);
void CanBus_FlushTxQueue(void);
void CanBus_ProcessNextTx(TickType_t wait_ticks, bool abort_if_idle);

void CanBus_SendEcuStatus(
    EcuState_t state,
    bool motor_enable,
    uint8_t flags,
    uint8_t alive_cnt,
    bool urgent);
void CanBus_SendWheel(int16_t steer_permille, bool motor_enable, uint8_t seq);
void CanBus_SendAccel(uint16_t accel_permille, bool motor_enable, uint8_t seq, bool urgent);
void CanBus_SendBrake(uint16_t brake_permille, uint8_t seq, bool emergency_forced);

void CanBus_GetMotorFeedback(CanMotorFeedbackPayload_t *out);
void CanBus_ResetMotorFeedback(void);
bool CanBus_IsMotorFeedbackFresh(TickType_t now_tick);  /* 0x200 seen within MOTOR_FB_FRESH_TIMEOUT_MS */
void CanBus_GetStats(uint32_t *ack_cnt, uint32_t *noack_cnt);

#ifdef __cplusplus
}
#endif

#endif /* CAN_BUS_H */
