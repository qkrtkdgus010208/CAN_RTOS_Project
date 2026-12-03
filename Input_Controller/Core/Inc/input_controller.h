/**
  ******************************************************************************
  * @file    input_controller.h
  * @brief   FreeRTOS Input_Controller RTOS Coordinator:
  *          - Safety state machine (OFF / RUN / E-STOP / WAIT_RESTART / FAULT)
  *          - USB Serial 3-Channel Split Receiver ('W' Wheel, 'A' Accel, 'B' Brake, 'S' Sys)
  *          - Ignition-gated CAN1 Transmitter (PA11=CAN_RX, PA12=CAN_TX @ 500 kbps)
  *            * Ignition OFF (ECU_OFF): All CAN communication halted
  *            * Wheel (0x101): Forwarded only when ignition is ON (ECU != OFF)
  *            * Accel/Brake (0x102/0x103): Gated by ECU_RUN state
  ******************************************************************************
  */
#ifndef INPUT_CONTROLLER_H
#define INPUT_CONTROLLER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "can_proto.h"
#include <stdbool.h>
#include <stdint.h>

/* ===================== Timing Configuration ===================== */
#define JETSON_LINK_TIMEOUT_MS      500U    /* Cut driving commands if USB silent > 500ms */
#define ECU_STATUS_PERIOD_MS        50U     /* CAN 0x050 heartbeat period (20 Hz) */
#define TELEMETRY_BIN_PERIOD_MS     50U     /* UART binary 'T' telemetry period (20 Hz) */
#define TELEMETRY_PRINT_PERIOD_MS   400U    /* UART text status line period (multiple of BIN) */
/* ================================================================ */

void       InputController_RTOS_InitAndStart(void);
void       InputController_UartRxByteFromISR(uint8_t byte);

EcuState_t InputController_GetState(void);
bool       InputController_SteeringEnable(void);
bool       InputController_MotorEnable(void);

#ifdef __cplusplus
}
#endif

#endif /* INPUT_CONTROLLER_H */
