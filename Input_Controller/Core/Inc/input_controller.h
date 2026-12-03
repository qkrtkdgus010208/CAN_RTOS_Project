/**
  ******************************************************************************
  * @file    input_controller.h
  * @brief   FreeRTOS Input_Controller:
  *          - Buttons (BTN0/BTN1/BTN2), LEDs (RED/GREEN/BLUE/LD2), E-Stop (NC/NO)
  *          - USB Serial 3-Channel Split Receiver ('W' Wheel, 'A' Accel, 'B' Brake)
  *          - CAN1 Transmitter (PA11=CAN_RX, PA12=CAN_TX @ 500 kbps)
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

/* ===================== User Configuration ===================== */
#define DEBOUNCE_MS                 20U     /* Button debounce time (ms) */
#define ESTOP_SETTLE_MS             30U     /* E-Stop dual-contact settle time (ms) */
#define LED_ACTIVE_HIGH             1       /* 1 = GPIO HIGH turns LED ON */

#define JETSON_LINK_TIMEOUT_MS      500U    /* Cut driving commands if USB silent > 500ms */
#define ECU_STATUS_PERIOD_MS        50U     /* CAN 0x050 heartbeat period (20 Hz) */
#define TELEMETRY_PRINT_PERIOD_MS   400U    /* UART telemetry status period */

/* Optional System channel ('S') command bits (hardware E-Stop always overrides) */
#define SERIAL_SYS_CMD_PWR_ON       0x10U
#define SERIAL_SYS_CMD_PWR_OFF      0x20U
#define SERIAL_SYS_CMD_RESTART      0x40U
/* ============================================================== */

typedef enum
{
  ECU_OFF = 0,          /* Ignition OFF (motor disabled, driving CAN gated) */
  ECU_RUN,              /* Normal driving (motor enabled, W/A/B forwarded to CAN) */
  ECU_ESTOP,            /* Emergency Stop engaged (immediate CAN stop) */
  ECU_WAIT_RESTART,     /* E-Stop released, waiting for BTN1 restart */
  ECU_FAULT             /* E-Stop NC/NO wiring fault */
} EcuState_t;

void       InputController_RTOS_InitAndStart(void);
void       InputController_UartRxByteFromISR(uint8_t byte);

EcuState_t InputController_GetState(void);
bool       InputController_SteeringEnable(void);
bool       InputController_MotorEnable(void);

#ifdef __cplusplus
}
#endif

#endif /* INPUT_CONTROLLER_H */
