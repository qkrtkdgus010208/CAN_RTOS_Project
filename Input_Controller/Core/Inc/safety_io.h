/**
  ******************************************************************************
  * @file    safety_io.h
  * @brief   Physical buttons (BTN0/BTN1/BTN2), dual-contact E-Stop (NC/NO),
  *          and status LED indicator driver for Input_Controller
  ******************************************************************************
  */
#ifndef SAFETY_IO_H
#define SAFETY_IO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "can_proto.h"
#include <stdbool.h>
#include <stdint.h>

#define DEBOUNCE_MS                 20U     /* Button debounce time (ms) */
#define ESTOP_SETTLE_MS             30U     /* E-Stop dual-contact settle time (ms) */
#define LED_ACTIVE_HIGH             1       /* 1 = GPIO HIGH turns LED ON */

typedef struct
{
  bool btn0_pressed;  /* Power / Ignition toggle */
  bool btn1_pressed;  /* Restart after E-Stop release */
  bool btn2_pressed;  /* Diagnostic / Error button */
} SafetyIoEvents_t;

void SafetyIO_Init(uint32_t now_ms);
void SafetyIO_Poll(uint32_t now_ms, SafetyIoEvents_t *events);

bool SafetyIO_IsEstopActive(void);
bool SafetyIO_IsEstopRawNormal(void);
bool SafetyIO_IsSwitchFault(void);

void SafetyIO_UpdateLeds(uint32_t now_ms, bool powered, EcuState_t state, bool motor_enable);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_IO_H */
