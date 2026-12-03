/**
  ******************************************************************************
  * @file    motor_actuators.h
  * @brief   Steering servo (TIM3), rear L298N drive motor (TIM4), longitudinal
  *          pedal dynamics, and TIM2 quadrature encoder RPM measurement
  ******************************************************************************
  */
#ifndef MOTOR_ACTUATORS_H
#define MOTOR_ACTUATORS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/* ===================== Steering Servo Settings ===================== */
#define SERVO_CENTER_US             1850
#define SERVO_LEFT_US               1280
#define SERVO_RIGHT_US              2280
#define SERVO_ABS_MIN_US            700
#define SERVO_ABS_MAX_US            2300
#define SERVO_SLEW_US               35      /* Max us change per 20 ms tick */
#define SERVO_FINE_US               10      /* ',' / '.' fine trim step (us) */
#define SERVO_TRIM_LIMIT_US         300

/* ===================== Rear Drive Motor Settings =================== */
#define MOTOR_PWM_MIN_PERCENT       40      /* Minimum duty to overcome friction */
#define MOTOR_PWM_MAX_PERCENT       80      /* Max duty on 8V supply */
#define MOTOR_RAMP_STEP_PCT         2       /* Smooth PWM slew per 20 ms tick */

/* Real-car longitudinal pedal dynamics per 20 ms tick (speed_x10: 0 .. 10000) */
#define ACCEL_BASE_X10_PER_TICK     12      /* Gentle initial acceleration response */
#define ACCEL_GAIN_X10_PER_TICK     55      /* Full throttle -> 0..100% in ~3.0s */
#define ENGINE_BRAKE_X10_PER_TICK   28      /* Releasing accel -> coast stop in ~5.0s */
#define ENGINE_DRAG_DIVISOR         350     /* Speed-proportional coasting drag */
#define BRAKE_DECEL_X10_PER_TICK    260     /* Active brake -> proportional stop (~0.4s full) */

/* Encoder parameters */
#define ENC_PPR_MOTOR_SHAFT         11
#define GEAR_RATIO_X10              96
#define ENC_COUNTS_PER_REV_X10      (ENC_PPR_MOTOR_SHAFT * 4 * GEAR_RATIO_X10)

#define MOTOR_DIR_INVERT            0

void    MotorActuators_Init(void);
void    MotorActuators_ImmediateStop(void);

void    MotorActuators_SetSteeringTarget(int16_t steer_permille);
void    MotorActuators_HoldSteering(void);
void    MotorActuators_AdjustTrim(int delta_us, bool apply_now);
void    MotorActuators_ResetTrim(bool apply_now);

void    MotorActuators_StepDrive(uint16_t accel_permille, uint16_t brake_permille);
void    MotorActuators_StepServo(void);
void    MotorActuators_SampleEncoder(uint32_t dt_ms);

int16_t MotorActuators_GetSteerPermille(void);
int     MotorActuators_GetPulseUs(void);
int32_t MotorActuators_GetSpeedX10(void);
int     MotorActuators_GetOutPct(void);
int32_t MotorActuators_GetRpmX10(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_ACTUATORS_H */
