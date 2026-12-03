/**
  ******************************************************************************
  * @file    motor_actuators.c
  * @brief   Steering servo slew control, L298N pedal physics, and TIM2 encoder
  ******************************************************************************
  */
#include "motor_actuators.h"
#include "main.h"

#include <stdlib.h>

extern TIM_HandleTypeDef htim2;  /* Encoder */
extern TIM_HandleTypeDef htim3;  /* Servo 50Hz */
extern TIM_HandleTypeDef htim4;  /* Motor PWM 2kHz */

#define PWM_ARR                 999

static volatile int16_t s_steer_permille = 0;
static volatile int     s_trim_offset_us = 0;
static volatile int     s_target_us      = SERVO_CENTER_US;
static volatile int     s_pulse_us       = SERVO_CENTER_US;

static volatile int32_t s_speed_x10      = 0;   /* 0 .. 10000 (0..100.0%) */
static volatile int     s_out_pct        = 0;   /* Applied PWM % */
static volatile int32_t s_rpm_x10        = 0;
static uint16_t         s_last_enc_cnt   = 0U;

static inline int clampi(int v, int lo, int hi)
{
  return (v < lo) ? lo : (v > hi) ? hi : v;
}

static inline int approach(int now, int target, int step)
{
  if (now < target) return (now + step > target) ? target : now + step;
  if (now > target) return (now - step < target) ? target : now - step;
  return now;
}

static void servo_hw_write(int pulse_us)
{
  int clamped = clampi(pulse_us, SERVO_ABS_MIN_US, SERVO_ABS_MAX_US);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, (uint32_t)clamped);
}

static int compute_servo_us(int steer_permille, int trim_us)
{
  int sp  = clampi(steer_permille, -1000, 1000);
  int end = (sp < 0) ? SERVO_LEFT_US : SERVO_RIGHT_US;
  int us  = SERVO_CENTER_US + ((end - SERVO_CENTER_US) * abs(sp)) / 1000 + trim_us;
  return clampi(us, SERVO_ABS_MIN_US, SERVO_ABS_MAX_US);
}

static void motor_hw_write(int pct)
{
  int clamped  = clampi(pct, -100, 100);
  uint32_t ccr = (uint32_t)abs(clamped) * (PWM_ARR + 1U) / 100U;
  int dir      = MOTOR_DIR_INVERT ? -clamped : clamped;

  HAL_GPIO_WritePin(
      MOTOR1_IN1_GPIO_Port, MOTOR1_IN1_Pin, (dir > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(
      MOTOR1_IN2_GPIO_Port, MOTOR1_IN2_Pin, (dir < 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, ccr);
}

static int speed_permille_to_pwm_pct(int speed_permille)
{
  if (speed_permille < 15) return 0;
  int span = MOTOR_PWM_MAX_PERCENT - MOTOR_PWM_MIN_PERCENT;
  int pct  = MOTOR_PWM_MIN_PERCENT + (span * (speed_permille - 15)) / 985;
  return clampi(pct, MOTOR_PWM_MIN_PERCENT, MOTOR_PWM_MAX_PERCENT);
}

static int ramp_motor(int out, int target)
{
  if (out == target) return out;
  if (out == 0)
  {
    return (target > 0) ? MOTOR_PWM_MIN_PERCENT : -MOTOR_PWM_MIN_PERCENT;
  }

  int sign = (out > 0) ? 1 : -1;
  int mag  = abs(out);
  int goal = (target * sign > 0) ? abs(target) : 0;

  mag = approach(mag, goal, MOTOR_RAMP_STEP_PCT);
  if (mag < MOTOR_PWM_MIN_PERCENT) mag = 0;
  return sign * mag;
}

void MotorActuators_Init(void)
{
  MotorActuators_ImmediateStop();
  s_steer_permille = 0;
  s_trim_offset_us = 0;
  s_pulse_us       = SERVO_CENTER_US;
  s_target_us      = SERVO_CENTER_US;
  servo_hw_write(SERVO_CENTER_US);

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  s_last_enc_cnt = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
}

void MotorActuators_ImmediateStop(void)
{
  s_speed_x10 = 0;
  s_out_pct   = 0;
  motor_hw_write(0);
}

void MotorActuators_SetSteeringTarget(int16_t steer_permille)
{
  int sp = clampi((int)steer_permille, -1000, 1000);
  s_steer_permille = (int16_t)sp;
  s_target_us      = compute_servo_us(sp, s_trim_offset_us);
}

void MotorActuators_HoldSteering(void)
{
  s_target_us = s_pulse_us;
}

void MotorActuators_AdjustTrim(int delta_us, bool apply_now)
{
  s_trim_offset_us = clampi(s_trim_offset_us + delta_us, -SERVO_TRIM_LIMIT_US, SERVO_TRIM_LIMIT_US);
  if (apply_now)
  {
    s_target_us = compute_servo_us(s_steer_permille, s_trim_offset_us);
  }
}

void MotorActuators_ResetTrim(bool apply_now)
{
  s_trim_offset_us = 0;
  if (apply_now)
  {
    s_target_us = compute_servo_us(s_steer_permille, 0);
  }
}

void MotorActuators_StepDrive(uint16_t accel_permille, uint16_t brake_permille)
{
  int32_t spd   = s_speed_x10;
  int32_t accel = (int32_t)accel_permille;
  int32_t brake = (int32_t)brake_permille;

  if (brake >= 20)
  {
    /* Active braking: engine brake + proportional brake force (Brake Override) */
    int32_t dec = ENGINE_BRAKE_X10_PER_TICK + (BRAKE_DECEL_X10_PER_TICK * brake) / 1000;
    if (brake >= 850) dec += BRAKE_DECEL_X10_PER_TICK;
    spd = (spd > dec) ? (spd - dec) : 0;
  }
  else
  {
    int32_t target_x10 = (accel >= 20) ? (accel * 10) : 0;

    if (spd < target_x10)
    {
      int32_t inc = ACCEL_BASE_X10_PER_TICK + (ACCEL_GAIN_X10_PER_TICK * accel) / 1000;
      spd += inc;
      if (spd > target_x10) spd = target_x10;
    }
    else if (spd > target_x10)
    {
      int32_t dec = ENGINE_BRAKE_X10_PER_TICK + (spd / ENGINE_DRAG_DIVISOR);
      spd -= dec;
      if (spd < target_x10) spd = target_x10;
    }
  }

  if (spd < 0)     spd = 0;
  if (spd > 10000) spd = 10000;

  s_speed_x10    = spd;
  int target_pct = speed_permille_to_pwm_pct((int)(spd / 10));
  s_out_pct      = ramp_motor(s_out_pct, target_pct);
  motor_hw_write(s_out_pct);
}

void MotorActuators_StepServo(void)
{
  s_pulse_us = approach(s_pulse_us, s_target_us, SERVO_SLEW_US);
  servo_hw_write(s_pulse_us);
}

void MotorActuators_SampleEncoder(uint32_t dt_ms)
{
  if (dt_ms == 0U) return;
  uint16_t c = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
  int32_t  d = (int16_t)(uint16_t)(c - s_last_enc_cnt);
  s_last_enc_cnt = c;
  s_rpm_x10 = (int32_t)((int64_t)d * 6000000LL / ((int64_t)dt_ms * ENC_COUNTS_PER_REV_X10));
}

int16_t MotorActuators_GetSteerPermille(void) { return s_steer_permille; }
int     MotorActuators_GetPulseUs(void)       { return s_pulse_us; }
int32_t MotorActuators_GetSpeedX10(void)      { return s_speed_x10; }
int     MotorActuators_GetOutPct(void)        { return s_out_pct; }
int32_t MotorActuators_GetRpmX10(void)        { return s_rpm_x10; }
