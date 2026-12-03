/**
  ******************************************************************************
  * @file    can_proto.h
  * @brief   Shared USB 3-Channel Split & STM32-to-STM32 CAN Protocol Definitions
  ******************************************************************************
  */
#ifndef CAN_PROTO_H
#define CAN_PROTO_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ============================================================================
 * 1. USB Serial 3-Channel Split Protocol (Jetson -> Input STM32, 115200 8N1)
 *    6 bytes per frame: [0xAA] [channel] [val_lo] [val_hi] [seq] [checksum]
 * ============================================================================ */
#define SERIAL_SOF_BYTE             0xAAU
#define SERIAL_CHECKSUM_SALT        0x5AU
#define SERIAL_PACKET_SIZE          6U

#define SERIAL_CH_WHEEL             ((uint8_t)'W')  /* -1000 .. +1000 */
#define SERIAL_CH_ACCEL             ((uint8_t)'A')  /*     0 ..  1000 */
#define SERIAL_CH_BRAKE             ((uint8_t)'B')  /*     0 ..  1000 */
#define SERIAL_CH_SYSTEM            ((uint8_t)'S')  /* bit0=conn, bit1=estop */

#define SERIAL_SYS_WHEEL_CONNECTED  0x01U
#define SERIAL_SYS_JETSON_ESTOP     0x02U

/* ============================================================================
 * 2. CAN Bus Protocol (Input STM32 <-> Motor STM32, 500 kbps, PA11/PA12)
 *    Standard 11-bit IDs (Lower ID = Higher Hardware Arbitration Priority)
 * ============================================================================ */
#define CAN_ID_ECU_STATUS           0x050U  /* DLC=4: ECU State & Motor Enable */
#define CAN_ID_WHEEL_STEER          0x101U  /* DLC=4: Wheel Steering (-1000..+1000) */
#define CAN_ID_PEDAL_ACCEL          0x102U  /* DLC=4: Accel Pedal    (0..1000) */
#define CAN_ID_PEDAL_BRAKE          0x103U  /* DLC=4: Brake Pedal    (0..1000) */
#define CAN_ID_MOTOR_FEEDBACK       0x200U  /* DLC=6: Motor -> Input Feedback */

#define ECU_FLAG_JETSON_LINK_OK     0x01U
#define ECU_FLAG_HW_ESTOP_ACTIVE    0x02U
#define ECU_FLAG_JETSON_ESTOP       0x04U

typedef struct __attribute__((packed))
{
  uint8_t ecu_state;      /* 0=OFF, 1=RUN, 2=ESTOP, 3=WAIT_RESTART, 4=FAULT */
  uint8_t motor_enable;   /* 1 = RUN & safe, 0 = cut motor immediately */
  uint8_t flags;          /* ECU_FLAG_* bitmask */
  uint8_t alive_cnt;      /* Rolling counter 0..255 */
} CanEcuStatusPayload_t;  /* 4 bytes */

typedef struct __attribute__((packed))
{
  int16_t steer_permille; /* -1000 (left) .. 0 (center) .. +1000 (right) */
  uint8_t flags;          /* bit0: motor_enable */
  uint8_t seq;            /* Rolling sequence 0..255 */
} CanWheelPayload_t;      /* 4 bytes */

typedef struct __attribute__((packed))
{
  uint16_t accel_permille; /* 0 .. 1000 */
  uint8_t  flags;          /* bit0: motor_enable */
  uint8_t  seq;            /* Rolling sequence 0..255 */
} CanAccelPayload_t;       /* 4 bytes */

typedef struct __attribute__((packed))
{
  uint16_t brake_permille; /* 0 .. 1000 */
  uint8_t  flags;          /* bit0: emergency forced brake */
  uint8_t  seq;            /* Rolling sequence 0..255 */
} CanBrakePayload_t;       /* 4 bytes */

typedef struct __attribute__((packed))
{
  int16_t  rpm_x10;        /* Measured encoder RPM * 10 */
  int8_t   pwm_pct;        /* Applied motor PWM duty % */
  int8_t   steer_pct;      /* Current steering -100..+100% */
  uint16_t servo_us;       /* Current servo pulse width in us */
} CanMotorFeedbackPayload_t; /* 6 bytes */

typedef struct
{
  uint16_t std_id;
  uint8_t  dlc;
  uint8_t  data[8];
} CanMsg_t;

#ifdef __cplusplus
}
#endif

#endif /* CAN_PROTO_H */
