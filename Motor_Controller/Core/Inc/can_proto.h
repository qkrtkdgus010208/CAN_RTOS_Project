/**
  ******************************************************************************
  * @file    can_proto.h
  * @brief   Shared USB 3-Channel Split & STM32-to-STM32 CAN Protocol Definitions
  *          (Kept identical between Input_Controller and Motor_Controller)
  ******************************************************************************
  */
#ifndef CAN_PROTO_H
#define CAN_PROTO_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ============================================================================
 * 1. USB Serial 3-Channel Split Protocol (Jetson -> Input_Controller, 115200 8N1)
 *    6 bytes per frame: [0xAA] [channel] [val_lo] [val_hi] [seq] [checksum]
 * ============================================================================ */
#define SERIAL_SOF_BYTE             0xAAU
#define SERIAL_CHECKSUM_SALT        0x5AU
#define SERIAL_PACKET_SIZE          6U

#define SERIAL_CH_WHEEL             ((uint8_t)'W')  /* -1000 .. +1000 */
#define SERIAL_CH_ACCEL             ((uint8_t)'A')  /*     0 ..  1000 */
#define SERIAL_CH_BRAKE             ((uint8_t)'B')  /*     0 ..  1000 */
#define SERIAL_CH_SYSTEM            ((uint8_t)'S')  /* status flags & commands */

#define SERIAL_SYS_WHEEL_CONNECTED  0x01U
#define SERIAL_SYS_JETSON_ESTOP     0x02U
#define SERIAL_SYS_SPEED_MODE_REQ   0x04U  /* level: driver requests closed-loop speed mode */
#define SERIAL_SYS_CMD_PWR_ON       0x10U
#define SERIAL_SYS_CMD_PWR_OFF      0x20U
#define SERIAL_SYS_CMD_RESTART      0x40U
#define SERIAL_SYS_CMD_MASK         (SERIAL_SYS_CMD_PWR_ON | SERIAL_SYS_CMD_PWR_OFF | SERIAL_SYS_CMD_RESTART)

/* ----------------------------------------------------------------------------
 * 1b. Binary Telemetry (Input_Controller -> Jetson, same 6-byte frame layout)
 *     [0xAA] ['T'] [val_lo] [val_hi] [field_id] [checksum]
 *     Byte 4 carries the field ID instead of a sequence counter. One telemetry
 *     cycle sends every field in ascending ID order; TLM_FIELD_ECU is always
 *     last and commits the snapshot. Interleaved with ASCII log lines, which
 *     never contain 0xAA.
 * -------------------------------------------------------------------------- */
#define SERIAL_CH_TELEMETRY         ((uint8_t)'T')  /* STM32 -> Jetson only */

#define TLM_FIELD_RPM_X10           0U  /* int16: encoder output-shaft RPM * 10 (signed) */
#define TLM_FIELD_PWM_PCT           1U  /* int16: applied motor PWM % (-100..+100) */
#define TLM_FIELD_STEER             2U  /* int16: applied steering permille */
#define TLM_FIELD_ACCEL             3U  /* int16: applied accel permille (after gating) */
#define TLM_FIELD_BRAKE             4U  /* int16: applied brake permille (after gating) */
#define TLM_FIELD_TARGET_RPM_X10    5U  /* int16: closed-loop target RPM * 10 (0 in open loop) */
#define TLM_FIELD_ECU               6U  /* lo = EcuState_t, hi = TLM_FLAG_* (always last) */
#define TLM_FIELD_COUNT             7U

#define TLM_FLAG_MOTOR_ENABLE       0x01U
#define TLM_FLAG_MOTOR_FB_FRESH     0x02U
#define TLM_FLAG_HW_ESTOP           0x04U
#define TLM_FLAG_JETSON_ESTOP       0x08U
#define TLM_FLAG_SPEED_MODE         0x10U  /* Motor_Controller reports closed-loop mode active */
#define TLM_FLAG_STALL_FAULT        0x20U  /* Motor_Controller cut the motor: stall / encoder fault */

/* ============================================================================
 * 2. CAN Bus Protocol (Input_Controller <-> Motor_Controller, 500 kbps, PA11/PA12)
 *    Standard 11-bit IDs (Lower ID = Higher Hardware Arbitration Priority)
 * ============================================================================ */
/* Lower ID wins arbitration: safety state > stop > direction > go > monitoring */
#define CAN_ID_ECU_STATUS           0x050U  /* DLC=4: ECU State & Motor Enable */
#define CAN_ID_PEDAL_BRAKE          0x101U  /* DLC=4: Brake Pedal    (0..1000) */
#define CAN_ID_WHEEL_STEER          0x102U  /* DLC=4: Wheel Steering (-1000..+1000) */
#define CAN_ID_PEDAL_ACCEL          0x103U  /* DLC=4: Accel Pedal    (0..1000) */
#define CAN_ID_MOTOR_FEEDBACK       0x200U  /* DLC=8: Motor -> Input Feedback */

#define ECU_FLAG_JETSON_LINK_OK     0x01U
#define ECU_FLAG_HW_ESTOP_ACTIVE    0x02U
#define ECU_FLAG_JETSON_ESTOP       0x04U
#define ECU_FLAG_SPEED_MODE         0x08U  /* Closed-loop speed mode granted (switch only at standstill) */

#define CAN_CTRL_FLAG_MOTOR_ENABLE  0x01U
#define CAN_BRAKE_FLAG_EMERGENCY    0x01U
#define MOTOR_FB_FLAG_SPEED_MODE    0x01U  /* 0x200 flags: closed-loop speed control active */
#define MOTOR_FB_FLAG_STALL_FAULT   0x02U  /* 0x200 flags: stall / encoder fault latched, motor cut */

typedef enum
{
  ECU_OFF = 0,          /* Ignition OFF (all CAN comms halted, actuators locked) */
  ECU_RUN,              /* Normal driving (CAN + Wheel + Accel/Brake active) */
  ECU_ESTOP,            /* Emergency Stop engaged (motor cut, steering active) */
  ECU_WAIT_RESTART,     /* E-Stop released, waiting for BTN1 restart */
  ECU_FAULT,            /* E-Stop NC/NO wiring fault */
  ECU_STATE_COUNT
} EcuState_t;

typedef struct __attribute__((packed))
{
  uint8_t ecu_state;        /* EcuState_t */
  uint8_t motor_enable;     /* 1 = RUN & safe, 0 = cut motor immediately */
  uint8_t flags;            /* ECU_FLAG_* bitmask */
  uint8_t alive_cnt;        /* Rolling counter 0..255 */
} CanEcuStatusPayload_t;    /* 4 bytes */

typedef struct __attribute__((packed))
{
  int16_t steer_permille;   /* -1000 (left) .. 0 (center) .. +1000 (right) */
  uint8_t flags;            /* bit0: CAN_CTRL_FLAG_MOTOR_ENABLE */
  uint8_t seq;              /* Rolling sequence 0..255 */
} CanWheelPayload_t;        /* 4 bytes */

typedef struct __attribute__((packed))
{
  uint16_t accel_permille;  /* 0 .. 1000 */
  uint8_t  flags;           /* bit0: CAN_CTRL_FLAG_MOTOR_ENABLE */
  uint8_t  seq;             /* Rolling sequence 0..255 */
} CanAccelPayload_t;        /* 4 bytes */

typedef struct __attribute__((packed))
{
  uint16_t brake_permille;  /* 0 .. 1000 */
  uint8_t  flags;           /* bit0: CAN_BRAKE_FLAG_EMERGENCY */
  uint8_t  seq;             /* Rolling sequence 0..255 */
} CanBrakePayload_t;        /* 4 bytes */

typedef struct __attribute__((packed))
{
  int16_t  rpm_x10;         /* Measured encoder RPM * 10 */
  int8_t   pwm_pct;         /* Applied motor PWM duty % */
  int8_t   steer_pct;       /* Current steering -100..+100% */
  uint16_t servo_us;        /* Current servo pulse width in us */
  uint8_t  flags;           /* MOTOR_FB_FLAG_* bitmask */
  uint8_t  target_rpm_div2; /* Closed-loop target RPM / 2 (0..510), 0 in open loop */
} CanMotorFeedbackPayload_t; /* 8 bytes */

typedef struct
{
  uint16_t std_id;
  uint8_t  dlc;
  uint8_t  data[8];
} CanMsg_t;

static inline uint8_t can_proto_serial_checksum(const uint8_t frame[SERIAL_PACKET_SIZE])
{
  return (uint8_t)(frame[0] ^ frame[1] ^ frame[2] ^ frame[3] ^ frame[4] ^ SERIAL_CHECKSUM_SALT);
}

static inline const char *can_proto_ecu_state_name(uint8_t state)
{
  static const char * const k_names[ECU_STATE_COUNT] = {
    "OFF", "RUN", "E-STOP", "WAIT_RESTART", "FAULT"
  };
  return (state < (uint8_t)ECU_STATE_COUNT) ? k_names[state] : "UNK";
}

#ifdef __cplusplus
}
#endif

#endif /* CAN_PROTO_H */
