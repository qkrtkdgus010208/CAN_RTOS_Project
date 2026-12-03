/**
  ******************************************************************************
  * @file    safety_io.c
  * @brief   Debounced buttons, dual-contact E-Stop monitor, and LED patterns
  ******************************************************************************
  */
#include "safety_io.h"
#include "main.h"

typedef struct
{
  GPIO_TypeDef *port;
  uint16_t      pin;
  bool          raw;
  bool          down;
  uint32_t      changed_ms;
} Button_t;

typedef enum
{
  SW_NORMAL = 0,
  SW_PRESSED,
  SW_FAULT_OPEN,
  SW_FAULT_SHORT
} EstopSwitch_t;

static Button_t s_btn0 = { BTN0_PWR_GPIO_Port, BTN0_PWR_Pin, false, false, 0U };
static Button_t s_btn1 = { BTN1_RUN_GPIO_Port, BTN1_RUN_Pin, false, false, 0U };
static Button_t s_btn2 = { BTN2_ERR_GPIO_Port, BTN2_ERR_Pin, false, false, 0U };

static EstopSwitch_t s_sw_raw    = SW_NORMAL;
static EstopSwitch_t s_sw_stable = SW_NORMAL;
static uint32_t      s_sw_ts_ms  = 0U;

static inline bool pin_is_low(GPIO_TypeDef *port, uint16_t pin)
{
  return HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET;
}

static inline void led_write(GPIO_TypeDef *port, uint16_t pin, bool on)
{
  HAL_GPIO_WritePin(
      port,
      pin,
      (on == (LED_ACTIVE_HIGH != 0)) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void button_init(Button_t *b, uint32_t now_ms)
{
  b->raw        = pin_is_low(b->port, b->pin);
  b->down       = b->raw;
  b->changed_ms = now_ms;
}

static bool button_poll_edge(Button_t *b, uint32_t now_ms)
{
  bool r = pin_is_low(b->port, b->pin);
  if (r != b->raw)
  {
    b->raw        = r;
    b->changed_ms = now_ms;
  }
  if (b->raw != b->down && (now_ms - b->changed_ms) >= DEBOUNCE_MS)
  {
    b->down = b->raw;
    return b->down;
  }
  return false;
}

static EstopSwitch_t estop_read_raw(void)
{
  bool nc = pin_is_low(ESTOP_NC_GPIO_Port, ESTOP_NC_Pin);
  bool no = pin_is_low(ESTOP_NO_GPIO_Port, ESTOP_NO_Pin);

  if ( nc && !no) return SW_NORMAL;
  if (!nc &&  no) return SW_PRESSED;
  if (!nc && !no) return SW_FAULT_OPEN;
  return SW_FAULT_SHORT;
}

static inline bool nc_contact_open(void)
{
  return !pin_is_low(ESTOP_NC_GPIO_Port, ESTOP_NC_Pin);
}

void SafetyIO_Init(uint32_t now_ms)
{
  button_init(&s_btn0, now_ms);
  button_init(&s_btn1, now_ms);
  button_init(&s_btn2, now_ms);
  s_sw_raw    = estop_read_raw();
  s_sw_stable = s_sw_raw;
  s_sw_ts_ms  = now_ms;
}

void SafetyIO_Poll(uint32_t now_ms, SafetyIoEvents_t *events)
{
  EstopSwitch_t cur = estop_read_raw();
  if (cur != s_sw_raw)
  {
    s_sw_raw   = cur;
    s_sw_ts_ms = now_ms;
  }
  if (s_sw_raw != s_sw_stable && (now_ms - s_sw_ts_ms) >= ESTOP_SETTLE_MS)
  {
    s_sw_stable = s_sw_raw;
  }

  if (events != NULL)
  {
    events->btn0_pressed = button_poll_edge(&s_btn0, now_ms);
    events->btn1_pressed = button_poll_edge(&s_btn1, now_ms);
    events->btn2_pressed = button_poll_edge(&s_btn2, now_ms);
  }
}

bool SafetyIO_IsSwitchFault(void)
{
  return (s_sw_stable == SW_FAULT_OPEN) || (s_sw_stable == SW_FAULT_SHORT);
}

bool SafetyIO_IsEstopActive(void)
{
  return nc_contact_open() || (s_sw_stable != SW_NORMAL);
}

bool SafetyIO_IsEstopRawNormal(void)
{
  return estop_read_raw() == SW_NORMAL;
}

void SafetyIO_UpdateLeds(uint32_t now_ms, bool powered, EcuState_t state, bool motor_enable)
{
  bool slow_blink = ((now_ms / 500U) & 1U) == 0U;
  bool fast_blink = ((now_ms / 120U) & 1U) == 0U;

  led_write(LED_RED_GPIO_Port, LED_RED_Pin, powered);
  led_write(
      LED_GREEN_GPIO_Port,
      LED_GREEN_Pin,
      (state == ECU_RUN) || ((state == ECU_WAIT_RESTART) && slow_blink));
  led_write(
      LED_BLUE_GPIO_Port,
      LED_BLUE_Pin,
      SafetyIO_IsSwitchFault()
          ? fast_blink
          : (((state == ECU_ESTOP) || (s_sw_stable == SW_PRESSED)) && slow_blink));
  led_write(LD2_GPIO_Port, LD2_Pin, motor_enable);
}
