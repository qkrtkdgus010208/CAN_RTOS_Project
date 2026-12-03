/**
  ******************************************************************************
  * @file    uart_log.c
  * @brief   Thread-safe lock-free-TX USART2 formatted telemetry logger
  ******************************************************************************
  */
#include "uart_log.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>

#define UART_LOG_BUF_SIZE       200U
#define UART_TX_SPIN_GUARD      80000U
#define UART_LOG_MUTEX_WAIT_MS  40U

static SemaphoreHandle_t s_uartTxMutex = NULL;

static void uart_write_raw(const char *buf, int len)
{
  for (int i = 0; i < len; i++)
  {
    uint32_t guard = UART_TX_SPIN_GUARD;
    while (((USART2->SR & USART_SR_TXE) == 0U) && (--guard > 0U)) {}
    USART2->DR = (uint8_t)buf[i];
  }
}

void UartLog_Init(void)
{
  if (s_uartTxMutex == NULL)
  {
    s_uartTxMutex = xSemaphoreCreateMutex();
  }
}

/* Returns false if the mutex could not be taken (caller must drop the write). */
static bool uart_lock(bool *locked)
{
  *locked = false;
  if (s_uartTxMutex != NULL && xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
  {
    if (xSemaphoreTake(s_uartTxMutex, pdMS_TO_TICKS(UART_LOG_MUTEX_WAIT_MS)) != pdTRUE)
    {
      return false;
    }
    *locked = true;
  }
  return true;
}

static void uart_unlock(bool locked)
{
  if (locked)
  {
    xSemaphoreGive(s_uartTxMutex);
  }
}

void UartLog_WriteBytes(const uint8_t *buf, size_t len)
{
  bool locked;
  if (buf == NULL || len == 0U || !uart_lock(&locked))
  {
    return;
  }
  uart_write_raw((const char *)buf, (int)len);
  uart_unlock(locked);
}

void UartLog_Printf(const char *fmt, ...)
{
  static char s_fmt_buf[UART_LOG_BUF_SIZE];
  bool locked;

  if (!uart_lock(&locked))
  {
    return;
  }

  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(s_fmt_buf, sizeof(s_fmt_buf), fmt, ap);
  va_end(ap);

  if (n > 0)
  {
    if (n >= (int)sizeof(s_fmt_buf))
    {
      n = (int)sizeof(s_fmt_buf) - 1;
    }
    uart_write_raw(s_fmt_buf, n);
  }

  uart_unlock(locked);
}
