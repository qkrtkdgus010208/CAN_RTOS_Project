/**
  ******************************************************************************
  * @file    uart_log.h
  * @brief   Thread-safe lock-free-TX USART2 formatted telemetry logger
  ******************************************************************************
  */
#ifndef UART_LOG_H
#define UART_LOG_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stddef.h>
#include <stdint.h>

void UartLog_Init(void);
void UartLog_Printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void UartLog_WriteBytes(const uint8_t *buf, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* UART_LOG_H */
