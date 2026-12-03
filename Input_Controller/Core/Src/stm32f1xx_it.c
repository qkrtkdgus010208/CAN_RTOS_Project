/**
  ******************************************************************************
  * @file    stm32f1xx_it.c
  * @brief   Interrupt Service Routines for Input Control ECU (FreeRTOS + CAN + UART)
  ******************************************************************************
  */
#include "main.h"
#include "stm32f1xx_it.h"
#include "input_controller.h"
#include "FreeRTOS.h"
#include "task.h"

extern CAN_HandleTypeDef hcan1;
extern UART_HandleTypeDef huart2;
extern void xPortSysTickHandler(void);

void NMI_Handler(void)
{
  while (1) {}
}

void HardFault_Handler(void)
{
  while (1) {}
}

void MemManage_Handler(void)
{
  while (1) {}
}

void BusFault_Handler(void)
{
  while (1) {}
}

void UsageFault_Handler(void)
{
  while (1) {}
}

void DebugMon_Handler(void)
{
}

/**
  * @brief System tick timer: drives both STM32 HAL tick and FreeRTOS scheduler.
  */
void SysTick_Handler(void)
{
  HAL_IncTick();
  if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
  {
    xPortSysTickHandler();
  }
}

/**
  * @brief CAN1 TX mailbox empty interrupt (tracks physical CAN ACK completion).
  */
void USB_HP_CAN1_TX_IRQHandler(void)
{
  HAL_CAN_IRQHandler(&hcan1);
}

/**
  * @brief CAN1 RX FIFO 0 message pending interrupt.
  */
void USB_LP_CAN1_RX0_IRQHandler(void)
{
  HAL_CAN_IRQHandler(&hcan1);
}

/**
  * @brief Lock-free USART2 RXNE/ORE interrupt handler (avoids HAL_UART Lock race).
  */
void USART2_IRQHandler(void)
{
  uint32_t sr = USART2->SR;
  if ((sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) != 0U)
  {
    uint8_t b = (uint8_t)(USART2->DR & 0xFFU);
    if ((sr & (USART_SR_RXNE)) != 0U && (sr & (USART_SR_FE | USART_SR_NE)) == 0U)
    {
      InputController_UartRxByteFromISR(b);
    }
  }
}
