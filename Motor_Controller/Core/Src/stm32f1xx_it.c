/**
  ******************************************************************************
  * @file    stm32f1xx_it.c
  * @brief   Interrupt Service Routines for Motor/Servo Control ECU (FreeRTOS)
  ******************************************************************************
  */
#include "main.h"
#include "stm32f1xx_it.h"
#include "motor_controller.h"
#include "FreeRTOS.h"
#include "task.h"

extern CAN_HandleTypeDef  hcan1;
extern UART_HandleTypeDef huart2;
extern void xPortSysTickHandler(void);

void NMI_Handler(void)
{
  while (1) {}
}

void HardFault_Handler(void)
{
  /* Safe motor cutoff on fault */
  HAL_GPIO_WritePin(GPIOC, MOTOR1_IN1_Pin | MOTOR1_IN2_Pin, GPIO_PIN_RESET);
  TIM4->CCR1 = 0U;
  while (1) {}
}

void MemManage_Handler(void)
{
  HAL_GPIO_WritePin(GPIOC, MOTOR1_IN1_Pin | MOTOR1_IN2_Pin, GPIO_PIN_RESET);
  TIM4->CCR1 = 0U;
  while (1) {}
}

void BusFault_Handler(void)
{
  HAL_GPIO_WritePin(GPIOC, MOTOR1_IN1_Pin | MOTOR1_IN2_Pin, GPIO_PIN_RESET);
  TIM4->CCR1 = 0U;
  while (1) {}
}

void UsageFault_Handler(void)
{
  HAL_GPIO_WritePin(GPIOC, MOTOR1_IN1_Pin | MOTOR1_IN2_Pin, GPIO_PIN_RESET);
  TIM4->CCR1 = 0U;
  while (1) {}
}

void DebugMon_Handler(void)
{
}

void SysTick_Handler(void)
{
  HAL_IncTick();
  if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
  {
    xPortSysTickHandler();
  }
}

void USB_HP_CAN1_TX_IRQHandler(void)
{
  HAL_CAN_IRQHandler(&hcan1);
}

void USB_LP_CAN1_RX0_IRQHandler(void)
{
  HAL_CAN_IRQHandler(&hcan1);
}

void USART2_IRQHandler(void)
{
  uint32_t sr = USART2->SR;
  if ((sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) != 0U)
  {
    uint8_t b = (uint8_t)(USART2->DR & 0xFFU);
    if (((sr & USART_SR_RXNE) != 0U) && ((sr & (USART_SR_FE | USART_SR_NE)) == 0U))
    {
      MotorController_UartRxByteFromISR(b);
    }
  }
}
