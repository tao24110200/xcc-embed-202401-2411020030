/**
  ******************************************************************************
  * @file    stm32f4xx_it.c
  * @brief   Interrupt service routines for the UMT experiment.
  ******************************************************************************
  */
#include "main.h"
#include "stm32f4xx_it.h"
#include "dht11.h"

extern UART_HandleTypeDef huart1;
extern TIM_HandleTypeDef  htim6;
extern TIM_HandleTypeDef  htim7;

/* key debounce flags, consumed in main loop (manual: edge IRQ + main-loop debounce) */
volatile uint8_t key_flag_min  = 0u;
volatile uint8_t key_flag_sec  = 0u;
volatile uint8_t key_flag_hour = 0u;

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void USART1_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart1);
}

void TIM6_DAC_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim6);
}

void TIM7_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim7);
}

void EXTI0_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_0) != RESET)
    {
        __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_0);
        key_flag_min = 1u;
    }
}

void EXTI1_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_1) != RESET)
    {
        __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_1);
        key_flag_sec = 1u;
    }
}

void EXTI2_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_2) != RESET)
    {
        __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_2);
        key_flag_hour = 1u;
    }
}

void EXTI15_10_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_13) != RESET)
    {
        __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_13);
        DHT11_EXTI_Callback(GPIO_PIN_13);
    }
}
