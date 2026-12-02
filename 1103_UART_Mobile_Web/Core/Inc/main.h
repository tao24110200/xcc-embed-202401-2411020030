/**
  ******************************************************************************
  * @file    main.h
  * @brief   Header for main module. USART Clock + DHT11 Monitor (UMT experiment).
  *          Target: STM32F407ZET6, HSE 8MHz -> SYSCLK 168MHz, HAL.
  ******************************************************************************
  */
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

/* ---------------- UART receive queue (interrupt -> main loop) ---------------- */
#define UART_RX_QUEUE_SIZE   128u
#define UART_RX_QUEUE_MASK   (UART_RX_QUEUE_SIZE - 1u)   /* usable bytes = 127 */

/* ---------------- UART transmit queue (non-blocking line output) ------------ */
#define UART_TX_QUEUE_SIZE   512u
#define UART_TX_QUEUE_MASK   (UART_TX_QUEUE_SIZE - 1u)
#define UART_TX_CHUNK_SIZE   64u

/* ---------------- seven-byte time packet ------------------------------------ */
#define TIME_PACKET_LEN      7u

/* ---------------- UART application interface -------------------------------- */
void App_RxIRQ(uint8_t byte);   /* called from USART1 RX callback (IRQ context)  */
void App_Task(void);            /* called from main loop: parse + ACK + DHT11 + LCD */

/* ---------------- Debug ------------------------------------------------------ */
void Error_Handler(void);

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
