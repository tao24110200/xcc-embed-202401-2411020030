/**
  ******************************************************************************
  * @file    dht11.h
  * @brief   DHT11 driver adapted for on-board sensor at PC13 (UMT experiment).
  *          Open-drain data line with external 4.7k pull-up (R25).
  *          Uses EXTI15_10 both-edge interrupt + DWT CYCCNT to measure high
  *          pulse widths. 1st high pulse = response, next 40 = data bits.
  ******************************************************************************
  */
#ifndef __DHT11_H
#define __DHT11_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

/* DHT11 result status codes (see lab manual section 5) */
#define DHT11_STATUS_OK            0u  /* normal                                  */
#define DHT11_STATUS_TIMEOUT       1u  /* timeout / not enough pulses             */
#define DHT11_STATUS_PULSE_RANGE   2u  /* data high-pulse width out of range      */
#define DHT11_STATUS_CHECKSUM      3u  /* checksum mismatch                       */

typedef struct
{
    __IO uint8_t  status;       /* 0=OK,1=timeout,2=pulse range,3=checksum     */
    __IO uint8_t  valid;        /* 1 if at least one successful sample occurred*/
    __IO uint32_t successes;    /* count of successful reads                   */
    __IO uint32_t failures;     /* count of failed reads                       */
    __IO uint8_t  raw[5];       /* last GOOD 5 bytes (only overwritten on OK)  */
    __IO uint8_t  report_pending; /* 1 = a completed sample needs ENV/ERR line */
    __IO uint8_t  report_status;  /* status of that completed sample           */
} DHT11_HandleTypeDef;

extern DHT11_HandleTypeDef dht11;

void DHT11_Init(void);
void DHT11_Task(void);
void DHT11_EXTI_Callback(uint16_t GPIO_Pin);   /* called from EXTI15_10 IRQ */

#ifdef __cplusplus
}
#endif

#endif /* __DHT11_H */
