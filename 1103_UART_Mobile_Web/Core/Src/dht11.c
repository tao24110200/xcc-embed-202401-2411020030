/**
  ******************************************************************************
  * @file    dht11.c
  * @brief   DHT11 driver adapted for on-board sensor at PC13 (UMT experiment).
  *          Open-drain data line, external 4.7k pull-up (R25), 3.3V.
  *          PC13 both-edge EXTI + DWT CYCCNT measures high pulse widths.
  *          First high pulse = sensor response, next 40 = data bits
  *          (short pulse = 0, long pulse = 1).
  *
  *          Sequence per manual section 5:
  *            power-on wait 2.1s -> drive low 20ms -> release -> wait <=10ms
  *            -> parse/checksum -> interval 2.1s -> repeat.
  *          No global interrupt disable while waiting for the sensor.
  ******************************************************************************
  */
#include "dht11.h"
#include "main.h"

/* ------------------- hardware binding --------------------------------------- */
#define DHT11_PORT          GPIOC
#define DHT11_PIN           GPIO_PIN_13
#define DHT11_IRQn          EXTI15_10_IRQn
#define CYCCNT_US           (SystemCoreClock / 1000000UL)   /* 168 @168MHz */

/* pulse width thresholds in microseconds (DHT11 datasheet) */
#define RESP_MIN_US         60u
#define RESP_MAX_US        110u
#define BIT_MIN_US          18u
#define BIT_MAX_US          95u
#define BIT_THRESH_US       48u     /* > threshold = '1' (~70us), else '0' (~27us) */

/* timing (ms) */
#define T_POWERON_MS       2100u
#define T_START_LOW_MS       20u
#define T_WAIT_CAPTURE_MS    10u
#define T_INTERVAL_MS      2100u

#define MAX_PULSES          48u

/* ------------------- state --------------------------------------------------- */
typedef enum
{
    ST_WAIT_START = 0,     /* waiting for the 2.1s interval                    */
    ST_PULL_LOW,           /* driving bus low for 20ms                         */
    ST_CAPTURE             /* released, capturing pulses in EXTI callback      */
} DHT11_State;

static DHT11_State   s_state        = ST_WAIT_START;
static uint32_t      s_tick0        = 0;
static uint32_t      s_rise_cc      = 0;
static uint8_t       s_rise_valid   = 0;
static uint16_t      s_width[MAX_PULSES];
static uint16_t      s_width_cnt    = 0;
static uint8_t       s_capture_on   = 0;   /* gate for EXTI callback            */

DHT11_HandleTypeDef dht11;

/* ------------------- low-level pin direction -------------------------------- */
/* open-drain: output SET means "released" (pull-up raises the line)            */
static void DHT11_Pin_OutputLow(void)
{
    GPIO_InitTypeDef g;
    g.Pin   = DHT11_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(DHT11_PORT, &g);
    HAL_GPIO_WritePin(DHT11_PORT, DHT11_PIN, GPIO_PIN_RESET);
}

static void DHT11_Pin_Release_IRQ(void)
{
    GPIO_InitTypeDef g;
    g.Pin   = DHT11_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(DHT11_PORT, &g);
    HAL_GPIO_WritePin(DHT11_PORT, DHT11_PIN, GPIO_PIN_SET);  /* release bus */

    /* configure both-edge EXTI on PC13, keep the pin released */
    g.Mode  = GPIO_MODE_IT_RISING_FALLING;
    g.Pull  = GPIO_NOPULL;
    HAL_GPIO_Init(DHT11_PORT, &g);
    __HAL_GPIO_EXTI_CLEAR_IT(DHT11_PIN);
    HAL_NVIC_EnableIRQ(DHT11_IRQn);
}

/* ------------------- parse --------------------------------------------------- */
static void DHT11_Parse(void)
{
    uint8_t  bytes[5] = {0, 0, 0, 0, 0};
    uint16_t resp;
    int i;

    /* need response pulse + 40 data pulses */
    if (s_width_cnt < 41u)
    {
        dht11.status = DHT11_STATUS_TIMEOUT;
        dht11.failures++;
        dht11.report_status  = dht11.status;
        dht11.report_pending = 1u;
        return;
    }

    /* data bits are the LAST 40 pulses; the one before them is the response.
       Taking the last 40 makes the decoder robust to a spurious first edge
       produced when the pin is switched from output-low to input.            */
    resp = s_width[s_width_cnt - 41u];
    if (resp < (uint16_t)(RESP_MIN_US * CYCCNT_US) ||
        resp > (uint16_t)(RESP_MAX_US * CYCCNT_US))
    {
        /* response pulse out of typical range -> treat as timeout/no response */
        dht11.status = DHT11_STATUS_TIMEOUT;
        dht11.failures++;
        dht11.report_status  = dht11.status;
        dht11.report_pending = 1u;
        return;
    }

    for (i = 0; i < 40; i++)
    {
        uint16_t w = s_width[s_width_cnt - 40u + (uint16_t)i];
        if (w < (uint16_t)(BIT_MIN_US * CYCCNT_US) ||
            w > (uint16_t)(BIT_MAX_US * CYCCNT_US))
        {
            dht11.status = DHT11_STATUS_PULSE_RANGE;
            dht11.failures++;
            dht11.report_status  = dht11.status;
            dht11.report_pending = 1u;
            return;
        }
        if (w > (uint16_t)(BIT_THRESH_US * CYCCNT_US))
        {
            bytes[i / 8] |= (uint8_t)(1u << (7 - (i % 8)));
        }
    }

    if (bytes[4] != (uint8_t)(bytes[0] + bytes[1] + bytes[2] + bytes[3]))
    {
        dht11.status = DHT11_STATUS_CHECKSUM;
        dht11.failures++;
        dht11.report_status  = dht11.status;
        dht11.report_pending = 1u;
        return;
    }

    /* success: overwrite raw only on a good sample */
    for (i = 0; i < 5; i++) dht11.raw[i] = bytes[i];
    dht11.status    = DHT11_STATUS_OK;
    dht11.valid     = 1u;
    dht11.successes++;
    dht11.report_status  = DHT11_STATUS_OK;
    dht11.report_pending = 1u;
}

/* ------------------- public API --------------------------------------------- */
void DHT11_Init(void)
{
    /* enable DWT cycle counter (Cortex-M4) */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    /* PC13 clock (GPIOC is enabled by MX_GPIO_Init in main) */
    __HAL_RCC_GPIOC_CLK_ENABLE();

    dht11.status    = DHT11_STATUS_OK;
    dht11.valid     = 0u;
    dht11.successes = 0u;
    dht11.failures  = 0u;
    dht11.report_pending = 0u;
    dht11.report_status  = DHT11_STATUS_OK;
    for (int i = 0; i < 5; i++) dht11.raw[i] = 0u;

    /* EXTI15_10 priority 1 (per manual), USART1=5, TIM7=6 */
    HAL_NVIC_SetPriority(DHT11_IRQn, 1u, 0u);
    /* interrupt stays disabled until the first start pulse */

    /* released idle state */
    DHT11_Pin_Release_IRQ();
    HAL_NVIC_DisableIRQ(DHT11_IRQn);

    s_state      = ST_WAIT_START;
    s_tick0      = HAL_GetTick();
    s_capture_on = 0u;
}

void DHT11_Task(void)
{
    uint32_t now = HAL_GetTick();

    switch (s_state)
    {
    case ST_WAIT_START:
        if ((now - s_tick0) >= T_POWERON_MS)
        {
            HAL_NVIC_DisableIRQ(DHT11_IRQn);
            DHT11_Pin_OutputLow();                 /* drive low ~20ms */
            s_state = ST_PULL_LOW;
            s_tick0 = now;
        }
        break;

    case ST_PULL_LOW:
        if ((now - s_tick0) >= T_START_LOW_MS)
        {
            /* reset capture, then release bus and enable EXTI */
            s_width_cnt  = 0u;
            s_rise_valid = 0u;
            s_capture_on = 1u;
            DHT11_Pin_Release_IRQ();
            s_state = ST_CAPTURE;
            s_tick0 = now;
        }
        break;

    case ST_CAPTURE:
        if (s_capture_on == 0u)                    /* callback finished capture */
        {
            HAL_NVIC_DisableIRQ(DHT11_IRQn);
            DHT11_Parse();
            s_state = ST_WAIT_START;
            s_tick0 = HAL_GetTick();               /* 2.1s interval after read */
        }
        else if ((now - s_tick0) >= T_WAIT_CAPTURE_MS)   /* 10ms timeout */
        {
            HAL_NVIC_DisableIRQ(DHT11_IRQn);
            s_capture_on = 0u;
            dht11.status = DHT11_STATUS_TIMEOUT;
            dht11.failures++;
            dht11.report_status  = dht11.status;
            dht11.report_pending = 1u;
            s_state = ST_WAIT_START;
            s_tick0 = HAL_GetTick();
        }
        break;

    default:
        s_state = ST_WAIT_START;
        s_tick0 = now;
        break;
    }
}

/* EXTI15_10 callback: called from stm32f4xx_it.c for PC13 edges */
void DHT11_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin != DHT11_PIN) return;
    if (!s_capture_on) return;

    if (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN) == GPIO_PIN_SET)
    {
        /* rising edge: start of a high pulse */
        s_rise_cc    = DWT->CYCCNT;
        s_rise_valid = 1u;
    }
    else
    {
        /* falling edge: end of a high pulse -> record width */
        if (s_rise_valid)
        {
            uint32_t w = DWT->CYCCNT - s_rise_cc;
            if (s_width_cnt < MAX_PULSES)
            {
                s_width[s_width_cnt++] = (uint16_t)w;
            }
            s_rise_valid = 0u;

            /* response pulse + 40 data bits collected */
            if (s_width_cnt >= 41u) s_capture_on = 0u;
        }
    }
}
