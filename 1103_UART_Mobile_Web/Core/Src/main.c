/**
  ******************************************************************************
  * @file    main.c
  * @brief   Serial telemetry + phone web monitor (STM32F407ZET6, HAL, Keil).
  *
  *          Kept from the previous experiment: DHT11 at PC13, LCD on FSMC,
  *          TIM6 1Hz software clock, TIM7 1kHz digit scan, PE0/1/2 keys,
  *          USART1 115200/8N1 with interrupt receive.
  *
  *          New application protocol on USART1 (all text lines end with LF):
  *            ENV,<seq>,<temp>,<hum>,OK       - one per valid DHT11 sample
  *            ERR,DHT11,<code>                - one per failed DHT11 sample
  *            ACK,<count>                     - one per received byte
  *            TIME,OK / TIME,INVALID          - result of a 7-byte time packet
  *          The real time packet is still 7 binary bytes:
  *            year(0-99), month, day, week, hour, min, sec.
  *          0xFF is an ordinary (invalid) byte and is used by the host to
  *          probe/align the 7-byte boundary. All periodic tasks are driven
  *          by non-blocking state machines in the main loop.
  ******************************************************************************
  */
#include "main.h"
#include "dht11.h"
#include "lcd.h"
#include <stdio.h>

/* ---------------- UART receive queue (IRQ -> main loop) ---------------------- */
typedef struct
{
    __IO uint16_t head;                 /* written by IRQ                        */
    __IO uint16_t tail;                 /* read by main loop                     */
    __IO uint16_t overflow;             /* queue-full overflow counter           */
    uint8_t buf[UART_RX_QUEUE_SIZE];
} UART_RX_Queue;

/* ---------------- UART transmit queue (main loop -> IRQ) -------------------- */
typedef struct
{
    uint16_t head;                      /* written by main loop                  */
    uint16_t tail;                      /* written by TX-complete callback       */
    uint8_t buf[UART_TX_QUEUE_SIZE];
} UART_TX_Queue;

static UART_RX_Queue s_rxq;
static UART_TX_Queue s_txq;
static uint8_t  s_rx_byte;              /* single-byte receive staging buffer    */
static uint8_t  s_tx_chunk[UART_TX_CHUNK_SIZE];
static volatile uint8_t s_tx_busy = 0u;

UART_HandleTypeDef huart1;   /* global: referenced from stm32f4xx_it.c */
TIM_HandleTypeDef  htim6;
TIM_HandleTypeDef  htim7;

/* ---------------- seven-byte time state ------------------------------------- */
static uint8_t  s_packet[TIME_PACKET_LEN];
static uint8_t  s_pos   = 0u;            /* 0..6 grouping position                */
static uint8_t  s_ack   = 0u;            /* cumulative ACK counter (uint8 wrap)   */
static uint32_t s_rx_last_tick = 0u;     /* for lost-boundary recovery            */

typedef struct
{
    uint8_t year;                       /* 0..99 -> 2000..2099                   */
    uint8_t mon;                        /* 1..12                                 */
    uint8_t day;                        /* 1..31 (checked against month/leap)    */
    uint8_t week;                       /* 1..7  (Mon..Sun)                       */
    uint8_t hour;                       /* 0..23                                 */
    uint8_t min;                        /* 0..59                                 */
    uint8_t sec;                        /* 0..59                                 */
} TimeState;

static volatile TimeState s_time;
static const char *WeekName[7] = {"Mon", "Tue", "Wed", "Thu", "Fri", "Sat", "Sun"};

/* ---------------- telemetry state ------------------------------------------- */
static uint8_t s_env_seq = 0u;           /* ENV sequence counter, wraps at 255    */

/* ---------------- debug counters (observe in debugger) ----------------------- */
volatile uint32_t uart_bytes     = 0u;
volatile uint32_t uart_frames    = 0u;
volatile uint32_t uart_errors    = 0u;
volatile uint32_t uart_overflows = 0u;
volatile uint32_t uart_tx_drops  = 0u;

/* ---------------- LCD refresh cache ----------------------------------------- */
static uint8_t s_last_hour = 0xFFu, s_last_min = 0xFFu, s_last_sec = 0xFFu;
static uint8_t s_last_date[5] = {0xFF,0xFF,0xFF,0xFF,0xFF};

/* ---------------- prototypes ------------------------------------------------- */
static void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM6_Init(void);
static void MX_TIM7_Init(void);
static void MX_NVIC_Init(void);
static void TX_Start(void);
static void TX_PutString(const char *s);
static void SendAck(void);
static void SendTimeResult(uint8_t ok);
static void SendSampleReport(uint8_t status);
static void LCD_ShowClock(void);
static void LCD_ShowDate(void);
static void LCD_ShowDHT11(void);
static uint8_t DaysInMonth(uint8_t mon, uint8_t year);
static uint8_t Time_Commit(const uint8_t *p);

/* ============================================================================ */
/*  UART RX helpers (IRQ context: only head/overflow touched)                    */
/* ============================================================================ */
void App_RxIRQ(uint8_t byte)
{
    uint16_t next = (uint16_t)((s_rxq.head + 1u) & UART_RX_QUEUE_MASK);
    if (next == s_rxq.tail)
    {
        s_rxq.overflow++;
        uart_overflows++;
        return;
    }
    s_rxq.buf[s_rxq.head] = byte;
    s_rxq.head = next;
    uart_bytes++;
}

/* ============================================================================ */
/*  UART TX helpers (main loop writes queue, IRQ drains it)                      */
/* ============================================================================ */
static void TX_Start(void)
{
    uint16_t n = 0u;

    if (s_tx_busy) return;
    while ((s_txq.tail != s_txq.head) && (n < (uint16_t)UART_TX_CHUNK_SIZE))
    {
        s_tx_chunk[n++] = s_txq.buf[s_txq.tail];
        s_txq.tail = (uint16_t)((s_txq.tail + 1u) & UART_TX_QUEUE_MASK);
    }
    if (n == 0u) return;

    s_tx_busy = 1u;
    if (HAL_UART_Transmit_IT(&huart1, s_tx_chunk, n) != HAL_OK)
    {
        s_tx_busy = 0u;                  /* later call will retry the queue      */
    }
}

static void TX_PutString(const char *s)
{
    while (*s != '\0')
    {
        uint16_t next = (uint16_t)((s_txq.head + 1u) & UART_TX_QUEUE_MASK);
        if (next == s_txq.tail)
        {
            uart_tx_drops++;             /* host too slow: drop rather than block */
            break;
        }
        s_txq.buf[s_txq.head] = (uint8_t)(*s++);
        s_txq.head = next;
    }
    TX_Start();
}

static void SendAck(void)
{
    char line[16];
    s_ack++;
    snprintf(line, sizeof(line), "ACK,%u\n", (unsigned)s_ack);
    TX_PutString(line);
}

static void SendTimeResult(uint8_t ok)
{
    TX_PutString(ok ? "TIME,OK\n" : "TIME,INVALID\n");
}

/* Report one completed DHT11 sample: valid -> ENV, failed -> ERR.
   A failed sample keeps the last valid raw values and the last valid time. */
static void SendSampleReport(uint8_t status)
{
    char line[64];

    if (status == DHT11_STATUS_OK)
    {
        uint8_t hum_int   = dht11.raw[0];
        uint8_t hum_frac  = dht11.raw[1];
        uint8_t mag       = (uint8_t)(dht11.raw[2] & 0x7Fu);
        int16_t temp_int  = (dht11.raw[2] & 0x80u) ? -(int16_t)mag : (int16_t)mag;
        uint8_t temp_frac = (uint8_t)(dht11.raw[3] & 0x0Fu);

        snprintf(line, sizeof(line), "ENV,%u,%d.%u,%u.%u,OK\n",
                 (unsigned)s_env_seq, (int)temp_int, (unsigned)temp_frac,
                 (unsigned)hum_int, (unsigned)hum_frac);
        s_env_seq++;
    }
    else
    {
        snprintf(line, sizeof(line), "ERR,DHT11,%u\n", (unsigned)status);
    }
    TX_PutString(line);
}

/* ============================================================================ */
/*  Calendar helpers                                                             */
/* ============================================================================ */
static uint8_t DaysInMonth(uint8_t mon, uint8_t year)
{
    static const uint8_t mdays[12] = {31,28,31,30,31,30,31,31,30,31,30,31};
    uint8_t leap = (uint8_t)(((year % 4u == 0u) && (year % 100u != 0u)) || (year % 400u == 0u));
    if (mon < 1u || mon > 12u) return 0u;
    if (mon == 2u && leap) return 29u;
    return mdays[mon - 1u];
}

/* key edge flags set in EXTI handlers, consumed (debounced) in main loop */
extern volatile uint8_t key_flag_min;
extern volatile uint8_t key_flag_sec;
extern volatile uint8_t key_flag_hour;

static uint32_t s_key_tick = 0u;

static void Key_Task(void)
{
    uint32_t now = HAL_GetTick();
    if ((now - s_key_tick) < 20u) return;  /* 20ms debounce, no busy waiting */
    s_key_tick = now;

    if (key_flag_min)
    {
        key_flag_min = 0u;
        s_time.min++;
        if (s_time.min > 59u) s_time.min = 0u;
        s_last_min = 0xFFu;
    }
    if (key_flag_sec)
    {
        key_flag_sec = 0u;
        s_time.sec++;
        if (s_time.sec > 59u) s_time.sec = 0u;
        s_last_sec = 0xFFu;
    }
    if (key_flag_hour)
    {
        key_flag_hour = 0u;
        s_time.hour++;
        if (s_time.hour > 23u) s_time.hour = 0u;
        s_last_hour = 0xFFu;
    }
}

/* ============================================================================ */
/*  Application task: parse queue, validate packet, ACK, clock, DHT11, LCD       */
/* ============================================================================ */
void App_Task(void)
{
    uint32_t now = HAL_GetTick();

    Key_Task();
    DHT11_Task();

    if (dht11.report_pending)
    {
        dht11.report_pending = 0u;
        SendSampleReport(dht11.report_status);
    }

    /* recover a lost 7-byte boundary after 3 seconds without incoming bytes */
    if ((s_pos != 0u) && ((now - s_rx_last_tick) > 3000u))
    {
        s_pos = 0u;
    }

    /* drain a small batch of received bytes per pass (never block the loop) */
    {
        uint16_t batch = 0u;
        while ((s_rxq.tail != s_rxq.head) && (batch < 8u))
        {
            uint8_t b = s_rxq.buf[s_rxq.tail];
            uint8_t complete;

            s_rxq.tail = (uint16_t)((s_rxq.tail + 1u) & UART_RX_QUEUE_MASK);
            batch++;
            s_rx_last_tick = HAL_GetTick();

            s_packet[s_pos++] = b;
            complete = (s_pos >= TIME_PACKET_LEN) ? 1u : 0u;
            if (complete) s_pos = 0u;

            SendAck();                   /* ACK counts every byte, valid or not */
            if (complete)
            {
                uint8_t ok = Time_Commit(s_packet);
                uart_frames++;
                SendTimeResult(ok);      /* only the real packet's TIME counts */
            }
        }
    }

    LCD_ShowClock();
    LCD_ShowDate();
    LCD_ShowDHT11();
}

/* Validate a complete 7-byte packet and (if legal) commit to the time state.
   TIM6 update interrupt is briefly masked so the seven fields are not written
   half-way while the 1Hz tick increments them. Returns 1 on commit.          */
static uint8_t Time_Commit(const uint8_t *p)
{
    uint8_t y = p[0], m = p[1], d = p[2], w = p[3], h = p[4], mi = p[5], s = p[6];

    if (m < 1u || m > 12u) return 0u;                 /* check month before table */
    if (d < 1u || d > DaysInMonth(m, y)) return 0u;   /* day vs month/leap        */
    if (w < 1u || w > 7u) return 0u;                  /* check week before index  */
    if (h > 23u || mi > 59u || s > 59u) return 0u;

    __HAL_TIM_DISABLE_IT(&htim6, TIM_IT_UPDATE);
    s_time.year = y; s_time.mon = m; s_time.day = d; s_time.week = w;
    s_time.hour = h; s_time.min = mi; s_time.sec = s;
    __HAL_TIM_ENABLE_IT(&htim6, TIM_IT_UPDATE);

    s_last_hour = 0xFFu; s_last_min = 0xFFu; s_last_sec = 0xFFu; /* force redraw */
    s_last_date[0] = 0xFFu;
    return 1u;
}

/* ============================================================================ */
/*  LCD display helpers (manual section 6 layout)                                */
/* ============================================================================ */
static void LCD_ShowClock(void)
{
    char buf[16];
    if (s_time.hour == s_last_hour && s_time.min == s_last_min && s_time.sec == s_last_sec)
        return;
    s_last_hour = s_time.hour; s_last_min = s_time.min; s_last_sec = s_time.sec;

    buf[0] = (char)('0' + (s_time.hour / 10u));
    buf[1] = (char)('0' + (s_time.hour % 10u));
    buf[2] = ':';
    buf[3] = (char)('0' + (s_time.min / 10u));
    buf[4] = (char)('0' + (s_time.min % 10u));
    buf[5] = ':';
    buf[6] = (char)('0' + (s_time.sec / 10u));
    buf[7] = (char)('0' + (s_time.sec % 10u));
    buf[8] = '\0';
    LCD_Fill(80, 64, 80 + 8 * 16u, 64 + 32u, LCD_COLOR_GREEN);
    LCD_ShowString(80, 64, buf, LCD_COLOR_RED, LCD_COLOR_GREEN, 32);
}

static void LCD_ShowDate(void)
{
    char buf[24];
    uint8_t changed = 0;
    for (int i = 0; i < 5; i++)
        if (s_last_date[i] != ((i == 0) ? s_time.year : (i == 1) ? s_time.mon :
                               (i == 2) ? s_time.day : (i == 3) ? s_time.week : 0))
            changed = 1;
    if (!changed) return;
    s_last_date[0] = s_time.year; s_last_date[1] = s_time.mon; s_last_date[2] = s_time.day;
    s_last_date[3] = s_time.week; s_last_date[4] = 0u;

    LCD_Fill(0, 100, LCD_GetWidth(), 116, LCD_COLOR_WHITE);

    buf[0] = '2'; buf[1] = '0';
    buf[2] = (char)('0' + (s_time.year / 10u));
    buf[3] = (char)('0' + (s_time.year % 10u));
    buf[4] = '-';
    buf[5] = (char)('0' + (s_time.mon / 10u));
    buf[6] = (char)('0' + (s_time.mon % 10u));
    buf[7] = '-';
    buf[8] = (char)('0' + (s_time.day / 10u));
    buf[9] = (char)('0' + (s_time.day % 10u));
    buf[10] = ' ';
    buf[11] = '\0';
    LCD_ShowString(80, 100, buf, LCD_COLOR_BLUE, LCD_COLOR_WHITE, 16);
    if (s_time.week >= 1u && s_time.week <= 7u)
        LCD_ShowString(80 + 11u * 8u, 100, WeekName[s_time.week - 1u],
                       LCD_COLOR_BLUE, LCD_COLOR_WHITE, 16);
}

static void LCD_ShowDHT11(void)
{
    char buf[24];
    uint8_t hum_int   = dht11.raw[0];
    uint8_t hum_frac  = dht11.raw[1];
    uint8_t mag       = (uint8_t)(dht11.raw[2] & 0x7Fu);
    int16_t temp_int  = (dht11.raw[2] & 0x80u) ? -(int16_t)mag : (int16_t)mag;
    uint8_t temp_frac = (uint8_t)(dht11.raw[3] & 0x0Fu);

    snprintf(buf, sizeof(buf), "T:%c%2d.%u C",
             (dht11.raw[2] & 0x80u) ? '-' : '+', (int)temp_int, (unsigned)temp_frac);
    LCD_ShowString(16, 120, buf, LCD_COLOR_WHITE, LCD_COLOR_BLUE, 24);

    snprintf(buf, sizeof(buf), "H:%2u.%u%%", (unsigned)hum_int, (unsigned)hum_frac);
    LCD_ShowString(16, 144, buf, LCD_COLOR_WHITE, LCD_COLOR_BLUE, 24);

    snprintf(buf, sizeof(buf), "DHT:%s", (dht11.status == DHT11_STATUS_OK) ? "OK" :
             (dht11.status == DHT11_STATUS_TIMEOUT) ? "TIMEOUT" :
             (dht11.status == DHT11_STATUS_PULSE_RANGE) ? "PULSE" : "CHKSUM");
    LCD_Fill(16, 208, 16 + 20u * 8u, 224, LCD_COLOR_BLUE);
    LCD_ShowString(16, 208, buf, LCD_COLOR_WHITE, LCD_COLOR_BLUE, 16);
}

/* ============================================================================ */
/*  Main                                                                         */
/* ============================================================================ */
int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_USART1_UART_Init();
    MX_TIM6_Init();
    MX_TIM7_Init();
    MX_NVIC_Init();

    LCD_Init();

    LCD_Clear(LCD_COLOR_WHITE);
    LCD_Fill(0, 120, LCD_GetWidth(), LCD_GetHeight(), LCD_COLOR_BLUE);
    LCD_ShowString(16, 24, "Serial Telemetry + Web Monitor",
                   LCD_COLOR_BLUE, LCD_COLOR_WHITE, 16);

    DHT11_Init();

    /* default time until the host sends a valid 7-byte packet */
    s_time.year = 26u; s_time.mon = 11u; s_time.day = 28u; s_time.week = 6u;
    s_time.hour = 0u;  s_time.min = 0u;  s_time.sec = 0u;

    HAL_TIM_Base_Start_IT(&htim6);          /* 1Hz software clock */
    HAL_TIM_Base_Start_IT(&htim7);          /* 1kHz digit scan    */

    if (HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u) != HAL_OK)
        Error_Handler();

    s_rx_last_tick = HAL_GetTick();
    TX_PutString("BOOT,OK\n");

    while (1)
    {
        App_Task();
    }
}

/* ============================================================================ */
/*  USART1 callbacks: RX always re-armed, TX drains the queue                    */
/* ============================================================================ */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        App_RxIRQ(s_rx_byte);
        HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u);   /* MUST re-arm           */
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        s_tx_busy = 0u;
        TX_Start();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        uart_errors++;
        HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u);   /* recover              */
    }
}

/* ============================================================================ */
/*  TIM6 1Hz: increment hh:mm:ss in interrupt                                    */
/* ============================================================================ */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        s_time.sec++;
        if (s_time.sec >= 60u) { s_time.sec = 0u; s_time.min++; }
        if (s_time.min >= 60u) { s_time.min = 0u; s_time.hour++; }
        if (s_time.hour >= 24u) { s_time.hour = 0u; /* basic version: date stays */ }
    }
    /* TIM7: one digit-scan tick (framework; digit GPIO can be added here) */
}

/* ============================================================================ */
/*  Clock configuration: HSE 8MHz -> PLL 168MHz, APB1 42MHz (TIM 84MHz)          */
/* ============================================================================ */
static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    osc.OscillatorType      = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState            = RCC_HSE_ON;
    osc.PLL.PLLState        = RCC_PLL_ON;
    osc.PLL.PLLSource       = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM            = 8u;    /* 8MHz / 8 = 1MHz */
    osc.PLL.PLLN            = 336u;  /* 1MHz * 336 = 336MHz */
    osc.PLL.PLLP            = RCC_PLLP_DIV2; /* 336/2 = 168MHz SYSCLK */
    osc.PLL.PLLQ            = 7u;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

    clk.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;     /* HCLK = 168MHz */
    clk.APB1CLKDivider = RCC_HCLK_DIV4;       /* PCLK1 = 42MHz, TIMxCLK = 84MHz */
    clk.APB2CLKDivider = RCC_HCLK_DIV2;       /* PCLK2 = 84MHz */
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK) Error_Handler();
}

/* ============================================================================ */
/*  GPIO: USART1 PA9/PA10, EXTI keys PE0/PE1/PE2 (falling edge)                  */
/* ============================================================================ */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef g;

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_SYSCFG_CLK_ENABLE();

    g.Pin = GPIO_PIN_9 | GPIO_PIN_10;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &g);

    g.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2;
    g.Mode = GPIO_MODE_IT_FALLING;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOE, &g);

    HAL_NVIC_SetPriority(EXTI0_IRQn, 6u, 0u);
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);
    HAL_NVIC_SetPriority(EXTI1_IRQn, 6u, 0u);
    HAL_NVIC_EnableIRQ(EXTI1_IRQn);
    HAL_NVIC_SetPriority(EXTI2_IRQn, 6u, 0u);
    HAL_NVIC_EnableIRQ(EXTI2_IRQn);
}

/* ============================================================================ */
/*  USART1: 115200 8N1 no flow control                                           */
/* ============================================================================ */
static void MX_USART1_UART_Init(void)
{
    huart1.Instance        = USART1;
    huart1.Init.BaudRate   = 115200;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits   = UART_STOPBITS_1;
    huart1.Init.Parity     = UART_PARITY_NONE;
    huart1.Init.Mode       = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl  = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart1) != HAL_OK) Error_Handler();
}

/* ============================================================================ */
/*  TIM6: PSC=8399, ARR=9999 -> 84MHz/8400/10000 = 1Hz                          */
/*  TIM7: PSC=83,   ARR=999  -> 84MHz/84/1000   = 1kHz                          */
/* ============================================================================ */
static void MX_TIM6_Init(void)
{
    htim6.Instance = TIM6;
    htim6.Init.Prescaler = 8399u;
    htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim6.Init.Period = 9999u;
    htim6.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    if (HAL_TIM_Base_Init(&htim6) != HAL_OK) Error_Handler();
}

static void MX_TIM7_Init(void)
{
    htim7.Instance = TIM7;
    htim7.Init.Prescaler = 83u;
    htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim7.Init.Period = 999u;
    htim7.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    if (HAL_TIM_Base_Init(&htim7) != HAL_OK) Error_Handler();
}

static void MX_NVIC_Init(void)
{
    HAL_NVIC_SetPriority(USART1_IRQn, 5u, 0u);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 7u, 0u);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
    HAL_NVIC_SetPriority(TIM7_IRQn, 6u, 0u);
    HAL_NVIC_EnableIRQ(TIM7_IRQn);
}

/* ============================================================================ */
/*  MSP init (called by HAL): clocks for USART1/TIM6/TIM7                        */
/* ============================================================================ */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) __HAL_RCC_USART1_CLK_ENABLE();
}

void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6) __HAL_RCC_TIM6_CLK_ENABLE();
    if (htim->Instance == TIM7) __HAL_RCC_TIM7_CLK_ENABLE();
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) { }
}
