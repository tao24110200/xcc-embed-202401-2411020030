/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LED_MODE_ON          0u
#define LED_MODE_BLINK       1u
#define LED_MODE_BREATH      2u

#define PWM_MAX              999u
#define BREATH_PERIOD_MS     3000u
#define BLINK_PERIOD_MS      500u
#define KEY_DEBOUNCE_MS      200u
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint8_t  g_led_mode    = LED_MODE_ON;
static uint8_t  s_blink_on    = 1u;
static uint32_t s_blink_tick  = 0u;
static uint32_t s_breath_tick = 0u;
static uint32_t s_last_key_ms = 0u;
static uint8_t  s_key_ready   = 0u;
static uint8_t  s_key_idle    = 1u;
static uint8_t  s_key_held    = 0u;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void APP_Key_Action(void);
static void APP_Key_Poll(void);
static void APP_LED_ApplyMode(void);
static void APP_Breath_Update(void);
static void APP_LED_InitKey(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void APP_LED_ApplyMode(void)
{
  s_blink_on    = 1u;
  s_blink_tick  = HAL_GetTick();
  s_breath_tick = HAL_GetTick();

  if (g_led_mode == LED_MODE_ON)
  {
    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, PWM_MAX);
  }
  else if (g_led_mode == LED_MODE_BLINK)
  {
    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, PWM_MAX);
  }
  else
  {
    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, 0u);
  }
}

static void APP_Breath_Update(void)
{
  uint32_t t    = (HAL_GetTick() - s_breath_tick) % BREATH_PERIOD_MS;
  uint32_t half = BREATH_PERIOD_MS / 2u;
  uint32_t duty;

  if (t < half)
  {
    duty = (t * PWM_MAX) / half;
  }
  else
  {
    duty = ((BREATH_PERIOD_MS - t) * PWM_MAX) / half;
  }

  __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, duty);
}

static void APP_Key_Action(void)
{
  uint32_t now = HAL_GetTick();

  if ((s_key_ready == 1u) && ((now - s_last_key_ms) < KEY_DEBOUNCE_MS))
  {
    return;
  }
  s_last_key_ms = now;
  s_key_ready   = 1u;

  g_led_mode++;
  if (g_led_mode > LED_MODE_BREATH)
  {
    g_led_mode = LED_MODE_ON;
  }

  APP_LED_ApplyMode();
}

static void APP_Key_Poll(void)
{
  GPIO_PinState level  = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0);
  uint8_t       pressed = 0u;

  if (level != (GPIO_PinState)s_key_idle)
  {
    pressed = 1u;
  }

  if (pressed == 1u)
  {
    if (s_key_held == 0u)
    {
      s_key_held = 1u;
      APP_Key_Action();
    }
  }
  else
  {
    s_key_held = 0u;
  }
}

static void APP_LED_InitKey(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOE_CLK_ENABLE();
  GPIO_InitStruct.Pin  = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM10_Init();
  /* USER CODE BEGIN 2 */

  APP_LED_InitKey();

  HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);

  for (uint8_t i = 0u; i < 3u; i++)
  {
    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, PWM_MAX);
    HAL_Delay(120);
    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, 0u);
    HAL_Delay(120);
  }

  s_key_idle = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0);
  APP_LED_ApplyMode();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    APP_Key_Poll();

    if (g_led_mode == LED_MODE_BLINK)
    {
      if ((HAL_GetTick() - s_blink_tick) >= BLINK_PERIOD_MS)
      {
        s_blink_tick = HAL_GetTick();
        s_blink_on   = (s_blink_on == 0u) ? 1u : 0u;
        if (s_blink_on == 1u)
        {
          __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, PWM_MAX);
        }
        else
        {
          __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, 0u);
        }
      }
    }
    else if (g_led_mode == LED_MODE_BREATH)
    {
      APP_Breath_Update();
    }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */