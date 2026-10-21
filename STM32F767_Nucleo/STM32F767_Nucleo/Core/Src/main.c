/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Peripheral demonstration: PWM, encoders, ADC and UART.
 ******************************************************************************
 * @attention
 *
 * <h2><center>&copy; Copyright (c) 2021 STMicroelectronics.
 * All rights reserved.</center></h2>
 *
 * This software component is licensed by ST under BSD 3-Clause license,
 * the "License"; You may not use this file except in compliance with the
 * License. You may obtain a copy of the License at:
 *                        opensource.org/licenses/BSD-3-Clause
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "Encoder.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USART1 echoes complete fixed-size blocks; there is no text delimiter. */
#define RX_BUFFER_SIZE 20

/* Requested PWM periods in microseconds (10..60000) and duty in percent.
 * The legacy register calculations below include correction factors, so the
 * requested values are approximate. Verify the outputs with an oscilloscope.
 * Pins: TIM2=PA15, TIM3=PA6, TIM9=PE5, TIM10=PF6 (all channel 1).
 */
#define TIM2_PWM_Time  10
#define TIM3_PWM_Time  10
#define TIM10_PWM_Time  10
#define TIM9_PWM_Time  10

#define TIM2_PWM_Duty  50
#define TIM3_PWM_Duty  50
#define TIM10_PWM_Duty 50
#define TIM9_PWM_Duty  50

/* Application inputs have pull-ups; six outputs are driven high at startup. */
#define GPIO_INPUT_0_Pin GPIO_PIN_0
#define GPIO_INPUT_0_GPIO_Port GPIOB

#define GPIO_INPUT_1_Pin GPIO_PIN_1
#define GPIO_INPUT_1_GPIO_Port GPIOB

#define GPIO_OUT0_Pin GPIO_PIN_8
#define GPIO_OUT0_GPIO_Port GPIOC

#define GPIO_OUT1_Pin GPIO_PIN_9
#define GPIO_OUT1_GPIO_Port GPIOC

#define GPIO_OUT2_Pin GPIO_PIN_10
#define GPIO_OUT2_GPIO_Port GPIOC

#define GPIO_OUT3_Pin GPIO_PIN_11
#define GPIO_OUT3_GPIO_Port GPIOC

#define GPIO_OUT4_Pin GPIO_PIN_12
#define GPIO_OUT4_GPIO_Port GPIOC

#define GPIO_OUT5_Pin GPIO_PIN_0
#define GPIO_OUT5_GPIO_Port GPIOD

#define LD2_Pin GPIO_PIN_7
#define LD2_GPIO_Port GPIOB

/* Historical name: PC13 is a user input, not the MCU reset pin. */
#define USER_RST_Pin GPIO_PIN_13
#define USER_RST_GPIO_Port GPIOC

/* DMA scans IN0..IN5; IN1 is sampled but excluded from reported voltages. */
#define ADC_BUF_SIZE   6
#define __VREFANALOG_VOLTAGE__  3300

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim9;
TIM_HandleTypeDef htim10;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
/* USART1 interrupt producer and foreground echo consumer share this buffer.
 * A completed block is not protected against a subsequent reception; this is
 * a low-rate demo, not a queued or lossless serial protocol.
 */
uint8_t rx_buffer[RX_BUFFER_SIZE];
uint8_t buffer[RX_BUFFER_SIZE]; /* Reserved legacy test buffer; currently unused. */
uint8_t rx_idx = 0;
uint8_t rx_data = 0;
uint8_t Transfer_Cplt = 0;

/* Each encoder tracks an unsigned sampled position, not a signed total.
 * Counter rollover is not compensated by the direction comparisons below.
 */
static uint16_t newCount_tim1;
static uint32_t Enco1_Revo = 0;
static uint16_t prevCount_tim1;
static float    ENCO_DEGREETIM1 = 0;
static int16_t Encoder_DIRTIM1 = 0;

static uint16_t newCount_tim4;
static uint16_t prevCount_tim4;
static uint32_t Enco2_Revo = 0;
static float    ENCO_DEGREETIM4 = 0;
static int16_t  Encoder_DIRTIM4 = 0;
uint8_t Encoder1_Flag = 0;
uint8_t Encoder2_Flag = 0;

/* Circular DMA writes raw ADC codes; its completion callback publishes volts.
 * These objects/flags are shared with interrupt context without a snapshot or
 * volatile qualifiers. Review synchronization before changing optimization.
 */
uint32_t DMA_buffer[ADC_BUF_SIZE];
/* Original voltage scale is 3.33 V / 4096; calibrate to measured VDDA. */
float Vsense = 3.33/4096, ADC_buffer[ADC_BUF_SIZE];
uint8_t ADCs_Rd_Flag = 0;
uint8_t idx = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM9_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM4_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM10_Init(void);
/* USER CODE BEGIN PFP */
uint8_t SerialPutByte(uint8_t ucByte);

#ifdef __GNUC__
/* GCC/newlib uses __io_putchar() through the _write() hook in syscalls.c. */
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#define GETCHAR_PROTOTYPE int __io_getchar(void)
#else
#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#define GETCHAR_PROTOTYPE int fgetc(FILE *f)
#endif /* __GNUC__ */

/* printf() reaches USART3 through _write() in syscalls.c; transmission blocks. */
PUTCHAR_PROTOTYPE
{
  HAL_UART_Transmit(&huart3, (uint8_t*)&ch, 1, 100);
  return ch;
}
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Called after each six-channel DMA scan, independently of the main loop. */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  /* Buffer indices match ADC channel numbers because ranks run from IN0 to IN5. */
  for (int i = 0; i < ADC_BUF_SIZE; i++)
  {
    ADC_buffer[i] = DMA_buffer[i] * Vsense;
    /* IN1 is deliberately hidden from the five-channel application output. */
    ADC_buffer[1] = 0;
  }
  ADCs_Rd_Flag = 1;
  /* Legacy restart retained; DMA is already circular. Review before reuse. */
  HAL_ADC_Start_DMA(&hadc1, DMA_buffer, ADC_BUF_SIZE);
}

/* Peripheral/pin setup is performed by MX_TIM1_Init() and MX_TIM4_Init(). */
void Encoder_Init(void)
{
  /* Legacy logical OR is retained. TIM_CHANNEL_ALL expresses both channels
   * explicitly; review this selector when changing the HAL version.
   */
  HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_1 || TIM_CHANNEL_2);
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_1 || TIM_CHANNEL_2);
}

/* Divide the hardware edge count by two before applying the 600-count scale. */
uint16_t EncoderTIM1_Read(void)
{
  uint16_t val = __HAL_TIM_GET_COUNTER(&htim1);
  return val >> 1;
}

/* Divide the hardware edge count by two before applying the 600-count scale. */
uint16_t EncoderTIM4_Read(void)
{
  uint16_t val = __HAL_TIM_GET_COUNTER(&htim4);
  return val >> 1;
}

/* Update debug values; angle can exceed 360 degrees and wraps with the timer. */
Encoder_Status EncoderTIM1_Get_Status(void)
{
  newCount_tim1 = EncoderTIM1_Read();
  ENCO_DEGREETIM1 = (newCount_tim1  * 360) / 600.0;
  Enco1_Revo = newCount_tim1 / 600;
  if (newCount_tim1 != prevCount_tim1)
  {
    Encoder1_Flag = 1;
    if (newCount_tim1 > prevCount_tim1)
    {
      prevCount_tim1 = newCount_tim1;
      return Incremented;
    }
    else
    {
      prevCount_tim1 = newCount_tim1;
      return Decremented;
    }
  }
  return Neutral;
}

/* Update debug values; angle can exceed 360 degrees and wraps with the timer. */
Encoder_Status EncoderTIM4_Get_Status(void)
{
  newCount_tim4 = EncoderTIM4_Read();
  ENCO_DEGREETIM4 = (newCount_tim4  * 360) / 600.0;
  Enco2_Revo = newCount_tim4 / 600;

  if (newCount_tim4 != prevCount_tim4)
  {

    Encoder2_Flag = 1;
    if (newCount_tim4 > prevCount_tim4)
    {
      prevCount_tim4 = newCount_tim4;
      return Incremented;
    }
    else
    {
      prevCount_tim4 = newCount_tim4;
      return Decremented;
    }
  }
  return Neutral;
}

/* Collect one byte per interrupt, flag each complete block, then rearm RX. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{

  if (huart->Instance == USART1 )
  {

    if (rx_idx == 0) /* Start the next block at index zero; no buffer clearing is needed. */
    {
      rx_buffer[0] = rx_data;
      rx_idx += 1;
    }
    else
    {
      rx_buffer[rx_idx] = rx_data;
      rx_idx += 1;
      if (rx_idx == RX_BUFFER_SIZE)
      {
        /* Notify the main loop that RX_BUFFER_SIZE bytes are ready to echo. */
        rx_idx = 0;
        Transfer_Cplt = 1;
        rx_data = 0;
      }

    }
    HAL_UART_Receive_IT(&huart1, &rx_data, 1); /* Queue the next single-byte reception. */
  }
}

uint8_t SerialPutByte(uint8_t ucByte)
{
  /* Blocking USART1 transmit: return 1 on HAL_OK, otherwise 0.
   * No protocol stack is implemented; main() uses this for its echo demo.
   */
  return (HAL_OK == HAL_UART_Transmit(&huart1, (uint8_t*)&ucByte, 1, 10));
}

/* PWM helpers: period is requested microseconds, duty is requested percent.
 * A 32 MHz timer clock / 32 prescaler gives a 1 us counter tick.
 * Legacy formula: ARR = period * 1.002; CCR1 = ARR_unrounded * (duty + 2) / 100.
 * Float-to-integer truncation and ARR + 1 affect the actual pulse. Arguments
 * are not clamped, and 0%/100% are not guaranteed to be exact endpoints.
 */
void Timer2_Set_Period_Duty(uint32_t period, uint8_t duty)
{
  float duty_cycle = 0;

  duty_cycle = ((period * 100.2) / 100) * (duty + 2) / 100;

  TIM2->ARR = (period * 100.2) / 100; // Period

  __HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_1, duty_cycle);
}

/* Apply the same legacy PWM calculation to TIM3 channel 1. */
void Timer3_Set_Period_Duty(uint32_t period, uint8_t duty)
{
  float duty_cycle = 0;

  duty_cycle = ((period * 100.2) / 100) * (duty + 2) / 100;
  TIM3->ARR = (period * 100.2) / 100; // Period

  __HAL_TIM_SetCompare(&htim3, TIM_CHANNEL_1, duty_cycle);
}

/* Apply the same legacy PWM calculation to TIM10 channel 1. */
void Timer10_Set_Period_Duty(uint32_t period, uint8_t duty)
{
  float duty_cycle = 0;

  duty_cycle = ((period * 100.2) / 100) * (duty + 2) / 100;
  TIM10->ARR = (period * 100.2) / 100; // Period

  __HAL_TIM_SetCompare(&htim10, TIM_CHANNEL_1, duty_cycle);
}

/* Apply the same legacy PWM calculation to TIM9 channel 1. */
void Timer9_Set_Period_Duty(uint32_t period, uint8_t duty)
{
  float duty_cycle = 0;

  duty_cycle = ((period * 100.2) / 100) * (duty + 2) / 100;
  TIM9->ARR = (period * 100.2) / 100; // Period

  __HAL_TIM_SetCompare(&htim9, TIM_CHANNEL_1, duty_cycle);
}

/* Output helpers accept RESET/0 for low and SET/1 for high. */
void Write_HIGH_LOW_GPIOOUT_PIN0(char value)
{
  HAL_GPIO_WritePin(GPIO_OUT0_GPIO_Port, GPIO_OUT0_Pin, value);
}

void Write_HIGH_LOW_GPIOOUT_PIN1(char value)
{
  HAL_GPIO_WritePin(GPIO_OUT1_GPIO_Port, GPIO_OUT1_Pin, value);
}

void Write_HIGH_LOW_GPIOOUT_PIN2(char value)
{
  HAL_GPIO_WritePin(GPIO_OUT2_GPIO_Port, GPIO_OUT2_Pin, value);
}

void Write_HIGH_LOW_GPIOOUT_PIN3(char value)
{
  HAL_GPIO_WritePin(GPIO_OUT3_GPIO_Port, GPIO_OUT3_Pin, value);
}

void Write_HIGH_LOW_GPIOOUT_PIN4(char value)
{
  HAL_GPIO_WritePin(GPIO_OUT4_GPIO_Port, GPIO_OUT4_Pin, value);
}

void Write_HIGH_LOW_GPIOOUT_PIN5(char value)
{
  HAL_GPIO_WritePin(GPIO_OUT5_GPIO_Port, GPIO_OUT5_Pin, value);
}

/* PB0/PB1 are configured inputs; the demonstration loop does not use them. */
GPIO_PinState Read_GPIOIN_PINB0(void)
{
  uint16_t PinSate = HAL_GPIO_ReadPin(GPIO_INPUT_0_GPIO_Port, GPIO_INPUT_0_Pin);
  return PinSate;
}

GPIO_PinState Read_GPIOIN_PINB1(void)
{
  uint16_t PinSate = HAL_GPIO_ReadPin(GPIO_INPUT_1_GPIO_Port, GPIO_INPUT_1_Pin);
  return PinSate;
}

/* PC13 is polled as a user input and mirrored to the PB7 LED. */
GPIO_PinState Read_GPIOIN_USER_RST(void)
{
  uint16_t PinSate = HAL_GPIO_ReadPin(USER_RST_GPIO_Port, USER_RST_Pin);
  return PinSate;
}

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void)
{
  /* USER CODE BEGIN 1 */
  rx_idx = 0;
  Transfer_Cplt = 0;
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* HSI/PLL supplies 32 MHz to CPU and both peripheral buses.
   * PWM prescalers depend on this clock configuration.
   */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM9_Init();
  MX_TIM1_Init();
  MX_TIM4_Init();
  MX_ADC1_Init();
  MX_TIM10_Init();
  /* USER CODE BEGIN 2 */
  HAL_UART_Receive_IT(&huart1, &rx_data, 1);  /* Begin interrupt-driven USART1 reception. */
  __HAL_UART_ENABLE_IT(&huart1, UART_IT_RXNE); /* Enable the receive-data interrupt. */

  /* ADC conversions and encoder counting run while foreground logging blocks. */
  HAL_ADC_Start_DMA(&hadc1, DMA_buffer, ADC_BUF_SIZE);
  Encoder_Init();

  /* Start all four independent PWM outputs on channel 1. */
  HAL_TIM_Base_Start(&htim2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1); /* PWM output: PA15. */

  HAL_TIM_Base_Start(&htim3);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1); /* PWM output: PA6. */

  HAL_TIM_Base_Start(&htim10);
  HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1); /* PWM output: PF6. */

  HAL_TIM_Base_Start(&htim9);
  HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_1); /* PWM output: PE5. */

  Timer2_Set_Period_Duty(10, 50); /* Requested period: 10 us; requested duty: 50%. */
  Timer3_Set_Period_Duty(10, 50);
  Timer10_Set_Period_Duty(10, 50);
  Timer9_Set_Period_Duty(10, 50);

  /* GPIO initialization first drives these low; the demo then drives them high. */
  Write_HIGH_LOW_GPIOOUT_PIN0(SET);
  Write_HIGH_LOW_GPIOOUT_PIN1(SET);
  Write_HIGH_LOW_GPIOOUT_PIN2(SET);
  Write_HIGH_LOW_GPIOOUT_PIN3(SET);
  Write_HIGH_LOW_GPIOOUT_PIN4(SET);
  Write_HIGH_LOW_GPIOOUT_PIN5(SET);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* Echo only complete blocks. Shorter input remains buffered until filled. */
    if (Transfer_Cplt)
    {
      for (int i = 0; i < RX_BUFFER_SIZE; i++)
        SerialPutByte(rx_buffer[i]);
      Transfer_Cplt = 0;
    }

    /* ADC logging adds a 1 s delay; flags refer to the preceding encoder poll. */
    if (ADCs_Rd_Flag == 1 && Encoder1_Flag == 0 && Encoder2_Flag == 0)
    {
      printf("\n\r");
      printf("\n\r");
      printf("ADCCH0: %.3f , ADCCH2: %.3f , ADCCH3: %.3f , ADCCH4: %.3f , ADCCH5: %.3f", ADC_buffer[0], ADC_buffer[2], ADC_buffer[3], ADC_buffer[4], ADC_buffer[5]);
      ADCs_Rd_Flag = 0;
      HAL_Delay(1000);
    }

    /* Poll both counters and report only encoders whose sampled count changed. */
    Encoder_DIRTIM1 = EncoderTIM1_Get_Status();
    Encoder_DIRTIM4 = EncoderTIM4_Get_Status();

    if (Encoder1_Flag == 1)
    {
      printf("\n\r");
      printf("\n\r");
      printf("Enco#1=>Degree:%.1f , Dir: %d , Revo: %d" , ENCO_DEGREETIM1, Encoder_DIRTIM1, Enco1_Revo);
      Encoder1_Flag = 0;

    }

    if (Encoder2_Flag == 1)
    {
      printf("\n\r");
      printf("\n\r");
      printf("Enco#2=>Degree:%.1f , Dir: %d , Revo: %d" , ENCO_DEGREETIM4, Encoder_DIRTIM4, Enco2_Revo);
      Encoder2_Flag = 0;
    }

    if (GPIO_PIN_SET == Read_GPIOIN_USER_RST())
    {
      HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, SET);
    }
    else if (GPIO_PIN_RESET == Read_GPIOIN_USER_RST())
    {
      HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, RESET);
    }

    /* This additional delay makes the foreground polling rate intentionally slow. */
    HAL_Delay(500);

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
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);
  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 96;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV6;
  RCC_OscInitStruct.PLL.PLLQ = 2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_USART1|RCC_PERIPHCLK_USART3;
  PeriphClkInitStruct.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
  PeriphClkInitStruct.Usart3ClockSelection = RCC_USART3CLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */
  /* Six DMA ranks are configured even though the application reports five. */

  /* USER CODE END ADC1_Init 1 */
  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 6;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = ADC_REGULAR_RANK_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = ADC_REGULAR_RANK_6;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI1;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 10;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 10;
  if (HAL_TIM_Encoder_Init(&htim1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */
  /* Period/pulse expressions below are manual edits outside USER CODE regions;
   * CubeMX regeneration can replace them. See README.md before regenerating.
   */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 32-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = (TIM2_PWM_Time*100.2)/100;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse =((TIM2_PWM_Time*100.2)/100)*(TIM2_PWM_Duty+2)/100 ;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */
  /* Period/pulse expressions below are manual edits outside USER CODE regions;
   * CubeMX regeneration can replace them. See README.md before regenerating.
   */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 32-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = (TIM3_PWM_Time*100.2)/100;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse =((TIM3_PWM_Time*100.2)/100)*(TIM3_PWM_Duty+2)/100 ;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI1;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 10;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 10;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief TIM9 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM9_Init(void)
{

  /* USER CODE BEGIN TIM9_Init 0 */

  /* USER CODE END TIM9_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM9_Init 1 */
  /* Period/pulse expressions below are manual edits outside USER CODE regions;
   * CubeMX regeneration can replace them. See README.md before regenerating.
   */

  /* USER CODE END TIM9_Init 1 */
  htim9.Instance = TIM9;
  htim9.Init.Prescaler = 32-1;
  htim9.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim9.Init.Period = (TIM9_PWM_Time*100.2)/100;
  htim9.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim9.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim9) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim9, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim9) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse =((TIM9_PWM_Time*100.2)/100)*(TIM9_PWM_Duty+2)/100 ;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim9, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM9_Init 2 */

  /* USER CODE END TIM9_Init 2 */
  HAL_TIM_MspPostInit(&htim9);

}

/**
  * @brief TIM10 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM10_Init(void)
{

  /* USER CODE BEGIN TIM10_Init 0 */

  /* USER CODE END TIM10_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM10_Init 1 */
  /* Period/pulse expressions below are manual edits outside USER CODE regions;
   * CubeMX regeneration can replace them. See README.md before regenerating.
   */

  /* USER CODE END TIM10_Init 1 */
  htim10.Instance = TIM10;
  htim10.Init.Prescaler = 32-1;
  htim10.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim10.Init.Period = (TIM10_PWM_Time*100.2)/100;
  htim10.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim10.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim10) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim10) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse =((TIM10_PWM_Time*100.2)/100)*(TIM10_PWM_Duty+2)/100 ;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim10, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM10_Init 2 */

  /* USER CODE END TIM10_Init 2 */
  HAL_TIM_MspPostInit(&htim10);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_OUT0_Pin|GPIO_OUT1_Pin|GPIO_OUT2_Pin|GPIO_OUT3_Pin
                          |GPIO_OUT4_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIO_OUT5_GPIO_Port, GPIO_OUT5_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : USER_RST_Pin */
  GPIO_InitStruct.Pin = USER_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_RST_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : GPIO_INPUT_0_Pin GPIO_INPUT_1_Pin */
  GPIO_InitStruct.Pin = GPIO_INPUT_0_Pin|GPIO_INPUT_1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : GPIO_OUT0_Pin GPIO_OUT1_Pin GPIO_OUT2_Pin GPIO_OUT3_Pin
                           GPIO_OUT4_Pin */
  GPIO_InitStruct.Pin = GPIO_OUT0_Pin|GPIO_OUT1_Pin|GPIO_OUT2_Pin|GPIO_OUT3_Pin
                          |GPIO_OUT4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : GPIO_OUT5_Pin */
  GPIO_InitStruct.Pin = GPIO_OUT5_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIO_OUT5_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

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

#ifdef  USE_FULL_ASSERT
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

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
