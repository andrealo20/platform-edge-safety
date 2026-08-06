/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Board #1 – LiDAR + Servo + IR sensors, sends zone data,
  * receives train flag from Board 2 to disable security
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "stm32f429i_discovery_lcd.h"
#include "stm32f429i_discovery.h"
/* USER CODE END Includes */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA2D_HandleTypeDef hdma2d;
I2C_HandleTypeDef hi2c3;
LTDC_HandleTypeDef hltdc;
SPI_HandleTypeDef hspi5;
TIM_HandleTypeDef htim2;
UART_HandleTypeDef huart5;
UART_HandleTypeDef huart1;
SDRAM_HandleTypeDef hsdram1;

/* USER CODE BEGIN PV */

/* ---------- LiDAR (TFmini-S via USART1) ---------- */
uint8_t temp_byte;           /* one-byte buffer filled by USART1 RX interrupt   */
uint8_t packet[9];           /* accumulates a full 9-byte TFmini-S data frame   */
uint8_t packet_index = 0;    /* write position inside packet[]                  */
uint16_t distance = 0;       /* latest distance reading in centimetres          */
char display_str[30];        /* formatted string for the LCD distance line      */

/* ---------- IR sensor LCD strings ---------- */
char ir1_str[30];
char ir2_str[30];

/* ---------- Servo sweep ---------- */
uint16_t servo_pulse = 500;  /* current TIM2 compare value (maps to pulse width)*/
int8_t servo_step = 60;      /* increment per tick; sign reverses at limits     */
uint32_t last_servo_time = 0;/* timestamp of the last servo update              */

/* ---------- UART5 TX – zone flags sent to Board 2 ---------- */
char tx_buf[10];

/* ---------- UART5 RX – train flag received from Board 2 ---------- */
char rx5_byte;               /* one-byte buffer for UART5 RX interrupt          */
char rx5_buffer[10];         /* accumulates characters until newline            */
uint8_t rx5_index = 0;
volatile int train_flag = 0; /* 1 when Board 2 reports a train at the station   */

/* Prevents redrawing the "DISABLED" screen every loop iteration */
uint8_t disabled_displayed = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_FMC_Init(void);
static void MX_LTDC_Init(void);
static void MX_SPI5_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_DMA2D_Init(void);
static void MX_I2C3_Init(void);
static void MX_TIM2_Init(void);
static void MX_UART5_Init(void);
static void MX_ADC1_Init(void);

/* USER CODE BEGIN PFP */
uint32_t Read_ADC_Channel(uint32_t Channel);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */

/* ===================================================================
 * UART RX interrupt callback
 * Two sources share this handler:
 * USART1 – assembles 9-byte TFmini-S packets (header 0x59 0x59)
 * UART5  – collects newline-terminated strings ("0\n" or "1\n")
 * carrying the train-presence flag from Board 2
 * =================================================================== */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    /* --- USART1: TFmini-S LiDAR frame assembly --- */
    if (huart->Instance == USART1)
    {
        packet[packet_index] = temp_byte;

        /* Byte 0 must be the header marker 0x59 */
        if (packet_index == 0 && packet[0] != 0x59)
        {
            packet_index = 0;
        }
        /* Byte 1 must also be 0x59 to confirm a valid header */
        else if (packet_index == 1 && packet[1] != 0x59)
        {
            packet_index = 0;
        }
        else
        {
            packet_index++;
        }

        /* All 9 bytes received – extract the 16-bit distance (little-endian) */
        if (packet_index == 9)
        {
            distance = packet[2] + (packet[3] << 8);
            packet_index = 0;
        }

        HAL_UART_Receive_IT(&huart1, &temp_byte, 1);
    }

    /* --- UART5: train flag from Board 2 --- */
    else if (huart->Instance == UART5)
    {
        /* Newline marks end of message; parse the accumulated digits */
        if (rx5_byte == '\n')
        {
            rx5_buffer[rx5_index] = '\0';
            int val = 0;
            sscanf(rx5_buffer, "%d", &val);
            train_flag = val;
            rx5_index = 0;
        }
        else
        {
            rx5_buffer[rx5_index++] = rx5_byte;
            if (rx5_index >= 10) rx5_index = 0;
        }

        HAL_UART_Receive_IT(&huart5, (uint8_t *)&rx5_byte, 1);
    }
}

/* ===================================================================
 * Read_ADC_Channel
 * Selects the given channel on ADC1, runs a single polled conversion,
 * and returns the 12-bit result (0–4095).
 * =================================================================== */
uint32_t Read_ADC_Channel(uint32_t Channel)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel = Channel;
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_15CYCLES;

    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
    {
        Error_Handler();
    }

    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 10);
    uint32_t adc_val = HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);

    return adc_val;
}

/* USER CODE END 0 */

int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FMC_Init();
  MX_LTDC_Init();
  MX_SPI5_Init();
  MX_USART1_UART_Init();
  MX_DMA2D_Init();
  MX_I2C3_Init();
  MX_TIM2_Init();
  MX_UART5_Init();
  MX_ADC1_Init();

  /* USER CODE BEGIN 2 */

  /* --- LCD: white background, black text, 16-pt font --- */
  BSP_LCD_Init();
  BSP_LCD_LayerDefaultInit(1, LCD_FRAME_BUFFER);
  BSP_LCD_SelectLayer(1);
  BSP_LCD_DisplayOn();

  BSP_LCD_Clear(LCD_COLOR_WHITE);
  BSP_LCD_SetTextColor(LCD_COLOR_BLACK);
  BSP_LCD_SetBackColor(LCD_COLOR_WHITE);
  BSP_LCD_SetFont(&Font16);

  BSP_LCD_DisplayStringAt(0, 60, (uint8_t *)"SECURITY SYSTEM", CENTER_MODE);

  /* Start interrupt-driven UART reception on both ports */
  HAL_UART_Receive_IT(&huart1, &temp_byte, 1);            /* LiDAR on USART1 */
  HAL_UART_Receive_IT(&huart5, (uint8_t *)&rx5_byte, 1);  /* Board 2 on UART5 */

  /* Start servo PWM output */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);

  uint16_t last_distance = 0xFFFF;  /* forces an LCD update on the first pass */
  uint32_t last_lidar_display_time = HAL_GetTick();
  last_servo_time = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      /* --------------------------------------------------------
       * TRAIN FLAG CHECK
       * When Board 2 detects a train, stop all scanning and
       * display "DISABLED" until the train leaves.
       * -------------------------------------------------------- */
      if (train_flag)
      {
          /* Park the servo (pulse = 0 disables the output) */
          __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);

          /* Draw the disabled screen only once to avoid flicker */
          if (!disabled_displayed)
          {
              BSP_LCD_Clear(LCD_COLOR_WHITE);
              BSP_LCD_SetTextColor(LCD_COLOR_RED);
              BSP_LCD_DisplayStringAt(0, 60, (uint8_t *)"SECURITY SYSTEM", CENTER_MODE);
              BSP_LCD_DisplayStringAt(0, 120, (uint8_t *)"   DISABLED    ", CENTER_MODE);
              BSP_LCD_SetTextColor(LCD_COLOR_BLACK);
              BSP_LCD_DisplayStringAt(0, 160, (uint8_t *)"Train at station", CENTER_MODE);
              disabled_displayed = 1;
              last_distance = 0xFFFF;
          }
      }
      else
      {
          /* --------------------------------------------------------
           * RE-ENABLE after train leaves
           * Clear the disabled screen and restore the normal layout.
           * -------------------------------------------------------- */
          if (disabled_displayed)
          {
              BSP_LCD_Clear(LCD_COLOR_WHITE);
              BSP_LCD_SetTextColor(LCD_COLOR_BLACK);
              BSP_LCD_SetBackColor(LCD_COLOR_WHITE);
              BSP_LCD_DisplayStringAt(0, 60, (uint8_t *)"SECURITY SYSTEM", CENTER_MODE);
              disabled_displayed = 0;
          }

          /* --------------------------------------------------------
                     * READ IR SENSORS
                     * PA1 (ADC CH1) = yellow-zone IR
                     * PA2 (ADC CH2) = red-zone IR
                     * Both sensors strictly use the same threshold.
                     * -------------------------------------------------------- */
                    uint32_t ir1_adc = Read_ADC_Channel(ADC_CHANNEL_1);
                    uint32_t ir2_adc = Read_ADC_Channel(ADC_CHANNEL_2);

                    uint32_t ir_threshold = 40;

                    int yellow_zone = (ir1_adc > ir_threshold) ? 1 : 0;
                    int red_zone    = (ir2_adc > ir_threshold) ? 1 : 0;

                    /* --------------------------------------------------------
                     * LiDAR OVERRIDE (Both Zones)
                     * If LiDAR detects an object < 20 cm, force Red Zone ON.
                     * If LiDAR detects an object < 32 cm, force Yellow Zone ON.
                     * -------------------------------------------------------- */
                    if (distance > 0)
                    {
                        if (distance < 20)
                        {
                            red_zone = 1;
                        }
                        else if (distance < 32)
                        {
                            yellow_zone = 1;
                        }
                    }

                    /* --------------------------------------------------------
                     * LCD – LiDAR distance (updated at most every 250 ms)
                     * Colour changes with proximity
                     * -------------------------------------------------------- */
                    if ((HAL_GetTick() - last_lidar_display_time) >= 250)
                    {
              last_lidar_display_time = HAL_GetTick();

              if (distance != last_distance)
              {
                  if (distance > 0 && distance < 18) {
                      BSP_LCD_SetTextColor(LCD_COLOR_RED);
                  } else if (distance > 0 && distance < 27) {
                      BSP_LCD_SetTextColor(LCD_COLOR_ORANGE);
                  } else {
                      BSP_LCD_SetTextColor(LCD_COLOR_BLACK);
                  }

                  sprintf(display_str, "LiDAR: %5d cm   ", distance);
                  BSP_LCD_DisplayStringAt(0, 120, (uint8_t *)display_str, CENTER_MODE);
                  last_distance = distance;
              }
          }

          /* --------------------------------------------------------
           * LCD – Yellow-zone IR status
           * -------------------------------------------------------- */
          if (yellow_zone) {
              BSP_LCD_SetTextColor(LCD_COLOR_ORANGE);
              sprintf(ir1_str, "YEL: DETECT");
          } else {
              BSP_LCD_SetTextColor(LCD_COLOR_BLACK);
              sprintf(ir1_str, "YEL: CLEAR ");
          }
          BSP_LCD_DisplayStringAt(0, 160, (uint8_t *)ir1_str, CENTER_MODE);

          /* --------------------------------------------------------
           * LCD – Red-zone IR status
           * Note: Will display "DETECT" if LiDAR overrides the zone.
           * -------------------------------------------------------- */
          if (red_zone) {
              BSP_LCD_SetTextColor(LCD_COLOR_RED);
              sprintf(ir2_str, "RED: DETECT");
          } else {
              BSP_LCD_SetTextColor(LCD_COLOR_BLACK);
              sprintf(ir2_str, "RED: CLEAR ");
          }
          BSP_LCD_DisplayStringAt(0, 200, (uint8_t *)ir2_str, CENTER_MODE);

          /* --------------------------------------------------------
           * UART5 TX – send zone flags to Board 2
           * Format: "yellow,red\n"  (e.g. "0,1\n")
           * -------------------------------------------------------- */
          uint8_t len = sprintf(tx_buf, "%d,%d\n", yellow_zone, red_zone);
          HAL_UART_Transmit(&huart5, (uint8_t *)tx_buf, len, 10);

          /* --------------------------------------------------------
           * SERVO SWEEP
           * Steps the pulse width every 5 ms.
           * Bounces between 1100 and 1900 (~90 deg total arc).
           * -------------------------------------------------------- */
          if ((HAL_GetTick() - last_servo_time) >= 5)
          {
              last_servo_time = HAL_GetTick();
              servo_pulse += servo_step;

              if (servo_pulse >= 1900)
              {
                  servo_pulse = 1900;
                  servo_step = -servo_step;
              }
              else if (servo_pulse <= 1100)
              {
                  servo_pulse = 1100;
                  servo_step = -servo_step;
              }
              __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, servo_pulse);
          }
      }

      HAL_Delay(50);

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * HSI 16 MHz -> PLL -> 180 MHz SYSCLK
  * APB1 = 45 MHz (timers x2 = 90 MHz), APB2 = 90 MHz
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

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
  * @brief  ADC1 – 12-bit, single conversion, software trigger.
  * Used for reading the analogue IR sensors on PA1 and PA2.
  */
static void MX_ADC1_Init(void)
{
  __HAL_RCC_ADC1_CLK_ENABLE();
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK) { Error_Handler(); }
}

/** @brief  DMA2D – memory-to-memory mode for the LCD frame buffer. */
static void MX_DMA2D_Init(void)
{
  hdma2d.Instance = DMA2D;
  hdma2d.Init.Mode = DMA2D_M2M;
  hdma2d.Init.ColorMode = DMA2D_OUTPUT_ARGB8888;
  hdma2d.Init.OutputOffset = 0;
  hdma2d.LayerCfg[1].InputOffset = 0;
  hdma2d.LayerCfg[1].InputColorMode = DMA2D_INPUT_ARGB8888;
  hdma2d.LayerCfg[1].AlphaMode = DMA2D_NO_MODIF_ALPHA;
  hdma2d.LayerCfg[1].InputAlpha = 0;
  if (HAL_DMA2D_Init(&hdma2d) != HAL_OK) { Error_Handler(); }
  if (HAL_DMA2D_ConfigLayer(&hdma2d, 1) != HAL_OK) { Error_Handler(); }
}

/** @brief  I2C3 – on-board touch-screen / IO expander. */
static void MX_I2C3_Init(void)
{
  hi2c3.Instance = I2C3;
  hi2c3.Init.ClockSpeed = 100000;
  hi2c3.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK) { Error_Handler(); }
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c3, I2C_ANALOGFILTER_ENABLE) != HAL_OK) { Error_Handler(); }
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c3, 0) != HAL_OK) { Error_Handler(); }
}

/** @brief  LTDC – LCD-TFT display controller (ILI9341, 240x320). */
static void MX_LTDC_Init(void)
{
  LTDC_LayerCfgTypeDef pLayerCfg = {0};
  LTDC_LayerCfgTypeDef pLayerCfg1 = {0};
  hltdc.Instance = LTDC;
  hltdc.Init.HSPolarity = LTDC_HSPOLARITY_AL;
  hltdc.Init.VSPolarity = LTDC_VSPOLARITY_AL;
  hltdc.Init.DEPolarity = LTDC_DEPOLARITY_AL;
  hltdc.Init.PCPolarity = LTDC_PCPOLARITY_IPC;
  hltdc.Init.HorizontalSync = 8;
  hltdc.Init.VerticalSync = 0;
  hltdc.Init.AccumulatedHBP = 37;
  hltdc.Init.AccumulatedVBP = 3;
  hltdc.Init.AccumulatedActiveW = 277;
  hltdc.Init.AccumulatedActiveH = 323;
  hltdc.Init.TotalWidth = 287;
  hltdc.Init.TotalHeigh = 327;
  hltdc.Init.Backcolor.Blue = 0;
  hltdc.Init.Backcolor.Green = 0;
  hltdc.Init.Backcolor.Red = 0;
  if (HAL_LTDC_Init(&hltdc) != HAL_OK) { Error_Handler(); }
  pLayerCfg.PixelFormat = LTDC_PIXEL_FORMAT_ARGB8888;
  pLayerCfg.BlendingFactor1 = LTDC_BLENDING_FACTOR1_CA;
  pLayerCfg.BlendingFactor2 = LTDC_BLENDING_FACTOR2_CA;
  if (HAL_LTDC_ConfigLayer(&hltdc, &pLayerCfg, 0) != HAL_OK) { Error_Handler(); }
  pLayerCfg1.PixelFormat = LTDC_PIXEL_FORMAT_ARGB8888;
  pLayerCfg1.BlendingFactor1 = LTDC_BLENDING_FACTOR1_CA;
  pLayerCfg1.BlendingFactor2 = LTDC_BLENDING_FACTOR2_CA;
  if (HAL_LTDC_ConfigLayer(&hltdc, &pLayerCfg1, 1) != HAL_OK) { Error_Handler(); }
}

/** @brief  SPI5 – LCD command/data interface (ILI9341 init). */
static void MX_SPI5_Init(void)
{
  hspi5.Instance = SPI5;
  hspi5.Init.Mode = SPI_MODE_MASTER;
  hspi5.Init.Direction = SPI_DIRECTION_2LINES;
  hspi5.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi5.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi5.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi5.Init.NSS = SPI_NSS_SOFT;
  hspi5.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi5.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi5.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi5.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi5.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi5) != HAL_OK) { Error_Handler(); }
}

/**
  * @brief  TIM2 – servo PWM.
  * PSC = 89 -> 1 MHz tick, ARR = 9999 -> 100 Hz.
  */
static void MX_TIM2_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 90-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 10000-1;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK) { Error_Handler(); }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK) { Error_Handler(); }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK) { Error_Handler(); }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) { Error_Handler(); }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) { Error_Handler(); }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) { Error_Handler(); }
  HAL_TIM_MspPostInit(&htim2);
}

/**
  * @brief  UART5 – 9600 baud, bidirectional link with Board 2.
  * TX sends "yellow,red\n"; RX receives "0\n"/"1\n" train flag.
  */
static void MX_UART5_Init(void)
{
  huart5.Instance = UART5;
  huart5.Init.BaudRate = 9600;
  huart5.Init.WordLength = UART_WORDLENGTH_8B;
  huart5.Init.StopBits = UART_STOPBITS_1;
  huart5.Init.Parity = UART_PARITY_NONE;
  huart5.Init.Mode = UART_MODE_TX_RX;
  huart5.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart5.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart5) != HAL_OK) { Error_Handler(); }
  HAL_NVIC_SetPriority(UART5_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(UART5_IRQn);
}

/** @brief  USART1 – 115200 baud for TFmini-S LiDAR (interrupt-driven RX). */
static void MX_USART1_UART_Init(void)
{
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK) { Error_Handler(); }
}

/** @brief  FMC / SDRAM – frame buffer memory for the LCD. */
static void MX_FMC_Init(void)
{
  FMC_SDRAM_TimingTypeDef SdramTiming = {0};
  hsdram1.Instance = FMC_SDRAM_DEVICE;
  hsdram1.Init.SDBank = FMC_SDRAM_BANK2;
  hsdram1.Init.ColumnBitsNumber = FMC_SDRAM_COLUMN_BITS_NUM_8;
  hsdram1.Init.RowBitsNumber = FMC_SDRAM_ROW_BITS_NUM_12;
  hsdram1.Init.MemoryDataWidth = FMC_SDRAM_MEM_BUS_WIDTH_16;
  hsdram1.Init.InternalBankNumber = FMC_SDRAM_INTERN_BANKS_NUM_2;
  hsdram1.Init.CASLatency = FMC_SDRAM_CAS_LATENCY_1;
  hsdram1.Init.WriteProtection = FMC_SDRAM_WRITE_PROTECTION_DISABLE;
  hsdram1.Init.SDClockPeriod = FMC_SDRAM_CLOCK_DISABLE;
  hsdram1.Init.ReadBurst = FMC_SDRAM_RBURST_DISABLE;
  hsdram1.Init.ReadPipeDelay = FMC_SDRAM_RPIPE_DELAY_2;
  SdramTiming.LoadToActiveDelay = 16;
  SdramTiming.ExitSelfRefreshDelay = 16;
  SdramTiming.SelfRefreshTime = 16;
  SdramTiming.RowCycleDelay = 16;
  SdramTiming.WriteRecoveryTime = 16;
  SdramTiming.RPDelay = 16;
  SdramTiming.RCDDelay = 16;
  if (HAL_SDRAM_Init(&hsdram1, &SdramTiming) != HAL_OK) { Error_Handler(); }
}

/**
  * @brief  GPIO – all Board 1 pins.
  * PA1,PA2: analogue (IR sensors)  |  PF6: buzzer
  * PG13,PG14: on-board LEDs        |  PA0: servo (via MspPostInit)
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /* Default output levels */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_5, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOF, GPIO_PIN_6, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOC, NCS_MEMS_SPI_Pin|CSX_Pin|OTG_FS_PSO_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(ACP_RST_GPIO_Port, ACP_RST_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOD, RDX_Pin|WRX_DCX_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOG, LD3_Pin|LD4_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);

  /* PA1, PA2 – analogue mode for IR sensors */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* PE5 */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* PF6 – buzzer */
  GPIO_InitStruct.Pin = GPIO_PIN_6;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /* Board-level SPI chip-select pins */
  GPIO_InitStruct.Pin = NCS_MEMS_SPI_Pin|CSX_Pin|OTG_FS_PSO_Pin;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = ACP_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(ACP_RST_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = OTG_FS_OC_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(OTG_FS_OC_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = BOOT1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  HAL_GPIO_Init(BOOT1_GPIO_Port, &GPIO_InitStruct);

  /* USB OTG HS */
  GPIO_InitStruct.Pin = OTG_HS_ID_Pin|OTG_HS_DM_Pin|OTG_HS_DP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF12_OTG_HS_FS;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = VBUS_HS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(VBUS_HS_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = TE_Pin;
  HAL_GPIO_Init(TE_GPIO_Port, &GPIO_InitStruct);

  /* LCD data/command select */
  GPIO_InitStruct.Pin = RDX_Pin|WRX_DCX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* On-board LEDs */
  GPIO_InitStruct.Pin = LD3_Pin|LD4_Pin;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /* PB3 */
  GPIO_InitStruct.Pin = GPIO_PIN_3;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1) {}
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) {}
#endif
