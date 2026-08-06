/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Board #2 – Receives zone data from Board 1, drives
  *                   RGB LED + buzzer alerts, sends train flag back
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "stm32f429i_discovery_lcd.h"
#include "stm32f429i_discovery_sdram.h"
/* USER CODE END Includes */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
UART_HandleTypeDef huart5;

/* USER CODE BEGIN PV */

/* ---------- RGB LED pin definitions ---------- */
#define LED_R_PIN  GPIO_PIN_4       /* PD4 – red channel   */
#define LED_G_PIN  GPIO_PIN_5       /* PD5 – green channel */
#define LED_B_PIN  GPIO_PIN_7       /* PD7 – blue channel  */
#define LED_PORT   GPIOD

/* ---------- Buzzer pin ---------- */
#define BUZZER_PIN GPIO_PIN_6       /* PF6 */
#define BUZZER_PORT GPIOF

/* ---------- UART5 RX state machine ---------- */
char rx_byte;                       /* single-byte buffer filled by interrupt  */
char rx_buffer[30];                 /* accumulates chars until newline arrives  */
uint8_t rx_index = 0;               /* write position inside rx_buffer         */
volatile uint8_t data_ready = 0;    /* set in ISR when a full line is received */

/* ---------- Zone flags received from Board 1 ---------- */
int remote_yellow = 0;              /* 1 = yellow-zone IR triggered on Board 1 */
int remote_red = 0;                 /* 1 = red-zone IR triggered on Board 1    */

/* ---------- UART5 TX – train flag sent back to Board 1 ---------- */
char tx_flag[4];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_UART5_Init(void);
static void MX_FMC_Init(void);

/* USER CODE BEGIN PFP */
uint32_t Read_ADC_Channel(uint32_t Channel);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */

/* ===================================================================
 * UART5 RX callback
 * Board 1 sends "yellow,red\n" (e.g. "0,1\n").
 * Bytes are accumulated one at a time; when '\n' arrives the line
 * is null-terminated and data_ready is set for the main loop.
 * =================================================================== */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == UART5) {
        if (rx_byte == '\n') {
            rx_buffer[rx_index] = '\0';
            data_ready = 1;
            rx_index = 0;
        } else {
            rx_buffer[rx_index++] = rx_byte;
            if (rx_index >= 30) rx_index = 0;
        }
        HAL_UART_Receive_IT(&huart5, (uint8_t *)&rx_byte, 1);
    }
}

/* ===================================================================
 * Read_ADC_Channel
 * Configures ADC1 for the specified channel, runs a single polled
 * conversion, and returns the 12-bit result (0–4095).
 * =================================================================== */
uint32_t Read_ADC_Channel(uint32_t Channel) {
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel = Channel;
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_15CYCLES;
    HAL_ADC_ConfigChannel(&hadc1, &sConfig);
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 10);
    uint32_t val = HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    return val;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void) {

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
  MX_ADC1_Init();
  MX_UART5_Init();
  MX_FMC_Init();

  /* USER CODE BEGIN 2 */

  /* --- LCD: layer 1, white background, 20-pt font --- */
  BSP_LCD_Init();
  BSP_LCD_LayerDefaultInit(1, LCD_FRAME_BUFFER);
  BSP_LCD_SelectLayer(1);
  BSP_LCD_DisplayOn();
  BSP_LCD_Clear(LCD_COLOR_WHITE);
  BSP_LCD_SetFont(&Font20);

  /* Buzzer beep state tracking */
  int previous_zone = 0;       /* 0 = safe, 1 = yellow, 2 = red              */
  int beep_toggles = 0;        /* counts on/off edges; 6 = three full beeps  */
  uint32_t last_beep_tick = 0;
  uint32_t last_led_tick = 0;

  /* Only transmit the train flag when its value changes */
  int prev_train = -1;

  /* Start interrupt-driven UART5 reception */
  HAL_UART_Receive_IT(&huart5, (uint8_t *)&rx_byte, 1);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
        /* --------------------------------------------------------
         * 1. LOCAL TRAIN SENSOR
         * Analogue IR sensor on PA5 (ADC CH5) detects whether
         * a train is present at the station.
         * ADC value > 500 means an object is within close range.
         * -------------------------------------------------------- */
        uint32_t ir_val = Read_ADC_Channel(ADC_CHANNEL_5);
        int train_at_station = (ir_val > 500) ? 1 : 0;

        /* --------------------------------------------------------
         * SEND TRAIN FLAG TO BOARD 1
         * Only transmitted when the state changes to avoid
         * flooding the UART link with redundant data.
         * Format: "0\n" (no train) or "1\n" (train present)
         * -------------------------------------------------------- */
        if (train_at_station != prev_train) {
            uint8_t len = sprintf(tx_flag, "%d\n", train_at_station);
            HAL_UART_Transmit(&huart5, (uint8_t *)tx_flag, len, 10);
            prev_train = train_at_station;
        }

        /* --------------------------------------------------------
         * 2. PARSE ZONE DATA FROM BOARD 1
         * Expected format: "yellow,red\n" with values 0 or 1.
         * If parsing fails both flags default to 0 (safe).
         * -------------------------------------------------------- */
        if (data_ready) {
            int parsed = sscanf(rx_buffer, "%d,%d", &remote_yellow, &remote_red);
            if (parsed != 2) {
                remote_yellow = 0;
                remote_red = 0;
            }
            memset(rx_buffer, 0, sizeof(rx_buffer));
            data_ready = 0;
        }

        /* --------------------------------------------------------
         * 3. OUTPUT LOGIC – LCD + LED + BUZZER
         * Two mutually exclusive modes:
         *   A) Train present  -> warning on LCD, all outputs off
         *   B) No train       -> react to zone flags from Board 1
         * -------------------------------------------------------- */
        if (train_at_station) {
            /* --- MODE A: train at station --- */
            BSP_LCD_SetTextColor(LCD_COLOR_RED);
            BSP_LCD_DisplayStringAt(0, 50, (uint8_t *)"TRAIN APPROACHING", CENTER_MODE);

            /* Clear the zone line */
            BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
            BSP_LCD_DisplayStringAt(0, 120, (uint8_t *)"                ", CENTER_MODE);

            /* All outputs off while a train is present */
            HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(LED_PORT, LED_R_PIN | LED_G_PIN | LED_B_PIN, GPIO_PIN_RESET);
        }
        else {
            /* --- MODE B: no train – safety system active --- */
            BSP_LCD_SetTextColor(LCD_COLOR_GREEN);
            BSP_LCD_DisplayStringAt(0, 50, (uint8_t *)"    NO TRAIN     ", CENTER_MODE);

            if (remote_red == 1) {
                /* ---- RED ZONE ----
                 * Solid red LED, continuous buzzer */
                BSP_LCD_SetTextColor(LCD_COLOR_RED);
                BSP_LCD_DisplayStringAt(0, 120, (uint8_t *)"   RED ZONE!    ", CENTER_MODE);

                HAL_GPIO_WritePin(LED_PORT, LED_R_PIN, GPIO_PIN_SET);
                HAL_GPIO_WritePin(LED_PORT, LED_G_PIN | LED_B_PIN, GPIO_PIN_RESET);
                HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_SET);

                previous_zone = 2;
            }
            else if (remote_yellow == 1) {
                /* ---- YELLOW ZONE ----
                 * R + G channels high = yellow on a common-cathode RGB LED.
                 * Three short beeps play when first entering this zone. */
                BSP_LCD_SetTextColor(LCD_COLOR_ORANGE);
                BSP_LCD_DisplayStringAt(0, 120, (uint8_t *)"  YELLOW ZONE   ", CENTER_MODE);

                /* Reset the beep sequence on zone entry */
                if (previous_zone != 1) {
                    beep_toggles = 0;
                    last_beep_tick = HAL_GetTick();
                    HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_SET);
                    previous_zone = 1;
                }

                /* 3 beeps = 6 toggle edges, 150 ms between each edge */
                if (beep_toggles < 6) {
                    if (HAL_GetTick() - last_beep_tick >= 150) {
                        HAL_GPIO_TogglePin(BUZZER_PORT, BUZZER_PIN);
                        beep_toggles++;
                        last_beep_tick = HAL_GetTick();
                    }
                } else {
                    HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_RESET);
                }

                HAL_GPIO_WritePin(LED_PORT, LED_R_PIN | LED_G_PIN, GPIO_PIN_SET);
                HAL_GPIO_WritePin(LED_PORT, LED_B_PIN, GPIO_PIN_RESET);
            }
            else {
                /* ---- SAFE (green zone) ----
                 * Green LED only, buzzer off */
                BSP_LCD_SetTextColor(LCD_COLOR_DARKGREEN);
                BSP_LCD_DisplayStringAt(0, 120, (uint8_t *)"      SAFE      ", CENTER_MODE);

                HAL_GPIO_WritePin(LED_PORT, LED_G_PIN, GPIO_PIN_SET);
                HAL_GPIO_WritePin(LED_PORT, LED_R_PIN | LED_B_PIN, GPIO_PIN_RESET);
                HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_RESET);

                previous_zone = 0;
            }
        }

        HAL_Delay(5);

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  *        HSI 16 MHz -> PLL -> 180 MHz SYSCLK
  *        APB1 = 45 MHz (timers x2 = 90 MHz), APB2 = 90 MHz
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
  *         Used for reading the local IR train sensor on PA5.
  */
static void MX_ADC1_Init(void) {
    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion = 1;
    HAL_ADC_Init(&hadc1);
}

/**
  * @brief  UART5 – 9600 baud, bidirectional link with Board 1.
  *         RX receives "yellow,red\n" zone flags (interrupt-driven).
  *         TX sends "0\n" or "1\n" train-presence flag (polled).
  */
static void MX_UART5_Init(void) {
    huart5.Instance = UART5;
    huart5.Init.BaudRate = 9600;
    huart5.Init.WordLength = UART_WORDLENGTH_8B;
    huart5.Init.StopBits = UART_STOPBITS_1;
    huart5.Init.Parity = UART_PARITY_NONE;
    huart5.Init.Mode = UART_MODE_TX_RX;
    huart5.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart5.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart5);
    HAL_NVIC_SetPriority(UART5_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(UART5_IRQn);
}

/**
  * @brief  GPIO – all Board 2 pins.
  *         PD4,PD5,PD7: RGB LED outputs  |  PF6: buzzer output
  *         PA5: analogue input (train IR) |  PC12: UART5 TX  |  PD2: UART5 RX
  */
static void MX_GPIO_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* Enable clocks for all GPIO ports in use */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();

    /* PD4/PD5/PD7 – RGB LED outputs */
    GPIO_InitStruct.Pin = LED_R_PIN | LED_G_PIN | LED_B_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_PORT, &GPIO_InitStruct);

    /* PF6 – buzzer output */
    GPIO_InitStruct.Pin = BUZZER_PIN;
    HAL_GPIO_Init(BUZZER_PORT, &GPIO_InitStruct);

    /* PA5 – analogue input for the local IR train sensor */
    GPIO_InitStruct.Pin = GPIO_PIN_5;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PC12 – UART5 TX */
    GPIO_InitStruct.Pin = GPIO_PIN_12;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF8_UART5;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /* PD2 – UART5 RX */
    GPIO_InitStruct.Pin = GPIO_PIN_2;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);
}

/**
  * @brief  FMC / SDRAM – frame buffer memory for the LCD.
  */
static void MX_FMC_Init(void)
{
  SDRAM_HandleTypeDef hsdram1 = {0};
  FMC_SDRAM_TimingTypeDef SdramTiming = {0};

  hsdram1.Instance = FMC_SDRAM_DEVICE;
  hsdram1.Init.SDBank = FMC_SDRAM_BANK2;
  hsdram1.Init.ColumnBitsNumber = FMC_SDRAM_COLUMN_BITS_NUM_8;
  hsdram1.Init.RowBitsNumber = FMC_SDRAM_ROW_BITS_NUM_12;
  hsdram1.Init.MemoryDataWidth = FMC_SDRAM_MEM_BUS_WIDTH_16;
  hsdram1.Init.InternalBankNumber = FMC_SDRAM_INTERN_BANKS_NUM_4;
  hsdram1.Init.CASLatency = FMC_SDRAM_CAS_LATENCY_3;
  hsdram1.Init.WriteProtection = FMC_SDRAM_WRITE_PROTECTION_DISABLE;
  hsdram1.Init.SDClockPeriod = FMC_SDRAM_CLOCK_PERIOD_2;
  hsdram1.Init.ReadBurst = FMC_SDRAM_RBURST_DISABLE;
  hsdram1.Init.ReadPipeDelay = FMC_SDRAM_RPIPE_DELAY_1;

  SdramTiming.LoadToActiveDelay = 2;
  SdramTiming.ExitSelfRefreshDelay = 7;
  SdramTiming.SelfRefreshTime = 4;
  SdramTiming.RowCycleDelay = 7;
  SdramTiming.WriteRecoveryTime = 2;
  SdramTiming.RPDelay = 2;
  SdramTiming.RCDDelay = 2;

  if (HAL_SDRAM_Init(&hsdram1, &SdramTiming) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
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
