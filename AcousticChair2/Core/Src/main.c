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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "air_sensor.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include "microphone.h"
#include "snore_detector.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SAI_HandleTypeDef hsai_BlockA1;
DMA_HandleTypeDef hdma_sai1_a;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

// ---- Snore detection -> air control ----
// Set once per second from the snore detector, read by the air logic below.
// TODO: left/right localization is not implemented yet, so both flags are
// set together whenever snoring is detected (both bladders are triggered).
static bool is_left_snoring = false;
static bool is_right_snoring = false;

// ---- Microphone + snore detector ----
// One SAI receiver for two microphones.
static Microphone mic;

// Mono (L+R)/2 PCM read from the microphone ring buffer per loop iteration.
#define AUDIO_CHUNK_SAMPLES 256U
static int16_t pcm_block[AUDIO_CHUNK_SAMPLES];

// Snore score (0..1) at or above this is reported as SNORING.
#define SNORE_THRESHOLD 0.80f

// Snores come once per breath, so keep the bladder at the snore pressure
// until no snore has been heard for this long.
#define SNORE_RELEASE_MS 5000U
static uint32_t last_snore_ms = 0;
static bool snore_heard = false;

// Per-second statistics, printed and cleared once per second.
static int32_t peak_1s = 0;
static uint32_t samples_1s = 0;
static uint32_t predictions_1s = 0;
static float max_score_1s = 0.0f;
static uint32_t worst_feed_ms_1s = 0;
static uint32_t ring_max_1s = 0;
static uint32_t snore_errors_1s = 0;

// Persistent state.
static float last_score = 0.0f;
static int last_snore_error = 0;
static uint32_t last_dropped = 0;

// UART print timer.
static uint32_t last_print = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_SAI1_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int __io_putchar(int ch) {
    HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
}

extern uint8_t _estack;
extern uint8_t _Min_Stack_Size;
extern void *_sbrk(ptrdiff_t incr);

// Heap space never handed out by _sbrk (the heap high-water margin).
static uint32_t heap_headroom_bytes(void)
{
    uint32_t top = (uint32_t)_sbrk(0);
    uint32_t limit = (uint32_t)&_estack - (uint32_t)&_Min_Stack_Size;
    return limit - top;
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
  MX_DMA_Init();
  MX_SAI1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  AirSensor_Init();
  AirControl_Init();

  // Route printf / ei_printf to USART2 without a heap-allocated buffer.
  setvbuf(stdout, NULL, _IONBF, 0);

  // Snore detector (Edge Impulse, 48 kHz model).
  if (!snore_detector_init(48000U)) {
      Error_Handler();
  }

  // Initialize microphone driver.
  if (!microphone_init(&mic, &hsai_BlockA1)) {
      Error_Handler();
  }

  // Feed the detector with (left + right) / 2.
  if (!microphone_set_channel(&mic, MICROPHONE_MIX)) {
      Error_Handler();
  }

  // Start stereo DMA recording; the DMA interrupt fills the mono ring buffer.
  if (!microphone_start(&mic)) {
      Error_Handler();
  }

  last_print = HAL_GetTick();
  /* USER CODE END 2 */

  /* Initialize leds */
  /* PB3 is the second deflate output; do not initialize the LED. */

  /* USER CODE BEGIN BSP */
  // air_pressure_sensor test code


  /* USER CODE END BSP */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    // Snoring holds the bladder at 1.0 kPa; otherwise it returns to 0.9 kPa.
    AirControl_SetSnoring(0, is_left_snoring);
    AirControl_SetSnoring(1, is_right_snoring);

    AirControl_Update();
    
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    // ---- Microphone + snore detection ----
    // Audio level in the ring before reading = how far behind the loop is.
    uint32_t ring_level = microphone_ring_level(&mic);
    if (ring_level > ring_max_1s) {
        ring_max_1s = ring_level;
    }

    // Mono (L+R)/2 samples captured by the DMA interrupt.
    size_t count = microphone_read_ring(&mic, pcm_block, AUDIO_CHUNK_SAMPLES);

    // An audio gap breaks the sliding window: restart the detector.
    uint32_t dropped = mic.ring_dropped_blocks;
    if (dropped != last_dropped) {
        last_dropped = dropped;
        snore_detector_reset();
    }

    if (count > 0U) {
        samples_1s += count;

        for (size_t i = 0; i < count; i++) {
            int32_t v = (int32_t)pcm_block[i];
            if (v < 0) {
                v = -v;
            }
            if (v > peak_1s) {
                peak_1s = v;
            }
        }

        // Blocks for MFE + CNN (~26 ms at 80 MHz) whenever a slice completes.
        float score = 0.0f;
        uint32_t t0 = HAL_GetTick();
        SnoreStatus status = snore_detector_feed(pcm_block, count, &score);
        uint32_t feed_ms = HAL_GetTick() - t0;

        if (feed_ms > worst_feed_ms_1s) {
            worst_feed_ms_1s = feed_ms;
        }

        if (status == SNORE_PREDICTION_READY) {
            predictions_1s++;
            last_score = score;
            if (score > max_score_1s) {
                max_score_1s = score;
            }
        } else if (status == SNORE_ERROR) {
            snore_errors_1s++;
            last_snore_error = snore_detector_last_error();
            snore_detector_reset();
        }
    }

    // Once per second: update the snoring flags and print mic status.
    if (HAL_GetTick() - last_print >= 1000U) {

        last_print = HAL_GetTick();

        bool snoring = (predictions_1s > 0U && max_score_1s >= SNORE_THRESHOLD);

        if (snoring) {
            last_snore_ms = last_print;
            snore_heard = true;
        }
        bool snore_active = snore_heard &&
                            (last_print - last_snore_ms) < SNORE_RELEASE_MS;

        // TODO: replace with left/right localization (louder side only).
        is_left_snoring = snore_active;
        is_right_snoring = snore_active;

        char msg[200];

        int n = snprintf(
            msg,
            sizeof(msg),
            "%s score=%3d%% max=%3d%% pred=%lu peak=%ld "
            "samples=%lu feed=%lums ring=%lu drop=%lu "
            "err=%lu/%d sai=%08lX headroom=%lu\r\n",
            snoring ? "SNORING " : "-       ",
            (int)(last_score * 100.0f),
            (int)(max_score_1s * 100.0f),
            (unsigned long)predictions_1s,
            (long)peak_1s,
            (unsigned long)samples_1s,
            (unsigned long)worst_feed_ms_1s,
            (unsigned long)ring_max_1s,
            (unsigned long)mic.ring_dropped_blocks,
            (unsigned long)snore_errors_1s,
            last_snore_error,
            (unsigned long)mic.error_code,
            (unsigned long)heap_headroom_bytes()
        );

        if (n > 0 && (size_t)n < sizeof(msg)) {
            HAL_UART_Transmit(&huart2, (uint8_t *)msg, (uint16_t)n, 100U);
        }

        // Reset statistics for the next second.
        peak_1s = 0;
        samples_1s = 0U;
        predictions_1s = 0U;
        max_score_1s = 0.0f;
        worst_feed_ms_1s = 0U;
        ring_max_1s = 0U;
        snore_errors_1s = 0U;
    }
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
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SAI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SAI1_Init(void)
{

  /* USER CODE BEGIN SAI1_Init 0 */

  /* USER CODE END SAI1_Init 0 */

  /* USER CODE BEGIN SAI1_Init 1 */

  /* USER CODE END SAI1_Init 1 */
  hsai_BlockA1.Instance = SAI1_Block_A;
  hsai_BlockA1.Init.Protocol = SAI_FREE_PROTOCOL;
  hsai_BlockA1.Init.AudioMode = SAI_MODEMASTER_RX;
  hsai_BlockA1.Init.DataSize = SAI_DATASIZE_24;
  hsai_BlockA1.Init.FirstBit = SAI_FIRSTBIT_MSB;
  hsai_BlockA1.Init.ClockStrobing = SAI_CLOCKSTROBING_RISINGEDGE;
  hsai_BlockA1.Init.Synchro = SAI_ASYNCHRONOUS;
  hsai_BlockA1.Init.OutputDrive = SAI_OUTPUTDRIVE_DISABLE;
  hsai_BlockA1.Init.NoDivider = SAI_MASTERDIVIDER_ENABLE;
  hsai_BlockA1.Init.FIFOThreshold = SAI_FIFOTHRESHOLD_EMPTY;
  hsai_BlockA1.Init.AudioFrequency = SAI_AUDIO_FREQUENCY_48K;
  hsai_BlockA1.Init.SynchroExt = SAI_SYNCEXT_DISABLE;
  hsai_BlockA1.Init.MonoStereoMode = SAI_STEREOMODE;
  hsai_BlockA1.Init.CompandingMode = SAI_NOCOMPANDING;
  hsai_BlockA1.FrameInit.FrameLength = 64;
  hsai_BlockA1.FrameInit.ActiveFrameLength = 32;
  hsai_BlockA1.FrameInit.FSDefinition = SAI_FS_CHANNEL_IDENTIFICATION;
  hsai_BlockA1.FrameInit.FSPolarity = SAI_FS_ACTIVE_LOW;
  hsai_BlockA1.FrameInit.FSOffset = SAI_FS_BEFOREFIRSTBIT;
  hsai_BlockA1.SlotInit.FirstBitOffset = 0;
  hsai_BlockA1.SlotInit.SlotSize = SAI_SLOTSIZE_32B;
  hsai_BlockA1.SlotInit.SlotNumber = 2;
  hsai_BlockA1.SlotInit.SlotActive = 0x0000FFFF;
  if (HAL_SAI_Init(&hsai_BlockA1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SAI1_Init 2 */

  /* USER CODE END SAI1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Channel1_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, HX710_CLK_Pin|HX710_CLK_2_Pin|VALVE_CTRL_Pin|DEFLATE_VALVE_CTRL_Pin
                          |VALVE_2_CTRL_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, HX710_CLK_3_Pin|DEFLATE_VALVE_2_CTRL_Pin|VALVE_3_CTRL_Pin|DEFLATE_VALVE_3_CTRL_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : HX710_DATA_Pin HX710_DATA_2_Pin */
  GPIO_InitStruct.Pin = HX710_DATA_Pin|HX710_DATA_2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : HX710_CLK_Pin */
  GPIO_InitStruct.Pin = HX710_CLK_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(HX710_CLK_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : HX710_CLK_2_Pin VALVE_CTRL_Pin DEFLATE_VALVE_CTRL_Pin VALVE_2_CTRL_Pin */
  GPIO_InitStruct.Pin = HX710_CLK_2_Pin|VALVE_CTRL_Pin|DEFLATE_VALVE_CTRL_Pin|VALVE_2_CTRL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : HX710_DATA_3_Pin */
  GPIO_InitStruct.Pin = HX710_DATA_3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(HX710_DATA_3_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : HX710_CLK_3_Pin DEFLATE_VALVE_2_CTRL_Pin VALVE_3_CTRL_Pin DEFLATE_VALVE_3_CTRL_Pin */
  GPIO_InitStruct.Pin = HX710_CLK_3_Pin|DEFLATE_VALVE_2_CTRL_Pin|VALVE_3_CTRL_Pin|DEFLATE_VALVE_3_CTRL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
