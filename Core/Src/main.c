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
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "usbd_cdc_if.h"
#include "imu.h"
#include "crsf.h"
#include "arming.h"
#include "motors.h"
#include "dshot.h"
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

/* USER CODE BEGIN PV */
static const float GYRO_LPF_ALPHA = 0.24f; // ~100 Hz cutoff at 2 kHz; placeholder, tune in Stage 5

static char text[128];
static volatile uint32_t ticks = 0;

static volatile int16_t gx = 0, gy = 0, gz = 0;
static volatile float gx_f = 0, gy_f = 0, gz_f = 0;

static volatile uint32_t last_cyc = 0; // CYCCNT at the previous interrupt
static volatile uint32_t min_cyc = 0xFFFFFFFF; // start huge so the first interval replaces it
static volatile uint32_t max_cyc = 0;

static uint8_t crsf_byte; // HAL puts each received byte here
static volatile uint32_t crsf_count = 0; // bytes received so far
static volatile uint32_t crsf_errors = 0;
static volatile uint32_t crsf_last_err = 0; // HAL clears ErrorCode on restart, so keep a copy

static volatile uint8_t link_ok; // set by the 2 kHz loop, not the UART: a dead link stops the UART callbacks
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM6) {
        const uint32_t now = DWT->CYCCNT;
        const uint32_t interval = now - last_cyc;
        last_cyc = now;
        if (interval < min_cyc) {
            min_cyc = interval;
        }
        if (interval > max_cyc) {
            max_cyc = interval;
        }

        ticks++;
        int16_t x, y, z;
        imu_read_gyro(&x, &y, &z);
        gx = x;
        gy = y;
        gz = z;

        gx_f = gx_f + GYRO_LPF_ALPHA * (x - gx_f);
        gy_f = gy_f + GYRO_LPF_ALPHA * (y - gy_f);
        gz_f = gz_f + GYRO_LPF_ALPHA * (z - gz_f);

        uint32_t now_ms = HAL_GetTick();
        link_ok = crsf_link_ok(now_ms);
        arming_update(now_ms);

        // if (arming_is_armed()) {
        //   const uint16_t us = crsf_to_us(crsf_channel(2));
        //   motors_set(us, us, us, us);
        // } else {
        //   motors_stop();
        // }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART2) {
        if (huart->ErrorCode != HAL_UART_ERROR_NONE) {
            crsf_last_err = huart->ErrorCode; // read before Receive_IT clears it
        }

        crsf_count++;

        crsf_process_byte(crsf_byte, HAL_GetTick());

        HAL_UART_Receive_IT(&huart2, &crsf_byte, 1); // re-arm for the next byte
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART2) {
        crsf_errors++;
        HAL_UART_Receive_IT(&huart2, &crsf_byte, 1); // an error stops reception; start it again
    }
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

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USB_DEVICE_Init();
  MX_SPI1_Init();
  MX_TIM6_Init();
  MX_USART2_UART_Init();
  MX_TIM5_Init();
  MX_TIM8_Init();
  /* USER CODE BEGIN 2 */
    // HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_1);
    // HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_3);
    imu_init();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; // enable the trace block that contains DWT
    DWT->CYCCNT = 0; // start counting from zero
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk; // start the cycle counter
    HAL_TIM_Base_Start_IT(&htim6);
    HAL_UART_Receive_IT(&huart2, &crsf_byte, 1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
        // BLHeli_32 picks its input protocol from the signal present at power-up, so DShot has to be a
        // continuous stream, not a burst. Idle frames are "motor stop"; commands are inserted into them.
        //
        // Two bench modes. The beep test answers one question on its own: does this ESC act on DShot
        // commands at all? BLHeli sounds a beep through the motor windings without turning the rotor, and
        // the command is sent exactly the way the direction command is sent, so whatever happens here
        // transfers to that one. The other mode is the real job: reverse this ESC's direction and save it
        // to its EEPROM, where it survives going back to plain PWM.
#define DSHOT_BENCH_BEEP 0      // 1 = beep test, 0 = the direction sequence
#define DSHOT_CMD_REPEATS 10    // Betaflight sends ten; six is the documented minimum

#if DSHOT_BENCH_BEEP
#define DSHOT_BEEP_VALUE DSHOT_CMD_BEEP5
#define DSHOT_BEEP_PERIOD_MS 2000   // BLHeli wants a quiet gap between beeps, not more repeats
#else
#define DSHOT_SPIN 1            // props off: spin the motor after the command, to see which way it turns
#define DSHOT_SPIN_VALUE 450    // throttle starts at 48; 200 was below this motor's starting threshold
// This mirrors what ArduPilot does, since it flew this aircraft with SERVO_BLH_RVMASK = 9. From
// AP_HAL_ChibiOS/RCOutput_serial.cpp: update_channel_masks() runs at 1 Hz and, while the vehicle is not
// armed, sends DSHOT_REVERSE (21) with the telemetry bit and a repeat count of 10. It never sends
// SAVE_SETTINGS - the reversal is re-applied at every boot rather than written to the ESC's EEPROM.
// 0 sends no command at all: idle frames, then the spin. That is the only way to ask whether the ESC
// kept the direction by itself, since with the command on, a reversed motor proves nothing about storage.
#define DSHOT_DIR_SEND 0
#define DSHOT_DIR_CMD DSHOT_CMD_SPIN_DIRECTION_REVERSED
#define DSHOT_DIR_FIRST_MS 500
#define DSHOT_DIR_GAP_MS 1000   // ArduPilot repeats this once a second for as long as it is disarmed
#define DSHOT_DIR_BURSTS 6
// ArduPilot never does this - it re-applies the reversal at every boot instead. We try it because a
// setting that lives in the ESC survives going back to plain PWM, which is what v1 is meant to fly on.
#define DSHOT_DIR_SAVE 1
#define DSHOT_SPIN_FROM_MS 3000 // with no command to send, just give the ESC time to come up and arm
#endif

        static uint32_t last_frame_ms = 0;
        static uint16_t seq_sent = 0;
        static uint8_t seq_runs = 0;
        static uint16_t last_value = 0;
        static uint32_t frames_sent = 0;
        static uint32_t frames_failed = 0;
#if DSHOT_BENCH_BEEP
        static uint32_t beep_at_ms = 3000;  // 3 s of idle frames first, so the ESC has settled
#elif DSHOT_DIR_SEND
        static uint32_t burst_at_ms = DSHOT_DIR_FIRST_MS;
        static uint32_t bursts_done_ms = 0;
        static uint16_t save_sent = 0;
        static uint32_t saved_ms = 0;
#endif

        if (HAL_GetTick() != last_frame_ms) {
            last_frame_ms = HAL_GetTick();

            uint16_t value = DSHOT_CMD_MOTOR_STOP;
            uint8_t telemetry = 0; // a command is only acted on when its frame asks for telemetry

#if DSHOT_BENCH_BEEP
            if (last_frame_ms >= beep_at_ms && seq_sent < DSHOT_CMD_REPEATS) {
                value = DSHOT_BEEP_VALUE;
                telemetry = 1;
                seq_sent++;
                if (seq_sent == DSHOT_CMD_REPEATS) {
                    seq_sent = 0;
                    seq_runs++;
                    beep_at_ms = last_frame_ms + DSHOT_BEEP_PERIOD_MS;
                }
            }

            last_value = value;
            frames_sent++;
            if (dshot_send(value, telemetry) != HAL_OK) {
                frames_failed++;
            }
#elif !DSHOT_DIR_SEND
            // Nothing to send, so no quiet gap either. A 50 ms hole in the stream reads as lost signal to
            // the ESC: it disarms, and then wants zero throttle again before it will accept any.
            if (DSHOT_SPIN && last_frame_ms >= DSHOT_SPIN_FROM_MS) {
                value = DSHOT_SPIN_VALUE;
            }

            last_value = value;
            frames_sent++;
            if (dshot_send(value, telemetry) != HAL_OK) {
                frames_failed++;
            }
#else
            uint8_t last_save_frame = 0;
            if (bursts_done_ms == 0 && last_frame_ms >= burst_at_ms && seq_sent < DSHOT_CMD_REPEATS) {
                value = DSHOT_DIR_CMD;
                telemetry = 1;
                seq_sent++;
                if (seq_sent == DSHOT_CMD_REPEATS) {
                    seq_sent = 0;
                    seq_runs++;
                    burst_at_ms = last_frame_ms + DSHOT_DIR_GAP_MS;
                    if (seq_runs >= DSHOT_DIR_BURSTS) {
                        bursts_done_ms = last_frame_ms;
                    }
                }
            } else if (DSHOT_DIR_SAVE && bursts_done_ms != 0 && save_sent < DSHOT_CMD_REPEATS) {
                value = DSHOT_CMD_SAVE_SETTINGS;
                telemetry = 1;
                save_sent++;
                last_save_frame = save_sent == DSHOT_CMD_REPEATS;
            }

            // The ESC needs a quiet line to commit the save; motor stop is itself a command, so send nothing
            if (saved_ms != 0 && last_frame_ms - saved_ms < 50) {
                continue;
            }

            // Bench probe: once everything is out, spin the motor slowly and look at it. A full second of
            // zero throttle first, so the ESC has re-armed after the gap above.
            const uint32_t ready_ms = DSHOT_DIR_SAVE ? saved_ms : bursts_done_ms;
            if (DSHOT_SPIN && ready_ms != 0 && last_frame_ms >= ready_ms + 2000) {
                value = DSHOT_SPIN_VALUE;
            }

            last_value = value;
            frames_sent++;
            if (dshot_send(value, telemetry) != HAL_OK) {
                frames_failed++;
            }

            // The quiet period starts once the last save frame is on the wire, not when it is chosen
            if (last_save_frame) {
                saved_ms = last_frame_ms;
            }
#endif
        }

        static uint32_t last_ms = 0;
        if (HAL_GetTick() - last_ms >= 1000) {
            last_ms += 1000;
            const int len = snprintf(text, sizeof text,
                                     "ch0=%4u ch1=%4u ch2=%4u ch3=%4u ch4=%4u link=%u armed=%u  m3=%u buf=%08lX seq=%u runs=%u val=%u tx=%lu err=%lu\r\n",
                                     crsf_channel(0), crsf_channel(1), crsf_channel(2), crsf_channel(3),
                                     crsf_channel(4), link_ok, arming_is_armed(), crsf_to_us(crsf_channel(2)),
                                     (unsigned long) dshot_buf_addr(), seq_sent, seq_runs, last_value,
                                     (unsigned long) frames_sent, (unsigned long) frames_failed);
            CDC_Transmit_FS((uint8_t *) text, len);

            min_cyc = 0xFFFFFFFF;
            max_cyc = 0;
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
  RCC_CRSInitTypeDef RCC_CRSInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSI
                              |RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 480;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_1;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable the SYSCFG APB clock
  */
  __HAL_RCC_CRS_CLK_ENABLE();

  /** Configures CRS
  */
  RCC_CRSInitStruct.Prescaler = RCC_CRS_SYNC_DIV1;
  RCC_CRSInitStruct.Source = RCC_CRS_SYNC_SOURCE_USB2;
  RCC_CRSInitStruct.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
  RCC_CRSInitStruct.ReloadValue = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000,1000);
  RCC_CRSInitStruct.ErrorLimitValue = 34;
  RCC_CRSInitStruct.HSI48CalibrationValue = 32;

  HAL_RCCEx_CRSConfig(&RCC_CRSInitStruct);
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_CKPER;
  PeriphClkInitStruct.CkperClockSelection = RCC_CLKPSOURCE_HSI;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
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
    while (1) {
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
