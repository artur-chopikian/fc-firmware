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
static char text[128];
static volatile uint32_t ticks = 0;

static volatile int16_t gx = 0, gy = 0, gz = 0;
static volatile float gx_f = 0, gy_f = 0, gz_f = 0;

static const float GYRO_LPF_ALPHA = 0.24f; // ~100 Hz cutoff at 2 kHz; placeholder, tune in Stage 5

static volatile uint32_t last_cyc = 0; // CYCCNT at the previous interrupt
static volatile uint32_t min_cyc = 0xFFFFFFFF; // start huge so the first interval replaces it
static volatile uint32_t max_cyc = 0;

static uint8_t crsf_byte; // HAL puts each received byte here
static volatile uint32_t crsf_count = 0; // bytes received so far
static volatile uint32_t crsf_errors = 0;
static volatile uint32_t crsf_last_err = 0; // HAL clears ErrorCode on restart, so keep a copy
static uint8_t crsf_buff[64];
static uint8_t crsf_pos = 0;
static volatile uint32_t crsf_frames = 0;
static volatile uint32_t crsf_bad_crc = 0;
static volatile uint8_t crsf_type = 0;
static volatile uint16_t crsf_channels[16];
static volatile uint32_t crsf_last_ms;
static volatile uint8_t crsf_link_ok;

static const uint32_t CRSF_TIMEOUT_MS = 50;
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

        crsf_link_ok = HAL_GetTick() - crsf_last_ms < CRSF_TIMEOUT_MS;
    }
}

static uint8_t crsf_crc8(const uint8_t *data, uint8_t len) {
    uint8_t crc = 0;
    for (int i = 0; i < len; i++) {
        const uint8_t b = data[i];
        crc = crc ^ b;
        for (int j = 0; j < 8; j++) {
            if (crc & 0x80) {
                crc = (crc << 1) ^ 0xD5;
            } else {
                crc = crc << 1;
            }
        }
    }
    return crc;
}

static void crsf_unpack(const uint8_t *payload, uint16_t *channels) {
    uint32_t bits = 0;
    uint8_t nbits = 0, ch = 0;

    for (size_t i = 0; i < 22; i++) {
        bits = bits | (payload[i] << nbits);
        nbits += 8;

        while (nbits >= 11) {
            const uint16_t result = bits & 0x7FF;
            channels[ch] = result;
            ch++;
            bits = bits >> 11;
            nbits -= 11;
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART2) {
        if (huart->ErrorCode != HAL_UART_ERROR_NONE) {
            crsf_last_err = huart->ErrorCode; // read before Receive_IT clears it
        }

        crsf_count++;

        if (!(crsf_pos == 0 && crsf_byte != 0xC8)) {
            crsf_buff[crsf_pos] = crsf_byte;
            crsf_pos++;
            if (crsf_pos == 2) {
                const uint8_t len = crsf_byte;
                if (len < 2 || len > 62) {
                    crsf_pos = 0;
                }
            }
            if (crsf_pos >= 2 && crsf_pos == crsf_buff[1] + 2) {
                const uint8_t len = crsf_buff[1];
                if (crsf_crc8(&crsf_buff[2], len - 1) == crsf_buff[len + 1]) {
                    crsf_type = crsf_buff[2];
                    crsf_frames++;

                    if (crsf_type == 0x16) {
                        uint16_t channels[16];
                        crsf_unpack(&crsf_buff[3], channels);
                        for (uint8_t i = 0; i < 16; i++) {
                            crsf_channels[i] = channels[i];
                        }
                        crsf_last_ms = HAL_GetTick();
                    }
                } else {
                    crsf_bad_crc++;
                }
                crsf_pos = 0;
            }
        }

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
  MX_USB_DEVICE_Init();
  MX_SPI1_Init();
  MX_TIM6_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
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
        static uint32_t last_ms = 0;
        if (HAL_GetTick() - last_ms >= 1000) {
            last_ms += 1000;
            const int len = snprintf(text, sizeof text,
                                     "ch0=%4u ch1=%4u ch2=%4u ch3=%4u ch4=%4u link=%u\r\n",
                                     crsf_channels[0], crsf_channels[1], crsf_channels[2], crsf_channels[3],
                                     crsf_channels[4], crsf_link_ok);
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
