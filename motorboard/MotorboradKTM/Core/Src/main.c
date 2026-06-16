/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2026 STMicroelectronics.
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
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>

#ifdef __GNUC__
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif

PUTCHAR_PROTOTYPE
{
    HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
}
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define YAW_STEP_PORT GPIOB
#define YAW_STEP_PIN GPIO_PIN_13

#define YAW_DIR_PORT GPIOB
#define YAW_DIR_PIN GPIO_PIN_14

#define PITCH_STEP_PORT GPIOB
#define PITCH_STEP_PIN GPIO_PIN_15

#define PITCH_DIR_PORT GPIOB
#define PITCH_DIR_PIN GPIO_PIN_1

#define DEAD_BAND_DEG 2
#define STEP_INTERVAL_TICKS 1
#define YAW_STEPS_PER_DEGREE 20
#define PITCH_STEPS_PER_DEGREE 20



/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint8_t i2c_rx_data[4];

volatile int16_t received_yaw = 0;
volatile int16_t received_pitch = 0;

volatile int32_t yaw_target_steps = 0;
volatile int32_t yaw_current_steps = 0;

volatile int32_t pitch_target_steps = 0;
volatile int32_t pitch_current_steps = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_I2C2_Init();
  MX_USART2_UART_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */

  HAL_StatusTypeDef i2c_status;
  i2c_status = HAL_I2C_Slave_Receive_IT(&hi2c2, i2c_rx_data, 4);
  printf("I2C status: %d\r\n", i2c_status);

  HAL_TIM_Base_Start_IT(&htim3);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      /* USER CODE END WHILE */

      /* USER CODE BEGIN 3 */
      static uint32_t last_print_ms = 0;

      if (HAL_GetTick() - last_print_ms >= 100) {
          last_print_ms = HAL_GetTick();

          int16_t yaw;
          int16_t pitch;

          __disable_irq();
          yaw = received_yaw;
          pitch = received_pitch;
          __enable_irq();

          printf("Yaw: %d  Pitch: %d\r\n", yaw, pitch);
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);
  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_I2C_SlaveRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C2) {
        received_yaw = (int16_t)((uint16_t)i2c_rx_data[0] |
                                ((uint16_t)i2c_rx_data[1] << 8));

        received_pitch = (int16_t)((uint16_t)i2c_rx_data[2] |
                                  ((uint16_t)i2c_rx_data[3] << 8));

        if (received_yaw > -DEAD_BAND_DEG && received_yaw < DEAD_BAND_DEG) {
            received_yaw = 0;
        }

        if (received_pitch > -DEAD_BAND_DEG && received_pitch < DEAD_BAND_DEG) {
            received_pitch = 0;
        }

        yaw_target_steps = (int32_t)received_yaw * YAW_STEPS_PER_DEGREE;
        pitch_target_steps = (int32_t)received_pitch * PITCH_STEPS_PER_DEGREE;

        HAL_I2C_Slave_Receive_IT(&hi2c2, i2c_rx_data, 4);
    }
}



void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C2) {
        HAL_I2C_Slave_Receive_IT(&hi2c2, i2c_rx_data, 4);
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3) {
        static uint8_t yaw_step_high = 0;
        static uint8_t pitch_step_high = 0;

        static uint16_t yaw_div = 0;
        static uint16_t pitch_div = 0;

        if (yaw_step_high) {
            HAL_GPIO_WritePin(YAW_STEP_PORT, YAW_STEP_PIN, GPIO_PIN_RESET);
            yaw_step_high = 0;
        } else {
            yaw_div++;

            if (yaw_div >= STEP_INTERVAL_TICKS) {
                yaw_div = 0;

                if (yaw_current_steps < yaw_target_steps) {
                    HAL_GPIO_WritePin(YAW_DIR_PORT, YAW_DIR_PIN, GPIO_PIN_SET);
                    HAL_GPIO_WritePin(YAW_STEP_PORT, YAW_STEP_PIN, GPIO_PIN_SET);
                    yaw_current_steps++;
                    yaw_step_high = 1;
                } else if (yaw_current_steps > yaw_target_steps) {
                    HAL_GPIO_WritePin(YAW_DIR_PORT, YAW_DIR_PIN, GPIO_PIN_RESET);
                    HAL_GPIO_WritePin(YAW_STEP_PORT, YAW_STEP_PIN, GPIO_PIN_SET);
                    yaw_current_steps--;
                    yaw_step_high = 1;
                }
            }
        }

        if (pitch_step_high) {
            HAL_GPIO_WritePin(PITCH_STEP_PORT, PITCH_STEP_PIN, GPIO_PIN_RESET);
            pitch_step_high = 0;
        } else {
            pitch_div++;

            if (pitch_div >= STEP_INTERVAL_TICKS) {
                pitch_div = 0;

                if (pitch_current_steps < pitch_target_steps) {
                    HAL_GPIO_WritePin(PITCH_DIR_PORT, PITCH_DIR_PIN, GPIO_PIN_SET);
                    HAL_GPIO_WritePin(PITCH_STEP_PORT, PITCH_STEP_PIN, GPIO_PIN_SET);
                    pitch_current_steps++;
                    pitch_step_high = 1;
                } else if (pitch_current_steps > pitch_target_steps) {
                    HAL_GPIO_WritePin(PITCH_DIR_PORT, PITCH_DIR_PIN, GPIO_PIN_RESET);
                    HAL_GPIO_WritePin(PITCH_STEP_PORT, PITCH_STEP_PIN, GPIO_PIN_SET);
                    pitch_current_steps--;
                    pitch_step_high = 1;
                }
            }
        }
    }
}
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
