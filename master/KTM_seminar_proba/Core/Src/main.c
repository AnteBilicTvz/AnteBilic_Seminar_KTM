/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2025 STMicroelectronics.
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
#include "adc.h"
#include "i2c.h"
#include "iwdg.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "fusion.h"
#include <math.h>
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#ifdef __GNUC__
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#define GETCHAR_PROTOTYPE int __io_getchar(void)
#else
#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#define GETCHAR_PROTOTYPE int fgetc(FILE *f)
#endif
PUTCHAR_PROTOTYPE {
HAL_UART_Transmit(&huart2, (uint8_t*) &ch, 1, HAL_MAX_DELAY);
return ch;
}
GETCHAR_PROTOTYPE {
uint8_t ch = 0;
__HAL_UART_CLEAR_OREFLAG(&huart2);
HAL_UART_Receive(&huart2, (uint8_t*) &ch, 1, HAL_MAX_DELAY);
HAL_UART_Transmit(&huart2, (uint8_t*) &ch, 1, HAL_MAX_DELAY);
return ch;
}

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
uint8_t wake = 0x00 ;
int16_t ax = 0;
int16_t ay = 0;
int16_t az = 0;
int16_t gx = 0;
int16_t gy = 0;
int16_t gz = 0;
int16_t mx = 0;
int16_t mz = 0;
int16_t my = 0;
uint8_t raw_data_a[6];
uint8_t raw_data_g[6];
uint8_t raw_data_m[7];
//-----magnetometar kalibracije---
#define MX_OFFSET -33.0f
#define MY_OFFSET 214.0f
#define MZ_OFFSET -256.5f
#define MX_SCALE 1.284f
#define MY_SCALE 0.883f
#define MZ_SCALE 0.918f
#define SECOND_BOARD_ADDR (0x12 << 1)
//-------ADRESE-AKCEL-------
#define ax_addr_h 0x3B  //adresa akc hi byte(x-os)
#define ay_addr_h 0x3D  //adresa akc hi byte(y-os)
#define az_addr_h 0x3F  //adresa akc hi byte(z-os)
#define ax_addr_l 0x3c  //adresa akc lo byte(x-os)
#define ay_addr_l 0x3E //adresa akc lo byte(y-os)
#define az_addr_l 0x40 //adresa akc lo byte(z-os)
#define MPU9250_ADDR (0x68 << 1) //Device adresa
//-------ADRESE-GYRO-------
#define gx_addr_h 0x43 //adresa gy hi byte(x-os)
#define gy_addr_h 0x45 //adresa gy hi byte(y-os)
#define gz_addr_h 0x47 //adresa gy hi byte(z-os)
#define gx_addr_l 0x44 //adresa gy lo byte(x-os)
#define gy_addr_l 0x46 //adresa gy lo byte(y-os)
#define gz_addr_l 0x48 //adresa gy lo byte(z-os)
//--------ADRESE MAGNETOMETAR-----
#define mag_x_h 0x03
#define mag_x_l 0x04
#define mag_z_h 0x05
#define mag_z_l 0x06
#define mag_y_h 0x07
#define mag_y_l 0x08
#define AK8963_addr (0x0C << 1)

//volatile uint8_t imu_ready = 0;
volatile uint32_t imu_ticks = 0;


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
float AngleDifference(float current, float zero)
{
    float diff = current - zero;

    if (diff > 180.0f) {
        diff -= 360.0f;
    }

    if (diff < -180.0f) {
        diff += 360.0f;
    }

    return diff;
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
  MX_ADC1_Init();
  MX_I2C2_Init();
  MX_IWDG_Init();
  MX_USART2_UART_Init();
  MX_TIM3_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  setvbuf(stdin, NULL, _IONBF, 0);

  //konfiguracija uređaja pri pokretanju
//--HMC5888L
uint8_t config;
HAL_I2C_Mem_Write(&hi2c2, MPU9250_ADDR, 0x6B, 1, &wake, 1, 100); // wake
HAL_Delay(100);
config = 0x02;
HAL_I2C_Mem_Write(&hi2c2, MPU9250_ADDR, 0x37, 1, &config, 1, 10); // pass-through
HAL_Delay(10);
config = 0x16; // 16-bit, 100Hz continuous
HAL_I2C_Mem_Write(&hi2c2, AK8963_addr, 0x0A, 1, &config, 1, 10);
HAL_Delay(10);




FusionAhrs ahrs;
FusionAhrsSettings settings = {
    .convention = FusionConventionNwu,
    .gain = .50f,
    .gyroscopeRange = 250.0f,
    .accelerationRejection = 90.0f,
    .magneticRejection = 90.0f,
    .recoveryTriggerPeriod = 5*100
};
FusionAhrsInitialise(&ahrs);
FusionAhrsSetSettings(&ahrs, &settings);
HAL_TIM_Base_Start_IT(&htim3);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  if (imu_ticks > 0) {

	      imu_ticks = 0;
	  HAL_I2C_Mem_Read(&hi2c2, MPU9250_ADDR, ax_addr_h, 1, raw_data_a, 6, 25); // burst-reading registers

	  ax = (int16_t)((raw_data_a[0]<<8) | raw_data_a[1]);
	  ay = (int16_t)((raw_data_a[2]<<8) | raw_data_a[3]);
	  az = (int16_t)((raw_data_a[4]<<8) | raw_data_a[5]);

	  HAL_I2C_Mem_Read(&hi2c2, MPU9250_ADDR, gx_addr_h, 1, raw_data_g, 6, 25); // burst-reading registers

	  gx = (int16_t)((raw_data_g[0]<<8) | raw_data_g[1]);
	  gy = (int16_t)((raw_data_g[2]<<8) | raw_data_g[3]);
	  gz = (int16_t)((raw_data_g[4]<<8) | raw_data_g[5]);

	  HAL_I2C_Mem_Read(&hi2c2, AK8963_addr, 0x03, 1, raw_data_m, 7, 25);

	  if (raw_data_m[6] & 0x08) {
		  HAL_IWDG_Refresh(&hiwdg);
	      continue; // magnetometer overflow
	  }

	  mx = (int16_t)((raw_data_m[1] << 8) | raw_data_m[0]);
	  my = (int16_t)((raw_data_m[3] << 8) | raw_data_m[2]);
	  mz = (int16_t)((raw_data_m[5] << 8) | raw_data_m[4]);


	  uint32_t now_ms = HAL_GetTick();
	  float dt = 0.01f;

	  float mx_cal = ((float)mx - MX_OFFSET) * MX_SCALE;
	  float my_cal = ((float)my - MY_OFFSET) * MY_SCALE;
	  float mz_cal = ((float)mz - MZ_OFFSET) * MZ_SCALE;

	  FusionVector Gyro = {{
	      gx / 131.0f,
	      gy / 131.0f,
	      gz / 131.0f
	  }};

	  FusionVector Accel = {{
	      ax / 16384.0f,
	      ay / 16384.0f,
	      az / 16384.0f
	  }};

	  FusionVector Magmet = {{
	      my_cal,
	      mx_cal,
	      -mz_cal
	  }};

	  FusionAhrsUpdate(&ahrs, Gyro, Accel, Magmet, dt);

	  FusionEuler euler = FusionQuaternionToEuler(FusionAhrsGetQuaternion(&ahrs));

	  float pitch = euler.angle.pitch;
	  float yaw = euler.angle.yaw;

	  static uint8_t zero_set = 0;
	  static float yaw_zero = 0.0f;
	  static float pitch_zero = 0.0f;
	  static uint32_t start_ms = 0;

	  if (start_ms == 0) {
	      start_ms = now_ms;
	  }

	  float yaw_relative = 0.0f;
	  float pitch_relative = 0.0f;

	  if (!zero_set) {
	      if (now_ms - start_ms >= 8000) {
	          yaw_zero = yaw;
	          pitch_zero = pitch;
	          zero_set = 1;
	      }

	      yaw_relative = 0.0f;
	      pitch_relative = 0.0f;
	  } else {
		  yaw_relative = AngleDifference(yaw, yaw_zero);
		      pitch_relative = pitch - pitch_zero;

		      yaw_relative = roundf(yaw_relative);
		      pitch_relative = roundf(pitch_relative);
	  }


	  static uint32_t last_send_ms = 0;

	  if (zero_set && (now_ms - last_send_ms >= 50)) {
	      last_send_ms = now_ms;

	      int16_t yaw_send = (int16_t)yaw_relative;
	      int16_t pitch_send = (int16_t)pitch_relative;

	      uint8_t data[4];

	      data[0] = yaw_send & 0xFF;
	      data[1] = (yaw_send >> 8) & 0xFF;
	      data[2] = pitch_send & 0xFF;
	      data[3] = (pitch_send >> 8) & 0xFF;

	      HAL_StatusTypeDef tx_status;

	      if (HAL_I2C_GetState(&hi2c1) == HAL_I2C_STATE_READY) {
	          tx_status = HAL_I2C_Master_Transmit(&hi2c1, SECOND_BOARD_ADDR, data, 4, 10);
	      } else {
	          tx_status = HAL_BUSY;
	      }



	  }
	  uint8_t who = 0;

	 	      HAL_StatusTypeDef mpu_status =
	 	          HAL_I2C_Mem_Read(&hi2c2,
	 	                           MPU9250_ADDR,
	 	                           0x75,
	 	                           I2C_MEMADD_SIZE_8BIT,
	 	                           &who,
	 	                           1,
	 	                           100);

	 	      printf("MPU status:%d WHO:0x%02X I2C2err:%lu\r\n",
	 	             (int)mpu_status,
	 	             who,
	 	             (unsigned long)HAL_I2C_GetError(&hi2c2));
	 HAL_IWDG_Refresh(&hiwdg);
	  }
	  //shifitng data to create two complement values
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);
  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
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


void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3) {
        imu_ticks++;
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
