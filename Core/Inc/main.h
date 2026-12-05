/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define RANGE_EN_Pin GPIO_PIN_2
#define RANGE_EN_GPIO_Port GPIOE
#define DAC_TEST_CS2_Pin GPIO_PIN_3
#define DAC_TEST_CS2_GPIO_Port GPIOE
#define LENS_RST_Pin GPIO_PIN_5
#define LENS_RST_GPIO_Port GPIOE
#define STATUS_LED_Pin GPIO_PIN_13
#define STATUS_LED_GPIO_Port GPIOC
#define DAC_TEST_CS1_Pin GPIO_PIN_4
#define DAC_TEST_CS1_GPIO_Port GPIOA
#define LENS_CS_Pin GPIO_PIN_12
#define LENS_CS_GPIO_Port GPIOB
#define RS485_DIR_Pin GPIO_PIN_10
#define RS485_DIR_GPIO_Port GPIOD
/* 镜头光耦/霍尔限位开关输入（低电平 0V 触发，未触发 2.5~3.3V）：PA12=变焦(M1)，PA11=对焦(M2)。 */
#define LENS_FOCUS_LIM_Pin GPIO_PIN_11
#define LENS_FOCUS_LIM_GPIO_Port GPIOA
#define LENS_ZOOM_LIM_Pin GPIO_PIN_12
#define LENS_ZOOM_LIM_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
