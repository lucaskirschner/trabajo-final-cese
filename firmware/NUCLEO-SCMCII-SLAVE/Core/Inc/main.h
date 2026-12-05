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
#include "stm32h5xx_hal.h"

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
#define USER_BUTTON_Pin GPIO_PIN_13
#define USER_BUTTON_GPIO_Port GPIOC
#define YE_LED_Pin GPIO_PIN_4
#define YE_LED_GPIO_Port GPIOF
#define RS485_RO_Pin GPIO_PIN_6
#define RS485_RO_GPIO_Port GPIOF
#define RS485_DI_Pin GPIO_PIN_7
#define RS485_DI_GPIO_Port GPIOF
#define RS485_DE_Pin GPIO_PIN_8
#define RS485_DE_GPIO_Port GPIOF
#define RS485_RE_Pin GPIO_PIN_9
#define RS485_RE_GPIO_Port GPIOF
#define INT_Pin GPIO_PIN_0
#define INT_GPIO_Port GPIOA
#define INT_EXTI_IRQn EXTI0_IRQn
#define TP1_Pin GPIO_PIN_3
#define TP1_GPIO_Port GPIOA
#define GR_LED_Pin GPIO_PIN_0
#define GR_LED_GPIO_Port GPIOB
#define OUT_EN_Pin GPIO_PIN_9
#define OUT_EN_GPIO_Port GPIOE
#define SPI1_CS_VNI_Pin GPIO_PIN_14
#define SPI1_CS_VNI_GPIO_Port GPIOD
#define SPI1_CS_CLT_Pin GPIO_PIN_15
#define SPI1_CS_CLT_GPIO_Port GPIOD
#define RE_LED_Pin GPIO_PIN_4
#define RE_LED_GPIO_Port GPIOG
#define SPI3_CS_Pin GPIO_PIN_15
#define SPI3_CS_GPIO_Port GPIOA
#define WAKE_Pin GPIO_PIN_2
#define WAKE_GPIO_Port GPIOD
#define RESET_Pin GPIO_PIN_12
#define RESET_GPIO_Port GPIOG

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
