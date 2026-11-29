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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define LED_Pin GPIO_PIN_13
#define LED_GPIO_Port GPIOC
#define SBase_Pin GPIO_PIN_0
#define SBase_GPIO_Port GPIOA
#define SArm1_Pin GPIO_PIN_1
#define SArm1_GPIO_Port GPIOA
#define SArm2_Pin GPIO_PIN_2
#define SArm2_GPIO_Port GPIOA
#define SRot_Pin GPIO_PIN_3
#define SRot_GPIO_Port GPIOA
#define CSN_Pin GPIO_PIN_4
#define CSN_GPIO_Port GPIOA
#define CE_Pin GPIO_PIN_0
#define CE_GPIO_Port GPIOB
#define M_IN1_Pin GPIO_PIN_12
#define M_IN1_GPIO_Port GPIOB
#define M_IN2_Pin GPIO_PIN_13
#define M_IN2_GPIO_Port GPIOB
#define E_A_Pin GPIO_PIN_14
#define E_A_GPIO_Port GPIOA
#define E_A_EXTI_IRQn EXTI15_10_IRQn
#define E_B_Pin GPIO_PIN_15
#define E_B_GPIO_Port GPIOA
#define E_B_EXTI_IRQn EXTI15_10_IRQn
#define SJaw_Pin GPIO_PIN_6
#define SJaw_GPIO_Port GPIOB
#define ENA_Pin GPIO_PIN_7
#define ENA_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
