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
#include "stm32g4xx_hal.h"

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

/* USER CODE BEGIN Private defines */
#define DAC1_Pin GPIO_PIN_4
#define DAC1_GPIO_Port GPIOA
#define DAC2_Pin GPIO_PIN_5
#define DAC2_GPIO_Port GPIOA
#define DAC3_Pin GPIO_PIN_6
#define DAC3_GPIO_Port GPIOA
#define SRV_X_ON_Pin GPIO_PIN_4
#define SRV_X_ON_GPIO_Port GPIOC
#define SRV_R_ON_Pin GPIO_PIN_0
#define SRV_R_ON_GPIO_Port GPIOB
#define SRV_Z_ON_Pin GPIO_PIN_2
#define SRV_Z_ON_GPIO_Port GPIOB
#define X_C_o_Pin GPIO_PIN_13
#define X_C_o_GPIO_Port GPIOB
#define X_L_o_Pin GPIO_PIN_14
#define X_L_o_GPIO_Port GPIOB
#define X_R_o_Pin GPIO_PIN_15
#define X_R_o_GPIO_Port GPIOB
#define Z_C_o_Pin GPIO_PIN_7
#define Z_C_o_GPIO_Port GPIOC
#define Z_L_O_Pin GPIO_PIN_8
#define Z_L_O_GPIO_Port GPIOC
#define Z_R_o_Pin GPIO_PIN_9
#define Z_R_o_GPIO_Port GPIOC
#define R_C_o_Pin GPIO_PIN_9
#define R_C_o_GPIO_Port GPIOA
#define R_L_o_Pin GPIO_PIN_10
#define R_L_o_GPIO_Port GPIOA
#define R_R_o_Pin GPIO_PIN_11
#define R_R_o_GPIO_Port GPIOA
#define RS485_DE_Pin GPIO_PIN_15
#define RS485_DE_GPIO_Port GPIOA

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
