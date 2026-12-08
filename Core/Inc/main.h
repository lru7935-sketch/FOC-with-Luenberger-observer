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
#define BOOT_Pin GPIO_PIN_13
#define BOOT_GPIO_Port GPIOC
#define BOOT_EXTI_IRQn EXTI15_10_IRQn
#define Vm_Pin GPIO_PIN_3
#define Vm_GPIO_Port GPIOC
#define VA_Pin GPIO_PIN_1
#define VA_GPIO_Port GPIOA
#define VB_Pin GPIO_PIN_3
#define VB_GPIO_Port GPIOA
#define VC_Pin GPIO_PIN_7
#define VC_GPIO_Port GPIOA
#define SOA_Pin GPIO_PIN_0
#define SOA_GPIO_Port GPIOB
#define SOB_Pin GPIO_PIN_1
#define SOB_GPIO_Port GPIOB
#define SOC_Pin GPIO_PIN_2
#define SOC_GPIO_Port GPIOB
#define nFAULT_Pin GPIO_PIN_10
#define nFAULT_GPIO_Port GPIOB
#define nFAULT_EXTI_IRQn EXTI15_10_IRQn
#define nSLEEP_Pin GPIO_PIN_11
#define nSLEEP_GPIO_Port GPIOB
#define SPI2_nSCS_Pin GPIO_PIN_12
#define SPI2_nSCS_GPIO_Port GPIOB
#define PWM_INLC_Pin GPIO_PIN_6
#define PWM_INLC_GPIO_Port GPIOC
#define PWM_INHC_Pin GPIO_PIN_7
#define PWM_INHC_GPIO_Port GPIOC
#define PWM_INLB_Pin GPIO_PIN_8
#define PWM_INLB_GPIO_Port GPIOC
#define PWM_INHB_Pin GPIO_PIN_9
#define PWM_INHB_GPIO_Port GPIOC
#define PWM_INLA_Pin GPIO_PIN_8
#define PWM_INLA_GPIO_Port GPIOA
#define PWM_INHA_Pin GPIO_PIN_9
#define PWM_INHA_GPIO_Port GPIOA
#define DRVOFF_Pin GPIO_PIN_10
#define DRVOFF_GPIO_Port GPIOA
#define SPI1_nSCS_Pin GPIO_PIN_6
#define SPI1_nSCS_GPIO_Port GPIOB
#define RGB_Pin GPIO_PIN_9
#define RGB_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
