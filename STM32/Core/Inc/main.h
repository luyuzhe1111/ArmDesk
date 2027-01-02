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
#define START_KEY_Pin GPIO_PIN_13
#define START_KEY_GPIO_Port GPIOC
#define ARM_TX_Pin GPIO_PIN_8
#define ARM_TX_GPIO_Port GPIOD
#define ARM_RX_Pin GPIO_PIN_9
#define ARM_RX_GPIO_Port GPIOD
#define START_KEY2_Pin GPIO_PIN_13
#define START_KEY2_GPIO_Port GPIOD
#define RADIO_TX_Pin GPIO_PIN_12
#define RADIO_TX_GPIO_Port GPIOC
#define RADIO_RX_Pin GPIO_PIN_2
#define RADIO_RX_GPIO_Port GPIOD
#define DCAR_TX_Pin GPIO_PIN_6
#define DCAR_TX_GPIO_Port GPIOC
#define DCAR_RX_Pin GPIO_PIN_7
#define DCAR_RX_GPIO_Port GPIOC
#define GRIPPER_PWM_Pin GPIO_PIN_9
#define GRIPPER_PWM_GPIO_Port GPIOC
#define HTS_DATA_Pin GPIO_PIN_10
#define HTS_DATA_GPIO_Port GPIOC

/* USER CODE BEGIN Private defines */
/* 两个上拉启动键：PC13选1号区，PD13选2号区；低电平有效。
 * 兼容旧代码的Pin2/Port2命名，正式主流程使用生成的START_KEY2宏。
 */
#ifndef START_KEY_Pin
#define START_KEY_Pin GPIO_PIN_13
#endif
#ifndef START_KEY_GPIO_Port
#define START_KEY_GPIO_Port GPIOC
#endif

#ifndef START_KEY_Pin2
#define START_KEY_Pin2 START_KEY2_Pin
#endif
#ifndef START_KEY_GPIO_Port2
#define START_KEY_GPIO_Port2 START_KEY2_GPIO_Port
#endif
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
