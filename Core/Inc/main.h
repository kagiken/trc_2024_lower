/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "stm32f7xx_hal.h"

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
#define MOTOR6_0_Pin GPIO_PIN_13
#define MOTOR6_0_GPIO_Port GPIOC
#define MOTOR6_1_Pin GPIO_PIN_14
#define MOTOR6_1_GPIO_Port GPIOC
#define MOTOR7_0_Pin GPIO_PIN_15
#define MOTOR7_0_GPIO_Port GPIOC
#define MOTOR7_1_Pin GPIO_PIN_0
#define MOTOR7_1_GPIO_Port GPIOF
#define AIR2_0_Pin GPIO_PIN_2
#define AIR2_0_GPIO_Port GPIOF
#define AIR2_1_Pin GPIO_PIN_3
#define AIR2_1_GPIO_Port GPIOF
#define AIR2_2_Pin GPIO_PIN_4
#define AIR2_2_GPIO_Port GPIOF
#define AIR2_3_Pin GPIO_PIN_5
#define AIR2_3_GPIO_Port GPIOF
#define MOTOR0_0_Pin GPIO_PIN_0
#define MOTOR0_0_GPIO_Port GPIOC
#define MOTOR0_1_Pin GPIO_PIN_1
#define MOTOR0_1_GPIO_Port GPIOC
#define MOTOR1_0_Pin GPIO_PIN_2
#define MOTOR1_0_GPIO_Port GPIOC
#define MOTOR1_1_Pin GPIO_PIN_3
#define MOTOR1_1_GPIO_Port GPIOC
#define MOTOR2_0_Pin GPIO_PIN_4
#define MOTOR2_0_GPIO_Port GPIOA
#define MOTOR2_1_Pin GPIO_PIN_6
#define MOTOR2_1_GPIO_Port GPIOA
#define MOTOR3_0_Pin GPIO_PIN_7
#define MOTOR3_0_GPIO_Port GPIOA
#define MOTOR3_1_Pin GPIO_PIN_4
#define MOTOR3_1_GPIO_Port GPIOC
#define LED0_Pin GPIO_PIN_5
#define LED0_GPIO_Port GPIOC
#define LED1_Pin GPIO_PIN_0
#define LED1_GPIO_Port GPIOB
#define LED2_Pin GPIO_PIN_1
#define LED2_GPIO_Port GPIOB
#define LED3_Pin GPIO_PIN_2
#define LED3_GPIO_Port GPIOB
#define LED4_Pin GPIO_PIN_11
#define LED4_GPIO_Port GPIOF
#define LED5_Pin GPIO_PIN_12
#define LED5_GPIO_Port GPIOF
#define LED6_Pin GPIO_PIN_13
#define LED6_GPIO_Port GPIOF
#define LED7_Pin GPIO_PIN_14
#define LED7_GPIO_Port GPIOF
#define SW0_Pin GPIO_PIN_15
#define SW0_GPIO_Port GPIOF
#define SW1_Pin GPIO_PIN_0
#define SW1_GPIO_Port GPIOG
#define SW2_Pin GPIO_PIN_1
#define SW2_GPIO_Port GPIOG
#define SW3_Pin GPIO_PIN_7
#define SW3_GPIO_Port GPIOE
#define MOTOR4_0_Pin GPIO_PIN_8
#define MOTOR4_0_GPIO_Port GPIOD
#define MOTOR4_1_Pin GPIO_PIN_9
#define MOTOR4_1_GPIO_Port GPIOD
#define MOTOR5_0_Pin GPIO_PIN_10
#define MOTOR5_0_GPIO_Port GPIOD
#define MOTOR5_1_Pin GPIO_PIN_11
#define MOTOR5_1_GPIO_Port GPIOD
#define AIR0_0_Pin GPIO_PIN_0
#define AIR0_0_GPIO_Port GPIOD
#define AIR0_1_Pin GPIO_PIN_1
#define AIR0_1_GPIO_Port GPIOD
#define AIR1_0_Pin GPIO_PIN_2
#define AIR1_0_GPIO_Port GPIOD
#define AIR1_1_Pin GPIO_PIN_3
#define AIR1_1_GPIO_Port GPIOD

/* USER CODE BEGIN Private defines */
#define PI					3.14159265358979f
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
