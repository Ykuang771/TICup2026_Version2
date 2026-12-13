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
#define STEP_EN_Pin GPIO_PIN_2
#define STEP_EN_GPIO_Port GPIOE
#define STEP_DIR_Pin GPIO_PIN_4
#define STEP_DIR_GPIO_Port GPIOE
#define STEP_PULSE_Pin GPIO_PIN_6
#define STEP_PULSE_GPIO_Port GPIOE
#define VISION_SDA_Pin GPIO_PIN_0
#define VISION_SDA_GPIO_Port GPIOF
#define VISION_SCL_Pin GPIO_PIN_1
#define VISION_SCL_GPIO_Port GPIOF
#define GRAY_OUT_Pin GPIO_PIN_3
#define GRAY_OUT_GPIO_Port GPIOF
#define GRAY_AD2_Pin GPIO_PIN_4
#define GRAY_AD2_GPIO_Port GPIOF
#define GRAY_AD0_Pin GPIO_PIN_5
#define GRAY_AD0_GPIO_Port GPIOF
#define GRAY_AD1_Pin GPIO_PIN_6
#define GRAY_AD1_GPIO_Port GPIOF
#define ENC_L_A_Pin GPIO_PIN_0
#define ENC_L_A_GPIO_Port GPIOA
#define ENC_L_B_Pin GPIO_PIN_1
#define ENC_L_B_GPIO_Port GPIOA
#define KEY_START_Pin GPIO_PIN_0
#define KEY_START_GPIO_Port GPIOG
#define KEY_MODE_Pin GPIO_PIN_1
#define KEY_MODE_GPIO_Port GPIOG
#define MOTOR_L_PWM_Pin GPIO_PIN_9
#define MOTOR_L_PWM_GPIO_Port GPIOE
#define MOTOR_R_PWM_Pin GPIO_PIN_11
#define MOTOR_R_PWM_GPIO_Port GPIOE
#define LIMIT_HOME_Pin GPIO_PIN_3
#define LIMIT_HOME_GPIO_Port GPIOG
#define LIMIT_HOME_EXTI_IRQn EXTI3_IRQn
#define LIMIT_UPPER_Pin GPIO_PIN_4
#define LIMIT_UPPER_GPIO_Port GPIOG
#define LIMIT_UPPER_EXTI_IRQn EXTI4_IRQn
#define ENC_STEP_Z_Pin GPIO_PIN_5
#define ENC_STEP_Z_GPIO_Port GPIOG
#define ENC_STEP_Z_EXTI_IRQn EXTI9_5_IRQn
#define ENC_STEP_ABS_PWM_Pin GPIO_PIN_6
#define ENC_STEP_ABS_PWM_GPIO_Port GPIOC
#define MOTOR_L_IN1_Pin GPIO_PIN_0
#define MOTOR_L_IN1_GPIO_Port GPIOD
#define MOTOR_L_IN2_Pin GPIO_PIN_1
#define MOTOR_L_IN2_GPIO_Port GPIOD
#define MOTOR_R_IN1_Pin GPIO_PIN_2
#define MOTOR_R_IN1_GPIO_Port GPIOD
#define MOTOR_R_IN2_Pin GPIO_PIN_3
#define MOTOR_R_IN2_GPIO_Port GPIOD
#define MOTOR_STBY_Pin GPIO_PIN_4
#define MOTOR_STBY_GPIO_Port GPIOD
#define DEBUG_RX_Pin GPIO_PIN_9
#define DEBUG_RX_GPIO_Port GPIOG
#define DEBUG_TX_Pin GPIO_PIN_14
#define DEBUG_TX_GPIO_Port GPIOG
#define ENC_R_A_Pin GPIO_PIN_4
#define ENC_R_A_GPIO_Port GPIOB
#define ENC_R_B_Pin GPIO_PIN_5
#define ENC_R_B_GPIO_Port GPIOB
#define ENC_STEP_A_Pin GPIO_PIN_6
#define ENC_STEP_A_GPIO_Port GPIOB
#define ENC_STEP_B_Pin GPIO_PIN_7
#define ENC_STEP_B_GPIO_Port GPIOB
#define OLED_SCL_Pin GPIO_PIN_8
#define OLED_SCL_GPIO_Port GPIOB
#define OLED_SDA_Pin GPIO_PIN_9
#define OLED_SDA_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
