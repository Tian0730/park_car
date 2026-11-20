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
#define KEY12_Pin GPIO_PIN_2
#define KEY12_GPIO_Port GPIOE
#define KEY11_Pin GPIO_PIN_3
#define KEY11_GPIO_Port GPIOE
#define BM_PWMA_Pin GPIO_PIN_5
#define BM_PWMA_GPIO_Port GPIOE
#define BM_PWMB_Pin GPIO_PIN_6
#define BM_PWMB_GPIO_Port GPIOE
#define KEY6_Pin GPIO_PIN_13
#define KEY6_GPIO_Port GPIOC
#define KEY4_Pin GPIO_PIN_0
#define KEY4_GPIO_Port GPIOC
#define BUZZER_Pin GPIO_PIN_1
#define BUZZER_GPIO_Port GPIOA
#define LED1_Pin GPIO_PIN_4
#define LED1_GPIO_Port GPIOC
#define LED2_Pin GPIO_PIN_5
#define LED2_GPIO_Port GPIOC
#define LED3_Pin GPIO_PIN_0
#define LED3_GPIO_Port GPIOB
#define BM_AIN1_Pin GPIO_PIN_7
#define BM_AIN1_GPIO_Port GPIOE
#define BM_AIN2_Pin GPIO_PIN_8
#define BM_AIN2_GPIO_Port GPIOE
#define ENC_RR_A_Pin GPIO_PIN_9
#define ENC_RR_A_GPIO_Port GPIOE
#define BM_BIN1_Pin GPIO_PIN_10
#define BM_BIN1_GPIO_Port GPIOE
#define ENC_RR_B_Pin GPIO_PIN_11
#define ENC_RR_B_GPIO_Port GPIOE
#define BM_BIN2_Pin GPIO_PIN_12
#define BM_BIN2_GPIO_Port GPIOE
#define FM_AIN1_Pin GPIO_PIN_13
#define FM_AIN1_GPIO_Port GPIOE
#define FM_AIN2_Pin GPIO_PIN_14
#define FM_AIN2_GPIO_Port GPIOE
#define FM_BIN1_Pin GPIO_PIN_15
#define FM_BIN1_GPIO_Port GPIOE
#define MPU6050_SCL_Pin GPIO_PIN_10
#define MPU6050_SCL_GPIO_Port GPIOB
#define MPU6050_SDA_Pin GPIO_PIN_11
#define MPU6050_SDA_GPIO_Port GPIOB
#define FM_PWMA_Pin GPIO_PIN_14
#define FM_PWMA_GPIO_Port GPIOB
#define FM_PWMB_Pin GPIO_PIN_15
#define FM_PWMB_GPIO_Port GPIOB
#define FM_BIN2_Pin GPIO_PIN_10
#define FM_BIN2_GPIO_Port GPIOD
#define ENC_LR_A_Pin GPIO_PIN_12
#define ENC_LR_A_GPIO_Port GPIOD
#define ENC_LR_B_Pin GPIO_PIN_13
#define ENC_LR_B_GPIO_Port GPIOD
#define ENC_LF_A_Pin GPIO_PIN_6
#define ENC_LF_A_GPIO_Port GPIOC
#define ENC_LF_B_Pin GPIO_PIN_7
#define ENC_LF_B_GPIO_Port GPIOC
#define KEY7_Pin GPIO_PIN_8
#define KEY7_GPIO_Port GPIOA
#define KEY3_Pin GPIO_PIN_10
#define KEY3_GPIO_Port GPIOC
#define KEY8_Pin GPIO_PIN_4
#define KEY8_GPIO_Port GPIOD
#define KEY9_Pin GPIO_PIN_5
#define KEY9_GPIO_Port GPIOD
#define KEY10_Pin GPIO_PIN_6
#define KEY10_GPIO_Port GPIOD
#define ENC_RF_A_Pin GPIO_PIN_4
#define ENC_RF_A_GPIO_Port GPIOB
#define ENC_RF_B_Pin GPIO_PIN_5
#define ENC_RF_B_GPIO_Port GPIOB
#define OLED_SCL_Pin GPIO_PIN_6
#define OLED_SCL_GPIO_Port GPIOB
#define OLED_SDA_Pin GPIO_PIN_7
#define OLED_SDA_GPIO_Port GPIOB
#define Servo_PWM_Pin GPIO_PIN_8
#define Servo_PWM_GPIO_Port GPIOB
#define KEY1_Pin GPIO_PIN_9
#define KEY1_GPIO_Port GPIOB
#define KEY5_Pin GPIO_PIN_0
#define KEY5_GPIO_Port GPIOE
#define KEY2_Pin GPIO_PIN_1
#define KEY2_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
