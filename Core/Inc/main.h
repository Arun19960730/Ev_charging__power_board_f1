/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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
#include "stm32f1xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>
/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */
#define switch_1_on   HAL_GPIO_WritePin(GPIOA, CSW1_Pin, GPIO_PIN_RESET)    // PA5
#define switch_1_off  HAL_GPIO_WritePin(GPIOA, CSW1_Pin, GPIO_PIN_SET)
#define switch_2_on   HAL_GPIO_WritePin(GPIOB, CSW2_Pin, GPIO_PIN_RESET)    // PB13
#define switch_2_off  HAL_GPIO_WritePin(GPIOB, CSW2_Pin, GPIO_PIN_SET)
#define switch_3_on   HAL_GPIO_WritePin(GPIOB, DSW3_Pin, GPIO_PIN_RESET)    // PB14
#define switch_3_off  HAL_GPIO_WritePin(GPIOB, DSW3_Pin, GPIO_PIN_SET)
#define switch_4_on   HAL_GPIO_WritePin(GPIOB, DSW4_Pin, GPIO_PIN_RESET)    // PB15
#define switch_4_off  HAL_GPIO_WritePin(GPIOB, DSW4_Pin, GPIO_PIN_SET)

// Relay controls
#define relay_1_on    HAL_GPIO_WritePin(GPIOB, Relay_1_Pin, GPIO_PIN_RESET) // PB0
#define relay_1_off   HAL_GPIO_WritePin(GPIOB, Relay_1_Pin, GPIO_PIN_SET)
#define relay_2_on    HAL_GPIO_WritePin(GPIOA, Relay_2_Pin, GPIO_PIN_RESET) // PA7
#define relay_2_off   HAL_GPIO_WritePin(GPIOA, Relay_2_Pin, GPIO_PIN_SET)
#define relay_3_on    HAL_GPIO_WritePin(GPIOA, Relay_3_Pin, GPIO_PIN_RESET) // PA6
#define relay_3_off   HAL_GPIO_WritePin(GPIOA, Relay_3_Pin, GPIO_PIN_SET)

#define GPIO_IS_ON(port, pin) (((port)->ODR & (pin)) == 0U)
/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
extern float vbus1, vshunt1, current1, power1;
extern float vbus2, vshunt2, current2, power2;
extern float vbus3, vshunt3, current3, power3;
extern float vbus4, vshunt4, current4, power4;
extern float vbus5, vshunt5, current5, power5;
extern bool INA219_status1;
extern bool INA219_status2;

extern bool switch_1_status;
extern bool switch_2_status;
extern bool switch_3_status;
extern bool switch_4_status;
extern bool relay_1_status;
extern bool relay_2_status;
extern bool relay_3_status;

void all_off(void);
void all_on(void);
void switch_on(void);
void switch_off(void);
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define HEART_BEAT_Pin GPIO_PIN_13
#define HEART_BEAT_GPIO_Port GPIOC
#define CSW1_Pin GPIO_PIN_5
#define CSW1_GPIO_Port GPIOA
#define Relay_3_Pin GPIO_PIN_6
#define Relay_3_GPIO_Port GPIOA
#define Relay_2_Pin GPIO_PIN_7
#define Relay_2_GPIO_Port GPIOA
#define Relay_1_Pin GPIO_PIN_0
#define Relay_1_GPIO_Port GPIOB
#define CSW2_Pin GPIO_PIN_13
#define CSW2_GPIO_Port GPIOB
#define DSW3_Pin GPIO_PIN_14
#define DSW3_GPIO_Port GPIOB
#define DSW4_Pin GPIO_PIN_15
#define DSW4_GPIO_Port GPIOB
#define ESP32_UART1_TX_Pin GPIO_PIN_9
#define ESP32_UART1_TX_GPIO_Port GPIOA
#define ESP32_UART1_RX_Pin GPIO_PIN_10
#define ESP32_UART1_RX_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
