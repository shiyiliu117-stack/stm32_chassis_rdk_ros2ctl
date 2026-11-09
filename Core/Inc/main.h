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
#include "stm32h7xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */
/* PC13、PC14：主电源使能脚；PC15：5V 电源使能脚，用 power(x) 同步控制。 */
#define POWER_EN1_Pin GPIO_PIN_13
#define POWER_EN1_GPIO_Port GPIOC
#define POWER_EN2_Pin GPIO_PIN_14
#define POWER_EN2_GPIO_Port GPIOC
#define POWER_5V_EN_Pin GPIO_PIN_15
#define POWER_5V_EN_GPIO_Port GPIOC
#define power(x)                         \
  do {                                   \
    HAL_GPIO_WritePin(POWER_EN1_GPIO_Port, POWER_EN1_Pin, (x)); \
    HAL_GPIO_WritePin(POWER_EN2_GPIO_Port, POWER_EN2_Pin, (x)); \
    HAL_GPIO_WritePin(POWER_5V_EN_GPIO_Port, POWER_5V_EN_Pin, (x)); \
  } while (0)

/* PB14 为扫查/升降共用 RS485 方向脚；高发送，低接收。 */
#define RS485_DE_Pin GPIO_PIN_14
#define RS485_DE_GPIO_Port GPIOB

/* 两路 TB6612 探头电机，与 mag_ctrl_20260927 的 M1/M2 接线一致。 */
#define TB6612_M1_PWM_Pin GPIO_PIN_2
#define TB6612_M1_PWM_GPIO_Port GPIOA
#define TB6612_M1_IN2_Pin GPIO_PIN_10
#define TB6612_M1_IN2_GPIO_Port GPIOC
#define TB6612_M1_IN1_Pin GPIO_PIN_11
#define TB6612_M1_IN1_GPIO_Port GPIOC
#define TB6612_M2_PWM_Pin GPIO_PIN_0
#define TB6612_M2_PWM_GPIO_Port GPIOA
#define TB6612_M2_IN2_Pin GPIO_PIN_0
#define TB6612_M2_IN2_GPIO_Port GPIOE
#define TB6612_M2_IN1_Pin GPIO_PIN_1
#define TB6612_M2_IN1_GPIO_Port GPIOE

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* Fatal-fault diagnostics retained across a software reset. */
typedef enum
{
  FAULT_BOOT_STAGE_RESET = 0U,
  FAULT_BOOT_STAGE_SYSTEM_CLOCK = 1U,
  FAULT_BOOT_STAGE_GPIO = 2U,
  FAULT_BOOT_STAGE_FDCAN1 = 3U,
  FAULT_BOOT_STAGE_TIM2 = 4U,
  FAULT_BOOT_STAGE_TIM3 = 5U,
  FAULT_BOOT_STAGE_USART1 = 6U,
  FAULT_BOOT_STAGE_USART3 = 7U,
  FAULT_BOOT_STAGE_UART5 = 8U,
  FAULT_BOOT_STAGE_APPLICATION = 9U,
  FAULT_BOOT_STAGE_RUNNING = 10U
} FaultBootStage;

void FaultManager_SetBootStage(FaultBootStage stage);
void FaultManager_ReportLastFault(UART_HandleTypeDef *huart);
void FaultManager_HandleError(void) __attribute__((noreturn));

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define POWER_EN1_Pin GPIO_PIN_13
#define POWER_EN1_GPIO_Port GPIOC
#define POWER_EN2_Pin GPIO_PIN_14
#define POWER_EN2_GPIO_Port GPIOC
#define POWER_5V_EN_Pin GPIO_PIN_15
#define POWER_5V_EN_GPIO_Port GPIOC
#define RS485_DE_Pin GPIO_PIN_14
#define RS485_DE_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
