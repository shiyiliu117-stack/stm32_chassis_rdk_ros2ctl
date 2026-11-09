/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.h
  * @brief   TIM 初始化头文件。
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __TIM_H__
#define __TIM_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern TIM_HandleTypeDef htim2;

extern TIM_HandleTypeDef htim3;

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_TIM2_Init(void);
void MX_TIM3_Init(void);

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* USER CODE BEGIN Prototypes */
extern TIM_HandleTypeDef htim1;
/* 舵机专用 TIM1 入口：仅配置，不启动、不启用中断；错误交由调用者处理。
 * prescaler/period 为 PSC/ARR 寄存器值。由 Servo_Control_Init 调用，
 * main 不需要额外调用 MX_TIM1_Init。TIM2/TIM3 保持原配置。 */
uint32_t TIM1_GetKernelClockHz(void);
HAL_StatusTypeDef TIM1_Servo_Init(uint32_t prescaler, uint32_t period);
HAL_StatusTypeDef TIM1_Servo_DeInit(void);

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __TIM_H__ */

