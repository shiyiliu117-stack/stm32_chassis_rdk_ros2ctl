/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.c
  * @brief   TIM2探头/TIM3底盘初始化，以及按需配置的TIM1舵机时基。
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "tim.h"

/* USER CODE BEGIN 0 */
/* TIM1由附件驱动按实际时钟配置，不由CubeMX生成的MX_TIM1_Init接管。 */
TIM_HandleTypeDef htim1;
/* USER CODE END 0 */

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* TIM2 init function */
void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 12-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 1000-1;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}
/* TIM3 init function */
void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 240-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 2000-1;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

void HAL_TIM_Base_MspInit(TIM_HandleTypeDef* tim_baseHandle)
{

  if(tim_baseHandle->Instance==TIM2)
  {
  /* USER CODE BEGIN TIM2_MspInit 0 */

  /* USER CODE END TIM2_MspInit 0 */
    /* TIM2 clock enable */
    __HAL_RCC_TIM2_CLK_ENABLE();
  /* USER CODE BEGIN TIM2_MspInit 1 */

  /* USER CODE END TIM2_MspInit 1 */
  }
  else if(tim_baseHandle->Instance==TIM3)
  {
  /* USER CODE BEGIN TIM3_MspInit 0 */

  /* USER CODE END TIM3_MspInit 0 */
    /* TIM3 clock enable */
    __HAL_RCC_TIM3_CLK_ENABLE();

    /* TIM3 interrupt Init */
    HAL_NVIC_SetPriority(TIM3_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);
  /* USER CODE BEGIN TIM3_MspInit 1 */

  /* USER CODE END TIM3_MspInit 1 */
  }
}
void HAL_TIM_MspPostInit(TIM_HandleTypeDef* timHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(timHandle->Instance==TIM2)
  {
  /* USER CODE BEGIN TIM2_MspPostInit 0 */

  /* USER CODE END TIM2_MspPostInit 0 */

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**TIM2 GPIO Configuration
    PA0     ------> TIM2_CH1
    PA2     ------> TIM2_CH3
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN TIM2_MspPostInit 1 */

  /* USER CODE END TIM2_MspPostInit 1 */
  }

}

void HAL_TIM_Base_MspDeInit(TIM_HandleTypeDef* tim_baseHandle)
{

  if(tim_baseHandle->Instance==TIM2)
  {
  /* USER CODE BEGIN TIM2_MspDeInit 0 */

  /* USER CODE END TIM2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM2_CLK_DISABLE();
  /* USER CODE BEGIN TIM2_MspDeInit 1 */

  /* USER CODE END TIM2_MspDeInit 1 */
  }
  else if(tim_baseHandle->Instance==TIM3)
  {
  /* USER CODE BEGIN TIM3_MspDeInit 0 */

  /* USER CODE END TIM3_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM3_CLK_DISABLE();

    /* TIM3 interrupt Deinit */
    HAL_NVIC_DisableIRQ(TIM3_IRQn);
  /* USER CODE BEGIN TIM3_MspDeInit 1 */

  /* USER CODE END TIM3_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

uint32_t TIM1_GetKernelClockHz(void)
{
  /* H723 的 TIM1 位于 APB2。TIMPRE=0 时 APB 分频非 1 则定时器
   * 时钟为 2*PCLK2；TIMPRE=1 时分频 1/2/4 使用 HCLK，8/16 为
   * 4*PCLK2。依据运行时 RCC 配置，不能直接使用固定 240MHz。 */
  uint32_t encoded = (RCC->D2CFGR & RCC_D2CFGR_D2PPRE2) >> RCC_D2CFGR_D2PPRE2_Pos;
  uint64_t clock = HAL_RCC_GetPCLK2Freq();
  if ((RCC->CFGR & RCC_CFGR_TIMPRE) != 0U) {
    clock = (encoded <= 5U) ? HAL_RCC_GetHCLKFreq() : clock * 4U;
  } else if (encoded >= 4U) {
    clock *= 2U;
  }
  return (clock <= UINT32_MAX) ? (uint32_t)clock : 0U;
}

HAL_StatusTypeDef TIM1_Servo_Init(uint32_t prescaler, uint32_t period)
{
  TIM_OC_InitTypeDef channel = {0};
  TIM_BreakDeadTimeConfigTypeDef safety = {0};
  GPIO_InitTypeDef pins = {0};

  if (prescaler > 65535U || period == 0U || period > 65535U) {
    return HAL_ERROR;
  }
  /* 已配置/已运行的 TIM1 不可被此驱动隐式接管。资源分配仍由上层负责。 */
  if (htim1.State != HAL_TIM_STATE_RESET ||
      (__HAL_RCC_TIM1_IS_CLK_ENABLED() &&
       ((TIM1->CR1 & TIM_CR1_CEN) != 0U || TIM1->CCER != 0U || TIM1->DIER != 0U))) {
    return HAL_BUSY;
  }
  __HAL_RCC_TIM1_CLK_ENABLE();
  __HAL_RCC_TIM1_FORCE_RESET();
  __HAL_RCC_TIM1_RELEASE_RESET();
  htim1 = (TIM_HandleTypeDef){0};
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = prescaler;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = period;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0U;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) {
    goto failed;
  }
  channel.OCMode = TIM_OCMODE_PWM1;
  channel.Pulse = 0U;
  channel.OCPolarity = TIM_OCPOLARITY_HIGH;
  channel.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  channel.OCFastMode = TIM_OCFAST_DISABLE;
  channel.OCIdleState = TIM_OCIDLESTATE_RESET;
  channel.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &channel, TIM_CHANNEL_3) != HAL_OK ||
      HAL_TIM_PWM_ConfigChannel(&htim1, &channel, TIM_CHANNEL_1) != HAL_OK) {
    goto failed;
  }
  /* MOE=0 时保持低电平；不配置外部刹车，不自动重启输出。 */
  safety.OffStateRunMode = TIM_OSSR_ENABLE;
  safety.OffStateIDLEMode = TIM_OSSI_ENABLE;
  safety.LockLevel = TIM_LOCKLEVEL_OFF;
  safety.BreakState = TIM_BREAK_DISABLE;
  safety.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  safety.Break2State = TIM_BREAK2_DISABLE;
  safety.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  safety.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &safety) != HAL_OK) {
    goto failed;
  }
  TIM1->DIER = 0U; /* 舵机无需 TIM1_UP、CC 中断或 DMA。 */
  TIM1->CCER = 0U;
  CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
  CLEAR_BIT(TIM1->CR1, TIM_CR1_CEN);
  TIM1->EGR = TIM_EGR_UG;
  TIM1->SR = 0U;
  __HAL_RCC_GPIOE_CLK_ENABLE();
  /* 初始化/禁用时使用 GPIO 低电平；只有显式命令才切换为 AF1。 */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13 | GPIO_PIN_9, GPIO_PIN_RESET);
  pins.Pin = GPIO_PIN_13 | GPIO_PIN_9;
  pins.Mode = GPIO_MODE_OUTPUT_PP;
  pins.Pull = GPIO_PULLDOWN;
  pins.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &pins);
  return HAL_OK;

failed:
  (void)TIM1_Servo_DeInit();
  return HAL_ERROR;
}

HAL_StatusTypeDef TIM1_Servo_DeInit(void)
{
  GPIO_InitTypeDef pins = {0};
  /* 停止是强制硬件操作，HAL 句柄即便处于错误状态也不能阻碍输出关闭。 */
  if (__HAL_RCC_TIM1_IS_CLK_ENABLED()) {
    TIM1->DIER = 0U;
    TIM1->CCER = 0U;
    CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
    CLEAR_BIT(TIM1->CR1, TIM_CR1_CEN);
    __HAL_RCC_TIM1_FORCE_RESET();
    __HAL_RCC_TIM1_RELEASE_RESET();
    __HAL_RCC_TIM1_CLK_DISABLE();
  }
  __HAL_RCC_GPIOE_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13 | GPIO_PIN_9, GPIO_PIN_RESET);
  pins.Pin = GPIO_PIN_13 | GPIO_PIN_9;
  pins.Mode = GPIO_MODE_OUTPUT_PP;
  pins.Pull = GPIO_PULLDOWN;
  pins.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &pins);
  htim1 = (TIM_HandleTypeDef){0};
  return HAL_OK;
}

/* USER CODE END 1 */
