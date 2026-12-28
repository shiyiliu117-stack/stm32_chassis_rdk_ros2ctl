/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "fdcan.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "drivers/chassis/chassis_motor.h"
#include "bsp/delay.h"
#include "communication/remote/sbus_remote.h"
#include "communication/ros2/ros2control_bridge.h"
#include "drivers/probe/probe_lift_motor.h"
#include "app/robot.h"
#include "app/imu_service.h"
#include "config/robot_boot_config.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* 只写入人工确认过的机械范围；不发运动或回零命令。
 * 零点仍须由本次显式回零的真实反馈建立，不能把编译参数当作到位反馈。 */
static RobotResult ConfigureAxisTravel(void)
{
  const RobotCommandContext context = {ROBOT_SOURCE_INTERNAL, 0U, HAL_GetTick()};
  const RobotAxisCalibration values[3] = {
    {ROBOT_BOOT_SCAN_MIN_PULSE, ROBOT_BOOT_SCAN_MAX_PULSE, false, false},
    {ROBOT_BOOT_LIFT1_MIN_PULSE, ROBOT_BOOT_LIFT1_MAX_PULSE, false,
     ROBOT_BOOT_LIFT1_HOME_LIMIT_VERIFIED != 0U},
    {ROBOT_BOOT_LIFT2_MIN_PULSE, ROBOT_BOOT_LIFT2_MAX_PULSE, false,
     ROBOT_BOOT_LIFT2_HOME_LIMIT_VERIFIED != 0U}
  };
  const bool confirmed[3] = {ROBOT_BOOT_SCAN_TRAVEL_CONFIRMED != 0U,
    ROBOT_BOOT_LIFT1_TRAVEL_CONFIRMED != 0U, ROBOT_BOOT_LIFT2_TRAVEL_CONFIRMED != 0U};
  for (unsigned i = 0U; i < 3U; ++i) {
    const VehicleModule module = i == 0U ? VEHICLE_MODULE_SCAN : VEHICLE_MODULE_AUX_AXES;
    if (confirmed[i] && Robot_IsModuleEnabled(module)) {
      RobotResult result = Robot_ConfigureAxisCalibration(&context, module,
        i == 0U ? 1U : (uint8_t)i, &values[i]);
      if (result != ROBOT_OK) return result;
    }
  }
  return ROBOT_OK;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */
  /*
   * TIM3 用作四个 DM2325 底盘电机的发送节拍。
   * 具体发送逻辑放在 chassis_motor.c，main.c 只负责转发 HAL 回调。
   */
  Chassis_Motor_PeriodElapsedCallback(htim);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  VehicleConfig boot_config;

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  /* 先验证装配，不允许冲突引脚或未实现模块进入硬件初始化。 */
  if (VehicleConfig_GetBoot(&boot_config) != VEHICLE_CONFIG_OK) {
    Error_Handler();
  }
  MX_GPIO_Init();
  MX_FDCAN1_Init();
  if (VehicleConfig_HasModule(&boot_config, VEHICLE_MODULE_PROBE)) {
    MX_TIM2_Init();
  }
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_UART5_Init();
  if (VehicleConfig_HasModule(&boot_config, VEHICLE_MODULE_RS485)) {
    MX_USART3_UART_Init();
  }
  /* USER CODE BEGIN 2 */
  FaultManager_SetBootStage(FAULT_BOOT_STAGE_APPLICATION);
  /*
   * 打开开发板可控电源：
   * PC13、PC14：主电源使能输出；
   * PC15：5V 电源使能输出。
   */
  power(1);
  HAL_Delay(1000);    // 等待四个 DM2325 底盘电机上电自检通过

  /* 附件初始化统一交给 Robot；初始化本身不运动，标定后再申请四驱上电回零。 */

  /* 初始化微秒级延时函数，当前系统主频按 480 MHz 传入。 */
  delay_init(480);

  /* 底盘选择来自 robot_boot_config.h；附件集合不随车型被强制替换。 */
  Chassis_Motor_Set_Model((uint16_t)boot_config.chassis.model);
  /* 初始化当前构型的达妙电机并启动 1ms 控制发送定时器。 */
  Chassis_Motor_Init();

  /*
   * UART1：PA10 RX / PA09 TX，921600。
   * 接收 A5 5A 参数设置帧和 B5 5B ros2_control 二进制帧。
   */
  /* 先建立IMU软件缓存；IMU接收在其他启动配置完成后再显式开放。 */
  ImuService_Init();
  Ros2Control_Init();
  RobotResult init_result = Robot_Init(&boot_config);
  if (init_result != ROBOT_OK && init_result != ROBOT_ACCEPTED) {
    Motor_Stop();
    Error_Handler();
  }
  /* 所有状态及队列建立后才开放 RX，避免中断访问尚未初始化的模块。 */
  if (ConfigureAxisTravel() != ROBOT_OK) {
    Motor_Stop();
    Error_Handler();
  }
  Sbus_Remote_Init();
#ifdef ROBOT_BUILD_DUCT
  /* 未标定时仍保留查询与停止；回零申请不重试。 */
  (void)Robot_StartBootHoming();
#endif
  /* 可选反馈：不等待IMU首帧；失败由服务锁存诊断，不阻止底盘启动。 */
  if (ROBOT_BOOT_IMU_ENABLED != 0U) {
    (void)ImuService_Start();
  }
  FaultManager_SetBootStage(FAULT_BOOT_STAGE_RUNNING);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /*
     * 主循环不做阻塞控制：
     * - 解析上位机数据；
     * - 推进 ros2_control 底盘协议与电机反馈；
     * - 处理底盘使能和人工控制输入。
     */
    Sbus_Remote_Task();
    /* 从接收缓存解析IMU；无新字节时立即返回，不等待设备。 */
    (void)ImuService_ProcessRx();
    Robot_Task(HAL_GetTick());
    Ros2Control_Task();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 6;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* Preserve the current boot stage and reset instead of hanging forever. */
  FaultManager_HandleError();
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
