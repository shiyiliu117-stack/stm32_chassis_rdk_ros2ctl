/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32h7xx_it.c
  * @brief   Interrupt Service Routines.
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
#include "stm32h7xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bsp/bsp_imu_can.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */
typedef enum
{
  FAULT_REASON_HARDFAULT = 1U,
  FAULT_REASON_MEMMANAGE = 2U,
  FAULT_REASON_BUSFAULT = 3U,
  FAULT_REASON_USAGEFAULT = 4U,
  FAULT_REASON_NMI = 5U,
  FAULT_REASON_ERROR_HANDLER = 6U
} FaultReason;

typedef struct
{
  uint32_t magic;
  uint32_t magic_inverse;
  uint32_t reason;
  uint32_t boot_stage;
  uint32_t occurrence_count;
  uint32_t r0;
  uint32_t r1;
  uint32_t r2;
  uint32_t r3;
  uint32_t r12;
  uint32_t lr;
  uint32_t pc;
  uint32_t xpsr;
  uint32_t cfsr;
  uint32_t hfsr;
  uint32_t dfsr;
  uint32_t afsr;
  uint32_t bfar;
  uint32_t mmfar;
} FaultRecord;

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define FAULT_RECORD_MAGIC       0xFA17FA17UL
#define FAULT_REPORT_BUFFER_SIZE 192U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
/* The linker keeps this section out of the normal .bss clear on soft reset. */
__attribute__((section(".noinit.fault_record"), aligned(4)))
static volatile FaultRecord fault_record;

static volatile uint32_t fault_boot_stage;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */
static uint8_t FaultManager_RecordIsValid(void);
static uint8_t FaultManager_StackIsValid(const uint32_t *stack);
static void FaultManager_RecordAndReset(FaultReason reason, const uint32_t *stack)
  __attribute__((noreturn));
void FaultManager_HandleException(uint32_t *stack, uint32_t reason)
  __attribute__((noreturn));

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static uint8_t FaultManager_RecordIsValid(void)
{
  return ((fault_record.magic == FAULT_RECORD_MAGIC) &&
          (fault_record.magic_inverse == ~FAULT_RECORD_MAGIC)) ? 1U : 0U;
}

static uint8_t FaultManager_AddressRangeContains(uintptr_t start,
                                                 uintptr_t end,
                                                 uintptr_t address,
                                                 size_t length)
{
  return ((address >= start) && (address <= end) &&
          (length <= (size_t)(end - address))) ? 1U : 0U;
}

static uint8_t FaultManager_StackIsValid(const uint32_t *stack)
{
  const uintptr_t address = (uintptr_t)stack;
  const size_t frame_size = 8U * sizeof(uint32_t);

  if ((address & 0x3U) != 0U) {
    return 0U;
  }

  return FaultManager_AddressRangeContains(0x20000000UL, 0x20020000UL,
                                            address, frame_size) ||
         FaultManager_AddressRangeContains(0x24000000UL, 0x24050000UL,
                                            address, frame_size) ||
         FaultManager_AddressRangeContains(0x30000000UL, 0x30008000UL,
                                            address, frame_size) ||
         FaultManager_AddressRangeContains(0x38000000UL, 0x38004000UL,
                                            address, frame_size);
}

void FaultManager_SetBootStage(FaultBootStage stage)
{
  fault_boot_stage = (uint32_t)stage;
}

void FaultManager_ReportLastFault(UART_HandleTypeDef *huart)
{
  char report[FAULT_REPORT_BUFFER_SIZE];
  int length;

  if ((huart == NULL) || (FaultManager_RecordIsValid() == 0U)) {
    return;
  }

  length = snprintf(report, sizeof(report),
                    "fault reason=%lu stage=%lu count=%lu pc=0x%08lX "
                    "lr=0x%08lX cfsr=0x%08lX hfsr=0x%08lX "
                    "bfar=0x%08lX mmfar=0x%08lX\n",
                    (unsigned long)fault_record.reason,
                    (unsigned long)fault_record.boot_stage,
                    (unsigned long)fault_record.occurrence_count,
                    (unsigned long)fault_record.pc,
                    (unsigned long)fault_record.lr,
                    (unsigned long)fault_record.cfsr,
                    (unsigned long)fault_record.hfsr,
                    (unsigned long)fault_record.bfar,
                    (unsigned long)fault_record.mmfar);

  if (length < 0) {
    return;
  }
  if ((size_t)length >= sizeof(report)) {
    length = (int)(sizeof(report) - 1U);
  }

  /* Keep the record until a new fault or a cold power cycle replaces it. */
  (void)HAL_UART_Transmit(huart, (uint8_t *)report, (uint16_t)length, 50U);
}

static void FaultManager_RecordAndReset(FaultReason reason, const uint32_t *stack)
{
  uint32_t occurrence_count = 1U;

  __disable_irq();

  if ((FaultManager_RecordIsValid() != 0U) &&
      (fault_record.reason == (uint32_t)reason) &&
      (fault_record.boot_stage == fault_boot_stage)) {
    occurrence_count = fault_record.occurrence_count + 1U;
    if (occurrence_count == 0U) {
      occurrence_count = 0xFFFFFFFFUL;
    }
  }

  /* Invalidate first so a reset during recording cannot expose a partial record. */
  fault_record.magic = 0U;
  fault_record.magic_inverse = 0U;
  fault_record.reason = (uint32_t)reason;
  fault_record.boot_stage = fault_boot_stage;
  fault_record.occurrence_count = occurrence_count;

  fault_record.r0 = 0U;
  fault_record.r1 = 0U;
  fault_record.r2 = 0U;
  fault_record.r3 = 0U;
  fault_record.r12 = 0U;
  fault_record.lr = 0U;
  fault_record.pc = 0U;
  fault_record.xpsr = 0U;

  if ((stack != NULL) && (FaultManager_StackIsValid(stack) != 0U)) {
    fault_record.r0 = stack[0];
    fault_record.r1 = stack[1];
    fault_record.r2 = stack[2];
    fault_record.r3 = stack[3];
    fault_record.r12 = stack[4];
    fault_record.lr = stack[5];
    fault_record.pc = stack[6];
    fault_record.xpsr = stack[7];
  }

  fault_record.cfsr = SCB->CFSR;
  fault_record.hfsr = SCB->HFSR;
  fault_record.dfsr = SCB->DFSR;
  fault_record.afsr = SCB->AFSR;
  fault_record.bfar = SCB->BFAR;
  fault_record.mmfar = SCB->MMFAR;

  fault_record.magic_inverse = ~FAULT_RECORD_MAGIC;
  __DMB();
  fault_record.magic = FAULT_RECORD_MAGIC;
  __DSB();
  __ISB();

  NVIC_SystemReset();

  /* CMSIS declares reset as returning; this is an unreachable hardware fallback. */
  for (;;) {
    __NOP();
  }
}

void FaultManager_HandleException(uint32_t *stack, uint32_t reason)
{
  FaultManager_RecordAndReset((FaultReason)reason, stack);
}

void FaultManager_HandleError(void)
{
  FaultManager_RecordAndReset(FAULT_REASON_ERROR_HANDLER, NULL);
}

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern FDCAN_HandleTypeDef hfdcan1;
extern TIM_HandleTypeDef htim3;
extern UART_HandleTypeDef huart5;
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart3;
/* USER CODE BEGIN EV */

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
  FaultManager_RecordAndReset(FAULT_REASON_NMI, NULL);
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void)
{
  /* 记录故障寄存器并软件复位，避免底盘和探头输出永久停留在故障前状态。 */
  FaultManager_RecordAndReset(FAULT_REASON_HARDFAULT, NULL);
}

/**
  * @brief This function handles Memory management fault.
  */
void MemManage_Handler(void)
{
  FaultManager_RecordAndReset(FAULT_REASON_MEMMANAGE, NULL);
}

/**
  * @brief This function handles Pre-fetch fault, memory access fault.
  */
void BusFault_Handler(void)
{
  FaultManager_RecordAndReset(FAULT_REASON_BUSFAULT, NULL);
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
void UsageFault_Handler(void)
{
  FaultManager_RecordAndReset(FAULT_REASON_USAGEFAULT, NULL);
}

/**
  * @brief This function handles System service call via SWI instruction.
  */
void SVC_Handler(void)
{
  /* USER CODE BEGIN SVCall_IRQn 0 */

  /* USER CODE END SVCall_IRQn 0 */
  /* USER CODE BEGIN SVCall_IRQn 1 */

  /* USER CODE END SVCall_IRQn 1 */
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/**
  * @brief This function handles Pendable request for system service.
  */
void PendSV_Handler(void)
{
  /* USER CODE BEGIN PendSV_IRQn 0 */

  /* USER CODE END PendSV_IRQn 0 */
  /* USER CODE BEGIN PendSV_IRQn 1 */

  /* USER CODE END PendSV_IRQn 1 */
}

/**
  * @brief This function handles System tick timer.
  */
void SysTick_Handler(void)
{
  /* USER CODE BEGIN SysTick_IRQn 0 */

  /* USER CODE END SysTick_IRQn 0 */
  HAL_IncTick();
  /* USER CODE BEGIN SysTick_IRQn 1 */

  /* USER CODE END SysTick_IRQn 1 */
}

/******************************************************************************/
/* STM32H7xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32h7xx.s).                    */
/******************************************************************************/

/** @brief IMU CAN2中断只转发给BSP；句柄保持私有，不在此解析或控制电机。 */
void FDCAN2_IT0_IRQHandler(void)
{
  BspImuCan_IrqHandler();
}

/** @brief 当前所有CAN2事件路由至IT0；保留IT1安全包装，但不启用该NVIC线。 */
void FDCAN2_IT1_IRQHandler(void)
{
  BspImuCan_IrqHandler();
}

/**
  * @brief This function handles FDCAN1 interrupt 0.
  */
void FDCAN1_IT0_IRQHandler(void)
{
  /* USER CODE BEGIN FDCAN1_IT0_IRQn 0 */

  /* USER CODE END FDCAN1_IT0_IRQn 0 */
  HAL_FDCAN_IRQHandler(&hfdcan1);
  /* USER CODE BEGIN FDCAN1_IT0_IRQn 1 */

  /* USER CODE END FDCAN1_IT0_IRQn 1 */
}

/**
  * @brief This function handles FDCAN1 interrupt 1.
  */
void FDCAN1_IT1_IRQHandler(void)
{
  /* USER CODE BEGIN FDCAN1_IT1_IRQn 0 */

  /* USER CODE END FDCAN1_IT1_IRQn 0 */
  HAL_FDCAN_IRQHandler(&hfdcan1);
  /* USER CODE BEGIN FDCAN1_IT1_IRQn 1 */

  /* USER CODE END FDCAN1_IT1_IRQn 1 */
}

/* USART3/RS485 的收发与错误统一由 HAL 回调路由，NVIC 由 usart.c 配置。 */
void USART3_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart3);
}

/**
  * @brief This function handles TIM3 global interrupt.
  */
void TIM3_IRQHandler(void)
{
  /* USER CODE BEGIN TIM3_IRQn 0 */

  /* USER CODE END TIM3_IRQn 0 */
  HAL_TIM_IRQHandler(&htim3);
  /* USER CODE BEGIN TIM3_IRQn 1 */

  /* USER CODE END TIM3_IRQn 1 */
}

/**
  * @brief This function handles USART1 global interrupt.
  */
void USART1_IRQHandler(void)
{
  /* USER CODE BEGIN USART1_IRQn 0 */

  /* USER CODE END USART1_IRQn 0 */
  HAL_UART_IRQHandler(&huart1);
  /* USER CODE BEGIN USART1_IRQn 1 */

  /* USER CODE END USART1_IRQn 1 */
}

/**
  * @brief This function handles UART5 global interrupt.
  */
void UART5_IRQHandler(void)
{
  /* USER CODE BEGIN UART5_IRQn 0 */

  /* USER CODE END UART5_IRQn 0 */
  HAL_UART_IRQHandler(&huart5);
  /* USER CODE BEGIN UART5_IRQn 1 */

  /* USER CODE END UART5_IRQn 1 */
}

/**
  * @brief This function handles FDCAN calibration unit interrupt.
  */
void FDCAN_CAL_IRQHandler(void)
{
  /* USER CODE BEGIN FDCAN_CAL_IRQn 0 */

  /* USER CODE END FDCAN_CAL_IRQn 0 */
  HAL_FDCAN_IRQHandler(&hfdcan1);
  /* USER CODE BEGIN FDCAN_CAL_IRQn 1 */

  /* USER CODE END FDCAN_CAL_IRQn 1 */
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
