/* 仅供遥控逻辑主机测试；生产固件不包含此目录。 */
#ifndef TEST_REMOTE_MAIN_H
#define TEST_REMOTE_MAIN_H
#include "../rs485_stubs/main.h"
typedef struct { void *Instance; } TIM_HandleTypeDef;
#define UART5 ((void *)(uintptr_t)5U)
#define USART1 ((void *)(uintptr_t)1U)
#define __disable_irq() ((void)0)
#define __enable_irq() ((void)0)
#endif
