/** 探头宿主测试专用 HAL 替身；引脚映射仍读取真实 Core/Inc/main.h。
 * 只记录软件寄存器/引脚写入，不模拟实际 PWM 预装载、驱动器或机械负载。
 */
#ifndef TEST_PROBE_HAL_H
#define TEST_PROBE_HAL_H
#include <stdint.h>
typedef struct { uint16_t output; } GPIO_TypeDef;
typedef struct { uint32_t period, compare[4]; } TIM_HandleTypeDef;
typedef struct { unsigned unused; } UART_HandleTypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
extern GPIO_TypeDef test_probe_gpio_c, test_probe_gpio_e;
#define GPIOC (&test_probe_gpio_c)
#define GPIOE (&test_probe_gpio_e)
#define GPIO_PIN_0  ((uint16_t)0x0001U)
#define GPIO_PIN_1  ((uint16_t)0x0002U)
#define GPIO_PIN_2  ((uint16_t)0x0004U)
#define GPIO_PIN_10 ((uint16_t)0x0400U)
#define GPIO_PIN_11 ((uint16_t)0x0800U)
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_3 2U
void TestProbe_SetCompare(TIM_HandleTypeDef *timer, uint32_t channel, uint32_t value);
#define __HAL_TIM_SET_COMPARE(t, c, v) TestProbe_SetCompare((t), (c), (v))
#define __HAL_TIM_GET_AUTORELOAD(t) ((t)->period)
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pins, GPIO_PinState state);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel);
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *timer, uint32_t channel);
#endif
