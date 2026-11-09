/* Robot宿主测试只替代硬件边界，真实运行时/配置/控制权代码仍参与编译。
 * RS485驱动自身的协议测试由test_rs485_motors.c覆盖，此处可精确控制ACK/测量时刻。 */
#ifndef TEST_ROBOT_ADAPTERS_H
#define TEST_ROBOT_ADAPTERS_H
#include "main.h"
typedef struct { unsigned dummy; } TIM_HandleTypeDef;
#include "drivers/chassis/chassis_motor.h"
#include "drivers/probe/probe_lift_motor.h"
typedef struct {
    unsigned id;
    struct { float pos_multi_turn,vel; unsigned p_total_initialized; int state; } para;
    struct { float vel_set; } ctrl;
} TestRobotMotor;
extern TestRobotMotor motor[4];
extern UART_HandleTypeDef huart3;
bool dm_motor_get_sample_tick(uint8_t index,uint32_t *tick);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t value);
#endif
