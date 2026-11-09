/**
 * @file probe_lift_motor.c
 * @brief 两路 TB6612 探头直流电机控制实现。
 * @details 电机1使用 TIM2_CH3，电机2使用 TIM2_CH1。PWM 使用0到1000千分比。
 *          相同非零命令不重写输出，同向调速只更新 PWM；启动/换向时先撤销输出。
 *          停止始终强制清零 PWM 并拉低方向脚，不因缓存为零而跳过停车。
 */
#include "drivers/probe/probe_lift_motor.h"

#include "tim.h"

/* 保存最近一次成功执行的命令：正值正转，负值反转，0表示停止。 */
static int16_t probe_lift_motor_command[probe_motor_count] = {0, 0};
/* 两个 PWM 通道均启动成功后才置位，防止初始化不完整时误动作。 */
static bool probe_lift_motor_initialized = false;

/**
 * @brief 把逻辑电机编号映射到 GPIO、定时器和 PWM 通道。
 * @param id 电机编号，只允许 probe_motor_1 或 probe_motor_2。
 * @param in1_port,in1_pin 返回 TB6612 IN1 的端口和引脚。
 * @param in2_port,in2_pin 返回 TB6612 IN2 的端口和引脚。
 * @param pwm_timer,pwm_channel 返回 PWM 定时器和通道。
 * @return true 表示映射成功，false 表示编号无效。
 */
static bool ProbeLiftMotor_Select(ProbeLiftMotor_TypeDef id,
                                  GPIO_TypeDef **in1_port,
                                  uint16_t *in1_pin,
                                  GPIO_TypeDef **in2_port,
                                  uint16_t *in2_pin,
                                  TIM_HandleTypeDef **pwm_timer,
                                  uint32_t *pwm_channel)
{
    /* 电机1：PA2/TIM2_CH3输出PWM，PC11/PC10控制方向。 */
    if (id == probe_motor_1) {
        *in1_port = TB6612_M1_IN1_GPIO_Port;
        *in1_pin = TB6612_M1_IN1_Pin;
        *in2_port = TB6612_M1_IN2_GPIO_Port;
        *in2_pin = TB6612_M1_IN2_Pin;
        *pwm_timer = &htim2;
        *pwm_channel = TIM_CHANNEL_3;
        return true;
    }

    /* 电机2：PA0/TIM2_CH1输出PWM，PE1/PE0控制方向。 */
    if (id == probe_motor_2) {
        *in1_port = TB6612_M2_IN1_GPIO_Port;
        *in1_pin = TB6612_M2_IN1_Pin;
        *in2_port = TB6612_M2_IN2_GPIO_Port;
        *in2_pin = TB6612_M2_IN2_Pin;
        *pwm_timer = &htim2;
        *pwm_channel = TIM_CHANNEL_1;
        return true;
    }

    return false;
}

/**
 * @brief 初始化两个探头电机，并以安全停止状态启动PWM。
 * @return true表示两个通道均启动成功，false表示启动失败。
 * @note 调用前必须完成GPIO和TIM2初始化。
 */
bool ProbeLiftMotor_Init(void)
{
    probe_lift_motor_initialized = false;
    /* 重新初始化即撤销旧命令；即使后续 PWM 启动失败，也不得上报旧占空比。 */
    probe_lift_motor_command[probe_motor_1] = 0;
    probe_lift_motor_command[probe_motor_2] = 0;

    /* 上电先将两路H桥的IN1和IN2全部拉低，确保电机保持停止。 */
    HAL_GPIO_WritePin(TB6612_M1_IN1_GPIO_Port,
                      TB6612_M1_IN1_Pin | TB6612_M1_IN2_Pin,
                      GPIO_PIN_RESET);
    HAL_GPIO_WritePin(TB6612_M2_IN1_GPIO_Port,
                      TB6612_M2_IN1_Pin | TB6612_M2_IN2_Pin,
                      GPIO_PIN_RESET);

    /* 启动PWM前先清零比较寄存器，避免输出旧占空比。 */
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 0U);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0U);

    /* PWM 只启动一次；运行中只修改 CCR，避免遥控帧导致反复启停和输出毛刺。 */
    if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3) != HAL_OK) {
        return false;
    }
    if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK) {
        (void)HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_3);
        return false;
    }

    probe_lift_motor_initialized = true;
    return true;
}

/**
 * @brief 按方向和PWM千分比控制一个探头电机。
 * @param id 目标电机编号。
 * @param direction 正转、反转或停止。
 * @param speed_duty PWM千分比，0表示停止，1000表示满占空比。
 * @return true表示命令执行成功，false表示初始化、编号或方向检查失败。
 */
bool ProbeLiftMotor_Control(ProbeLiftMotor_TypeDef id,
                            ProbeLiftMotor_Direction_TypeDef direction,
                            uint16_t speed_duty)
{
    GPIO_TypeDef *in1_port;
    GPIO_TypeDef *in2_port;
    uint16_t in1_pin;
    uint16_t in2_pin;
    TIM_HandleTypeDef *pwm_timer;
    uint32_t pwm_channel;
    uint32_t pwm_period;
    uint32_t compare;
    int16_t requested_duty;
    int16_t previous_duty;

    if (!probe_lift_motor_initialized ||
        !ProbeLiftMotor_Select(id, &in1_port, &in1_pin, &in2_port, &in2_pin,
                               &pwm_timer, &pwm_channel)) {
        return false;
    }

    if (speed_duty > PROBE_LIFT_MOTOR_MAX_DUTY) {
        speed_duty = PROBE_LIFT_MOTOR_MAX_DUTY;
    }

    const bool valid_direction = direction == motor_stop ||
                                 direction == motor_up || direction == motor_down;
    if (!valid_direction || direction == motor_stop || speed_duty == 0U) {
        /* 停止/非法方向必须真实撤销输出，不能被相同命令快速路径跳过。 */
        __HAL_TIM_SET_COMPARE(pwm_timer, pwm_channel, 0U);
        HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_RESET);
        probe_lift_motor_command[id] = 0;
        return valid_direction;
    }

    requested_duty = direction == motor_up ? (int16_t)speed_duty : -(int16_t)speed_duty;
    previous_duty = probe_lift_motor_command[id];
    if (requested_duty == previous_duty) {
        /* 遥控主循环和 ROS 周期续发相同值时保持现有输出，不制造方向脚低脉冲。
         * 这里只去除硬件重写；Robot 上层仍会处理每条新命令并更新租约。 */
        return true;
    }

    if (previous_duty == 0 || (previous_duty > 0) != (requested_duty > 0)) {
        /* 从停止启动或真正换向时，保留原有先撤销输出、再设置新方向的顺序。
         * 不重启 PWM/定时器，不加入阻塞延时，也不触碰另一台电机的通道。 */
        __HAL_TIM_SET_COMPARE(pwm_timer, pwm_channel, 0U);
        HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_RESET);
        if (direction == motor_up) {
            HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_SET);
        } else {
            HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_SET);
        }
    }

    /* 同方向只更新 CCR，不拉低方向脚、不先写零占空比。 */
    pwm_period = __HAL_TIM_GET_AUTORELOAD(pwm_timer) + 1U;
    compare = ((uint32_t)speed_duty * pwm_period) / PROBE_LIFT_MOTOR_MAX_DUTY;
    __HAL_TIM_SET_COMPARE(pwm_timer, pwm_channel, compare);
    probe_lift_motor_command[id] = requested_duty;
    return true;
}

/**
 * @brief 使用有符号PWM命令控制电机，供遥控和后续ROS 2协议共用。
 * @param id 目标电机编号。
 * @param signed_duty 范围-1000到1000，正数正转，负数反转，0停止。
 * @return true表示执行成功，false表示检查失败。
 */
bool ProbeLiftMotor_SetSignedDuty(ProbeLiftMotor_TypeDef id, int16_t signed_duty)
{
    int32_t limited = signed_duty;

    if (limited > (int32_t)PROBE_LIFT_MOTOR_MAX_DUTY) {
        limited = (int32_t)PROBE_LIFT_MOTOR_MAX_DUTY;
    } else if (limited < -(int32_t)PROBE_LIFT_MOTOR_MAX_DUTY) {
        limited = -(int32_t)PROBE_LIFT_MOTOR_MAX_DUTY;
    }

    if (limited > 0) {
        return ProbeLiftMotor_Control(id, motor_up, (uint16_t)limited);
    }
    if (limited < 0) {
        return ProbeLiftMotor_Control(id, motor_down, (uint16_t)(-limited));
    }
    return ProbeLiftMotor_Control(id, motor_stop, 0U);
}

/** @brief 停止指定电机，同时清零PWM并拉低两根方向线。 */
void ProbeLiftMotor_Stop(ProbeLiftMotor_TypeDef id)
{
    (void)ProbeLiftMotor_Control(id, motor_stop, 0U);
}

/** @brief 同时停止电机1和电机2，用于失联、坏帧和安全停机。 */
void ProbeLiftMotor_StopAll(void)
{
    ProbeLiftMotor_Stop(probe_motor_1);
    ProbeLiftMotor_Stop(probe_motor_2);
}

/** @brief 返回最近一次成功执行的有符号PWM命令，编号非法时返回0。 */
int16_t ProbeLiftMotor_GetSignedDuty(ProbeLiftMotor_TypeDef id)
{
    if ((uint32_t)id >= (uint32_t)probe_motor_count) {
        return 0;
    }
    return probe_lift_motor_command[id];
}
