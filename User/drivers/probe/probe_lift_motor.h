/**
 * @file probe_lift_motor.h
 * @brief 两路 TB6612 探头直流电机的统一控制接口。
 *
 * 两路电机均使用 0~1000 的千分比 PWM。该接口不依赖遥控器，后续
 * ros2_control 串口命令与 SBUS 遥控可以调用同一套函数，避免出现两套
 * 方向和占空比定义。
 */
#ifndef __PROBE_LIFT_MOTOR_H__
#define __PROBE_LIFT_MOTOR_H__

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** PWM 命令采用千分比：0=停止，500=50%，1000=100%。 */
#define PROBE_LIFT_MOTOR_MAX_DUTY 1000U

/** @brief 两路探头电机编号，对应参考工程 TB6612 Motor1/Motor2。 */
typedef enum {
    probe_motor_1 = 0,  /**< 探头电机 1：TIM2_CH3，PA2 PWM，PC11/PC10 方向。 */
    probe_motor_2,      /**< 探头电机 2：TIM2_CH1，PA0 PWM，PE1/PE0 方向。 */
    probe_motor_count   /**< 电机数量，仅用于数组长度和编号边界检查。 */
} ProbeLiftMotor_TypeDef;

/** @brief 电机方向；正负机械方向可在上层按实际安装关系解释。 */
typedef enum {
    motor_stop = 0, /**< 停止：PWM 清零，IN1/IN2 均拉低。 */
    motor_up,       /**< 正方向：IN1 有效、IN2 无效。 */
    motor_down      /**< 反方向：IN1 无效、IN2 有效。 */
} ProbeLiftMotor_Direction_TypeDef;

/** @brief 初始化两路方向脚，并启动 TIM2_CH3 与 TIM2_CH1 PWM。 */
bool ProbeLiftMotor_Init(void);

/**
  * @brief 按方向和 PWM 千分比控制指定电机。
 * @param id 电机编号。
 * @param direction 停止、正向或反向。
 * @param speed_duty PWM 千分比，超过 1000 时自动限幅。
 * @note 相同非零命令保持输出，同向调速只更新 PWM；启动/换向先撤销输出。
 *       停止始终强制清零 PWM 和方向脚；本接口不刷新上层控制权或运动租约。
 * @return true 命令执行成功；false 尚未初始化、编号无效或方向非法。
 */
bool ProbeLiftMotor_Control(ProbeLiftMotor_TypeDef id,
                            ProbeLiftMotor_Direction_TypeDef direction,
                            uint16_t speed_duty);

/**
 * @brief 使用有符号千分比控制，便于未来串口/ros2_control 驱动直接调用。
  * @param id 电机编号。
 * @param signed_duty -1000~1000；正值为 motor_up，负值为 motor_down。
 * @return true 命令执行成功；false 尚未初始化或编号无效。
 */
bool ProbeLiftMotor_SetSignedDuty(ProbeLiftMotor_TypeDef id, int16_t signed_duty);

/** @brief 停止一路或全部探头电机，并将 H 桥输入置低。 */
void ProbeLiftMotor_Stop(ProbeLiftMotor_TypeDef id);
void ProbeLiftMotor_StopAll(void);

/** @brief 返回最近一次接受的有符号占空比命令。 */
int16_t ProbeLiftMotor_GetSignedDuty(ProbeLiftMotor_TypeDef id);

#ifdef __cplusplus
}
#endif

#endif /* __PROBE_LIFT_MOTOR_H__ */
