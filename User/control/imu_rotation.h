/**
 * @file imu_rotation.h
 * @brief IMU原地定角旋转的纯计算接口，不初始化硬件、不直接发送电机命令。
 * Robot负责控制权、任务心跳、电机执行和最终轮速停稳确认。
 */
#ifndef IMU_ROTATION_H
#define IMU_ROTATION_H

#include "drivers/imu/imu_can.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    IMU_ROTATION_IDLE,       /**< 未执行动作，或已经显式取消。 */
    IMU_ROTATION_RUNNING,    /**< 正在计算纠偏角速度，也可能处于到位容差的等待阶段。 */
    IMU_ROTATION_SETTLED,    /**< IMU已持续停稳，Robot还须用新轮速确认机械停稳。 */
    IMU_ROTATION_FAULT       /**< 本计算模块检测到异常，输出角速度已清零。 */
} ImuRotationState;

/** 启动一次动作时复制的参数；不在动作中途自动改变。 */
typedef struct {
    float axis[3];                 /**< 车体+Z贴壁法向在IMU输出坐标中的单位向量。 */
    float kp;                      /**< P增益：把角度误差rad转换为角速度rad/s。 */
    float kd;                      /**< D增益：对实测角速度提供阻尼；本模块没有积分项。 */
    float acceleration_rad_s2;     /**< 输出角加速度上限，单位rad/s²。 */
    float angle_tolerance_rad;     /**< 允许的角度误差，单位rad，默认对应1度。 */
    float rate_tolerance_rad_s;    /**< 判定停稳时允许的实测角速度，单位rad/s。 */
    uint32_t settle_ms;            /**< 角度/角速度连续处于容差内的持续时间，默认300ms。 */
    uint32_t sample_timeout_ms;    /**< 各类IMU样本允许的最大年龄，默认100ms。 */
} ImuRotationConfig;

/** 一次定角动作的计算状态；字段名和布局保留，供Robot及现有调用方使用。 */
typedef struct {
    ImuRotationState state;       /**< 当前状态，见上面的枚举。 */
    ImuRotationConfig config;      /**< 本次动作使用的参数副本。 */
    float previous_q[4];           /**< 上一个已消费的姿态，[w,x,y,z]；不在此主动归一化。 */

    float target_rad;              /**< 相对动作起始方向的目标转角，单位rad。 */
    float actual_rad;              /**< 四元数增量累计出的实际相对转角，不是陀螺仪积分。 */
    float error_rad;               /**< 目标转角减实际转角，单位rad，P项使用。 */
    float omega_rad_s;             /**< 本模块建议的转向角速度输出；Robot再转为左右轮速。 */
    float rate_rad_s;              /**< IMU角速度沿axis的分量，单位rad/s，D项使用。 */
    float max_omega_rad_s;         /**< 调用方给出的本次角速度上限，单位rad/s。 */
    float progress_angle;          /**< 上一次记录运动进展时的累计转角，单位rad。 */

    uint32_t last_q_count;         /**< 上一份已消费四元数的更新计数，防止重复处理。 */
    uint32_t last_q_tick;          /**< 上一份已消费四元数的原接收时间，单位ms。 */
    uint32_t last_gyro_count;      /**< 最近观察到的陀螺仪更新计数，独立于四元数计数。 */
    uint32_t last_gyro_tick;       /**< 最近一份新陀螺仪样本的原接收时间，单位ms。 */
    uint32_t last_update_ms;       /**< 上次处理新姿态的主循环时间，用于计算控制间隔。 */
    uint32_t started_ms;           /**< 本次动作开始时间，用于检查总超时。 */
    uint32_t progress_ms;          /**< 上次累计角度变化超过进展阈值的时间，用于检查卡滞。 */
    uint32_t settle_started_ms;    /**< 当前这一段连续处于到位容差内的开始时间。 */
    bool settling;                /**< 是否已开始上述停稳计时；tick==0也是合法时间。 */
} ImuRotation;

/** 设置纯软件默认参数；axis假定IMU输出轴已与车体对齐，实际安装必须核对。 */
void ImuRotation_DefaultConfig(ImuRotationConfig *config);

/** 检查四元数/角速度的逐项年龄、有限数和模长；读取不刷新源接收时间。 */
bool ImuRotation_SampleValid(const ImuCan_Feedback *feedback, uint32_t now_ms, uint32_t max_age_ms);

/** 以本次姿态为0，启动一个相对角度动作。
 * angle_deg范围[-180,180]且非0；max_omega_rad_s范围0.05..0.5rad/s。
 * rotation须预先零初始化或处于非RUNNING状态；有新鲜静止样本才能开始。
 * 失败不修改原状态，成功也只建立计算状态，不直接使能或驱动电机。 */
bool ImuRotation_Start(ImuRotation *rotation, const ImuRotationConfig *config,
    const ImuCan_Feedback *feedback, uint32_t now_ms, float angle_deg, float max_omega_rad_s);

/** 主循环调用：读取新姿态 -> 算相对转角 -> 检查到位 -> 计算PD角速度。
 * true表示本次检查通过（包含无新样本、仍在运行或IMU已停稳），不等于机械到位。
 * false表示参数/状态不允许更新，或检测到故障；运行中的故障会置FAULT并清输出。
 * 重复四元数不重复累加转角、不推进到位判断，源数据仍须保持新鲜。
 * SETTLED后继续检查新姿态，受扰动时回到RUNNING；Robot确认轮速停稳后终止调用。 */
bool ImuRotation_Update(ImuRotation *rotation, const ImuCan_Feedback *feedback, uint32_t now_ms);

/** 撤销纯计算状态并清输出，保留其他诊断字段；实际停车由Robot执行。 */
void ImuRotation_Cancel(ImuRotation *rotation);
#endif
