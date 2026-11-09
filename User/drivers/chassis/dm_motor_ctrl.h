/**
 * @file dm_motor_ctrl.h
 * @brief 达妙电机管理层的参数量程、诊断数据结构和查询 API。
 */
#ifndef __DM_MOTOR_CTRL_H__
#define __DM_MOTOR_CTRL_H__

#include "main.h"
#include "drivers/chassis/dm_motor_drv.h"
#include <stdbool.h>

/*
 * DM3520 普通反馈帧的编码量程。现场所有 S2325/S3519 驱动器均配置为
 * PMAX=12.5、VMAX=200 rad/s、TMAX=10 Nm；这些值只用于编解码，
 * 不能作为底盘机械安全限值。
 */
#define DM_FEEDBACK_PMAX_RAD             12.5f
#define DM_FEEDBACK_VMAX_RAD_S           200.0f
#define DM_FEEDBACK_TMAX_NM              10.0f

/**
 * 调试器首次配置时可临时改为 1，把全部驱动器参数保存到 Flash。
 * 确认保存成功后必须恢复为 0，避免每次上电擦写驱动器 Flash。
 */
#define DM_COMMISSIONING_SAVE_PARAMS     0

/**
 * DM3520 欠压压降诊断开关。启用后，底盘初始化会把当前活动电机的
 * UV_Value 临时写为 DM_UV_DIAGNOSTIC_THRESHOLD_V 并读回校验，但绝不发送参数保存命令。
 * 这是诊断阈值，不是母线电压测量值；完成试验后应把本开关恢复为 0。
 * 当前阈值以紧随其后的宏为准（20V），不能沿用旧交接文档中的22V。
 * state=9 仅表示驱动器报告欠压；未置位也不能证明供电从未下降。
 * 做欠压/保持力试验前必须有独立机械防坠措施，不能依赖电机使能保持安全。
 */
#define DM_UV_DIAGNOSTIC_ENABLE          1U
#define DM_UV_DIAGNOSTIC_THRESHOLD_V     20.0f

extern int8_t motor_id;

extern uint32_t motor1_data_sent;
extern uint32_t motor2_data_sent;
extern uint32_t motor3_data_sent;
extern uint32_t motor4_data_sent;

/**
 * @brief 全局电机数组，保存每个电机的控制和状态信息
 */
extern motor_t motor[num];

/**
 * @brief 字节-浮点数共用体
 * 用于将 4 字节的寄存器数据与浮点数、无符号 32 位整型进行转换。
 */
typedef union
{
    float f_val;        /*!< 浮点数表示 */
    uint32_t u_val;     /*!< 32 位无符号整数表示 */
    uint8_t b_val[4];   /*!< 字节数组表示（按字节解析报文） */
} float_type_u;

/** 驱动器寄存器读回事件；value_raw 保留驱动器返回的原始4字节。 */
typedef struct
{
    uint8_t motor_index;  /*!< Motor1~Motor4 的内部索引（0~3） */
    uint16_t motor_id;    /*!< 驱动器 CAN ID */
    uint8_t rid;          /*!< 达妙寄存器地址 */
    uint8_t value_type;   /*!< 0=float32，1=uint32 */
    uint32_t value_raw;   /*!< 原始 IEEE-754 float 或 uint32，小端重组后的值 */
    uint32_t tick_ms;     /*!< 收到 CAN 应答时的 STM32 毫秒时基 */
} dm_motor_register_feedback_t;

/** @brief 初始化到达妙电机的控制配置及模式 */
void dm_motor_init(void);

/**
 * @brief 保持 DM3520 速度反馈映射量程，并读取驱动器 MAX_SPD 供诊断。
 * @note 手册中 MAX_SPD(0x06) 和 VMAX(0x16) 均为可读写参数，但按 Keil
 *       参考工程，本工程启动时不访问这两个驱动器参数，只使用本地
 *       DM_FEEDBACK_VMAX_RAD_S 映射值。
 * @return true 表示已采用本地映射值。
 */
bool dm_motor_configure_speed_limits(motor_t *motor);

/**
 * @brief 临时写入欠压保护阈值并通过寄存器读回值校验。
 * @note 只修改驱动器 RAM，不会保存到 Flash。
 */
bool dm_motor_set_uv_protection(motor_t *motor, float voltage_v);

/** @brief bit0~bit3 对应 Motor1~Motor4；置位表示 UV_Value 读回校验成功。 */
uint8_t dm_motor_get_uv_valid_mask(void);

/** @brief bit0~bit3 对应 Motor1~Motor4；欠压状态 9 一旦出现便保持到 STM32 重启。 */
uint8_t dm_motor_get_undervoltage_latched_mask(void);

/**
 * @brief 返回在指定超时时间内收到过普通 CAN 反馈的电机位掩码。
 * @param now_ms 当前 HAL 毫秒时基。
 * @param timeout_ms 反馈允许的最大年龄；bit0~bit3 对应 Motor1~Motor4。
 */
uint8_t dm_motor_get_feedback_fresh_mask(uint32_t now_ms, uint32_t timeout_ms);
/** @brief 获取 CAN 真实采样时刻；无样本/非法指针返回 false，查询本身不刷新时间。 */
bool dm_motor_get_sample_tick(uint8_t index, uint32_t *tick_ms);

/** 取走最近一次寄存器读回事件；返回 false 表示当前没有新事件。 */
bool dm_motor_take_register_feedback(dm_motor_register_feedback_t *feedback);
/* 返回寄存器反馈值类型：0=float32，1=uint32。 */
uint8_t dm_motor_register_value_type(uint8_t rid);


/** 丢弃初始化阶段遗留的寄存器读回事件。 */
void dm_motor_clear_register_feedback(void);

/** @brief 轮询读取电机的所有只读和配置寄存器参数 */
void read_all_motor_data(motor_t *motor);

/** @brief 解析接收到的电机寄存器读回数据帧 */
void receive_motor_data(motor_t *motor, uint8_t *data);

#endif /* __DM_MOTOR_CTRL_H__ */
