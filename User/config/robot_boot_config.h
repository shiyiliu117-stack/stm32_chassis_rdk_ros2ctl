/**
 * @file robot_boot_config.h
 * @brief 唯一的上电装配选择入口：底盘与附件各自配置。
 *
 * 这里只选择装了什么，不启动运动。新增附件必须先完成实际接线/地址确认；
 * 驱动编译进固件不代表设备在线。修改后重新编译，不支持运行中热切换。
 * 本轮不实现虚拟轴；TIM1/PE13/PE9 给舵机，TB6612 TIM2 可与舵机共存。
 */
#ifndef ROBOT_BOOT_CONFIG_H
#define ROBOT_BOOT_CONFIG_H

#include "config/vehicle_config.h"

/* 0=四轮 Motor1..4；1=两轮 Motor2/4。与 A5 0x0B 编号一致。 */
#define ROBOT_BOOT_CHASSIS_MODEL VEHICLE_CHASSIS_TRACKED_2WD

/* 保留当前已装配的两路探头电机。附件组合独立于上面的底盘类型。
 * 例如增加扫查、升降：加入 RS485、SCAN、AUX_AXES 三个位；
 * 增加舵机：加入 SERVO。PULSE 是保留位，当前启用会报告驱动缺失。 */
#define ROBOT_BOOT_MODULES (VEHICLE_MODULES_CORE | \
    VEHICLE_MODULE_BIT(VEHICLE_MODULE_PROBE))
#define ROBOT_BOOT_REQUIRED_MODULES ROBOT_BOOT_MODULES
#define ROBOT_BOOT_SCAN_NODE_ID 1U
/* 当前MD2202适配器固定地址2，其80ms节点间隔也按地址2调度，不可单独改站号。 */
#define ROBOT_BOOT_LIFT_NODE_ID 2U
/* 1 表示已人工核对装配；新接线尚未确认时改0，初始化将明确拒绝。 */
#define ROBOT_BOOT_CONFIGURATION_CONFIRMED 1U

/* 位置指令的机械行程，以驱动器 pulse 计数表示，绝不是毫米。
 * 原工程未给出经过验证的最大机械行程；MD2202 的1500测试值不能当安全限位。
 * 所以默认不开放定位/回零。测量各轴行程、核对方向与限位后，填写MIN/MAX并
 * 将对应TRAVEL_CONFIRMED改1。查询和停止不受此开关影响。
 * HOME_LIMIT_VERIFIED 仅确认MD2202零端限位配置，不会自动寻零或伪造homed。
 */
#define ROBOT_BOOT_SCAN_TRAVEL_CONFIRMED 0U
#define ROBOT_BOOT_SCAN_MIN_PULSE 0
#define ROBOT_BOOT_SCAN_MAX_PULSE 0
#define ROBOT_BOOT_LIFT1_TRAVEL_CONFIRMED 0U
#define ROBOT_BOOT_LIFT1_MIN_PULSE 0
#define ROBOT_BOOT_LIFT1_MAX_PULSE 0
#define ROBOT_BOOT_LIFT1_HOME_LIMIT_VERIFIED 0U
#define ROBOT_BOOT_LIFT2_TRAVEL_CONFIRMED 0U
#define ROBOT_BOOT_LIFT2_MIN_PULSE 0
#define ROBOT_BOOT_LIFT2_MAX_PULSE 0
#define ROBOT_BOOT_LIFT2_HOME_LIMIT_VERIFIED 0U

#endif
