/**
 * @file robot_boot_config.h
 * @brief 唯一的上电装配选择入口：底盘与附件各自配置。
 *
 * 四驱上电自动回零需要下方三轴行程与两路零限位均确认。新增附件必须先完成实际接线/地址确认；
 * 驱动编译进固件不代表设备在线。修改后重新编译，不支持运行中热切换。
 * 本轮不实现虚拟轴；TIM1/PE13/PE9 给舵机，TB6612 TIM2 可与舵机共存。
 */
#ifndef ROBOT_BOOT_CONFIG_H
#define ROBOT_BOOT_CONFIG_H

#include "config/vehicle_config.h"

/* 车型与接线配置在烧录前选定。CMake -DROBOT_BUILD_DUCT=ON 对应现用四驱装配。 */
#ifdef ROBOT_BUILD_DUCT
#define ROBOT_BOOT_CHASSIS_MODEL VEHICLE_CHASSIS_FOUR_WHEEL
#define ROBOT_BOOT_MODULES (VEHICLE_MODULES_CORE | \
    VEHICLE_MODULE_BIT(VEHICLE_MODULE_RS485) | VEHICLE_MODULE_BIT(VEHICLE_MODULE_SCAN) | \
    VEHICLE_MODULE_BIT(VEHICLE_MODULE_AUX_AXES))
#else
/* 默认两驱和两路探头电机。需要在 MAG 加装附件时可按装配修改本位图。 */
#define ROBOT_BOOT_CHASSIS_MODEL VEHICLE_CHASSIS_TRACKED_2WD
#define ROBOT_BOOT_MODULES (VEHICLE_MODULES_CORE | \
    VEHICLE_MODULE_BIT(VEHICLE_MODULE_PROBE))
#endif
#define ROBOT_BOOT_REQUIRED_MODULES ROBOT_BOOT_MODULES
#define ROBOT_BOOT_SCAN_NODE_ID 1U
/* USART2 上两台 YDMTMCA 的预配置 Modbus 地址，启用 AUX_AXES 时必须互异。 */
#define ROBOT_BOOT_YDMT_M1_NODE_ID 2U
#define ROBOT_BOOT_YDMT_M2_NODE_ID 3U
/* 1 表示已人工核对装配；新接线尚未确认时改0，初始化将明确拒绝。 */
#define ROBOT_BOOT_CONFIGURATION_CONFIRMED 1U

/* IMU反馈接收开关：1=启动所选接口，0=只初始化软件服务。常规固件使用UART7。
 * IMU不加入ROBOT_BOOT_REQUIRED_MODULES；普通运动不依赖它，只有显式定角旋转使用闭环。
 * 尚未接IMU也允许设1：启动不等数据，所有meta保持未收到；初始化失败仅留诊断。
 */
#define ROBOT_BOOT_IMU_ENABLED 1U
#if ROBOT_BOOT_IMU_ENABLED != 0U && ROBOT_BOOT_IMU_ENABLED != 1U
#error "ROBOT_BOOT_IMU_ENABLED must be 0 or 1"
#endif

/* 位置指令的机械行程，以驱动器 pulse 计数表示，绝不是毫米。
 * 每个装配分别测量安全行程，默认保持未标定。
 * 所以默认不开放定位/回零。测量各轴行程、核对方向与限位后，填写MIN/MAX并
 * 将对应TRAVEL_CONFIRMED改1。查询和停止不受此开关影响。
 * HOME_LIMIT_VERIFIED 确认 YDMTMCA 零端限位配置。五项确认全部生效后，
 * 四驱上电将自动并行回零 M1/M2，然后 DMTP 回零。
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
