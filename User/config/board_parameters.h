/**
 * @file board_parameters.h
 * @brief 当前 RDK 板级通信和底盘机械基线（无 HAL 依赖）。
 *
 * 这些值由当前工程和实际装配确定，不从旧涵道 main 整体覆盖。
 * 同时供外设初始化、底盘驱动、配置校验使用，避免多处默认值漂移。
 * 改主机波特率必须同步 ROS；反馈编码量程不在这里当作机械限速。
 */
#ifndef BOARD_PARAMETERS_H
#define BOARD_PARAMETERS_H

#define BOARD_HOST_BAUD_RATE          921600U
#define BOARD_AXIS_BUS_BAUD_RATE      115200U
#define BOARD_REMOTE_BAUD_RATE        100000U
#define BOARD_TRACKED_RADIUS_MM       20U
#define BOARD_TRACKED_TRACK_MM        215U
#define BOARD_FOUR_WHEEL_RADIUS_MM    39U
#define BOARD_FOUR_WHEEL_TRACK_MM     301.4f
#define BOARD_TRACKED_DRIVER_RATIO   (3591.0f / 187.0f)
#define BOARD_TRACKED_PHYSICAL_RATIO 50.0f
#define BOARD_FOUR_WHEEL_GEAR_RATIO   25.0f

#endif
