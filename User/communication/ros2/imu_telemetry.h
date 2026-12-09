/** @file imu_telemetry.h
 * @brief IMU只读遥测组包；不访问CAN、UART或电机，不把结构体内存直接上网。
 * 0x68：42B，单数据项+原接收时间/次数；0x69：46B，接收状态/诊断心跳。
 * 每项独立时间，避免把最新INFO时间套给其他异步CAN报文。全部小端、B5 CRC16。
 */
#ifndef IMU_TELEMETRY_H
#define IMU_TELEMETRY_H
#include "app/imu_service.h"
#include <stdbool.h>
#include <stdint.h>
#define ROS2_FRAME_IMU_DATA 0x68U
#define ROS2_FRAME_IMU_STATUS 0x69U
#define ROS2_IMU_DATA_LENGTH 42U
#define ROS2_IMU_STATUS_LENGTH 46U
/** flags：bit0软件初始化，bit1CAN配置完成，bit2正在接收，bit3CAN故障，bit4服务故障。 */
uint8_t ImuTelemetry_Flags(const ImuService_Diagnostics *diagnostics);
/** 调用者保证42B输出；未收到该项/指针无效/索引越界则false且输出不变。 */
bool ImuTelemetry_Data(uint8_t *frame, uint8_t sequence, ImuCan_DataItem item,
    uint32_t now, const ImuCan_Feedback *feedback, const ImuService_Diagnostics *diagnostics);
/** 调用者保证46B输出；允许尚无任何样本，表示状态而不是有效零姿态。 */
bool ImuTelemetry_Status(uint8_t *frame, uint8_t sequence, uint32_t now,
    const ImuCan_Feedback *feedback, const ImuService_Diagnostics *diagnostics);
/** UART真正发送前刷新snapshot tick/故障位和CRC；不改样本原时间。
 * 返回false表示旧启动会话或格式不符，调用者丢弃该排队帧，不能发成新反馈。
 */
bool ImuTelemetry_PrepareTx(uint8_t *frame, uint8_t length, uint32_t now,
    const ImuService_Diagnostics *diagnostics);
#endif
