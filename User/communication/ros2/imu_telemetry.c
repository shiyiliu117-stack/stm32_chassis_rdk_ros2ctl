/** @file imu_telemetry.c
 * @brief 把IMU反馈逐字段写成B5线协议；不依赖结构体布局，不执行任何硬件操作。
 * 调用约定：只在主循环使用，反馈与诊断来自同一ImuService。
 */
#include "communication/ros2/imu_telemetry.h"
#include "communication/ros2/ros2_protocol.h"
#include <stddef.h>
#include <string.h>

uint8_t ImuTelemetry_Flags(const ImuService_Diagnostics *diagnostics)
{
    if (diagnostics == NULL) {
        return 0U;
    }
    /* 这是接收链路的状态位，不等同于IMU算法收敛或测量有效。 */
    return (uint8_t)((diagnostics->initialized ? 1U : 0U) |
        (diagnostics->transport.initialized ? 2U : 0U) |
        (diagnostics->transport.running ? 4U : 0U) |
        (diagnostics->transport.faulted ? 8U : 0U) |
        (diagnostics->rx_fault_latched ? 16U : 0U));
}

/** 写两类遥测共用的帧头；CRC在所有payload写完后计算。 */
static void prefix(uint8_t *frame, uint8_t command, uint8_t sequence)
{
    frame[0] = ROS2_PROTOCOL_FRAME_HEAD1;
    frame[1] = ROS2_PROTOCOL_FRAME_HEAD2;
    frame[2] = command;
    frame[3] = sequence;
    frame[4] = 1U; /* IMU线协议版本，独立于CAN字段编号。 */
}

bool ImuTelemetry_Data(uint8_t *frame, uint8_t sequence, ImuCan_DataItem item,
    uint32_t now, const ImuCan_Feedback *feedback, const ImuService_Diagnostics *diagnostics)
{
    if (frame == NULL || feedback == NULL || diagnostics == NULL ||
        (unsigned)item >= IMU_CAN_DATA_COUNT || !feedback->meta[item].received) {
        return false;
    }
    /* 先写局部数组，成功后才提交输出；没有用到的数据区/保留字节统一为0。 */
    uint8_t output[ROS2_IMU_DATA_LENGTH] = {0};
    prefix(output, ROS2_FRAME_IMU_DATA, sequence);
    output[5] = (uint8_t)item;
    output[6] = ImuTelemetry_Flags(diagnostics);
    Ros2Protocol_WriteU32(output + 8, diagnostics->transport.generation);
    Ros2Protocol_WriteU32(output + 12, now);
    Ros2Protocol_WriteU32(output + 16, feedback->meta[item].received_ms);
    Ros2Protocol_WriteU32(output + 20, feedback->meta[item].update_count);

    /* [24..39]固定16B：向量按f32写；设备时间/状态保留整数原始值。
     * 加速度不扣重力，四元数不改轴向/符号，姿态精度不擅自转成协方差。
     */
    const float *values = NULL;
    unsigned count = 3U;
    switch (item) {
    case IMU_CAN_DATA_QUATERNION:
        values = feedback->quaternion;
        count = 4U;
        break;
    case IMU_CAN_DATA_EULER:
        values = feedback->euler_rad;
        break;
    case IMU_CAN_DATA_GYRO:
        values = feedback->gyro_rad_s;
        break;
    case IMU_CAN_DATA_ACCELERATION:
        values = feedback->acceleration_m_s2;
        break;
    case IMU_CAN_DATA_ORIENTATION_ACCURACY:
        values = feedback->orientation_accuracy_rad;
        break;
    case IMU_CAN_DATA_ATTITUDE_INFO:
        Ros2Protocol_WriteU32(output + 24, feedback->attitude_timestamp_raw);
        break;
    case IMU_CAN_DATA_IMU_INFO:
        Ros2Protocol_WriteU32(output + 24, feedback->imu_timestamp_raw);
        Ros2Protocol_WriteU16(output + 28, feedback->imu_status_raw);
        Ros2Protocol_WriteF32(output + 32, feedback->temperature_c);
        break;
    case IMU_CAN_DATA_STATUS01:
        Ros2Protocol_WriteU32(output + 24, feedback->status01_timestamp_raw);
        Ros2Protocol_WriteU16(output + 28, feedback->general_status_raw);
        Ros2Protocol_WriteU16(output + 30, feedback->clock_status_raw);
        break;
    default:
        return false;
    }
    if (values != NULL) {
        for (unsigned i = 0U; i < count; ++i) {
            Ros2Protocol_WriteF32(output + 24U + 4U * i, values[i]);
        }
    }
    Ros2Protocol_WriteU16(output + 40, Ros2Protocol_Crc16(output, 40U));
    memcpy(frame, output, sizeof(output));
    return true;
}

bool ImuTelemetry_Status(uint8_t *frame, uint8_t sequence, uint32_t now,
    const ImuCan_Feedback *feedback, const ImuService_Diagnostics *diagnostics)
{
    if (frame == NULL || feedback == NULL || diagnostics == NULL) {
        return false;
    }
    uint8_t output[ROS2_IMU_STATUS_LENGTH] = {0};
    prefix(output, ROS2_FRAME_IMU_STATUS, sequence);
    output[5] = ImuTelemetry_Flags(diagnostics);
    Ros2Protocol_WriteU32(output + 8, diagnostics->transport.generation);
    Ros2Protocol_WriteU32(output + 12, now);
    uint32_t received = 0U;
    for (unsigned i = 0U; i < IMU_CAN_DATA_COUNT; ++i) {
        if (feedback->meta[i].received) {
            received |= UINT32_C(1) << i;
        }
    }
    /* mask只表示收到过；当前是否新鲜必须由逐项时间及接收状态判断。 */
    Ros2Protocol_WriteU32(output + 16, received);
    Ros2Protocol_WriteU32(output + 20, diagnostics->transport.received_frames);
    Ros2Protocol_WriteU32(output + 24, diagnostics->transport.queue_overflow_count);
    Ros2Protocol_WriteU32(output + 28, diagnostics->transport.fifo_lost_events);
    Ros2Protocol_WriteU32(output + 32, diagnostics->transport.read_error_count);
    Ros2Protocol_WriteU32(output + 36, diagnostics->transport.last_hal_error);
    Ros2Protocol_WriteU32(output + 40, diagnostics->transport.last_error_status);
    Ros2Protocol_WriteU16(output + 44, Ros2Protocol_Crc16(output, 44U));
    memcpy(frame, output, sizeof(output));
    return true;
}

bool ImuTelemetry_PrepareTx(uint8_t *frame, uint8_t length, uint32_t now,
    const ImuService_Diagnostics *diagnostics)
{
    if (frame == NULL || diagnostics == NULL ||
        !((length == ROS2_IMU_DATA_LENGTH && frame[2] == ROS2_FRAME_IMU_DATA) ||
          (length == ROS2_IMU_STATUS_LENGTH && frame[2] == ROS2_FRAME_IMU_STATUS)) ||
        Ros2Protocol_ReadU32(frame + 8) != diagnostics->transport.generation) {
        return false;
    }
    /* 排队可能持续多轮；只刷新发送快照，不刷新样本原接收时间。
     * 这样主机用snapshot-sample计算年龄时，UART发送队列等待也包含在内。
     * CAN重启后generation改变，旧帧不能被贴上新时间后继续发送。
     */
    const unsigned flags_index = frame[2] == ROS2_FRAME_IMU_DATA ? 6U : 5U;
    frame[flags_index] = ImuTelemetry_Flags(diagnostics);
    Ros2Protocol_WriteU32(frame + 12, now);
    Ros2Protocol_WriteU16(frame + length - 2U,
        Ros2Protocol_Crc16(frame, (uint16_t)(length - 2U)));
    return true;
}
