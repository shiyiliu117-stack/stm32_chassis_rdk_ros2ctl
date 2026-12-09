/**
 * @file ros2_protocol.c
 * @brief B5 5B 固定长度帧的 CRC、小端数值转换和逐字节解码器。
 * @details 只负责帧边界与数据完整性，不执行底盘动作。
 */
#include "communication/ros2/ros2_protocol.h"

#include <stddef.h>
#include <string.h>

#define ROS2_CMD_SET_TRACK_SPEED         0x30U
#define ROS2_CMD_SET_WHEEL_SPEED         0x33U
#define ROS2_CMD_SET_PROBE_DUTY          0x38U
#define ROS2_CMD_TIME_SYNC_REQUEST       0x3AU
#define ROS2_FRAME_ACK                   0x7FU

uint8_t Ros2Protocol_CommandFieldsValid(const Ros2ProtocolFrame *f)
{
    uint8_t length;
    if (f == NULL) return 0U;
    length = Ros2Protocol_GetFrameLength(f->command);
    if (length < 6U || f->payload_len != length - 6U) return 0U;
    switch (f->command) {
        case ROS2_CMD_SET_TRACK_SPEED: return (f->payload[8] & 0xFCU) == 0U;
        case ROS2_CMD_SET_WHEEL_SPEED: return (f->payload[16] & 0xFCU) == 0U;
        case ROS2_CMD_SCAN_STOP:
        case ROS2_CMD_SCAN_ENABLE: return f->payload[0] <= 1U;
        case ROS2_CMD_AUX_STOP:
        case ROS2_CMD_AUX_ENABLE:
            return (f->payload[0] == 1U || f->payload[0] == 2U) && f->payload[1] <= 1U;
        case ROS2_CMD_HEARTBEAT:
            return (Ros2Protocol_ReadU32(f->payload) & ~UINT32_C(0x3FF)) == 0U;
        case ROS2_CMD_SERVO_STOP:
        case ROS2_CMD_SERVO_QUERY: return f->payload[0] == 1U || f->payload[0] == 2U;
        case ROS2_CMD_AUX_SPEED_CONFIG:
        case ROS2_CMD_AUX_MOVE_RELATIVE: return f->payload[0] == 1U || f->payload[0] == 2U;
        case ROS2_CMD_AXIS_DETAIL_QUERY: return f->payload[0] <= 2U;
        /* 虚拟轴尚不支持：保留解码并交由分发器明确回复UNSUPPORTED。 */
        default: return 1U;
    }
}

uint8_t Ros2Protocol_TxCanEnqueue(uint8_t count, uint8_t depth, uint8_t priority)
{
    if (depth < 4U || count >= depth) return 0U;
    return priority || count < depth - 4U;
}

uint8_t Ros2Protocol_IsPriorityTx(const uint8_t *frame, uint8_t length)
{
    if (frame == NULL || length < 6U) return 0U;
    if (frame[0] == 0xA5U && frame[1] == 0x5AU) return frame[2] == 0x81U;
    if (frame[0] != 0xB5U || frame[1] != 0x5BU) return 0U;
    return frame[2] == ROS2_FRAME_ACK || frame[2] == ROS2_FRAME_REQUEST ||
           frame[2] == ROS2_FRAME_CAPABILITIES || frame[2] == ROS2_FRAME_OPERATION ||
           frame[2] == ROS2_FRAME_TIME_SYNC_REPLY || frame[2] == ROS2_FRAME_SERVO_STATUS ||
           frame[2] == ROS2_FRAME_AXIS_DETAIL;
}

uint8_t Ros2Protocol_ShouldTagRequest(uint8_t command, uint8_t ack,
    uint8_t negotiated, uint32_t negotiated_tick, uint32_t now)
{
    if (!negotiated || (uint32_t)(now - negotiated_tick) >= 5000U ||
        ack != ROS2_ACK_ACCEPTED) return 0U;
    switch (command) {
        case ROS2_CMD_SCAN_SET_PROFILE:
        case ROS2_CMD_SCAN_MOVE_ABSOLUTE:
        case ROS2_CMD_SCAN_STOP:
        case ROS2_CMD_SCAN_ENABLE:
        case ROS2_CMD_SCAN_SET_COUNTER:
        case ROS2_CMD_SCAN_CLEAR_ALARM:
        case ROS2_CMD_AUX_MOVE_ABSOLUTE:
        case ROS2_CMD_AUX_MOVE_RELATIVE:
        case ROS2_CMD_AUX_STOP:
        case ROS2_CMD_AUX_VELOCITY:
        case ROS2_CMD_SCAN_HOME:
        case ROS2_CMD_AUX_HOME:
        case ROS2_CMD_AUX_SPEED_CONFIG:
        case ROS2_CMD_SERVO_ANGLE:
        case ROS2_CMD_SERVO_STOP:
        case ROS2_CMD_CHASSIS_ROTATE:
        case ROS2_CMD_CHASSIS_ROTATE_STOP: return 1U;
        default: return 0U;
    }
}

/* 队列内部执行器冲突位，与配置中的模块编号相互独立。 */
static uint16_t Ros2Protocol_CommandScope(const Ros2ProtocolFrame *f)
{
    switch (f->command) {
        case ROS2_CMD_SET_TRACK_SPEED:
        case ROS2_CMD_CHASSIS_ROTATE:
        case ROS2_CMD_CHASSIS_ROTATE_STOP:
        case ROS2_CMD_SET_WHEEL_SPEED: return 1U;
        case ROS2_CMD_SET_PROBE_DUTY: return 2U;
        case ROS2_CMD_SCAN_SET_PROFILE:
        case ROS2_CMD_SCAN_MOVE_ABSOLUTE:
        case ROS2_CMD_SCAN_STOP:
        case ROS2_CMD_SCAN_ENABLE:
        case ROS2_CMD_SCAN_SET_COUNTER:
        case ROS2_CMD_SCAN_CLEAR_ALARM:
        case ROS2_CMD_SCAN_HOME: return 4U;
        case ROS2_CMD_AUX_MOVE_ABSOLUTE:
        case ROS2_CMD_AUX_MOVE_RELATIVE:
        case ROS2_CMD_AUX_STOP:
        case ROS2_CMD_AUX_ENABLE:
        case ROS2_CMD_AUX_VELOCITY:
        case ROS2_CMD_AUX_HOME:
        case ROS2_CMD_AUX_SPEED_CONFIG:
            return f->payload[0] == 1U ? 8U : (f->payload[0] == 2U ? 16U : 0U);
        case ROS2_CMD_SERVO_ANGLE:
        case ROS2_CMD_SERVO_STOP:
            return f->payload[0] == 1U ? 32U : (f->payload[0] == 2U ? 64U : 0U);
        default: return 0U;
    }
}

uint8_t Ros2Protocol_IsPriorityStop(const Ros2ProtocolFrame *f)
{
    if (!Ros2Protocol_CommandFieldsValid(f)) return 0U;
    switch (f->command) {
        case ROS2_CMD_SET_TRACK_SPEED: return (f->payload[8] & 2U) != 0U;
        case ROS2_CMD_SET_WHEEL_SPEED: return (f->payload[16] & 2U) != 0U;
        case ROS2_CMD_SCAN_STOP: return f->payload[0] <= 1U;
        case ROS2_CMD_CHASSIS_ROTATE_STOP:
        case ROS2_CMD_SERVO_STOP: return 1U;
        case ROS2_CMD_AUX_STOP:
            return (f->payload[0] == 1U || f->payload[0] == 2U) && f->payload[1] <= 1U;
        case ROS2_CMD_SCAN_ENABLE: return f->payload[0] == 0U;
        case ROS2_CMD_SET_PROBE_DUTY:
            return Ros2Protocol_ReadU32(f->payload) == 0U;
        case ROS2_CMD_AUX_VELOCITY:
            return (f->payload[0] == 1U || f->payload[0] == 2U) &&
                   Ros2Protocol_ReadU32(&f->payload[1]) == 0U;
        default: return 0U;
    }
}

uint8_t Ros2Protocol_CommandExpired(const Ros2ProtocolFrame *frame, uint32_t now)
{
    if (frame == NULL) return 1U;
    /* 普通帧的两个毫秒数必须同源；停止帧即使排队较久也不能被超时门禁拦住。 */
    return !Ros2Protocol_IsPriorityStop(frame) &&
           (uint32_t)(now - frame->received_tick_ms) > ROS2_PROTOCOL_COMMAND_MAX_AGE_MS;
}

uint8_t Ros2Protocol_QueuePush(Ros2ProtocolQueue *q, const Ros2ProtocolFrame *f,
                              Ros2ProtocolFrame *discarded, uint8_t *discarded_count)
{
    uint8_t position;
    Ros2ProtocolFrame incoming;
    if (q == NULL || f == NULL || discarded == NULL || discarded_count == NULL ||
        q->count > ROS2_PROTOCOL_RX_DEPTH) return 0U;
    *discarded_count = 0U;
    incoming = *f;
    if (Ros2Protocol_IsPriorityStop(f)) {
        uint16_t scope = Ros2Protocol_CommandScope(f);
        for (uint8_t i = 0U; i < q->count;) {
            uint8_t same_scope = (scope & Ros2Protocol_CommandScope(&q->frames[i])) != 0U;
            uint8_t same_stop = same_scope && Ros2Protocol_IsPriorityStop(&q->frames[i]) &&
                q->frames[i].command == f->command;
            /* 合并重复停止，限制积压；已排队的急停不能降为普通停止。
             * 停止与失能保留为不同动作，避免合并时丢失失能请求。 */
            if (same_stop && f->command == ROS2_CMD_SCAN_STOP)
                incoming.payload[0] |= q->frames[i].payload[0];
            if (same_stop && f->command == ROS2_CMD_AUX_STOP)
                incoming.payload[1] |= q->frames[i].payload[1];
            if (same_scope && (!Ros2Protocol_IsPriorityStop(&q->frames[i]) || same_stop)) {
                discarded[(*discarded_count)++] = q->frames[i];
                --q->count;
                memmove(&q->frames[i], &q->frames[i + 1U],
                        (q->count - i) * sizeof(q->frames[0]));
            } else ++i;
        }
        if (q->count == ROS2_PROTOCOL_RX_DEPTH) {
            /* 合并后停止种类少于队列深度；满队列必有可让位的普通动作。 */
            for (uint8_t i = 0U; i < q->count; ++i) {
                if (!Ros2Protocol_IsPriorityStop(&q->frames[i]) ||
                    (q->frames[i].command == f->command &&
                     q->frames[i].payload_len == f->payload_len &&
                     memcmp(q->frames[i].payload, f->payload, f->payload_len) == 0)) {
                    discarded[(*discarded_count)++] = q->frames[i];
                    --q->count;
                    memmove(&q->frames[i], &q->frames[i + 1U],
                            (q->count - i) * sizeof(q->frames[0]));
                    break;
                }
            }
        }
        if (q->count == ROS2_PROTOCOL_RX_DEPTH) return 0U;
        position = 0U;
        while (position < q->count && Ros2Protocol_IsPriorityStop(&q->frames[position]))
            ++position;
    } else {
        if (q->count == ROS2_PROTOCOL_RX_DEPTH) return 0U;
        position = q->count;
    }
    memmove(&q->frames[position + 1U], &q->frames[position],
            (q->count - position) * sizeof(q->frames[0]));
    q->frames[position] = incoming;
    ++q->count;
    return 1U;
}

uint8_t Ros2Protocol_QueuePop(Ros2ProtocolQueue *q, Ros2ProtocolFrame *f)
{
    if (q == NULL || f == NULL || q->count == 0U || q->count > ROS2_PROTOCOL_RX_DEPTH)
        return 0U;
    *f = q->frames[0];
    --q->count;
    memmove(&q->frames[0], &q->frames[1], q->count * sizeof(q->frames[0]));
    return 1U;
}

void Ros2Protocol_WriteAxisDetailPayload(uint8_t *payload, uint8_t id, uint8_t flags,
    int32_t position, uint32_t error, uint32_t sample_tick, uint32_t now)
{
    /* 独立有效位不要求位置同时有效；各状态只服从自己的有效位。 */
    if ((uint32_t)(now - sample_tick) > 500U) flags = 0U;
    if (!(flags & 0x02U)) flags &= (uint8_t)~0x04U;
    if (!(flags & 0x08U)) flags &= (uint8_t)~0x10U;
    if (!(flags & 0x20U)) flags &= (uint8_t)~0x40U;
    payload[0] = id;
    payload[1] = flags;
    Ros2Protocol_WriteI32(&payload[2], position);
    Ros2Protocol_WriteU32(&payload[6], (flags & 0x80U) ? error : 0U);
    Ros2Protocol_WriteU32(&payload[10], sample_tick);
    Ros2Protocol_WriteU16(&payload[14], 0U);
}

/* CRC16-Modbus：初值 0xFFFF，多项式 0xA001，低字节先发送。 */
uint16_t Ros2Protocol_Crc16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;

    for (uint16_t i = 0U; i < length; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0U; bit < 8U; bit++) {
            crc = ((crc & 0x0001U) != 0U) ?
                  (uint16_t)((crc >> 1U) ^ 0xA001U) :
                  (uint16_t)(crc >> 1U);
        }
    }
    return crc;
}

/**
 * @brief Ros2Protocol_ReadU16：B5 5B 二进制协议编解码层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
uint16_t Ros2Protocol_ReadU16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8U);
}

/**
 * @brief Ros2Protocol_ReadI16：B5 5B 二进制协议编解码层中的专用函数。
 * @details 本函数是模块对外入口；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
int16_t Ros2Protocol_ReadI16(const uint8_t *data)
{
    return (int16_t)Ros2Protocol_ReadU16(data);
}

/**
 * @brief Ros2Protocol_ReadU32：B5 5B 二进制协议编解码层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
uint32_t Ros2Protocol_ReadU32(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8U) |
           ((uint32_t)data[2] << 16U) |
           ((uint32_t)data[3] << 24U);
}

uint64_t Ros2Protocol_ReadU64(const uint8_t *data)
{
    uint64_t value = 0U;
    for (uint8_t i = 0U; i < 8U; i++) {
        value |= ((uint64_t)data[i]) << (8U * i);
    }
    return value;
}

/**
 * @brief Ros2Protocol_ReadI32：B5 5B 二进制协议编解码层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
int32_t Ros2Protocol_ReadI32(const uint8_t *data)
{
    return (int32_t)Ros2Protocol_ReadU32(data);
}

/**
 * @brief Ros2Protocol_WriteU16：B5 5B 二进制协议编解码层中的专用函数。
 * @details 本函数是模块对外入口；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
void Ros2Protocol_WriteU16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)(value >> 8U);
}

void Ros2Protocol_WriteU32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)((value >> 8U) & 0xFFU);
    data[2] = (uint8_t)((value >> 16U) & 0xFFU);
    data[3] = (uint8_t)((value >> 24U) & 0xFFU);
}

void Ros2Protocol_WriteU64(uint8_t *data, uint64_t value)
{
    for (uint8_t i = 0U; i < 8U; i++) {
        data[i] = (uint8_t)((value >> (8U * i)) & 0xFFU);
    }
}

/**
 * @brief Ros2Protocol_WriteI16：B5 5B 二进制协议编解码层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void Ros2Protocol_WriteI16(uint8_t *data, int16_t value)
{
    Ros2Protocol_WriteU16(data, (uint16_t)value);
}

/**
 * @brief Ros2Protocol_WriteI32：B5 5B 二进制协议编解码层中的专用函数。
 * @details 本函数是模块对外入口；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
void Ros2Protocol_WriteI32(uint8_t *data, int32_t value)
{
    uint32_t raw = (uint32_t)value;
    data[0] = (uint8_t)(raw & 0xFFU);
    data[1] = (uint8_t)((raw >> 8U) & 0xFFU);
    data[2] = (uint8_t)((raw >> 16U) & 0xFFU);
    data[3] = (uint8_t)((raw >> 24U) & 0xFFU);
}

/**
 * @brief Ros2Protocol_WriteF32：B5 5B 二进制协议编解码层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void Ros2Protocol_WriteF32(uint8_t *data, float value)
{
    uint32_t raw;

    memcpy(&raw, &value, sizeof(raw));
    data[0] = (uint8_t)(raw & 0xFFU);
    data[1] = (uint8_t)((raw >> 8U) & 0xFFU);
    data[2] = (uint8_t)((raw >> 16U) & 0xFFU);
    data[3] = (uint8_t)((raw >> 24U) & 0xFFU);
}

/**
 * @brief Ros2Protocol_GetFrameLength：B5 5B 二进制协议编解码层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
uint8_t Ros2Protocol_GetFrameLength(uint8_t command)
{
    switch (command) {
        case ROS2_CMD_SET_TRACK_SPEED:     return 15U;
        case ROS2_CMD_SET_WHEEL_SPEED:     return 23U;
        /* B5 5B | 0x38 | seq | motor1 i16 | motor2 i16 | CRC16。 */
        case ROS2_CMD_SET_PROBE_DUTY:      return 10U;
        /* B5 5B | 0x3A | seq | sync_id u16 | CRC16。 */
        case ROS2_CMD_TIME_SYNC_REQUEST:   return 8U;
        case ROS2_CMD_CHASSIS_ROTATE:
        case ROS2_CMD_SCAN_SET_PROFILE: return 14U;
        case ROS2_CMD_SCAN_MOVE_ABSOLUTE:
        case ROS2_CMD_SCAN_SET_COUNTER: return 10U;
        case ROS2_CMD_SCAN_STOP:
        case ROS2_CMD_SCAN_ENABLE:
        case ROS2_CMD_PULSE_ENABLE:
        case ROS2_CMD_AUX_QUERY:
        case ROS2_CMD_AUX_HOME:
        case ROS2_CMD_SERVO_STOP:
        case ROS2_CMD_AXIS_DETAIL_QUERY:
        case ROS2_CMD_SERVO_QUERY: return 7U;
        case ROS2_CMD_SCAN_QUERY:
        case ROS2_CMD_SCAN_CLEAR_ALARM:
        case ROS2_CMD_PULSE_STOP:
        case ROS2_CMD_SCAN_HOME:
        case ROS2_CMD_CLEAR_FAULT:
        case ROS2_CMD_RESET_EMERGENCY:
        case ROS2_CMD_CHASSIS_ROTATE_STOP:
        case ROS2_CMD_CAPABILITIES: return 6U;
        case ROS2_CMD_PULSE_START: return 17U;
        case ROS2_CMD_AUX_MOVE_ABSOLUTE:
        case ROS2_CMD_AUX_MOVE_RELATIVE: return 15U;
        case ROS2_CMD_AUX_STOP:
        case ROS2_CMD_AUX_ENABLE: return 8U;
        case ROS2_CMD_AUX_SPEED_CONFIG: return 9U;
        case ROS2_CMD_AUX_VELOCITY:
        case ROS2_CMD_SERVO_ANGLE: return 11U;
        case ROS2_CMD_OPERATION_QUERY:
        case ROS2_CMD_HEARTBEAT: return 10U;
        default:                            return 0U;
    }
}

/**
 * @brief Ros2Protocol_DecoderInit：B5 5B 二进制协议编解码层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void Ros2Protocol_DecoderInit(Ros2ProtocolDecoder *decoder)
{
    if (decoder == NULL) {
        return;
    }
    decoder->state = 0U;
    decoder->count = 0U;
    decoder->expected_len = 0U;
}

uint8_t Ros2Protocol_DecoderFeed(Ros2ProtocolDecoder *decoder,
                                 uint8_t data,
                                 Ros2ProtocolFrame *decoded)
{
    uint16_t received_crc;
    uint8_t frame_len;

    if ((decoder == NULL) || (decoded == NULL)) {
        return 0U;
    }

    /* 状态 0 等待帧头第一个字节，状态 1 等待第二个帧头字节。 */
    if (decoder->state == 0U) {
        if (data != ROS2_PROTOCOL_FRAME_HEAD1) {
            return 0U;
        }
        decoder->frame[0] = data;
        decoder->count = 1U;
        decoder->expected_len = 0U;
        decoder->state = 1U;
        return 0U;
    }

    if (decoder->state == 1U) {
        if (data != ROS2_PROTOCOL_FRAME_HEAD2) {
            /*
             * 如果当前字节仍是 0xB5，则把它保留为下一次帧头起点；
             * 否则完全复位，等待新的 B5 5B。
             */
            if (data == ROS2_PROTOCOL_FRAME_HEAD1) {
                decoder->frame[0] = data;
                decoder->count = 1U;
                decoder->expected_len = 0U;
            } else {
                Ros2Protocol_DecoderInit(decoder);
            }
            return 0U;
        }

        /* 第二个帧头已确认，后续字节属于 command、sequence 和 payload。 */
        decoder->state = 2U;
    }

    if (decoder->count >= ROS2_PROTOCOL_MAX_FRAME_LEN) {
        Ros2Protocol_DecoderInit(decoder);
        return 0U;
    }

    decoder->frame[decoder->count++] = data;

    /*
     * 收到 command 和 sequence 之前还无法确定整帅读取长度。
     * 如果在只收到 B5 5B 时继续执行，expected_len 仍为 0，
     * frame_len - 2 会发生无符号下溢并导致越界读取。
     */
    if (decoder->count < 4U) {
        return 0U;
    }

    /* 收到 command 和 sequence 后，根据固定协议表确定整帧长度。 */
    if (decoder->count == 4U) {
        decoder->expected_len = Ros2Protocol_GetFrameLength(decoder->frame[2]);
        if ((decoder->expected_len < 6U) ||
            (decoder->expected_len > ROS2_PROTOCOL_MAX_FRAME_LEN) ||
            (decoder->expected_len - 6U > ROS2_PROTOCOL_MAX_PAYLOAD_LEN)) {
            Ros2Protocol_DecoderInit(decoder);
            return 0U;
        }
    }

    if ((decoder->expected_len == 0U) ||
        (decoder->count < decoder->expected_len)) {
        return 0U;
    }

    frame_len = decoder->expected_len;
    /* 先保存长度，再复位状态机；复位不会清除已接收的帧缓存。 */
    received_crc = (uint16_t)decoder->frame[frame_len - 2U] |
                   ((uint16_t)decoder->frame[frame_len - 1U] << 8U);
    if (Ros2Protocol_Crc16(decoder->frame,
                           (uint16_t)(frame_len - 2U)) != received_crc) {
        Ros2Protocol_DecoderInit(decoder);
        return 0U;
    }

    decoded->command = decoder->frame[2];
    decoded->sequence = decoder->frame[3];
    decoded->payload_len = (uint8_t)(frame_len - 6U);
    decoded->received_time_us = 0U;
    decoded->received_tick_ms = 0U;
    for (uint8_t i = 0U; i < decoded->payload_len; i++) {
        decoded->payload[i] = decoder->frame[4U + i];
    }
    Ros2Protocol_DecoderInit(decoder);
    return 1U;
}
