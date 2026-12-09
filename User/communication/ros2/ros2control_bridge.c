/**
 * @file ros2control_bridge.c
 * @brief ROS2 底盘命令分发、控制权看门狗与达妙电机完整反馈上报。
 * @details UART1 的 B5 5B 帧在此转为两轮/四轮速度；状态帧 0x31～0x37 也在此组包。
 */
#include "communication/ros2/ros2control_bridge.h"
#include "communication/remote/sbus_remote.h"

#include "drivers/chassis/chassis_motor.h"
#include "control/control_authority.h"
#include "control/robot_safety_manager.h"
#include "drivers/chassis/dm_motor_ctrl.h"
#include "drivers/chassis/dm_motor_drv.h"
#include "drivers/probe/probe_lift_motor.h"
#include "communication/ros2/ros2_protocol.h"
#include "app/robot.h"
#include "communication/ros2/imu_telemetry.h"
#include "usart.h"

#include <string.h>

/*
 * 本文件只做 ROS2 命令分发、设备操作排队和周期状态上报。
 * 帧头、长度、CRC、端序和接收状态机由 ros2_protocol.c 统一实现。
 */
/* Keep this header different from the existing A5 5A parameter frames. */
#define ROS2_FRAME_HEAD1                 0xB5U
#define ROS2_FRAME_HEAD2                 0x5BU

#define ROS2_CMD_SET_TRACK_SPEED         0x30U
#define ROS2_CMD_SET_WHEEL_SPEED         0x33U
#define ROS2_FRAME_STATUS                0x31U
#define ROS2_FRAME_FOUR_WHEEL_STATUS     0x32U
#define ROS2_FRAME_MOTOR_UV_DIAGNOSTIC   0x34U
#define ROS2_FRAME_MOTOR_PARAMETERS      0x35U
#define ROS2_FRAME_MOTOR_REGISTER        0x36U
#define ROS2_FRAME_MOTOR_TEMPERATURE     0x37U
#define ROS2_CMD_SET_PROBE_DUTY          0x38U
#define ROS2_FRAME_PROBE_STATUS          0x39U
#define ROS2_CMD_TIME_SYNC_REQUEST        0x3AU
#define ROS2_FRAME_TIME_SYNC_REPLY        0x3BU
#define ROS2_FRAME_ACK                   0x7FU
#define ROS2_FRAME_MAX_LEN               64U
#define ROS2_STATUS_FRAME_LEN            30U
#define ROS2_FOUR_WHEEL_STATUS_FRAME_LEN 46U
#define ROS2_MOTOR_UV_DIAG_FRAME_LEN     32U
#define ROS2_MOTOR_PARAMETERS_FRAME_LEN  32U
#define ROS2_MOTOR_REGISTER_FRAME_LEN    20U
#define ROS2_MOTOR_TEMPERATURE_FRAME_LEN 20U
#define ROS2_PROBE_STATUS_FRAME_LEN      12U
#define ROS2_TIME_SYNC_REPLY_FRAME_LEN    24U
#define ROS2_TX_QUEUE_DEPTH               16U
#define ROS2_STATUS_PERIOD_MS            50U
#define ROS2_MOTOR_UV_DIAG_PERIOD_MS     500U
#define ROS2_MOTOR_PARAMETERS_PERIOD_MS  50U
#define ROS2_MOTOR_FEEDBACK_FRESH_MS     200U
#define ROS2_MOTOR_REGISTER_PERIOD_MS    20U
#define ROS2_MOTOR_REGISTER_TIMEOUT_MS   60U
#define ROS2_MOTOR_REGISTER_CYCLE_GAP_MS 1000U

#define ROS2_FLAG_ENABLE                 0x01U
#define ROS2_FLAG_STOP                   0x02U

typedef Ros2ProtocolFrame Ros2PendingFrame;

static Ros2ProtocolDecoder ros2_decoder;
static Ros2ProtocolQueue ros2_rx_queue;
/* UART1中断专用暂存区，避免将16帧数据压入仅预留1KiB的MCU栈。 */
static Ros2PendingFrame ros2_rx_discarded[ROS2_PROTOCOL_RX_DEPTH];
static uint32_t ros2_request_id;
static uint8_t ros2_extensions_negotiated;
static uint32_t ros2_extensions_tick;
static Ros2ControlDiagnostics ros2_diagnostics;
static uint32_t ros2_last_accessory_tick;
static uint8_t ros2_scan_sequence;
static uint8_t ros2_aux_sequence;
static uint32_t imu_last_status_tick;
#ifdef CAN3_RAW_DIAG
static uint32_t imu_last_data_tick, imu_last_generation;
static uint32_t imu_sent_count[IMU_CAN_DATA_COUNT];
static bool imu_sent[IMU_CAN_DATA_COUNT];
#else
/* 一帧 FDILink 产生两条遥测。独立缓存防止突发输入占满 ACK 共用队列。 */
#define IMU_PENDING_CAPACITY 64U
static uint8_t imu_pending[IMU_PENDING_CAPACITY][ROS2_IMU_DATA_LENGTH];
static unsigned imu_pending_head, imu_pending_count;
#endif
static uint8_t imu_data_sequence, imu_status_sequence;


static uint32_t ros2_last_status_tick;
static uint32_t ros2_last_motor_uv_diag_tick;
static uint32_t ros2_last_motor_parameters_tick;
static uint8_t ros2_status_sequence;
static uint8_t ros2_four_wheel_sequence;
static uint8_t ros2_motor_uv_diag_sequence;
static uint8_t ros2_motor_parameters_sequence;
static uint8_t ros2_motor_register_sequence;
static uint8_t ros2_motor_temperature_sequence;
static uint8_t ros2_probe_status_sequence;
static uint8_t ros2_authority_sequence;
static uint8_t ros2_motor_register_slot;
static uint8_t ros2_motor_register_index;
static uint8_t ros2_motor_register_waiting;
static uint8_t ros2_motor_register_retry;
static uint32_t ros2_motor_register_request_tick;
static uint32_t ros2_motor_register_next_request_tick;

/*
 * USART1 发送队列。业务函数只复制帧并立即返回，真正发送由 UART 中断推进，
 * 避免 0x31~0x39 周期反馈阻塞底盘控制主循环。
 */
typedef struct {
    uint8_t data[ROS2_FRAME_MAX_LEN];
    uint8_t length;
    uint8_t prepare_time_sync;
} Ros2TxQueueEntry;

static Ros2TxQueueEntry ros2_tx_queue[ROS2_TX_QUEUE_DEPTH];
static uint8_t ros2_tx_active[ROS2_FRAME_MAX_LEN];
static volatile uint8_t ros2_tx_head;
static volatile uint8_t ros2_tx_tail;
static volatile uint8_t ros2_tx_count;
static volatile uint8_t ros2_tx_busy;
static uint32_t ros2_time_last_cycle;
static uint64_t ros2_time_accumulated_cycles;
static uint64_t ros2_time_base_us;
static uint32_t ros2_time_cycles_per_us;

/**
 * @brief Ros2Control_Crc16：ROS2 底盘命令与电机反馈桥接层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static uint16_t Ros2Control_Crc16(const uint8_t *data, uint16_t length)
{
    return Ros2Protocol_Crc16(data, length);
}

/**
 * @brief Ros2Control_ReadF32：ROS2 底盘命令与电机反馈桥接层中的专用函数。
 * @details 本函数只在当前源文件内部使用；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
static float Ros2Control_ReadF32(const uint8_t *data)
{
    uint32_t raw = (uint32_t)data[0] | ((uint32_t)data[1] << 8U) |
                   ((uint32_t)data[2] << 16U) | ((uint32_t)data[3] << 24U);
    float value;
    memcpy(&value, &raw, sizeof(value));
    return value;
}

/**
 * @brief Ros2Control_WriteU16：ROS2 底盘命令与电机反馈桥接层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static void Ros2Control_WriteU16(uint8_t *data, uint16_t value)
{
    Ros2Protocol_WriteU16(data, value);
}

/**
 * @brief Ros2Control_WriteF32：ROS2 底盘命令与电机反馈桥接层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static void Ros2Control_WriteF32(uint8_t *data, float value)
{
    Ros2Protocol_WriteF32(data, value);
}

/* 初始化 DWT 周期计数器，并以 HAL tick 作为开机时间基准。 */
static void Ros2Control_TimeInit(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    ros2_time_last_cycle = 0U;
    ros2_time_accumulated_cycles = 0U;
    ros2_time_base_us = ((uint64_t)HAL_GetTick()) * 1000ULL;
    ros2_time_cycles_per_us = SystemCoreClock / 1000000U;
    if (ros2_time_cycles_per_us == 0U) {
        ros2_time_cycles_per_us = 1U;
    }
}

/*
 * 返回自 MCU 上电以来的 64 位单调微秒时间。Ros2Control_Task 至少每 50 ms
 * 调用一次，因此能够可靠扩展约 9 秒一次的 32 位 DWT 回绕。
 */
static uint64_t Ros2Control_TimeUs(void)
{
    uint32_t primask = __get_PRIMASK();
    uint32_t now_cycle;
    uint64_t result;

    __disable_irq();
    now_cycle = DWT->CYCCNT;
    ros2_time_accumulated_cycles +=
        (uint32_t)(now_cycle - ros2_time_last_cycle);
    ros2_time_last_cycle = now_cycle;
    result = ros2_time_base_us +
        ros2_time_accumulated_cycles / ros2_time_cycles_per_us;
    if (primask == 0U) {
        __enable_irq();
    }
    return result;
}

static uint8_t Ros2Control_QueueTxInternal(
    const uint8_t *frame, uint8_t length, uint8_t prepare_time_sync)
{
    uint32_t primask;
    uint8_t slot;
    uint8_t priority = Ros2Protocol_IsPriorityTx(frame, length);

    if ((frame == NULL) || (length < 6U) || (length > ROS2_FRAME_MAX_LEN)) {
        return 0U;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    if (!Ros2Protocol_TxCanEnqueue(ros2_tx_count, ROS2_TX_QUEUE_DEPTH, priority)) {
        if (priority) ++ros2_diagnostics.tx_priority_dropped;
        else ++ros2_diagnostics.tx_telemetry_dropped;
        if (primask == 0U) {
            __enable_irq();
        }
        return 0U;
    }
    slot = ros2_tx_head;
    memcpy(ros2_tx_queue[slot].data, frame, length);
    ros2_tx_queue[slot].length = length;
    ros2_tx_queue[slot].prepare_time_sync = prepare_time_sync;
    ros2_tx_head = (uint8_t)((ros2_tx_head + 1U) % ROS2_TX_QUEUE_DEPTH);
    ros2_tx_count++;
    if (primask == 0U) {
        __enable_irq();
    }
    return 1U;
}

uint8_t Ros2Control_QueueTx(const uint8_t *frame, uint8_t length)
{
    return Ros2Control_QueueTxInternal(frame, length, 0U);
}

#ifdef CAN3_RAW_DIAG
/** 经典 CAN 数据帧：长度 28，扩展标志、DLC、取帧 tick、ID、序号、8 字节载荷和 CRC。 */
void Ros2Control_ReportCan3Raw(const ImuCan_Frame *raw, uint32_t tick, uint32_t count)
{
    uint8_t frame[28] = {ROS2_FRAME_HEAD1, ROS2_FRAME_HEAD2, 0x6FU, (uint8_t)count};
    frame[4] = raw->is_extended ? 1U : 0U;
    frame[5] = raw->length;
    Ros2Protocol_WriteU32(frame + 6, tick);
    Ros2Protocol_WriteU32(frame + 10, raw->id);
    Ros2Protocol_WriteU32(frame + 14, count);
    memcpy(frame + 18, raw->data, raw->length);
    Ros2Protocol_WriteU16(frame + 26, Ros2Protocol_Crc16(frame, 26));
    (void)Ros2Control_QueueTx(frame, sizeof(frame));
}
#endif

void Ros2Control_GetDiagnostics(Ros2ControlDiagnostics *diagnostics)
{
    uint32_t primask;
    if (diagnostics == NULL) return;
    primask = __get_PRIMASK();
    __disable_irq();
    *diagnostics = ros2_diagnostics;
    if (primask == 0U) __enable_irq();
}

static void Ros2Control_QueueTimeSyncReply(const Ros2PendingFrame *request)
{
    uint8_t frame[ROS2_TIME_SYNC_REPLY_FRAME_LEN] = {0};

    frame[0] = ROS2_FRAME_HEAD1;
    frame[1] = ROS2_FRAME_HEAD2;
    frame[2] = ROS2_FRAME_TIME_SYNC_REPLY;
    frame[3] = request->sequence;
    Ros2Protocol_WriteU16(&frame[4], Ros2Protocol_ReadU16(&request->payload[0]));
    Ros2Protocol_WriteU64(&frame[6], request->received_time_us);
    /* tx_time_us 和 CRC 在该帧真正启动发送前写入。 */
    (void)Ros2Control_QueueTxInternal(
        frame, ROS2_TIME_SYNC_REPLY_FRAME_LEN, 1U);
}

static void Ros2Control_ServiceTx(void)
{
    Ros2TxQueueEntry entry;
    uint32_t primask;
    uint16_t crc;

    primask = __get_PRIMASK();
    __disable_irq();
    if ((ros2_tx_busy != 0U) || (ros2_tx_count == 0U)) {
        if (primask == 0U) {
            __enable_irq();
        }
        return;
    }
    /* 保持优先应答彼此的FIFO顺序；普通遥测不阻挡ACK/关联帧。 */
    uint8_t offset = 0U;
    for (uint8_t i = 0U; i < ros2_tx_count; ++i) {
        uint8_t slot = (uint8_t)((ros2_tx_tail + i) % ROS2_TX_QUEUE_DEPTH);
        if (Ros2Protocol_IsPriorityTx(ros2_tx_queue[slot].data,
                                     ros2_tx_queue[slot].length)) {
            offset = i;
            break;
        }
    }
    entry = ros2_tx_queue[(ros2_tx_tail + offset) % ROS2_TX_QUEUE_DEPTH];
    for (uint8_t i = offset; i > 0U; --i)
        ros2_tx_queue[(ros2_tx_tail + i) % ROS2_TX_QUEUE_DEPTH] =
            ros2_tx_queue[(ros2_tx_tail + i - 1U) % ROS2_TX_QUEUE_DEPTH];
    ros2_tx_tail = (uint8_t)((ros2_tx_tail + 1U) % ROS2_TX_QUEUE_DEPTH);
    ros2_tx_count--;
    ros2_tx_busy = 1U;
    if (primask == 0U) {
        __enable_irq();
    }

    memcpy(ros2_tx_active, entry.data, entry.length);
    /* 排队时间必须计入样本年龄：只在真正发送前更新快照tick，保留源接收tick。
     * 旧generation帧或诊断不可读时直接丢弃，不能在重启后回放旧姿态。
     * ServiceTx只在主循环调用，不在UART完成中断里访问IMU软件对象。
     */
    if (ros2_tx_active[2] == ROS2_FRAME_IMU_DATA ||
        ros2_tx_active[2] == ROS2_FRAME_IMU_STATUS) {
        ImuService_Diagnostics diagnostics = {0};
        if (!ImuService_GetDiagnostics(&diagnostics) ||
            !ImuTelemetry_PrepareTx(ros2_tx_active, entry.length, HAL_GetTick(), &diagnostics)) {
            ros2_tx_busy = 0U;
            return;
        }
    }
    if (entry.prepare_time_sync != 0U) {
        Ros2Protocol_WriteU64(&ros2_tx_active[14], Ros2Control_TimeUs());
        crc = Ros2Control_Crc16(ros2_tx_active, 22U);
        Ros2Protocol_WriteU16(&ros2_tx_active[22], crc);
    }

    if (HAL_UART_Transmit_IT(&huart1, ros2_tx_active, entry.length) != HAL_OK) {
        ++ros2_diagnostics.tx_start_failed;
        ros2_tx_busy = 0U;
    }
}

void Ros2Control_OnTxComplete(void)
{
    ros2_tx_busy = 0U;
}

/**
 * @brief Ros2Control_MotorDirSign：ROS2 底盘命令与电机反馈桥接层中的专用函数。
 * @details 本函数只在当前源文件内部使用；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
static float Ros2Control_MotorDirSign(uint8_t motor_index)
{
    if (Chassis_Motor_Get_Model() == CHASSIS_MODEL_TRACKED_2WD) {
        if (motor_index == Motor2) return CHASSIS_TRACKED_MOTOR2_DIR_SIGN;
        if (motor_index == Motor4) return CHASSIS_TRACKED_MOTOR4_DIR_SIGN;
        return 1.0f;
    }

    switch (motor_index) {
        case Motor1: return CHASSIS_FOUR_WHEEL_MOTOR1_DIR_SIGN;
        case Motor2: return CHASSIS_FOUR_WHEEL_MOTOR2_DIR_SIGN;
        case Motor3: return CHASSIS_FOUR_WHEEL_MOTOR3_DIR_SIGN;
        case Motor4: return CHASSIS_FOUR_WHEEL_MOTOR4_DIR_SIGN;
        default:     return 1.0f;
    }
}

/* Two-wheel tracked feedback: independent Motor2 and Motor4 measurements. */
static void Ros2Control_SendTwoWheelStatus(void)
{
    uint8_t frame[ROS2_STATUS_FRAME_LEN] = {0};
    float motor2_vel_radps;
    float motor4_vel_radps;
    float motor2_pos_rad;
    float motor4_pos_rad;
    const float kinematic_scale = Chassis_Motor_Get_DriverToWheelKinematicScale();
    uint16_t status = 0U;
    uint16_t safety_flags = RobotSafety_GetStatusFlags();
    uint16_t fault = (uint16_t)(motor[Motor1].para.state & 0x0FU) |
                     (uint16_t)((motor[Motor2].para.state & 0x0FU) << 4U) |
                     (uint16_t)((motor[Motor3].para.state & 0x0FU) << 8U) |
                     (uint16_t)((motor[Motor4].para.state & 0x0FU) << 12U);
    uint16_t crc;

    /*
     * DM-S3519 驱动器仍按约 19.2 的内置减速比上报运动学量，而实际机械比已改为 50。
     * UART 反馈在此统一换算为真实车轮速度/位置，ROS 侧无需再次补偿。
     */
    motor2_vel_radps = motor[Motor2].para.vel * kinematic_scale *
                       Ros2Control_MotorDirSign(Motor2);
    motor4_vel_radps = motor[Motor4].para.vel * kinematic_scale *
                       Ros2Control_MotorDirSign(Motor4);
    motor2_pos_rad = motor[Motor2].para.pos_multi_turn * kinematic_scale *
                     Ros2Control_MotorDirSign(Motor2);
    motor4_pos_rad = motor[Motor4].para.pos_multi_turn * kinematic_scale *
                     Ros2Control_MotorDirSign(Motor4);

    if (Chassis_Motor_Is_Enabled() != 0U) {
        status |= 0x0001U;
    }
    if (Ros2Control_IsActive() != 0U) {
        status |= 0x0002U;
    }
    status |= 0x0004U;
    status |= (uint16_t)((safety_flags & 0x001FU) << 3U);
    status |= (uint16_t)((uint16_t)RobotSafety_GetFaultCode() << 8U);

    frame[0] = ROS2_FRAME_HEAD1;
    frame[1] = ROS2_FRAME_HEAD2;
    frame[2] = ROS2_FRAME_STATUS;
    frame[3] = ros2_status_sequence++;
    Ros2Control_WriteU16(&frame[4], status);
    Ros2Control_WriteF32(&frame[6], motor2_vel_radps);
    Ros2Control_WriteF32(&frame[10], motor4_vel_radps);
    Ros2Control_WriteF32(&frame[14], motor2_pos_rad);
    Ros2Control_WriteF32(&frame[18], motor4_pos_rad);
    Ros2Control_WriteU16(&frame[22], fault);
    uint32_t tick = (uint32_t)(Ros2Control_TimeUs() / 1000ULL);
    frame[24] = (uint8_t)(tick & 0xFFU);
    frame[25] = (uint8_t)((tick >> 8U) & 0xFFU);
    frame[26] = (uint8_t)((tick >> 16U) & 0xFFU);
    frame[27] = (uint8_t)((tick >> 24U) & 0xFFU);
    crc = Ros2Control_Crc16(frame, 28U);
    frame[28] = (uint8_t)(crc & 0xFFU);
    frame[29] = (uint8_t)(crc >> 8U);
    (void)Ros2Control_QueueTx(frame, ROS2_STATUS_FRAME_LEN);
}

/**
 * @brief 0x3C 底盘控制权反馈，每50ms发送；保持原0x31/0x32布局兼容。
 * @details [4..7]源tick，[8..11]CH11安全检查通过的交还累计次数，[12]底盘owner，
 * [13]高4位协议版本1、低位bit0遥控在线/bit1 CH11高/bit2重接管锁；[14..15]CRC。
 * 累计次数防止一次交还事件因单帧丢失而漏报；关闭遥控器不会递增次数。
 */
static void Ros2Control_SendAuthorityStatus(void)
{
    uint8_t frame[16] = {ROS2_FRAME_HEAD1, ROS2_FRAME_HEAD2, ROS2_FRAME_CONTROL_AUTHORITY, 0};
    frame[3] = ros2_authority_sequence++;
    Ros2Protocol_WriteU32(&frame[4], (uint32_t)(Ros2Control_TimeUs() / 1000ULL));
    Ros2Protocol_WriteU32(&frame[8], Remote_GetChassisReturnCount());
    frame[12] = (uint8_t)ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS);
    frame[13] = (uint8_t)(0x10U | Remote_GetAuthorityFlags());
    Ros2Protocol_WriteU16(&frame[14], Ros2Control_Crc16(frame, 14U));
    (void)Ros2Control_QueueTx(frame, sizeof(frame));
}

/* 四轮独立反馈：速度 rad/s，位置 rad，Motor1~Motor4 各自占用独立字段。 */
static void Ros2Control_SendFourWheelStatus(void)
{
    uint8_t frame[ROS2_FOUR_WHEEL_STATUS_FRAME_LEN] = {0};
    uint16_t fault = (uint16_t)(motor[Motor1].para.state & 0x0FU) |
                     (uint16_t)((motor[Motor2].para.state & 0x0FU) << 4U) |
                     (uint16_t)((motor[Motor3].para.state & 0x0FU) << 8U) |
                     (uint16_t)((motor[Motor4].para.state & 0x0FU) << 12U);
    uint16_t status = 0U;
    uint16_t crc;
    uint32_t tick = (uint32_t)(Ros2Control_TimeUs() / 1000ULL);
    const uint8_t motors[4] = {Motor1, Motor2, Motor3, Motor4};

    if (Chassis_Motor_Is_Enabled() != 0U) status |= 0x0001U;
    if (Ros2Control_IsActive() != 0U) status |= 0x0002U;
    status |= (uint16_t)((RobotSafety_GetStatusFlags() & 0x001FU) << 3U);
    status |= (uint16_t)((uint16_t)RobotSafety_GetFaultCode() << 8U);

    frame[0] = ROS2_FRAME_HEAD1;
    frame[1] = ROS2_FRAME_HEAD2;
    frame[2] = ROS2_FRAME_FOUR_WHEEL_STATUS;
    frame[3] = ros2_four_wheel_sequence++;
    for (uint8_t i = 0U; i < 4U; i++) {
        const float sign = Ros2Control_MotorDirSign(motors[i]);
        Ros2Control_WriteF32(&frame[4U + (uint8_t)(i * 4U)],
                             motor[motors[i]].para.vel * sign);
        Ros2Control_WriteF32(&frame[20U + (uint8_t)(i * 4U)],
                             motor[motors[i]].para.pos_multi_turn * sign);
    }
    Ros2Control_WriteU16(&frame[36], fault);
    Ros2Control_WriteU16(&frame[38], status);
    frame[40] = (uint8_t)(tick & 0xFFU);
    frame[41] = (uint8_t)((tick >> 8U) & 0xFFU);
    frame[42] = (uint8_t)((tick >> 16U) & 0xFFU);
    frame[43] = (uint8_t)((tick >> 24U) & 0xFFU);
    crc = Ros2Control_Crc16(frame, 44U);
    frame[44] = (uint8_t)(crc & 0xFFU);
    frame[45] = (uint8_t)(crc >> 8U);
    (void)Ros2Control_QueueTx(frame, ROS2_FOUR_WHEEL_STATUS_FRAME_LEN);
}

/**
 * @brief 上报两路探头电机当前执行的有符号 PWM 千分比和控制权来源。
 * @details 0x39 固定 12 字节：duty1(i16)、duty2(i16)、owner(u8)、flags(u8)。
 *          flags bit0 表示探头域由 ROS2 控制，bit1 表示由遥控器控制。
 */
static void Ros2Control_SendProbeStatus(void)
{
    uint8_t frame[ROS2_PROBE_STATUS_FRAME_LEN] = {0};
    uint16_t crc;
    ControlAuthoritySource owner =
        ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_PROBE);

    frame[0] = ROS2_FRAME_HEAD1;
    frame[1] = ROS2_FRAME_HEAD2;
    frame[2] = ROS2_FRAME_PROBE_STATUS;
    frame[3] = ros2_probe_status_sequence++;
    Ros2Protocol_WriteI16(&frame[4], ProbeLiftMotor_GetSignedDuty(probe_motor_1));
    Ros2Protocol_WriteI16(&frame[6], ProbeLiftMotor_GetSignedDuty(probe_motor_2));
    frame[8] = (uint8_t)owner;
    if (owner == CONTROL_AUTH_ROS2_PROBE) {
        frame[9] |= 0x01U;
    } else if (owner == CONTROL_AUTH_REMOTE) {
        frame[9] |= 0x02U;
    }
    crc = Ros2Control_Crc16(frame, 10U);
    frame[10] = (uint8_t)(crc & 0xFFU);
    frame[11] = (uint8_t)(crc >> 8U);
    (void)Ros2Control_QueueTx(frame, (uint8_t)sizeof(frame));
}

/*
 * DM3520 欠压诊断帧只报告保护阈值和故障状态，不代表实时母线电压。
 * 普通反馈没有电压字段，因此 state=9 采用锁存位，避免瞬时欠压被漏掉。
 *
 * 0x34 完整帧偏移（0起算），多字节字段小端：
 *  [0..3] B5 5B 34 sequence；[4] UV读回有效位；[5] 欠压锁存位；
 *  [6..21] M1..M4的UV_Value，各float32 V；[22..25] 四个原始state低4位；
 *  [26..29] 组包快照tick_ms；[30..31] CRC16（覆盖[0..29]）。
 * 掩码bit0..3对应M1..M4，履带活动位0x0A、四轮0x0F。
 * state=9锁存至STM32重启，valid表示阈值读回校验，不能代替普通反馈的新鲜度。
 *
 * 诊断解释：活动电机当前欠压或锁存置位应报故障；阈值未校验或反馈过期应报未知/警告。
 * 锁存为0只表示“尚未观察到欠压反馈”，不能证明没发生供电下降、丢包或短暂欠压。
 * 当前实际配置阈值来自dm_motor_ctrl.h，禁止把旧文档的22V硬编码到ROS端。
 * 监控应复用唯一的上位机串口驱动进程，不再单独开串口与控制节点竞争。
 */
static void Ros2Control_SendMotorUvDiagnostic(void)
{
    uint8_t frame[ROS2_MOTOR_UV_DIAG_FRAME_LEN] = {0};
    uint16_t crc;
    uint32_t tick = (uint32_t)(Ros2Control_TimeUs() / 1000ULL);

    frame[0] = ROS2_FRAME_HEAD1;
    frame[1] = ROS2_FRAME_HEAD2;
    frame[2] = ROS2_FRAME_MOTOR_UV_DIAGNOSTIC;
    frame[3] = ros2_motor_uv_diag_sequence++;
    frame[4] = dm_motor_get_uv_valid_mask();
    frame[5] = dm_motor_get_undervoltage_latched_mask();
    Ros2Control_WriteF32(&frame[6], motor[Motor1].tmp.UV_Value);
    Ros2Control_WriteF32(&frame[10], motor[Motor2].tmp.UV_Value);
    Ros2Control_WriteF32(&frame[14], motor[Motor3].tmp.UV_Value);
    Ros2Control_WriteF32(&frame[18], motor[Motor4].tmp.UV_Value);
    frame[22] = (uint8_t)(motor[Motor1].para.state & 0x0FU);
    frame[23] = (uint8_t)(motor[Motor2].para.state & 0x0FU);
    frame[24] = (uint8_t)(motor[Motor3].para.state & 0x0FU);
    frame[25] = (uint8_t)(motor[Motor4].para.state & 0x0FU);
    frame[26] = (uint8_t)(tick & 0xFFU);
    frame[27] = (uint8_t)((tick >> 8U) & 0xFFU);
    frame[28] = (uint8_t)((tick >> 16U) & 0xFFU);
    frame[29] = (uint8_t)((tick >> 24U) & 0xFFU);
    crc = Ros2Control_Crc16(frame, 30U);
    frame[30] = (uint8_t)(crc & 0xFFU);
    frame[31] = (uint8_t)(crc >> 8U);
    (void)Ros2Control_QueueTx(frame, ROS2_MOTOR_UV_DIAG_FRAME_LEN);
}

/*
 * DM-S2325/DM-S3519 实时参数帧。tor 来自普通 CAN 反馈，不是控制给定值；符号与
 * ROS 轮速/位置方向保持一致。feedback_valid_mask 用来排除断线后的旧数据。
 */
static void Ros2Control_SendMotorParameters(void)
{
    uint8_t frame[ROS2_MOTOR_PARAMETERS_FRAME_LEN] = {0};
    uint16_t crc;
    uint32_t tick = (uint32_t)(Ros2Control_TimeUs() / 1000ULL);
    uint8_t active_motor_mask =
        (Chassis_Motor_Get_Model() == CHASSIS_MODEL_TRACKED_2WD) ? 0x0AU : 0x0FU;

    frame[0] = ROS2_FRAME_HEAD1;
    frame[1] = ROS2_FRAME_HEAD2;
    frame[2] = ROS2_FRAME_MOTOR_PARAMETERS;
    frame[3] = ros2_motor_parameters_sequence++;
    frame[4] = active_motor_mask;
    frame[5] = dm_motor_get_feedback_fresh_mask(
        tick, ROS2_MOTOR_FEEDBACK_FRESH_MS) & active_motor_mask;
    Ros2Control_WriteF32(
        &frame[6], motor[Motor1].para.tor * Ros2Control_MotorDirSign(Motor1));
    Ros2Control_WriteF32(
        &frame[10], motor[Motor2].para.tor * Ros2Control_MotorDirSign(Motor2));
    Ros2Control_WriteF32(
        &frame[14], motor[Motor3].para.tor * Ros2Control_MotorDirSign(Motor3));
    Ros2Control_WriteF32(
        &frame[18], motor[Motor4].para.tor * Ros2Control_MotorDirSign(Motor4));
    frame[22] = (uint8_t)(motor[Motor1].para.state & 0x0FU);
    frame[23] = (uint8_t)(motor[Motor2].para.state & 0x0FU);
    frame[24] = (uint8_t)(motor[Motor3].para.state & 0x0FU);
    frame[25] = (uint8_t)(motor[Motor4].para.state & 0x0FU);
    frame[26] = (uint8_t)(tick & 0xFFU);
    frame[27] = (uint8_t)((tick >> 8U) & 0xFFU);
    frame[28] = (uint8_t)((tick >> 16U) & 0xFFU);
    frame[29] = (uint8_t)((tick >> 24U) & 0xFFU);
    crc = Ros2Control_Crc16(frame, 30U);
    frame[30] = (uint8_t)(crc & 0xFFU);
    frame[31] = (uint8_t)(crc >> 8U);
    (void)Ros2Control_QueueTx(frame, ROS2_MOTOR_PARAMETERS_FRAME_LEN);
}

/* DM3520 普通反馈中的 MOS/线圈温度；S2325 与 S3519 帧格式一致。 */
static const uint8_t ros2_motor_register_ids[] = {
    RID_UV_VALUE, RID_KT_VALUE, RID_OT_VALUE, RID_OC_VALUE,
    RID_ACC, RID_DEC, RID_MAX_SPD, RID_MST_ID, RID_ESC_ID, RID_TIMEOUT,
    RID_CMODE, RID_DAMP, RID_INERTIA, RID_HW_VER, RID_SW_VER, RID_SN,
    RID_NPP, RID_RS, RID_LS, RID_FLUX, RID_GR, RID_PMAX, RID_VMAX,
    RID_TMAX, RID_I_BW, RID_KP_ASR, RID_KI_ASR, RID_KP_APR, RID_KI_APR,
    RID_OV_VALUE, RID_GREF, RID_DETA, RID_V_BW, RID_IQ_CL, RID_VL_CL,
    RID_CAN_BR, RID_SUB_VER, RID_U_OFF, RID_V_OFF, RID_K1, RID_K2,
    RID_M_OFF, RID_DIR, RID_P_M, RID_X_OUT
};

/**
 * @brief Ros2Control_RegisterMotorCount：ROS2 底盘命令与电机反馈桥接层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static uint8_t Ros2Control_RegisterMotorCount(void)
{
    return (Chassis_Motor_Get_Model() == CHASSIS_MODEL_TRACKED_2WD) ? 2U : 4U;
}

/**
 * @brief Ros2Control_RegisterMotorIndex：ROS2 底盘命令与电机反馈桥接层中的专用函数。
 * @details 本函数只在当前源文件内部使用；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
static uint8_t Ros2Control_RegisterMotorIndex(uint8_t slot)
{
    if (Chassis_Motor_Get_Model() == CHASSIS_MODEL_TRACKED_2WD) {
        return (slot == 0U) ? Motor2 : Motor4;
    }
    return slot;
}

/**
 * @brief Ros2Control_SendMotorTemperature：ROS2 底盘命令与电机反馈桥接层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static void Ros2Control_SendMotorTemperature(void)
{
    uint8_t frame[ROS2_MOTOR_TEMPERATURE_FRAME_LEN] = {0};
    uint16_t crc;
    uint32_t tick = (uint32_t)(Ros2Control_TimeUs() / 1000ULL);
    uint8_t active_motor_mask =
        (Chassis_Motor_Get_Model() == CHASSIS_MODEL_TRACKED_2WD) ? 0x0AU : 0x0FU;

    frame[0] = ROS2_FRAME_HEAD1;
    frame[1] = ROS2_FRAME_HEAD2;
    frame[2] = ROS2_FRAME_MOTOR_TEMPERATURE;
    frame[3] = ros2_motor_temperature_sequence++;
    frame[4] = active_motor_mask;
    frame[5] = dm_motor_get_feedback_fresh_mask(
        tick, ROS2_MOTOR_FEEDBACK_FRESH_MS) & active_motor_mask;
    for (uint8_t i = Motor1; i <= Motor4; i++) {
        frame[6U + i] = (uint8_t)motor[i].para.Tmos;
        frame[10U + i] = (uint8_t)motor[i].para.Tcoil;
    }
    frame[14] = (uint8_t)(tick & 0xFFU);
    frame[15] = (uint8_t)((tick >> 8U) & 0xFFU);
    frame[16] = (uint8_t)((tick >> 16U) & 0xFFU);
    frame[17] = (uint8_t)((tick >> 24U) & 0xFFU);
    crc = Ros2Control_Crc16(frame, 18U);
    frame[18] = (uint8_t)(crc & 0xFFU);
    frame[19] = (uint8_t)(crc >> 8U);
    (void)Ros2Control_QueueTx(frame, ROS2_MOTOR_TEMPERATURE_FRAME_LEN);
}

static void Ros2Control_SendMotorRegister(
    const dm_motor_register_feedback_t *feedback, uint8_t valid)
{
    uint8_t frame[ROS2_MOTOR_REGISTER_FRAME_LEN] = {0};
    uint16_t crc;
    uint32_t value = feedback->value_raw;
    uint32_t tick = feedback->tick_ms;

    frame[0] = ROS2_FRAME_HEAD1;
    frame[1] = ROS2_FRAME_HEAD2;
    frame[2] = ROS2_FRAME_MOTOR_REGISTER;
    frame[3] = ros2_motor_register_sequence++;
    frame[4] = feedback->motor_index;
    frame[5] = (uint8_t)(feedback->motor_id & 0xFFU);
    frame[6] = (uint8_t)((feedback->motor_id >> 8U) & 0xFFU);
    frame[7] = feedback->rid;
    frame[8] = feedback->value_type;
    frame[9] = (valid != 0U) ? 0x01U : 0x00U;
    frame[10] = (uint8_t)(value & 0xFFU);
    frame[11] = (uint8_t)((value >> 8U) & 0xFFU);
    frame[12] = (uint8_t)((value >> 16U) & 0xFFU);
    frame[13] = (uint8_t)((value >> 24U) & 0xFFU);
    frame[14] = (uint8_t)(tick & 0xFFU);
    frame[15] = (uint8_t)((tick >> 8U) & 0xFFU);
    frame[16] = (uint8_t)((tick >> 16U) & 0xFFU);
    frame[17] = (uint8_t)((tick >> 24U) & 0xFFU);
    crc = Ros2Control_Crc16(frame, 18U);
    frame[18] = (uint8_t)(crc & 0xFFU);
    frame[19] = (uint8_t)(crc >> 8U);
    (void)Ros2Control_QueueTx(frame, ROS2_MOTOR_REGISTER_FRAME_LEN);
}

/**
 * @brief Ros2Control_AdvanceMotorRegister：ROS2 底盘命令与电机反馈桥接层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static void Ros2Control_AdvanceMotorRegister(uint32_t now)
{
    ros2_motor_register_index++;
    if (ros2_motor_register_index >=
        (uint8_t)(sizeof(ros2_motor_register_ids) /
                  sizeof(ros2_motor_register_ids[0]))) {
        ros2_motor_register_index = 0U;
        ros2_motor_register_slot++;
        if (ros2_motor_register_slot >= Ros2Control_RegisterMotorCount()) {
            ros2_motor_register_slot = 0U;
            ros2_motor_register_next_request_tick =
                now + ROS2_MOTOR_REGISTER_CYCLE_GAP_MS;
            return;
        }
    }
    ros2_motor_register_next_request_tick =
        now + ROS2_MOTOR_REGISTER_PERIOD_MS;
}

/**
 * @brief Ros2Control_RunMotorRegisterFeedback：ROS2 底盘命令与电机反馈桥接层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static void Ros2Control_RunMotorRegisterFeedback(uint32_t now)
{
    dm_motor_register_feedback_t feedback;
    uint8_t motor_index =
        Ros2Control_RegisterMotorIndex(ros2_motor_register_slot);
    uint8_t rid = ros2_motor_register_ids[ros2_motor_register_index];

    if (dm_motor_take_register_feedback(&feedback)) {
        Ros2Control_SendMotorRegister(&feedback, 1U);
        if ((ros2_motor_register_waiting != 0U) &&
            (feedback.motor_index == motor_index) &&
            (feedback.rid == rid)) {
            ros2_motor_register_waiting = 0U;
            Ros2Control_AdvanceMotorRegister(now);
        }
    }

    if (ros2_motor_register_waiting != 0U) {
        if ((now - ros2_motor_register_request_tick) <
            ROS2_MOTOR_REGISTER_TIMEOUT_MS) {
            return;
        }

        if (ros2_motor_register_retry == 0U) {
            read_motor_data(motor[motor_index].id, rid);
            ros2_motor_register_retry = 1U;
            ros2_motor_register_request_tick = now;
            return;
        }

        memset(&feedback, 0, sizeof(feedback));
        feedback.motor_index = motor_index;
        feedback.motor_id = motor[motor_index].id;
        feedback.rid = rid;
        feedback.value_type = dm_motor_register_value_type(rid);
        feedback.tick_ms = now;
        Ros2Control_SendMotorRegister(&feedback, 0U);
        ros2_motor_register_waiting = 0U;
        Ros2Control_AdvanceMotorRegister(now);
        return;
    }

    if ((int32_t)(now - ros2_motor_register_next_request_tick) < 0) {
        return;
    }

    dm_motor_clear_register_feedback();
    read_motor_data(motor[motor_index].id, rid);
    ros2_motor_register_waiting = 1U;
    ros2_motor_register_retry = 0U;
    ros2_motor_register_request_tick = now;
}

/* 普通控制命令 ACK：仅表示 STM32 已接收并进入处理路径。 */
static void Ros2Control_SendAck(uint8_t sequence, uint8_t original_command,
                               uint8_t result, uint16_t detail)
{
    uint8_t frame[10] = {0};
    uint16_t crc;
    frame[0] = ROS2_FRAME_HEAD1;
    frame[1] = ROS2_FRAME_HEAD2;
    frame[2] = ROS2_FRAME_ACK;
    frame[3] = sequence;
    frame[4] = original_command;
    frame[5] = result;
    Ros2Control_WriteU16(&frame[6], detail);
    crc = Ros2Control_Crc16(frame, 8U);
    frame[8] = (uint8_t)(crc & 0xFFU);
    frame[9] = (uint8_t)(crc >> 8U);
    (void)Ros2Control_QueueTx(frame, (uint8_t)sizeof(frame));
}

/* RobotResult是内部枚举，必须逐项映射到固定的线上ACK码。 */
static uint8_t Ros2Control_MapResult(RobotResult result, uint16_t *detail)
{
    *detail = 0U;
    switch (result) {
        case ROBOT_OK:
        case ROBOT_ACCEPTED: return ROS2_ACK_ACCEPTED;
        case ROBOT_INVALID_ARGUMENT: return ROS2_ACK_INVALID_ARGUMENT;
        case ROBOT_UNSUPPORTED: return ROS2_ACK_UNSUPPORTED;
        case ROBOT_NOT_READY: *detail = 1U; return ROS2_ACK_REJECTED;
        case ROBOT_STALE_FEEDBACK: *detail = 2U; return ROS2_ACK_REJECTED;
        case ROBOT_CONFIG_ERROR: *detail = 3U; return ROS2_ACK_FAILED;
        case ROBOT_NO_AUTHORITY: *detail = 4U; return ROS2_ACK_BUSY;
        case ROBOT_BUSY: return ROS2_ACK_BUSY;
        case ROBOT_SAFETY_LOCKED: return ROS2_ACK_SAFETY_LOCKED;
        case ROBOT_IO_ERROR:
        default: return ROS2_ACK_FAILED;
    }
}

static uint8_t Ros2Control_OperationState(RobotOperationState state)
{
    switch (state) {
        case ROBOT_OP_PENDING: return 1U;
        case ROBOT_OP_RUNNING: return 2U;
        case ROBOT_OP_SUCCEEDED: return 3U;
        case ROBOT_OP_FAILED: return 4U;
        case ROBOT_OP_CANCELLED: return 5U;
        default: return 0U;
    }
}

static void Ros2Control_SendPayload(uint8_t command, uint8_t sequence,
                                   uint8_t *frame, uint8_t length)
{
    frame[0] = ROS2_FRAME_HEAD1;
    frame[1] = ROS2_FRAME_HEAD2;
    frame[2] = command;
    frame[3] = sequence;
    Ros2Protocol_WriteU16(&frame[length - 2U], Ros2Protocol_Crc16(frame, length - 2U));
    (void)Ros2Control_QueueTx(frame, length);
}

static void Ros2Control_CommandResult(const Ros2PendingFrame *request,
                                      uint32_t request_id, RobotResult result)
{
    uint16_t detail;
    uint8_t ack = Ros2Control_MapResult(result, &detail);
    uint8_t frame[12] = {0};
    Ros2Control_SendAck(request->sequence, request->command, ack, detail);
    if (!Ros2Protocol_ShouldTagRequest(request->command, ack,
        ros2_extensions_negotiated, ros2_extensions_tick, HAL_GetTick())) return;
    /* ACK仅代表接收结果；5F额外保证此ID确实已有可查询的Robot操作记录。 */
    RobotOperation operation = {0};
    if (Robot_GetOperation(ROBOT_SOURCE_ROS2, request_id, &operation) != ROBOT_OK) return;
    frame[4] = request->command;
    frame[5] = ack;
    Ros2Protocol_WriteU32(&frame[6], request_id);
    Ros2Control_SendPayload(ROS2_FRAME_REQUEST, request->sequence, frame, sizeof(frame));
}

/* 仅读取Robot缓存；缺失字段保持无效，不由目标值推导反馈。
 * 扫描状态位保持Humble旧协议的定义。 */
static RobotResult Ros2Control_SendScanStatus(void)
{
    RobotScanTelemetry feedback = {0};
    RobotResult result = Robot_GetScanTelemetry(&feedback);
    uint8_t frame[19] = {0};
    uint8_t fresh = (result == ROBOT_OK) &&
        ((HAL_GetTick() - feedback.sample_tick_ms) <= 500U);
    Ros2Protocol_WriteI32(&frame[4], feedback.position_pulse);
    Ros2Protocol_WriteI16(&frame[8], feedback.speed_rpm);
    Ros2Protocol_WriteU16(&frame[10], feedback.raw_status);
    if (fresh) {
        if (feedback.position_valid) frame[12] |= 0x01U;
        if (feedback.speed_valid) frame[12] |= 0x02U;
        if (feedback.status_valid) frame[12] |= 0x04U;
        if (feedback.motion_valid && feedback.moving) frame[12] |= 0x08U;
        if (feedback.in_position_valid && feedback.in_position) frame[12] |= 0x10U;
    }
    /* 本阶段虚拟轴不实现，bit5/6保持0。 */
    Ros2Protocol_WriteU32(&frame[13], feedback.sample_tick_ms);
    Ros2Control_SendPayload(ROS2_FRAME_SCAN_STATUS, ros2_scan_sequence++, frame, sizeof(frame));
    return result;
}

static RobotResult Ros2Control_SendAuxStatus(uint8_t axis)
{
    RobotAxisFeedback feedback = {0};
    RobotResult result;
    uint8_t frame[17] = {0};
    if (axis != 1U && axis != 2U) return ROBOT_INVALID_ARGUMENT;
    result = Robot_GetAuxFeedback(axis, &feedback);
    frame[4] = axis;
    Ros2Protocol_WriteI32(&frame[5], feedback.position_pulse);
    frame[9] = result == ROBOT_OK && feedback.valid &&
        ((HAL_GetTick() - feedback.sample_tick_ms) <= 500U);
    /* 旧协议frame[10]为保留字节，保持0，不伪造报警字段。 */
    Ros2Protocol_WriteU32(&frame[11], feedback.sample_tick_ms);
    Ros2Control_SendPayload(ROS2_FRAME_AUX_STATUS, ros2_aux_sequence++, frame, sizeof(frame));
    return result;
}

/* 只读实际轴缓存：位置无效不自动否定其他独立反馈，过期处理由编码器统一执行。 */
static RobotResult Ros2Control_SendAxisDetail(uint8_t sequence, uint8_t id)
{
    RobotAxisFeedback feedback = {0};
    RobotResult result;
    uint8_t frame[22] = {0};
    uint8_t flags = 0U;
    if (id > 2U) return ROBOT_INVALID_ARGUMENT;
    result = id == 0U ? Robot_GetScanFeedback(&feedback) : Robot_GetAuxFeedback(id, &feedback);
    if (feedback.valid) flags |= 0x01U;
    if (feedback.motion_valid) flags |= 0x02U;
    if (feedback.moving) flags |= 0x04U;
    if (feedback.home_valid) flags |= 0x08U;
    if (feedback.homed) flags |= 0x10U;
    if (feedback.limit_valid) flags |= 0x20U;
    if (feedback.limit_active) flags |= 0x40U;
    if (feedback.error_valid) flags |= 0x80U;
    Ros2Protocol_WriteAxisDetailPayload(&frame[4], id, flags, feedback.position_pulse,
        feedback.error_code, feedback.sample_tick_ms, HAL_GetTick());
    Ros2Protocol_WriteU16(&frame[18], Robot_GetAuxConfiguredSpeed(id));
    Ros2Control_SendPayload(ROS2_FRAME_AXIS_DETAIL, sequence, frame, sizeof(frame));
    return result;
}

static RobotResult Ros2Control_SendCapabilities(uint8_t sequence)
{
    RobotStatus status = {0};
    RobotResult result = Robot_GetStatus(&status);
    uint8_t frame[26] = {0};
    frame[4] = 1U;
    frame[5] = status.chassis_model == VEHICLE_CHASSIS_TRACKED_2WD ? 1U : 0U;
    Ros2Protocol_WriteU16(&frame[6],
        (status.active ? 1U : 0U) | (status.emergency_latched ? 2U : 0U));
    Ros2Protocol_WriteU32(&frame[8], status.configured);
    Ros2Protocol_WriteU32(&frame[12], status.compiled);
    Ros2Protocol_WriteU32(&frame[16], status.ready);
    Ros2Protocol_WriteU32(&frame[20], status.faulted);
    Ros2Control_SendPayload(ROS2_FRAME_CAPABILITIES, sequence, frame, sizeof(frame));
    return result;
}

static RobotResult Ros2Control_SendOperation(uint8_t sequence, uint32_t request_id)
{
    RobotOperation operation = {0};
    RobotResult result = Robot_GetOperation(ROBOT_SOURCE_ROS2, request_id, &operation);
    uint8_t frame[20] = {0};
    uint16_t detail;
    Ros2Protocol_WriteU32(&frame[4], request_id);
    frame[8] = Ros2Control_OperationState(operation.state);
    frame[9] = Ros2Control_MapResult(result == ROBOT_OK ? operation.result : result, &detail);
    Ros2Protocol_WriteU16(&frame[10], detail);
    Ros2Protocol_WriteU32(&frame[12], operation.updated_tick_ms);
    /* 字节16..17保留并置0。 */
    Ros2Control_SendPayload(ROS2_FRAME_OPERATION, sequence, frame, sizeof(frame));
    return result;
}

/* 舵机没有编码器：仅报告最后施加的命令及输出状态，不标记实测位置有效。 */
static RobotResult Ros2Control_SendServoStatus(uint8_t sequence, uint8_t servo_id)
{
    RobotServoFeedback feedback = {0};
    RobotResult result = Robot_GetServoFeedback(servo_id, &feedback);
    uint8_t frame[16] = {0};
    frame[4] = servo_id;
    if (result == ROBOT_OK) {
        if (feedback.command_valid) frame[5] |= 0x01U;
    }
    /* 命令过期不等于PWM已关闭；输出位使用Robot实际缓存，不能因STALE而清零。 */
    if (feedback.output_enabled) frame[5] |= 0x02U;
    Ros2Protocol_WriteF32(&frame[6], feedback.applied_angle_deg);
    Ros2Protocol_WriteU32(&frame[10], feedback.applied_tick_ms);
    Ros2Control_SendPayload(ROS2_FRAME_SERVO_STATUS, sequence, frame, sizeof(frame));
    return result;
}

static void Ros2Control_ProcessFrame(void)
{
    Ros2PendingFrame frame;
    RobotResult result = ROBOT_UNSUPPORTED;
    RobotCommandContext context;
    uint32_t primask = __get_PRIMASK();
    uint8_t available;
    __disable_irq();
    available = Ros2Protocol_QueuePop(&ros2_rx_queue, &frame);
    if (primask == 0U) __enable_irq();
    if (!available) return;
    /* 必须在出队后重新取 HAL 毫秒时间：任务入口取时后，UART 中断可能
     * 才收到完整帧。复用旧 now 会使 now < received_tick_ms 并无符号下溢。 */
    uint32_t now = HAL_GetTick();
    if (!Ros2Protocol_CommandFieldsValid(&frame)) {
        Ros2Control_SendAck(frame.sequence, frame.command, ROS2_ACK_INVALID_ARGUMENT, 0U);
        return;
    }

    if (frame.command == ROS2_CMD_TIME_SYNC_REQUEST) {
        Ros2Control_QueueTimeSyncReply(&frame);
        return;
    }
    /* 超时、Robot 门禁及运动租约统一使用收包时的 HAL 毫秒时间。
     * DWT 微秒只服务校时/反馈时间戳，禁止将其换算后与 HAL tick 混减。 */
    context.source = ROBOT_SOURCE_ROS2;
    context.request_id = ++ros2_request_id;
    if (context.request_id == 0U) context.request_id = ++ros2_request_id;
    context.received_tick_ms = frame.received_tick_ms;
    if (Ros2Protocol_CommandExpired(&frame, now)) {
        Ros2Control_SendAck(frame.sequence, frame.command, ROS2_ACK_REJECTED, 7U);
        return;
    }

    switch (frame.command) {
        case ROS2_CMD_SET_TRACK_SPEED:
        case ROS2_CMD_SET_WHEEL_SPEED: {
            bool four = frame.command == ROS2_CMD_SET_WHEEL_SPEED;
            uint8_t flags = frame.payload[four ? 16U : 8U];
            float wheels[4] = {0};
            if (four == (Chassis_Motor_Get_Model() == CHASSIS_MODEL_TRACKED_2WD)) {
                result = ROBOT_UNSUPPORTED;
                break;
            }
            if (flags & ROS2_FLAG_STOP) {
                result = Robot_Stop(&context, VEHICLE_MODULE_BIT(VEHICLE_MODULE_CHASSIS), false);
                break;
            }
            if (four) {
                for (uint8_t i = 0U; i < 4U; ++i)
                    wheels[i] = Ros2Control_ReadF32(&frame.payload[i * 4U]);
            } else {
                wheels[1] = Ros2Control_ReadF32(&frame.payload[0]);
                wheels[3] = Ros2Control_ReadF32(&frame.payload[4]);
            }
            result = Robot_SetWheelSpeedsLegacy(&context, wheels, (flags & ROS2_FLAG_ENABLE) != 0U);
            break;
        }
        case ROS2_CMD_SET_PROBE_DUTY: {
            int16_t duty[2] = {Ros2Protocol_ReadI16(frame.payload),
                              Ros2Protocol_ReadI16(&frame.payload[2])};
            result = (duty[0] == 0 && duty[1] == 0) ?
                Robot_Stop(&context, VEHICLE_MODULE_BIT(VEHICLE_MODULE_PROBE), false) :
                Robot_SetProbeDuty(&context, duty);
            break;
        }
        case ROS2_CMD_SCAN_SET_PROFILE: {
            RobotScanProfile profile;
            profile.start_speed_rpm = Ros2Protocol_ReadU16(frame.payload);
            profile.accel_ms = Ros2Protocol_ReadU16(&frame.payload[2]);
            profile.decel_ms = Ros2Protocol_ReadU16(&frame.payload[4]);
            profile.run_speed_rpm = Ros2Protocol_ReadU16(&frame.payload[6]);
            result = Robot_ScanSetProfile(&context, &profile);
            break;
        }
        case ROS2_CMD_SCAN_MOVE_ABSOLUTE:
            result = Robot_ScanMoveAbsolute(&context, Ros2Protocol_ReadI32(frame.payload)); break;
        case ROS2_CMD_SCAN_STOP:
            result = frame.payload[0] > 1U ? ROBOT_INVALID_ARGUMENT :
                Robot_Stop(&context, VEHICLE_MODULE_BIT(VEHICLE_MODULE_SCAN), frame.payload[0] != 0U);
            break;
        case ROS2_CMD_SCAN_ENABLE:
            result = frame.payload[0] > 1U ? ROBOT_INVALID_ARGUMENT :
                Robot_ScanEnable(&context, frame.payload[0] != 0U); break;
        case ROS2_CMD_SCAN_SET_COUNTER:
            result = Robot_ScanSetCounter(&context, Ros2Protocol_ReadI32(frame.payload)); break;
        case ROS2_CMD_SCAN_QUERY:
            result = Ros2Control_SendScanStatus(); break;
        case ROS2_CMD_SCAN_CLEAR_ALARM:
            result = Robot_ScanClearAlarm(&context); break;
        case ROS2_CMD_PULSE_START:
        case ROS2_CMD_PULSE_ENABLE:
        case ROS2_CMD_PULSE_STOP:
            result = ROBOT_UNSUPPORTED; break;
        case ROS2_CMD_AUX_MOVE_ABSOLUTE:
            result = Robot_AuxMoveAbsolute(&context, frame.payload[0],
                Ros2Protocol_ReadI32(&frame.payload[1]), Ros2Protocol_ReadU32(&frame.payload[5]));
            break;
        case ROS2_CMD_AUX_MOVE_RELATIVE:
            result = Robot_AuxMoveRelative(&context, frame.payload[0],
                Ros2Protocol_ReadI32(&frame.payload[1]), Ros2Protocol_ReadU32(&frame.payload[5]));
            break;
        case ROS2_CMD_AUX_STOP:
            result = frame.payload[1] > 1U ? ROBOT_INVALID_ARGUMENT :
                Robot_AuxStop(&context, frame.payload[0], frame.payload[1] != 0U); break;
        case ROS2_CMD_AUX_ENABLE:
            result = (frame.payload[0] < 1U || frame.payload[0] > 2U || frame.payload[1] > 1U) ?
                ROBOT_INVALID_ARGUMENT : ROBOT_UNSUPPORTED; break;
        case ROS2_CMD_AUX_QUERY:
            result = Ros2Control_SendAuxStatus(frame.payload[0]); break;
        case ROS2_CMD_AUX_VELOCITY: {
            int32_t velocity = Ros2Protocol_ReadI32(&frame.payload[1]);
            result = velocity == 0 ? Robot_AuxStop(&context, frame.payload[0], false) :
                Robot_AuxSetVelocityPulseHz(&context, frame.payload[0], velocity);
            break;
        }
        case ROS2_CMD_SCAN_HOME: result = Robot_ScanHome(&context); break;
        case ROS2_CMD_AUX_SPEED_CONFIG:
            result = Robot_AuxConfigureSpeed(&context, frame.payload[0], Ros2Protocol_ReadU16(&frame.payload[1])); break;
        case ROS2_CMD_AUX_HOME: result = Robot_AuxHome(&context, frame.payload[0]); break;
        case ROS2_CMD_SERVO_ANGLE:
            result = Robot_ServoSetAngle(&context, frame.payload[0],
                                         Ros2Control_ReadF32(&frame.payload[1])); break;
        case ROS2_CMD_CAPABILITIES:
            ros2_extensions_negotiated = 1U;
            ros2_extensions_tick = now;
            result = Ros2Control_SendCapabilities(frame.sequence); break;
        case ROS2_CMD_OPERATION_QUERY:
            result = Ros2Control_SendOperation(frame.sequence, Ros2Protocol_ReadU32(frame.payload)); break;
        case ROS2_CMD_CHASSIS_ROTATE:
            result = Robot_RotateRelativeDeg(&context, Ros2Control_ReadF32(frame.payload),
                Ros2Control_ReadF32(frame.payload+4)); break;
        case ROS2_CMD_CHASSIS_ROTATE_STOP:
            result = Robot_Stop(&context, VEHICLE_MODULE_BIT(VEHICLE_MODULE_CHASSIS), false); break;
        case ROS2_CMD_HEARTBEAT:
            result = Robot_Heartbeat(&context, Ros2Protocol_ReadU32(frame.payload)); break;
        case ROS2_CMD_CLEAR_FAULT:
            result = Robot_ClearFault(&context); break;
        case ROS2_CMD_RESET_EMERGENCY:
            result = Robot_ResetEmergency(&context); break;
        case ROS2_CMD_SERVO_STOP:
            result = Robot_ServoStop(&context, frame.payload[0]); break;
        case ROS2_CMD_SERVO_QUERY:
            result = Ros2Control_SendServoStatus(frame.sequence, frame.payload[0]); break;
        case ROS2_CMD_AXIS_DETAIL_QUERY:
            result = Ros2Control_SendAxisDetail(frame.sequence, frame.payload[0]); break;
        default: break;
    }
    Ros2Control_CommandResult(&frame, context.request_id, result);
}

/**
 * @brief Ros2Control_Init：ROS2 底盘命令与电机反馈桥接层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
#ifndef CAN3_RAW_DIAG
bool Ros2Control_BufferImuSample(ImuCan_DataItem first, ImuCan_DataItem second,
    const ImuCan_Feedback *feedback, const ImuService_Diagnostics *diagnostics)
{
    if (imu_pending_count > IMU_PENDING_CAPACITY - 2U) return false;
    unsigned slot = (imu_pending_head + imu_pending_count) % IMU_PENDING_CAPACITY;
    unsigned next = (slot + 1U) % IMU_PENDING_CAPACITY;
    uint32_t now = HAL_GetTick();
    if (!ImuTelemetry_Data(imu_pending[slot], imu_data_sequence, first, now, feedback, diagnostics) ||
        !ImuTelemetry_Data(imu_pending[next], (uint8_t)(imu_data_sequence + 1U), second, now, feedback, diagnostics))
        return false;
    imu_data_sequence += 2U;
    imu_pending_count += 2U;
    return true;
}

/** 保留公共发送队列的大部分空间给其他模块。队列紧张时下一轮重试原样本。 */
static void drain_imu_samples(void)
{
    while (imu_pending_count && ros2_tx_count < ROS2_TX_QUEUE_DEPTH / 4U) {
        if (!Ros2Control_QueueTx(imu_pending[imu_pending_head], ROS2_IMU_DATA_LENGTH)) break;
        imu_pending_head = (imu_pending_head + 1U) % IMU_PENDING_CAPACITY;
        --imu_pending_count;
    }
}
#endif

/** IMU低优先级遥测：沿用队列预留ACK容量，不阻塞，不发送任何运动/查询命令。 */
static void Ros2Control_SendImu(uint32_t now)
{
    const bool status_due = (uint32_t)(now - imu_last_status_tick) >= 100U;
#ifdef CAN3_RAW_DIAG
    const bool data_due = (uint32_t)(now - imu_last_data_tick) >= 20U;
    if (!data_due && !status_due) {
        return;
    }
#else
    drain_imu_samples();
    if (!status_due) return;
#endif
    ImuCan_Feedback feedback = {0};
    ImuService_Diagnostics diagnostics = {0};
    if (!ImuService_GetFeedback(&feedback) || !ImuService_GetDiagnostics(&diagnostics)) {
        return;
    }
    /* 读取缓存后再取同源tick，不能把刚入队的新样本误判为“未来”。 */
    now = HAL_GetTick();
#ifdef CAN3_RAW_DIAG
    if (imu_last_generation != diagnostics.transport.generation) {
        memset(imu_sent, 0, sizeof(imu_sent));
        imu_last_generation = diagnostics.transport.generation;
    }
#endif
    uint8_t frame[ROS2_IMU_STATUS_LENGTH];
    /* 没有设备也定期发状态，主机才能区分“服务已启动但无样本”和串口无协议。 */
    if (status_due) {
        imu_last_status_tick = now;
        if (ImuTelemetry_Status(frame, imu_status_sequence, now, &feedback, &diagnostics) &&
            Ros2Control_QueueTx(frame, ROS2_IMU_STATUS_LENGTH)) {
            ++imu_status_sequence;
        }
    }
#ifdef CAN3_RAW_DIAG
    if (data_due) {
        imu_last_data_tick = now;
        for (unsigned item = 0U; item < IMU_CAN_DATA_COUNT; ++item) {
            if (!feedback.meta[item].received || (imu_sent[item] &&
                imu_sent_count[item] == feedback.meta[item].update_count)) {
                continue;
            }
            if (ImuTelemetry_Data(frame, imu_data_sequence, (ImuCan_DataItem)item,
                    now, &feedback, &diagnostics) &&
                Ros2Control_QueueTx(frame, ROS2_IMU_DATA_LENGTH)) {
                ++imu_data_sequence;
                imu_sent[item] = true;
                imu_sent_count[item] = feedback.meta[item].update_count;
            }
            /* 队列满不标已发送，下轮重试最新缓存；不能刷新原CAN接收时间。 */
        }
    }
#endif
}

void Ros2Control_Init(void)
{
    Ros2Control_TimeInit();
    ros2_tx_head = 0U;
    ros2_tx_tail = 0U;
    ros2_tx_count = 0U;
    ros2_tx_busy = 0U;
    Ros2Protocol_DecoderInit(&ros2_decoder);
    ros2_rx_queue.count = 0U;
    ros2_request_id = 0U;
    ros2_extensions_negotiated = 0U;
    ros2_extensions_tick = 0U;
    memset(&ros2_diagnostics, 0, sizeof(ros2_diagnostics));
    ros2_last_accessory_tick = HAL_GetTick();
    ros2_scan_sequence = 0U;
    ros2_aux_sequence = 0U;
    imu_last_status_tick = HAL_GetTick();
#ifdef CAN3_RAW_DIAG
    imu_last_data_tick = imu_last_status_tick;
    imu_last_generation = 0U;

    memset(imu_sent, 0, sizeof(imu_sent));
    memset(imu_sent_count, 0, sizeof(imu_sent_count));
#else
    imu_pending_head = imu_pending_count = 0U;
#endif
    imu_data_sequence = imu_status_sequence = 0U;
    ros2_last_status_tick = HAL_GetTick();
    ros2_last_motor_uv_diag_tick = HAL_GetTick();
    ros2_last_motor_parameters_tick = HAL_GetTick();
    ros2_status_sequence = 0U;
    ros2_four_wheel_sequence = 0U;
    ros2_motor_uv_diag_sequence = 0U;
    ros2_motor_parameters_sequence = 0U;
    ros2_motor_register_sequence = 0U;
    ros2_motor_temperature_sequence = 0U;
    ros2_probe_status_sequence = 0U;
    ros2_authority_sequence = 0U;
    ros2_motor_register_slot = 0U;
    ros2_motor_register_index = 0U;
    ros2_motor_register_waiting = 0U;
    ros2_motor_register_retry = 0U;
    ros2_motor_register_request_tick = 0U;
    ros2_motor_register_next_request_tick = HAL_GetTick();
    dm_motor_clear_register_feedback();
}

/**
 * @brief 人工接管触发时的安全处理回调
 * 
 * 当底层检测到遥控器摇杆有动作，主动抢占了 ROS2 的控制权时被调用。
 * 该函数仅清理排队中的ROS2指令及半帧。调用者须经Robot_Stop完成实际停止，
 * 然后施加新的遥控命令；不能依靠清队列代替停止执行器。
 */
void Ros2Control_OnManualTakeover(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    ros2_rx_queue.count = 0U;
    Ros2Protocol_DecoderInit(&ros2_decoder);
    if (primask == 0U) __enable_irq();
    /* 接管者先调用Robot_Stop；此回调仅清队列，不绕过Robot安全门禁。 */
}

/**
 * @brief Ros2Control_OnRxByte：ROS2 底盘命令与电机反馈桥接层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
uint8_t Ros2Control_OnRxByte(uint8_t data)
{
    Ros2PendingFrame frame;
    uint8_t discarded_count;
    uint8_t queued;
    uint32_t primask;
    uint8_t was_decoding;

    was_decoding = (ros2_decoder.state != 0U) ? 1U : 0U;

    if (Ros2Protocol_DecoderFeed(&ros2_decoder, data, &frame) == 0U) {
        /* 只有已经进入 B5 5B 帧，或当前字节本身是帧头，才消费该字节。 */
        return (was_decoding != 0U) || (data == ROS2_PROTOCOL_FRAME_HEAD1) ? 1U : 0U;
    }

    /* 两个时间均为 MCU 内部元数据，不增加串口字段。HAL 时间用于命令寿命；
     * DWT 时间保留给 0x3A/0x3B。完整帧才打戳，排队时不能刷新接收时间。 */
    frame.received_tick_ms = HAL_GetTick();
    frame.received_time_us = Ros2Control_TimeUs();
    if (!Ros2Protocol_CommandFieldsValid(&frame)) {
        Ros2Control_SendAck(frame.sequence, frame.command, ROS2_ACK_INVALID_ARGUMENT, 0U);
        return 1U;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    queued = Ros2Protocol_QueuePush(&ros2_rx_queue, &frame, ros2_rx_discarded, &discarded_count);
    ros2_diagnostics.rx_cancelled += discarded_count;
    if (!queued) ++ros2_diagnostics.rx_full;
    if (primask == 0U) __enable_irq();
    /* 发送入队不阻塞，即使在UART中断中调用也保持原PRIMASK。 */
    for (uint8_t i = 0U; i < discarded_count; ++i)
        Ros2Control_SendAck(ros2_rx_discarded[i].sequence, ros2_rx_discarded[i].command,
                            ROS2_ACK_REJECTED, 6U);
    if (!queued) Ros2Control_SendAck(frame.sequence, frame.command, ROS2_ACK_BUSY, 5U);
    return 1U;
}

/**
 * @brief Ros2Control_ResetRx：ROS2 底盘命令与电机反馈桥接层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void Ros2Control_ResetRx(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    Ros2Protocol_DecoderInit(&ros2_decoder);
    if (primask == 0U) __enable_irq();
}

/**
 * @brief Ros2Control_IsRxInProgress：ROS2 底盘命令与电机反馈桥接层中的专用函数。
 * @details 本函数是模块对外入口；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
uint8_t Ros2Control_IsRxInProgress(void)
{
    return (ros2_decoder.state != 0U) ? 1U : 0U;
}



/**
 * @brief Ros2Control_Task：ROS2 底盘命令与电机反馈桥接层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void Ros2Control_Task(void)
{
    uint32_t now = HAL_GetTick();

    /* 每次主循环先启动队首帧；发送完成中断只清忙标志，不做业务处理。 */
    (void)Ros2Control_TimeUs();
    Ros2Control_ServiceTx();

    Ros2Control_ProcessFrame();
    Ros2Control_RunMotorRegisterFeedback(now);

    if ((now - ros2_last_accessory_tick) >= 100U) {
        RobotStatus status = {0};
        ros2_last_accessory_tick = now;
        (void)Robot_GetStatus(&status);
        if (status.configured & VEHICLE_MODULE_BIT(VEHICLE_MODULE_SCAN))
            (void)Ros2Control_SendScanStatus();
        if (status.configured & VEHICLE_MODULE_BIT(VEHICLE_MODULE_AUX_AXES)) {
            (void)Ros2Control_SendAuxStatus(1U);
            (void)Ros2Control_SendAuxStatus(2U);
        }
    }

    if ((now - ros2_last_status_tick) >= ROS2_STATUS_PERIOD_MS) {
        ros2_last_status_tick = now;
        if (Chassis_Motor_Get_Model() == CHASSIS_MODEL_TRACKED_2WD) {
            Ros2Control_SendTwoWheelStatus();
        } else {
            Ros2Control_SendFourWheelStatus();
        }
        Ros2Control_SendProbeStatus();
        Ros2Control_SendAuthorityStatus();
    }

    if ((now - ros2_last_motor_uv_diag_tick) >=
        ROS2_MOTOR_UV_DIAG_PERIOD_MS) {
        ros2_last_motor_uv_diag_tick = now;
        Ros2Control_SendMotorUvDiagnostic();
    }

    if ((now - ros2_last_motor_parameters_tick) >=
        ROS2_MOTOR_PARAMETERS_PERIOD_MS) {
        ros2_last_motor_parameters_tick = now;
        Ros2Control_SendMotorParameters();
        Ros2Control_SendMotorTemperature();
    }

    Ros2Control_SendImu(HAL_GetTick());
    Ros2Control_ServiceTx();

}

/**
 * @brief Ros2Control_IsActive：ROS2 底盘命令与电机反馈桥接层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
uint8_t Ros2Control_IsActive(void)
{
    return ControlAuthority_IsRos2Active() ? 1U : 0U;
}
