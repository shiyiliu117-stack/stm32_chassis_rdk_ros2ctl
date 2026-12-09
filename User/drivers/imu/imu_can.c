/**
 * @file imu_can.c
 * @brief DETA40-A 标准 CAN 周期反馈：纯软件解析、缓存读取和新鲜度检查。
 *
 * 调用边界：本模块不包含 HAL，不初始化 FDCAN3，不挂接中断，不发送请求，
 * 不做方向闭环或 ROS 上传。由app/imu_service在主循环调用，BSP独立管理硬件接收。
 * 对象必须由调用者全零初始化，例如 ImuCan imu = {0}; 这不是硬件初始化。
 * 同一个对象只能由一个执行上下文访问；本实现没有中断/跨任务同步保护。
 *
 * 协议依据（ID 为十六进制）：
 * https://doc.fdisystems.cn/developers/02-fdilink/FDI_Standard_Can_Link.html
 * https://doc.fdisystems.cn/developers/02-fdilink/02-data-types.html
 * 字段按小端读取。公开下载的 CAN SDK 仍是 0xFC...0xFD 分包示例，
 * 与此处标准报文不同，因此本文件是依据厂家字段表编写的适配实现，
 * 不是将旧 SDK 函数改名后冒充标准报文解析。
 */
#include "drivers/imu/imu_can.h"

#include <stddef.h>

/* 四元数模平方的工程检查范围，不是厂家精度指标。
 * 有效单位四元数经 int16 量化会产生小误差，允许模平方偏离 1 达 0.01。
 * 拒绝全零和明显畸形数据，但不自动归一化、不强制改变 q/-q 的符号。
 * 只有对应报文通过此检查，才允许刷新其数据和接收时间。
 */
#define QUATERNION_NORM_SQUARED_MIN 0.99f
#define QUATERNION_NORM_SQUARED_MAX 1.01f

/** @brief 按小端读取两字节无符号整数，不依赖 CPU 字节序或地址对齐。 */
static uint16_t read_u16_le(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

/**
 * @brief 将两字节补码转换为带符号数，范围 -32768..32767。
 * @note 用 int32_t 承接，避免超范围 uint16_t 直接强转 int16_t 的实现相关行为。
 */
static int32_t read_i16_le(const uint8_t *data)
{
    uint16_t value = read_u16_le(data);
    return value < UINT16_C(0x8000)
        ? (int32_t)value : (int32_t)value - INT32_C(65536);
}

/** @brief 读取四字节的原始位模式；时间字段不在此做符号/单位推断。 */
static uint32_t read_u32_le(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8)
        | ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

/**
 * @brief 解出三个连续的 int16 字段，乘比例因子后保存为 float。
 * @param data  至少六个有效字节；长度已由统一入口检查。
 * @param scale 厂家字段表中的 Factor，不是坐标变换或控制增益。
 * @param out   三个输出分量，保持原始 X/Y/Z 或 roll/pitch/yaw 顺序。
 */
static void decode_vector3(const uint8_t *data, float scale, float out[3])
{
    for (unsigned i = 0; i < 3U; ++i) {
        out[i] = (float)read_i16_le(data + 2U * i) * scale;
    }
}

/** @brief 0x305/8B：Q0..Q3，各为 int16，Factor=1/32767，无单位。 */
static bool decode_quaternion(const uint8_t *data, ImuCan_Feedback *decoded)
{
    float q[4];
    float norm_squared = 0.0f;
    for (unsigned i = 0; i < 4U; ++i) {
        q[i] = (float)read_i16_le(data + 2U * i) / 32767.0f;
        norm_squared += q[i] * q[i];
    }
    /* 输入是有限范围整数，换算不会产生 NaN/Inf；此检查主要剔除无效姿态。
     * 不根据上次姿态判断角速度或翻转符号，那些属于后续上层控制职责。
     */
    if (norm_squared < QUATERNION_NORM_SQUARED_MIN ||
        norm_squared > QUATERNION_NORM_SQUARED_MAX) {
        return false;
    }
    for (unsigned i = 0; i < 4U; ++i) {
        decoded->quaternion[i] = q[i];
    }
    return true;
}

/** @brief 0x306/6B：roll/pitch/yaw，int16 * 0.0001，单位 rad。 */
static bool decode_euler(const uint8_t *data, ImuCan_Feedback *decoded)
{
    decode_vector3(data, 0.0001f, decoded->euler_rad);
    return true;
}

/** @brief 0x290/6B：X/Y/Z 角速度，int16 * 0.001，单位 rad/s。 */
static bool decode_gyro(const uint8_t *data, ImuCan_Feedback *decoded)
{
    decode_vector3(data, 0.001f, decoded->gyro_rad_s);
    return true;
}

/** @brief 0x289/6B：X/Y/Z 加速度，int16 * 0.01，单位 m/s^2，不扣重力。 */
static bool decode_acceleration(const uint8_t *data, ImuCan_Feedback *decoded)
{
    decode_vector3(data, 0.01f, decoded->acceleration_m_s2);
    return true;
}

/**
 * @brief 0x304/4B：姿态时间，保存原始 32 位位模式。
 * @note 官网类型写 int32_t/us；不在此扩展成 64 位或与其他帧强行配时。
 */
static bool decode_attitude_info(const uint8_t *data, ImuCan_Feedback *decoded)
{
    decoded->attitude_timestamp_raw = read_u32_le(data);
    return true;
}

/**
 * @brief 0x288/8B：时间[0..3]、状态[4..5]、温度[6..7]。
 * @note 官网的时间/状态 Factor 存在歧义：这两项只保留原始值，
 *       不乘 0.01、不猜状态位、不据此判定设备已就绪。
 *       温度字段为有符号 int16 * 0.01 摄氏度，负温度必须正确保留。
 */
static bool decode_imu_info(const uint8_t *data, ImuCan_Feedback *decoded)
{
    decoded->imu_timestamp_raw = read_u32_le(data);
    decoded->imu_status_raw = read_u16_le(data + 4U);
    decoded->temperature_c = (float)read_i16_le(data + 6U) * 0.01f;
    return true;
}

/**
 * @brief 0x307/6B：姿态精度，int16 * 0.0001，单位 rad。
 * @note ACC 不是加速度；保留有符号解码值，不把未知负值/哨兵值钳成零，
 *       也不自动生成协方差，具体统计含义留待设备手册/厂家核实。
 */
static bool decode_orientation_accuracy(const uint8_t *data, ImuCan_Feedback *decoded)
{
    decode_vector3(data, 0.0001f, decoded->orientation_accuracy_rad);
    return true;
}

/** @brief 0x256/8B：原始时间[0..3]、GENERAL[4..5]、CLOCK[6..7]。 */
static bool decode_status01(const uint8_t *data, ImuCan_Feedback *decoded)
{
    decoded->status01_timestamp_raw = read_u32_le(data);
    decoded->general_status_raw = read_u16_le(data + 4U);
    decoded->clock_status_raw = read_u16_le(data + 6U);
    return true;
}

/**
 * @brief 每类报文的“身份证”：ID、精确长度、数据项索引和解析函数。
 * @note 公共入口统一做帧/长度检查，内部函数只接收足够长的有效载荷。
 *       通过表明确映射关系，避免 ID 判断、长度判断、meta 索引各写一套后漂移。
 */
typedef struct {
    uint32_t id;
    uint8_t length;
    ImuCan_DataItem item;
    bool (*decode)(const uint8_t *data, ImuCan_Feedback *decoded);
} MessageDefinition;

static const MessageDefinition messages[] = {
    {IMU_CAN_ID_QUATERNION,           8U, IMU_CAN_DATA_QUATERNION,           decode_quaternion},
    {IMU_CAN_ID_EULER,                6U, IMU_CAN_DATA_EULER,                decode_euler},
    {IMU_CAN_ID_GYRO,                 6U, IMU_CAN_DATA_GYRO,                 decode_gyro},
    {IMU_CAN_ID_ACCELERATION,         6U, IMU_CAN_DATA_ACCELERATION,         decode_acceleration},
    {IMU_CAN_ID_ATTITUDE_INFO,        4U, IMU_CAN_DATA_ATTITUDE_INFO,        decode_attitude_info},
    {IMU_CAN_ID_IMU_INFO,             8U, IMU_CAN_DATA_IMU_INFO,             decode_imu_info},
    {IMU_CAN_ID_ORIENTATION_ACCURACY, 6U, IMU_CAN_DATA_ORIENTATION_ACCURACY, decode_orientation_accuracy},
    {IMU_CAN_ID_STATUS01,             8U, IMU_CAN_DATA_STATUS01,             decode_status01}
};

/** @brief 统一记录错误帧；与 BAD_ARGUMENT 区分，不刷新任何反馈字段或有效时间。 */
static ImuCan_Result bad_frame(ImuCan *imu)
{
    ++imu->diagnostics.bad_frame_count;
    return IMU_CAN_RESULT_BAD_FRAME;
}

/**
 * @brief 只初始化软件缓存，不配置任何硬件，不持有CAN句柄。
 * @note 类型化全零赋值表示所有数据“未收到”，四元数全零不能当有效姿态。
 *       只能在停止接收且没有其他执行上下文访问此对象时调用。
 */
bool ImuCan_Init(ImuCan *imu)
{
    if (imu == NULL) {
        return false;
    }
    *imu = (ImuCan){0};
    return true;
}

ImuCan_Result ImuCan_DecodeFrame(ImuCan *imu, const ImuCan_Frame *frame, uint32_t now_ms)
{
    /* 空对象没有可写的诊断空间；空帧只累计参数错误，不算收到一帧。 */
    if (imu == NULL) {
        return IMU_CAN_RESULT_BAD_ARGUMENT;
    }
    if (frame == NULL) {
        ++imu->diagnostics.bad_argument_count;
        return IMU_CAN_RESULT_BAD_ARGUMENT;
    }
    ++imu->diagnostics.frame_count;

    /* 先校验传输格式，再匹配 ID。即使 ID 未知，非法帧也不能算正常忽略。
     * length 是实际字节数，绝不能将 HAL 的编码 DLC 直接填到此字段。
     */
    if (frame->is_extended || frame->is_remote || frame->is_fd ||
        frame->id > UINT32_C(0x7FF) || frame->length > 8U) {
        return bad_frame(imu);
    }

    const MessageDefinition *message = NULL;
    for (size_t i = 0; i < sizeof(messages) / sizeof(messages[0]); ++i) {
        if (messages[i].id == frame->id) {
            message = &messages[i];
            break;
        }
    }
    if (message == NULL) {
        ++imu->diagnostics.ignored_count;
        return IMU_CAN_RESULT_IGNORED;
    }
    if (frame->length != message->length) {
        return bad_frame(imu);
    }

    /* 临时副本保留所有未更新项。只有本帧完全解析成功才提交：
     * - 错误帧不能将旧的有效姿态覆盖成半份新数据；
     * - 一类报文更新不能刷新其他类的时间或计数；
     * - INFO 中的设备时间不自动附着到其他报文。
     * 这是单执行上下文内的提交约定，不等于跨中断的原子快照。
     */
    ImuCan_Feedback decoded = imu->feedback;
    if (!message->decode(frame->data, &decoded)) {
        return bad_frame(imu);
    }
    ImuCan_DataMeta *meta = &decoded.meta[message->item];
    meta->received = true;
    meta->received_ms = now_ms;
    ++meta->update_count; /* uint32_t 自然回绕，不把计数回到零当作未收到。 */
    imu->feedback = decoded;
    ++imu->diagnostics.updated_count;
    return IMU_CAN_RESULT_UPDATED;
}

bool ImuCan_GetFeedback(const ImuCan *imu, ImuCan_Feedback *feedback)
{
    if (imu == NULL || feedback == NULL) {
        return false;
    }
    *feedback = imu->feedback; /* 复制值，不把内部缓存的指针交给外部修改。 */
    return true;
}

bool ImuCan_IsFresh(const ImuCan *imu, uint32_t required_mask,
                    uint32_t now_ms, uint32_t max_age_ms)
{
    /* 空掩码不应“所有检查都没执行却返回true”；未知位同样拒绝。
     * 超过半个tick周期的阈值会让时间方向失去可靠含义，明确判为非法。
     */
    if (imu == NULL || required_mask == 0U ||
        (required_mask & ~IMU_CAN_MASK_ALL) != 0U ||
        max_age_ms >= UINT32_C(0x80000000)) {
        return false;
    }
    for (unsigned i = 0; i < (unsigned)IMU_CAN_DATA_COUNT; ++i) {
        if ((required_mask & (UINT32_C(1) << i)) != 0U) {
            const ImuCan_DataMeta *meta = &imu->feedback.meta[i];
            /* uint32_t 相减允许一次正常回绕；包含阈值边界。
             * received_ms=0 可以是合法样本，必须单独检查 received。
             */
            if (!meta->received || (uint32_t)(now_ms - meta->received_ms) > max_age_ms) {
                return false;
            }
        }
    }
    return true;
}

bool ImuCan_GetDiagnostics(const ImuCan *imu, ImuCan_Diagnostics *diagnostics)
{
    if (imu == NULL || diagnostics == NULL) {
        return false;
    }
    *diagnostics = imu->diagnostics;
    return true;
}
