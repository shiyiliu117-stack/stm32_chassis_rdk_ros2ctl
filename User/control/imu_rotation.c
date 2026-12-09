/**
 * @file imu_rotation.c
 * @brief 原地转动指定角度：IMU测量相对转角，PD计算转向角速度。
 *
 * 建议阅读顺序：
 *   1. ImuRotation_Start()  ：记录起始姿态，把“当前方向”作为0度。
 *   2. ImuRotation_Update() ：按编号步骤处理一份新测量。
 *   3. update_pd_output()  ：角度误差 -> PD -> 限速 -> 限加速度。
 *   4. calculate_angle_increment()：最后再看四元数公式，不影响理解主流程。
 *
 * 本文件只计算，不发送CAN、不控制电机。Robot读取omega_rad_s后执行差速控制。
 * 内部角度一律用rad，角速度用rad/s，时间戳用STM32单调毫秒tick。
 */
#include "control/imu_rotation.h"
#include "config/imu_rotation_config.h"

#include <math.h>
#include <string.h>

#define DEGREES_TO_RADIANS       0.01745329251994329577f
#define MILLISECONDS_TO_SECONDS  0.001f
#define ACTION_TIMEOUT_MS        120000U
#define STALL_TIMEOUT_MS         3000U
#define PROGRESS_THRESHOLD_RAD   (0.2f * DEGREES_TO_RADIANS)
#define REVERSE_ANGLE_LIMIT_RAD  0.1f
#define MAX_RAMP_INTERVAL_S      0.05f

/* 以下辅助函数仅在本文件使用；先读公开入口，再按需要跳到相应实现。 */
static float limit_absolute(float value, float maximum);
static float dot_product_3d(const float a[3], const float b[3]);
static bool set_fault(ImuRotation *rotation);
static bool config_is_valid(const ImuRotationConfig *config);
static bool feedback_time_is_valid(ImuRotation *rotation,
    const ImuCan_Feedback *feedback, uint32_t now_ms);
static bool calculate_angle_increment(const ImuRotation *rotation,
    const ImuCan_Feedback *feedback, float sample_dt_s, float *increment_rad);
static bool update_angle_feedback(ImuRotation *rotation,
    const ImuCan_Feedback *feedback, float increment_rad);
static bool rotation_is_stalled(ImuRotation *rotation, uint32_t now_ms);
static bool update_settle_state(ImuRotation *rotation, bool within_target_window,
    uint32_t now_ms);
static void update_pd_output(ImuRotation *rotation, bool within_target_window,
    float control_dt_s);

void ImuRotation_DefaultConfig(ImuRotationConfig *config)
{
    if (config == NULL) {
        return;
    }

    *config = (ImuRotationConfig){
        .axis = {IMU_ROTATION_AXIS_X, IMU_ROTATION_AXIS_Y, IMU_ROTATION_AXIS_Z},
        .kp = IMU_ROTATION_KP,
        .kd = IMU_ROTATION_KD,
        .acceleration_rad_s2 = 0.3f,
        .angle_tolerance_rad = 1.0f * DEGREES_TO_RADIANS,
        .rate_tolerance_rad_s = 0.03f,
        .settle_ms = 300U,
        .sample_timeout_ms = 100U
    };
}

bool ImuRotation_SampleValid(const ImuCan_Feedback *feedback,
    uint32_t now_ms, uint32_t max_age_ms)
{
    if (feedback == NULL || max_age_ms == 0U || max_age_ms >= UINT32_C(0x80000000)) {
        return false;
    }

    const ImuCan_DataMeta *attitude = &feedback->meta[IMU_CAN_DATA_QUATERNION];
    const ImuCan_DataMeta *gyro = &feedback->meta[IMU_CAN_DATA_GYRO];
    if (!attitude->received || !gyro->received ||
        now_ms - attitude->received_ms > max_age_ms ||
        now_ms - gyro->received_ms > max_age_ms) {
        return false;
    }

    /* 四元数的模平方应接近1；这里仅检查容差，不偷偷改变设备输出。 */
    float quaternion_length_squared = 0.0f;
    for (unsigned i = 0U; i < 4U; ++i) {
        if (!isfinite(feedback->quaternion[i])) {
            return false;
        }
        quaternion_length_squared += feedback->quaternion[i] * feedback->quaternion[i];
    }
    for (unsigned i = 0U; i < 3U; ++i) {
        if (!isfinite(feedback->gyro_rad_s[i])) {
            return false;
        }
    }
    return quaternion_length_squared >= 0.99f && quaternion_length_squared <= 1.01f;
}

bool ImuRotation_Start(ImuRotation *rotation, const ImuRotationConfig *config,
    const ImuCan_Feedback *feedback, uint32_t now_ms,
    float angle_deg, float max_omega_rad_s)
{
    if (rotation == NULL || config == NULL || rotation->state == IMU_ROTATION_RUNNING) {
        return false;
    }
    if (!isfinite(angle_deg) || angle_deg == 0.0f || fabsf(angle_deg) > 180.0f ||
        !isfinite(max_omega_rad_s) || max_omega_rad_s < 0.05f || max_omega_rad_s > 0.5f ||
        !ImuRotation_SampleValid(feedback, now_ms, config->sample_timeout_ms)) {
        return false;
    }
    if (!config_is_valid(config)) {
        return false;
    }

    const float axis_length_squared = dot_product_3d(config->axis, config->axis);
    if (!isfinite(axis_length_squared) ||
        axis_length_squared < 0.99f || axis_length_squared > 1.01f) {
        return false;
    }
    /* 起转前要求整体角速度不超过0.1rad/s，而不只检查转向轴。 */
    if (dot_product_3d(feedback->gyro_rad_s, feedback->gyro_rad_s) > 0.01f) {
        return false;
    }

    /* 先准备完整新状态，成功后再提交，避免失败请求破坏已有状态。 */
    ImuRotation initial = {0};
    initial.config = *config;
    const float axis_scale = 1.0f / sqrtf(axis_length_squared);
    for (unsigned i = 0U; i < 3U; ++i) {
        initial.config.axis[i] *= axis_scale;
    }
    initial.state = IMU_ROTATION_RUNNING;
    memcpy(initial.previous_q, feedback->quaternion, sizeof(initial.previous_q));
    initial.target_rad = angle_deg * DEGREES_TO_RADIANS;
    initial.error_rad = initial.target_rad; /* 刚开始实际相对转角为0。 */
    initial.max_omega_rad_s = max_omega_rad_s;
    initial.last_q_count = feedback->meta[IMU_CAN_DATA_QUATERNION].update_count;
    initial.last_q_tick = feedback->meta[IMU_CAN_DATA_QUATERNION].received_ms;
    initial.last_gyro_count = feedback->meta[IMU_CAN_DATA_GYRO].update_count;
    initial.last_gyro_tick = feedback->meta[IMU_CAN_DATA_GYRO].received_ms;
    initial.last_update_ms = now_ms;
    initial.started_ms = now_ms;
    initial.progress_ms = now_ms;
    *rotation = initial;
    return true;
}

bool ImuRotation_Update(ImuRotation *rotation,
    const ImuCan_Feedback *feedback, uint32_t now_ms)
{
    if (rotation == NULL || (rotation->state != IMU_ROTATION_RUNNING &&
        rotation->state != IMU_ROTATION_SETTLED)) {
        return false;
    }

    /* 1. 检查测量/时钟是否可靠；故障时清除计算输出，由Robot执行停车。 */
    if (!feedback_time_is_valid(rotation, feedback, now_ms)) {
        return set_fault(rotation);
    }
    const ImuCan_DataMeta *attitude = &feedback->meta[IMU_CAN_DATA_QUATERNION];
    if (attitude->update_count == rotation->last_q_count) {
        return true; /* 没有新姿态：保留上次输出，不重复累加角度或更新到位状态。 */
    }

    /* 2. 两个时间间隔用途不同：采样间隔检查姿态跳变，控制间隔限制输出变化。 */
    const float sample_dt_s = (float)(uint32_t)(attitude->received_ms -
        rotation->last_q_tick) * MILLISECONDS_TO_SECONDS;
    const float control_dt_s = (float)(uint32_t)(now_ms -
        rotation->last_update_ms) * MILLISECONDS_TO_SECONDS;
    if (sample_dt_s <= 0.0f || control_dt_s <= 0.0f) {
        return true;
    }

    /* 3. 先算“这一小步转了多少”，再累计为实际角度，得到目标减实际的误差。 */
    float increment_rad;
    if (!calculate_angle_increment(rotation, feedback, sample_dt_s, &increment_rad) ||
        !update_angle_feedback(rotation, feedback, increment_rad)) {
        return set_fault(rotation);
    }
    rotation->last_update_ms = now_ms;
    rotation->last_q_count = attitude->update_count;
    rotation->last_q_tick = attitude->received_ms;
    memcpy(rotation->previous_q, feedback->quaternion, sizeof(rotation->previous_q));

    /* 4. 有转向输出却长时间没有角度变化，按卡滞处理。 */
    if (rotation_is_stalled(rotation, now_ms)) {
        return set_fault(rotation);
    }

    /* 5. 角度接近目标且转速足够低，还要持续停稳；不是进入角度容差就立即成功。 */
    const bool within_target_window =
        fabsf(rotation->error_rad) <= rotation->config.angle_tolerance_rad &&
        fabsf(rotation->rate_rad_s) <= rotation->config.rate_tolerance_rad_s;
    if (update_settle_state(rotation, within_target_window, now_ms)) {
        return true;
    }

    /* 6. 尚未持续停稳：PD计算角速度，再依次限速和限制角加速度。 */
    update_pd_output(rotation, within_target_window, control_dt_s);
    return true;
}

void ImuRotation_Cancel(ImuRotation *rotation)
{
    if (rotation != NULL) {
        rotation->state = IMU_ROTATION_IDLE;
        rotation->omega_rad_s = 0.0f;
    }
}

/* ------------------------ 内部辅助函数 ------------------------ */

/** 把value限制在[-maximum,+maximum]，保留正负方向。 */
static float limit_absolute(float value, float maximum)
{
    return fmaxf(-maximum, fminf(maximum, value));
}

/** 三维点积；b为单位轴时，结果就是a沿该轴的分量。 */
static float dot_product_3d(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/** 故障只清本模块的角速度输出，保留角度/时间供排查；不直接发送电机命令。 */
static bool set_fault(ImuRotation *rotation)
{
    rotation->state = IMU_ROTATION_FAULT;
    rotation->omega_rad_s = 0.0f;
    return false;
}

/** 检查PD、加速度、到位容差和停稳时间；轴向和样本年龄由Start另外检查。 */
static bool config_is_valid(const ImuRotationConfig *config)
{
    return isfinite(config->kp) && config->kp > 0.0f &&
        isfinite(config->kd) && config->kd >= 0.0f &&
        isfinite(config->acceleration_rad_s2) && config->acceleration_rad_s2 > 0.0f &&
        isfinite(config->angle_tolerance_rad) && config->angle_tolerance_rad > 0.0f &&
        config->angle_tolerance_rad <= 5.0f * DEGREES_TO_RADIANS &&
        isfinite(config->rate_tolerance_rad_s) && config->rate_tolerance_rad_s > 0.0f &&
        config->settle_ms > 0U && config->settle_ms <= 2000U;
}

/** 检查逐项新鲜度、总期限及时间倒退；只更新陀螺仪到达记录，不消费姿态。 */
static bool feedback_time_is_valid(ImuRotation *rotation,
    const ImuCan_Feedback *feedback, uint32_t now_ms)
{
    const uint32_t timeout_ms = rotation->config.sample_timeout_ms;
    if (!ImuRotation_SampleValid(feedback, now_ms, timeout_ms) ||
        now_ms - rotation->last_update_ms > timeout_ms ||
        now_ms - rotation->started_ms > ACTION_TIMEOUT_MS) {
        return false;
    }

    const ImuCan_DataMeta *attitude = &feedback->meta[IMU_CAN_DATA_QUATERNION];
    const ImuCan_DataMeta *gyro = &feedback->meta[IMU_CAN_DATA_GYRO];
    /* 无符号差值允许正常tick回绕；差值超过半周期视为异常倒退。 */
    if ((uint32_t)(attitude->received_ms - rotation->last_q_tick) >= UINT32_C(0x80000000) ||
        (uint32_t)(gyro->received_ms - rotation->last_gyro_tick) >= UINT32_C(0x80000000)) {
        return false;
    }
    if (gyro->update_count != rotation->last_gyro_count) {
        rotation->last_gyro_count = gyro->update_count;
        rotation->last_gyro_tick = gyro->received_ms;
    } else if (now_ms - rotation->last_gyro_tick > timeout_ms) {
        return false;
    }
    return true;
}

/** 累加四元数测出的转角，不是对陀螺仪做积分；角速度仅取贴壁法向分量。 */
static bool update_angle_feedback(ImuRotation *rotation,
    const ImuCan_Feedback *feedback, float increment_rad)
{
    rotation->actual_rad += increment_rad;
    rotation->error_rad = rotation->target_rad - rotation->actual_rad;
    rotation->rate_rad_s = dot_product_3d(feedback->gyro_rad_s, rotation->config.axis);

    if (!isfinite(rotation->actual_rad) || !isfinite(rotation->rate_rad_s) ||
        fabsf(rotation->actual_rad) > 4.0f) {
        return false;
    }
    /* 若安装轴向或执行符号反了，约5.7度反向偏离就退出，不能越纠越远。 */
    const bool wrong_way =
        (rotation->target_rad > 0.0f && rotation->actual_rad < -REVERSE_ANGLE_LIMIT_RAD) ||
        (rotation->target_rad < 0.0f && rotation->actual_rad > REVERSE_ANGLE_LIMIT_RAD);
    return !wrong_way;
}

/** 转角变化超过0.2度就记一次进展；远离目标且持续输出仍3秒不动，判为卡滞。 */
static bool rotation_is_stalled(ImuRotation *rotation, uint32_t now_ms)
{
    if (fabsf(rotation->actual_rad - rotation->progress_angle) > PROGRESS_THRESHOLD_RAD) {
        rotation->progress_angle = rotation->actual_rad;
        rotation->progress_ms = now_ms;
    }
    return fabsf(rotation->error_rad) > rotation->config.angle_tolerance_rad &&
        fabsf(rotation->omega_rad_s) > 0.05f &&
        now_ms - rotation->progress_ms > STALL_TIMEOUT_MS;
}

/** true表示IMU角度/角速度已持续停稳；Robot还须确认新的轮速反馈已停稳。 */
static bool update_settle_state(ImuRotation *rotation, bool within_target_window,
    uint32_t now_ms)
{
    if (!within_target_window) {
        rotation->settling = false;
        rotation->state = IMU_ROTATION_RUNNING;
        return false;
    }
    if (!rotation->settling) {
        rotation->settling = true;
        rotation->settle_started_ms = now_ms;
    }
    if (now_ms - rotation->settle_started_ms >= rotation->config.settle_ms) {
        rotation->state = IMU_ROTATION_SETTLED;
        rotation->omega_rad_s = 0.0f;
        return true;
    }
    return false;
}

/** PD及输出限制：这是实际控制律；四元数运算只负责提供前面的角度误差。 */
static void update_pd_output(ImuRotation *rotation, bool within_target_window,
    float control_dt_s)
{
    /* P拉回目标方向；D根据实际转动速度提供阻尼。进入容差窗口时请求0转速。 */
    const float wanted_omega_rad_s = within_target_window ? 0.0f : limit_absolute(
        rotation->config.kp * rotation->error_rad - rotation->config.kd * rotation->rate_rad_s,
        rotation->max_omega_rad_s);

    /* 限加速度：本次输出只能比上次增加/减少这么多，不能直接跳到PD给定。 */
    const float ramp_dt_s = fminf(control_dt_s, MAX_RAMP_INTERVAL_S);
    const float maximum_change_rad_s = rotation->config.acceleration_rad_s2 * ramp_dt_s;
    rotation->omega_rad_s += limit_absolute(
        wanted_omega_rad_s - rotation->omega_rad_s, maximum_change_rad_s);
}

/**
 * @brief 把“前后两次姿态”转换为“绕贴壁法向转过的一小步角度”。
 * @param[out] increment_rad 本次相对上次的转角，不是动作开始以来的总转角。
 * 四元数按[标量w,向量x,y,z]存储；以下公式集中在这里，主流程不展开它。
 */
static bool calculate_angle_increment(const ImuRotation *rotation,
    const ImuCan_Feedback *feedback, float sample_dt_s, float *increment_rad)
{
    const float *previous = rotation->previous_q;
    const float *current = feedback->quaternion;

    /* 相对姿态 = 上次姿态的逆 × 当前姿态，结果表达在上次IMU局部坐标内。 */
    float relative_w = previous[0] * current[0] + previous[1] * current[1] +
        previous[2] * current[2] + previous[3] * current[3];
    float relative_vector[3] = {
        previous[0] * current[1] - previous[1] * current[0] -
            previous[2] * current[3] + previous[3] * current[2],
        previous[0] * current[2] + previous[1] * current[3] -
            previous[2] * current[0] - previous[3] * current[1],
        previous[0] * current[3] - previous[1] * current[2] +
            previous[2] * current[1] - previous[3] * current[0]
    };

    /* q和-q表示同一姿态；统一到标量非负，防止符号切换产生虚假的大角度。 */
    if (relative_w < 0.0f) {
        relative_w = -relative_w;
        for (unsigned i = 0U; i < 3U; ++i) {
            relative_vector[i] = -relative_vector[i];
        }
    }

    const float along_axis = dot_product_3d(relative_vector, rotation->config.axis);
    const float angle_rad = 2.0f * atan2f(along_axis, relative_w);
    const float off_axis_squared = fmaxf(0.0f,
        dot_product_3d(relative_vector, relative_vector) - along_axis * along_axis);

    /* 过快跳变或明显绕其他轴翻转不能当作正常转向；阈值保持原实现不变。 */
    if (!isfinite(angle_rad) || fabsf(angle_rad) > 2.0f * sample_dt_s + 0.03f ||
        off_axis_squared > 0.0025f) {
        return false;
    }
    *increment_rad = angle_rad;
    return true;
}
