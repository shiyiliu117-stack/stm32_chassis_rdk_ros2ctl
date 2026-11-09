/**
 * @file sbus_remote.c
 * @brief UART5 SBUS 遥控、UART1 A5 参数帧、人工接管和底盘遥控斜坡。
 * @details 中断只收集字节，完整帧解析、CRC、控制权和电机操作都在主循环任务中执行。
 */
#include "communication/remote/sbus_remote.h"

#include "drivers/chassis/chassis_motor.h"
#include "drivers/probe/probe_lift_motor.h"
#include "communication/ros2/ros2_protocol.h"
#include "communication/ros2/ros2control_bridge.h"
#include "control/control_authority.h"
#include "control/robot_safety_manager.h"
#include "app/robot.h"
#include "app/robot_io.h"
#include "string.h"
#include "usart.h"

/*
 * 遥控与上位机协议层说明：
 *
 * UART5 接收标准 SBUS 25 字节人工遥控帧：用于实时控制底盘和两路探头电机。
 * UART1 只接收 A5 5A 参数帧和 ROS2 二进制帧。
 *
 * 两类帧帧头不同：
 * - SBUS 帧头：0x0F
 * - 参数帧头：0xA5 0x5A
 *
 * UART5 和 UART1 分开接收，人工遥控与 ros2_control 共用控制权仲裁。
 */
#define SBUS_CHANNEL_MIN        874U
#define SBUS_CHANNEL_MAX        2153U
#define SBUS_CENTER_MIN         1350U
#define SBUS_CENTER_MAX         1650U
#define SBUS_LOW_THRESHOLD      1350U
#define SBUS_HIGH_THRESHOLD     1650U
/*
 * 标准 SBUS 第 23 字节的 bit2/bit3 分别表示丢帧和接收机失控保护。
 * 两者都必须在解析通道前立即停车，不能把接收机的失控预置值当成人工命令。
 */
#define SBUS_FLAGS_BYTE_INDEX       23U
#define SBUS_FLAG_FRAME_LOST        0x04U
#define SBUS_FLAG_FAILSAFE_ACTIVE   0x08U
#define SBUS_SIGNAL_LOSS_MASK       (SBUS_FLAG_FRAME_LOST | SBUS_FLAG_FAILSAFE_ACTIVE)
/* SBUS 正常周期远小于 20ms；200ms 无有效帧即停车，避免旧命令持续 2.5s。 */
#define SBUS_LOST_TIMEOUT_MS        200U
/* 失联恢复后需连续收到 5 帧运动通道均回中，才重新允许人工接管。 */
#define SBUS_REARM_NEUTRAL_FRAMES   5U
/* CH5 三段式定速：高位前进、中位退出定速、低位后退。 */
#define SBUS_FIXED_SPEED_CHANNEL_INDEX 4U
/* CH11 只接受人工低→高交还边沿；持续高位不禁止后续人工接管。 */
#define SBUS_AUTO_RETURN_CHANNEL_INDEX 10U
/* 交还就绪与失联重接管分别配置；回中本身永不释放控制权。 */
#define SBUS_RETURN_NEUTRAL_FRAMES 5U
#define SBUS_RETURN_NEUTRAL_HOLD_MS 500U

#define SBUS_INVALID_FRAME_LIMIT        5U
/* 115200 baud 下最长 64 字节帧不到 6ms；100ms 无新字节即视为截断半帧。 */
#define HOST_BINARY_FRAME_TIMEOUT_MS  100U

/*
 * 仅用于 UART5 人工遥控底盘的速度斜坡。
 * 常用线速度 0.039~0.117m/s、默认角速度 0.3rad/s，约 0.3~0.5s 到达目标。
 * ROS2 控制不经过这里，保持原有响应特性。
 */
#define REMOTE_CHASSIS_LINEAR_SLEW_MPS2   0.25f
#define REMOTE_CHASSIS_ANGULAR_SLEW_RADPS2 1.0f
#define REMOTE_CHASSIS_RAMP_MAX_DT_MS     50U
/* CH3/CH4 控制探头电机 1/2，固定为 50% PWM。 */
#define REMOTE_PROBE_MOTOR_DUTY 500U

#define PARAM_FRAME_LEN                 8U
#define PARAM_FRAME_HEAD1               0xA5U
#define PARAM_FRAME_HEAD2               0x5AU
#define PARAM_CMD_SET                   0x01U
#define PARAM_CMD_GET                   0x02U
#define PARAM_CMD_ACK                   0x81U
#define PARAM_ID_CHASSIS_SPEED_MMPS     0x01U
#define PARAM_ID_CHASSIS_ANGULAR_MRADPS 0x05U
/* 0x0B selects chassis model; 0x0C/0x0D tune chassis geometry in mm. */
#define PARAM_ID_CHASSIS_MODEL          0x0BU
#define PARAM_ID_CHASSIS_WHEEL_RADIUS_MM 0x0CU
#define PARAM_ID_CHASSIS_TRACK_WIDTH_MM 0x0DU
/* 两电机履带转向内/外侧速度比千分比：300 表示 0.300。 */
#define PARAM_ID_TRACKED_TURN_RATIO_X1000    0x1DU
/* MAG 两电机编码器实时线速度，有符号 mm/s，只读。 */

/* 解析后的 16 路遥控通道。保留旧工程变量名，方便迁移原 STM32_Robot_V5 逻辑。 */
volatile uint16_t SBUS_thoroughfare[SBUS_CHANNEL_NUM] = {0};

/* UART5 SBUS 和 UART1 上位机协议单字节接收缓存。 */
static uint8_t sbus_rx_byte;
static uint8_t host_rx_byte;

/* SBUS 帧接收状态，完整帧在中断里复制到 sbus_frame，主循环再解析。 */
static volatile uint8_t sbus_data[SBUS_FRAME_LEN];
static volatile uint8_t sbus_frame[SBUS_FRAME_LEN];
static volatile uint8_t sbus_frame_ready;
/* 保存真正收齐一帧的时刻；主循环处理延迟不能把旧摇杆命令变成新命令。 */
static volatile uint32_t sbus_frame_received_tick;
static volatile uint8_t sbus_init;
static volatile uint8_t sbus_cnt;

/* 参数帧接收状态，参数帧同样在主循环处理，避免中断里做 HAL_UART_Transmit。 */
static volatile uint8_t param_frame[PARAM_FRAME_LEN];
static volatile uint8_t param_frame_ready;
static uint8_t param_rx_data[PARAM_FRAME_LEN];
static volatile uint8_t param_rx_cnt;
static volatile uint8_t param_rx_init;
/* USART1 中断更新、主循环读取，必须禁止编译器缓存。 */
static volatile uint32_t host_binary_last_byte_tick;
static uint32_t sbus_last_valid_tick;
static uint8_t sbus_remote_online;
/*
 * 上电或失联后锁住遥控接管；只有连续有效且运动通道回中的 SBUS 帧
 * 才会解除，避免接收机恢复时用保持的 CH5/摇杆值突然驱动车辆。
 */
static uint8_t sbus_rearm_required;
static uint8_t sbus_neutral_frame_count;
static uint8_t sbus_return_neutral_count;
static uint8_t sbus_return_low_seen, sbus_return_last_high, sbus_return_sample_valid;
/* 失联释放不代表交还：恢复后重新保留这些遥控域，仍须 CH11 确认。 */
static uint8_t sbus_lost_remote_domains;
static uint32_t sbus_return_neutral_since, sbus_return_sample_tick;
static void Remote_ResetReturnConfirmation(void);
static uint16_t sbus_last_valid_channels[SBUS_CHANNEL_NUM];
static uint8_t sbus_invalid_count;
/* 只有遥控实际拥有底盘且 CH11 交还全部检查通过时递增；失联/探头释放不递增。 */
static uint32_t remote_chassis_return_count;
static float remote_chassis_v_cmd;
static float remote_chassis_w_cmd;
static uint32_t remote_chassis_ramp_tick;
static uint8_t remote_chassis_ramp_initialized;

/* 分域接管判定在任务函数之前使用，声明放在文件内部避免导出无关接口。 */
static bool MC6RE_IsChassisTakeoverRequested(void);
static bool MC6RE_IsProbeTakeoverRequested(void);

static uint8_t Sbus_Channel_Valid(uint8_t index)
{
    /* 人工遥控通道值应落在 874~2153，越界说明帧解析异常或数据损坏。 */
    return (SBUS_thoroughfare[index] >= SBUS_CHANNEL_MIN && SBUS_thoroughfare[index] <= SBUS_CHANNEL_MAX) ? 1U : 0U;
}

uint8_t Remote_GetAuthorityFlags(void)
{
    const uint8_t online = (sbus_remote_online != 0U &&
        (uint32_t)(HAL_GetTick() - sbus_last_valid_tick) <= SBUS_LOST_TIMEOUT_MS) ? 1U : 0U;
    /* bit1 只反映在线有效 CH11 高位，不代表已经通过交还检查。 */
    const uint8_t ch11_high = online != 0U && Sbus_Channel_Valid(SBUS_AUTO_RETURN_CHANNEL_INDEX) &&
        SBUS_thoroughfare[SBUS_AUTO_RETURN_CHANNEL_INDEX] > SBUS_HIGH_THRESHOLD;
    return (uint8_t)(online | (ch11_high != 0U ? 2U : 0U) |
                     (sbus_rearm_required != 0U ? 4U : 0U));
}

uint32_t Remote_GetChassisReturnCount(void)
{
    return remote_chassis_return_count;
}
/**
 * @brief Sbus_Remote_ResetRxState：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static void Sbus_Remote_ResetRxState(void)
{
    sbus_init = 0;
    sbus_cnt = 0;
}

/**
 * @brief Remote_Param_ResetRxState：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static void Remote_Param_ResetRxState(void)
{
    param_rx_init = 0;
    param_rx_cnt = 0;
}

/**
 * @brief Sbus_Remote_ResetHostRxState：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static void Sbus_Remote_ResetHostRxState(void)
{
    Remote_Param_ResetRxState();
    Ros2Control_ResetRx();
}

/**
 * @brief Remote_Param_RxByte：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static uint8_t Remote_Param_RxByte(uint8_t data)
{
    /*
     * 参数帧接收状态机：
     * 只要看到 0xA5 就开始收，第二字节必须是 0x5A；
     * 收满 8 字节后交给主循环做 CRC 校验和参数处理。
     */
    if ((param_rx_init == 0U) && (data != PARAM_FRAME_HEAD1)) {
        return 0U;
    }

    if (param_rx_init == 0U) {
        param_rx_data[0] = data;
        param_rx_cnt = 1;
        param_rx_init = 1;
        return 1U;
    }

    if ((param_rx_cnt == 1U) && (data != PARAM_FRAME_HEAD2)) {
        /* 连续 A5 A5 时保留后一个 A5，作为新帧的起点。 */
        if (data == PARAM_FRAME_HEAD1) {
            param_rx_data[0] = data;
            param_rx_cnt = 1U;
            param_rx_init = 1U;
        } else {
            Remote_Param_ResetRxState();
        }
        return 1U;
    }

    param_rx_data[param_rx_cnt++] = data;
    if (param_rx_cnt >= PARAM_FRAME_LEN) {
        if (param_frame_ready == 0U) {
            for (uint8_t i = 0; i < PARAM_FRAME_LEN; i++) {
                param_frame[i] = param_rx_data[i];
            }
            param_frame_ready = 1;
        }
        Remote_Param_ResetRxState();
    }

    return 1U;
}

/**
 * @brief Sbus_Remote_HostRxByte：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static void Sbus_Remote_HostRxByte(uint8_t data)
{
    const uint32_t now = HAL_GetTick();

    /* 已进入二进制帧后，必须由同一解析器独占后续字节。 */
    if (Ros2Control_IsRxInProgress() != 0U) {
        (void)Ros2Control_OnRxByte(data);
        host_binary_last_byte_tick = now;
        return;
    }
    if (param_rx_init != 0U) {
        (void)Remote_Param_RxByte(data);
        host_binary_last_byte_tick = now;
        return;
    }

    /* 空闲时只按首字节选择一个二进制协议，避免解析器之间抢字节。 */
    if (data == ROS2_PROTOCOL_FRAME_HEAD1) {
        (void)Ros2Control_OnRxByte(data);
        host_binary_last_byte_tick = now;
        return;
    }
    if (data == PARAM_FRAME_HEAD1) {
        (void)Remote_Param_RxByte(data);
        host_binary_last_byte_tick = now;
        return;
    }
}

/**
 * @brief Sbus_Remote_SbusRxByte：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static void Sbus_Remote_SbusRxByte(uint8_t data)
{
    /*
     * 按 mag_ctrl_20260721 的方式接收：
     * 先等待 0x0F，再一次性接收剩余 24 字节；
     * SBUS 的最后一个字节不作为 0x00 结束符检查。
     */
    if ((sbus_frame_ready == 0U) && (data == SBUS_FRAME_HEAD)) {
        sbus_data[0] = data;
        sbus_cnt = 1U;
        sbus_init = 1U;
        HAL_UART_Receive_IT(&huart5, (uint8_t *)&sbus_data[1], SBUS_FRAME_LEN - 1U);
    }
}


/**
 * @brief Remote_ResetChassisRamp：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static void Remote_ResetChassisRamp(void)
{
    remote_chassis_v_cmd = 0.0f;
    remote_chassis_w_cmd = 0.0f;
    remote_chassis_ramp_tick = HAL_GetTick();
    remote_chassis_ramp_initialized = 0U;
}

/**
 * @brief Remote_SlewToward：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static float Remote_SlewToward(float current, float target, float max_delta)
{
    if (current < target) {
        current += max_delta;
        return (current > target) ? target : current;
    }

    if (current > target) {
        current -= max_delta;
        return (current < target) ? target : current;
    }

    return target;
}

/**
 * @brief Remote_ApplyChassisRamp：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
/* 每次调用有独立请求号，但时间始终使用真实 SBUS 帧时刻；缓存重放不会伪造新鲜度。 */
static RobotCommandContext Remote_CommandContext(void)
{
    static uint32_t request_id;
    RobotCommandContext context = {ROBOT_SOURCE_REMOTE, ++request_id, sbus_last_valid_tick};
    return context;
}

static void Remote_ApplyChassisRamp(float target_v, float target_w)
{
    uint32_t now = HAL_GetTick();
    uint32_t elapsed_ms;
    float elapsed_s;

    if (remote_chassis_ramp_initialized == 0U) {
        remote_chassis_ramp_tick = now;
        remote_chassis_ramp_initialized = 1U;
    }

    elapsed_ms = now - remote_chassis_ramp_tick;
    if (elapsed_ms > REMOTE_CHASSIS_RAMP_MAX_DT_MS) {
        elapsed_ms = REMOTE_CHASSIS_RAMP_MAX_DT_MS;
    }
    remote_chassis_ramp_tick = now;

    elapsed_s = ((float)elapsed_ms) / 1000.0f;
    remote_chassis_v_cmd = Remote_SlewToward(remote_chassis_v_cmd,
                                              target_v,
                                              REMOTE_CHASSIS_LINEAR_SLEW_MPS2 * elapsed_s);
    remote_chassis_w_cmd = Remote_SlewToward(remote_chassis_w_cmd,
                                              target_w,
                                              REMOTE_CHASSIS_ANGULAR_SLEW_RADPS2 * elapsed_s);

    if ((remote_chassis_v_cmd > -0.0001f && remote_chassis_v_cmd < 0.0001f) &&
        (remote_chassis_w_cmd > -0.0001f && remote_chassis_w_cmd < 0.0001f)) {
        remote_chassis_v_cmd = 0.0f;
        remote_chassis_w_cmd = 0.0f;
        Motor_Stop();
        return;
    }

    RobotCommandContext context = Remote_CommandContext();
    if (Robot_SetChassisTwist(&context, remote_chassis_v_cmd,
                             remote_chassis_w_cmd, true) != ROBOT_OK) {
        Motor_Stop();
    }
}

/**
 * @brief Remote_StopAll：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static void Remote_StopAll(void)
{
    /*
     * 只停止仍由遥控器拥有的执行器域。若 ROS2 正在控制底盘而遥控器只操作
     * 探头，遥控失联不能误停底盘。
     */
    if (ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS) == CONTROL_AUTH_REMOTE) {
        Remote_ResetChassisRamp();
        Motor_Stop();
    }
    if (ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_PROBE) == CONTROL_AUTH_REMOTE) {
        ProbeLiftMotor_StopAll();
    }
}

/** @brief 判断所有会产生运动的遥控通道是否都位于中位死区。 */
static bool Remote_MotionChannelsNeutral(void)
{
    const uint8_t motion_channels[] = {0U, 1U, 2U, 3U, SBUS_FIXED_SPEED_CHANNEL_INDEX};

    for (uint8_t i = 0U; i < (uint8_t)(sizeof(motion_channels) / sizeof(motion_channels[0])); i++) {
        uint16_t value = SBUS_thoroughfare[motion_channels[i]];
        if ((value < SBUS_CENTER_MIN) || (value > SBUS_CENTER_MAX)) {
            return false;
        }
    }
    return true;
}

/** @brief 将当前和历史 SBUS 通道强制回中，彻底清除失联前的运动命令。 */
static void Remote_ForceChannelsNeutral(void)
{
    for (uint8_t i = 0U; i < SBUS_CHANNEL_NUM; i++) {
        SBUS_thoroughfare[i] = 1500U;
        sbus_last_valid_channels[i] = 1500U;
    }
}

/**
 * @brief 处理 SBUS 丢帧、接收机 failsafe 或有效帧超时。
 * @param detail SBUS 标志字；无新帧超时时传 0。
 * @param now 当前 HAL 毫秒 Tick。
 * @note 必须先停止遥控实际拥有的执行器，再释放控制权；顺序不可交换。
 */
static void Remote_HandleSignalLoss(uint16_t detail, uint32_t now)
{
    if (ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS) == CONTROL_AUTH_REMOTE)
        sbus_lost_remote_domains |= 1U;
    if (ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_PROBE) == CONTROL_AUTH_REMOTE)
        sbus_lost_remote_domains |= 2U;
    Remote_StopAll();
    ControlAuthority_Release(CONTROL_AUTH_REMOTE);
    ControlAuthority_ReleaseAllDomains(CONTROL_AUTH_REMOTE);
    Remote_ResetChassisRamp();
    Remote_ForceChannelsNeutral();

    sbus_remote_online = 0U;
    sbus_rearm_required = 1U;
    sbus_neutral_frame_count = 0U;
    Remote_ResetReturnConfirmation();
    sbus_invalid_count = 0U;
    RobotSafety_ReportFault(ROBOT_FAULT_REMOTE_TIMEOUT, detail, now);
}

/** @brief 仅在连续有效且运动通道回中时解除失联后的遥控接管锁。 */
static void Remote_UpdateRearmState(void)
{
    if (sbus_rearm_required == 0U) {
        return;
    }

    if (Remote_MotionChannelsNeutral()) {
        if (sbus_neutral_frame_count < SBUS_REARM_NEUTRAL_FRAMES) {
            sbus_neutral_frame_count++;
        }
        if (sbus_neutral_frame_count >= SBUS_REARM_NEUTRAL_FRAMES) {
            /* 连续回中只允许恢复遥控链路故障；不得顺带清除电机故障或急停。
             * Robot 仍会检查各轴新鲜反馈、实际停稳及停止事务完成。
             * 若主循环尚未完成停车，下一个有效回中帧继续尝试，不恢复旧动作。 */
            RobotFaultCode fault = RobotSafety_GetFaultCode();
            if (fault == ROBOT_FAULT_REMOTE_TIMEOUT || fault == ROBOT_FAULT_REMOTE_INVALID_FRAME) {
                RobotCommandContext context = Remote_CommandContext();
                if (Robot_ClearFault(&context) != ROBOT_OK) return;
            }
            if (RobotSafety_IsAlarmActive()) return;
            /* 恢复链路不等于交还 ROS；只能保留失联前已属遥控的域，不恢复旧速度。 */
            for (unsigned i = 0U; i < 2U; ++i) {
                if ((sbus_lost_remote_domains & (1U << i)) == 0U) continue;
                const ControlAuthorityDomain domain = i == 0U ? CONTROL_DOMAIN_CHASSIS : CONTROL_DOMAIN_PROBE;
                const ControlAuthoritySource owner = ControlAuthority_GetDomainOwner(domain);
                if (owner != CONTROL_AUTH_NONE && owner != CONTROL_AUTH_REMOTE) return;
                if (!ControlAuthority_TryAcquireDomain(domain, CONTROL_AUTH_REMOTE, HAL_GetTick())) return;
            }
            sbus_lost_remote_domains = 0U;
            sbus_rearm_required = 0U;
        }
    } else {
        sbus_neutral_frame_count = 0U;
    }
}

/** @brief 失联、坏帧或重初始化时撤销交还边沿和连续回中证据。 */
static void Remote_ResetReturnConfirmation(void)
{
    sbus_return_neutral_count = 0U;
    sbus_return_low_seen = sbus_return_last_high = sbus_return_sample_valid = 0U;
}

/**
 * @brief 仅处理新的有效 SBUS 帧：回中只停车，CH11 低→高才申请交还。
 * @details 需 CH1～CH5 连续回中至少 500ms 且至少5帧、在线、无重接管锁、
 * 无安全故障，底盘编码器新鲜且实际停稳。失败边沿立即消费，不能保持高位等待恢复。
 * CH11 不发送运动命令、不清故障、不使能电机；成功后还需上位机人工启动循迹。
 */
static void Remote_UpdateReturnConfirmation(void)
{
    const uint32_t now = HAL_GetTick();
    const uint16_t ch11 = SBUS_thoroughfare[SBUS_AUTO_RETURN_CHANNEL_INDEX];
    const uint8_t high = ch11 > SBUS_HIGH_THRESHOLD;
    if (sbus_remote_online == 0U || sbus_rearm_required != 0U ||
        (uint32_t)(now - sbus_last_valid_tick) > SBUS_LOST_TIMEOUT_MS) {
        Remote_ResetReturnConfirmation();
        return;
    }
    if (sbus_return_sample_valid != 0U &&
        (uint32_t)(now - sbus_return_sample_tick) > SBUS_LOST_TIMEOUT_MS) {
        Remote_ResetReturnConfirmation();
    }
    sbus_return_sample_valid = 1U;
    sbus_return_sample_tick = now;
    const uint8_t chassis_remote =
        ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS) == CONTROL_AUTH_REMOTE;
    const uint8_t probe_remote =
        ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_PROBE) == CONTROL_AUTH_REMOTE;
    if (chassis_remote == 0U && probe_remote == 0U) {
        sbus_return_neutral_count = sbus_return_low_seen = 0U;
        sbus_return_last_high = high;
        return;
    }
    if (Remote_MotionChannelsNeutral()) {
        if (sbus_return_neutral_count == 0U) sbus_return_neutral_since = now;
        if (sbus_return_neutral_count < SBUS_RETURN_NEUTRAL_FRAMES) ++sbus_return_neutral_count;
        /* 回中立即停车，不能以速度斜坡未结束作为交还时的残留运动命令。 */
        Remote_StopAll();
    } else {
        sbus_return_neutral_count = 0U;
    }
    if (ch11 < SBUS_LOW_THRESHOLD) {
        sbus_return_low_seen = 1U;
        sbus_return_last_high = 0U;
        return;
    }
    if (high == 0U) return;
    const uint8_t requested = sbus_return_low_seen != 0U && sbus_return_last_high == 0U;
    sbus_return_last_high = 1U;
    sbus_return_low_seen = 0U; /* 无论成功与否，都不缓存本次人工确认。 */
    if (requested == 0U || sbus_return_neutral_count < SBUS_RETURN_NEUTRAL_FRAMES ||
        (uint32_t)(now - sbus_return_neutral_since) < SBUS_RETURN_NEUTRAL_HOLD_MS ||
        RobotSafety_IsAlarmActive()) return;
    if (chassis_remote != 0U && Robot_CheckChassisHandover() != ROBOT_OK) return;
    if (probe_remote != 0U && (ProbeLiftMotor_GetSignedDuty(probe_motor_1) != 0 ||
                             ProbeLiftMotor_GetSignedDuty(probe_motor_2) != 0)) return;
    Remote_StopAll();
    ControlAuthority_Release(CONTROL_AUTH_REMOTE);
    ControlAuthority_ReleaseAllDomains(CONTROL_AUTH_REMOTE);
    if (chassis_remote != 0U) ++remote_chassis_return_count;
    Remote_ResetReturnConfirmation();
}

/**
 * @brief 将一个 SBUS 遥控通道映射为指定探头电机的正转、反转或停止。
 * @param id 探头电机编号；当前只允许电机 1、2。
 * @param channel 已换算到约 874~2153 的 SBUS 通道值。
 * @details 大于 1650 正转，小于 1350 反转，中间死区停止；输出固定为 50% PWM。
 */
static int16_t Remote_ProbeDuty(uint16_t channel)
{
    /* 高位、低位分别对应两个机械方向；中位死区必须主动停止。 */
    if (channel > SBUS_HIGH_THRESHOLD) {
        return (int16_t)REMOTE_PROBE_MOTOR_DUTY;
    } else if (channel < SBUS_LOW_THRESHOLD) {
        return -(int16_t)REMOTE_PROBE_MOTOR_DUTY;
    }
    return 0;
}


/**
 * @brief Remote_Param_GetValue：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static uint16_t Remote_Param_GetValue(uint8_t id)
{
    /* 根据参数 ID 返回固件当前实际值，用于上位机读取和 ACK 回填。 */
    switch (id) {
        case PARAM_ID_CHASSIS_SPEED_MMPS:
            return Chassis_Motor_Get_ManualSpeedMmps();
        case PARAM_ID_CHASSIS_ANGULAR_MRADPS:
            return Chassis_Motor_Get_ManualAngularSpeedMradps();
        case PARAM_ID_CHASSIS_MODEL:
            return Chassis_Motor_Get_Model();
        case PARAM_ID_CHASSIS_WHEEL_RADIUS_MM:
            return Chassis_Motor_Get_WheelRadiusMm();
        case PARAM_ID_CHASSIS_TRACK_WIDTH_MM:
            return Chassis_Motor_Get_TrackWidthMm();
        case PARAM_ID_TRACKED_TURN_RATIO_X1000:
            return Chassis_Motor_Get_TrackedTurnRatioX1000();
        default:
            return 0U;
    }
}

/**
 * @brief Remote_Param_SetValue：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static void Remote_Param_SetValue(uint8_t id, uint16_t value)
{
    /* A5 旧协议没有错误码；拒绝修改时 ACK 返回未改变的实际值，主机必须比对。 */
    RobotStatus status;
    if (id == PARAM_ID_CHASSIS_MODEL) {
        RobotCommandContext context = {ROBOT_SOURCE_ROS2, 0U, HAL_GetTick()};
        (void)Robot_ConfigureChassis(&context, value);
        return;
    }
    if ((id == PARAM_ID_CHASSIS_WHEEL_RADIUS_MM || id == PARAM_ID_CHASSIS_TRACK_WIDTH_MM ||
         id == PARAM_ID_TRACKED_TURN_RATIO_X1000) &&
        (Robot_GetStatus(&status) != ROBOT_OK || status.active ||
         ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS) != CONTROL_AUTH_NONE))
        return;
    /* 参数设置入口。每个被设置的模块内部还会再次限幅。 */
    switch (id) {
        case PARAM_ID_CHASSIS_SPEED_MMPS:
            Chassis_Motor_Set_ManualSpeedMmps(value);
            break;
        case PARAM_ID_CHASSIS_ANGULAR_MRADPS:
            Chassis_Motor_Set_ManualAngularSpeedMradps(value);
            break;
        case PARAM_ID_CHASSIS_WHEEL_RADIUS_MM:
            Chassis_Motor_Set_WheelRadiusMm(value);
            break;
        case PARAM_ID_CHASSIS_TRACK_WIDTH_MM:
            Chassis_Motor_Set_TrackWidthMm(value);
            break;
        case PARAM_ID_TRACKED_TURN_RATIO_X1000:
            Chassis_Motor_Set_TrackedTurnRatioX1000(value);
            break;
        default:
            break;
    }
}

/**
 * @brief Remote_Param_SendAck：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static void Remote_Param_SendAck(uint8_t id, uint16_t value)
{
    /*
     * 参数 ACK 帧格式：
     * A5 5A 81 id value_L value_H crc_L crc_H
     */
    uint8_t tx_frame[PARAM_FRAME_LEN];

    tx_frame[0] = PARAM_FRAME_HEAD1;
    tx_frame[1] = PARAM_FRAME_HEAD2;
    tx_frame[2] = PARAM_CMD_ACK;
    tx_frame[3] = id;
    tx_frame[4] = (uint8_t)value;
    tx_frame[5] = (uint8_t)(value >> 8);
    uint16_t crc = Ros2Protocol_Crc16(tx_frame, 6);
    tx_frame[6] = (uint8_t)crc;
    tx_frame[7] = (uint8_t)(crc >> 8);

    /* UART1 参数 ACK 很短，只在主循环发送，不放到接收中断里。 */
    (void)Ros2Control_QueueTx(tx_frame, (uint8_t)sizeof(tx_frame));
}

/**
 * @brief Remote_ProcessParamFrame：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static void Remote_ProcessParamFrame(const uint8_t *frame)
{
    /*
     * 主循环处理参数帧：
     * - 校验帧头和 CRC；
     * - SET 帧先写入参数；
     * - GET/SET 都会返回 ACK，并返回限幅后的实际值。
     */
    if ((frame[0] != PARAM_FRAME_HEAD1) || (frame[1] != PARAM_FRAME_HEAD2)) {
        return;
    }

    uint16_t rx_crc = (uint16_t)frame[6] | ((uint16_t)frame[7] << 8);
    if (rx_crc != Ros2Protocol_Crc16(frame, 6)) {
        return;
    }

    uint8_t cmd = frame[2];
    uint8_t id = frame[3];
    uint16_t value = (uint16_t)frame[4] | ((uint16_t)frame[5] << 8);

    if (cmd == PARAM_CMD_SET) {
        Remote_Param_SetValue(id, value);
    } else if (cmd != PARAM_CMD_GET) {
        return;
    }

    Remote_Param_SendAck(id, Remote_Param_GetValue(id));
}

/**
 * @brief Remote_SbusValid：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static uint8_t Remote_SbusValid(void)
{
    /* 检查 CH1～CH8 和人工交还开关 CH11 的有效范围。 */
    for (uint8_t i = 0; i <= 7U; i++) {
        if (Sbus_Channel_Valid(i) == 0U) {
            return 0;
        }
    }
    return Sbus_Channel_Valid(SBUS_AUTO_RETURN_CHANNEL_INDEX);
}

/**
 * @brief Remote_ProcessChassisSpeed：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static void Remote_ProcessChassisSpeed(void)
{
    float wheel_speed_rad_s;
    uint16_t wheel_speed_mmps;

    if (SBUS_thoroughfare[7] < SBUS_LOW_THRESHOLD) {
        wheel_speed_rad_s = 1.0f;
    } else if (SBUS_thoroughfare[7] > SBUS_HIGH_THRESHOLD) {
        wheel_speed_rad_s = 3.0f;
    } else {
        wheel_speed_rad_s = 2.0f;
    }

    wheel_speed_mmps = (uint16_t)(wheel_speed_rad_s * (float)Chassis_Motor_Get_WheelRadiusMm() + 0.5f);
    Chassis_Motor_Set_ManualSpeedMmps(wheel_speed_mmps);
}

/**
 * @brief Remote_ProcessChassis：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static void Remote_ProcessChassis(void)
{
    RobotCommandContext context = Remote_CommandContext();
    if (Robot_CanCommand(&context, VEHICLE_MODULE_CHASSIS) != ROBOT_OK) {
        Remote_ResetChassisRamp();
        Motor_Stop();
        return;
    }
    float target_v = 0.0f;
    float target_w = 0.0f;
    float manual_speed_mps = ((float)Chassis_Motor_Get_ManualSpeedMmps()) / 1000.0f;
    float manual_angular_speed_radps =
        ((float)Chassis_Motor_Get_ManualAngularSpeedMradps()) / 1000.0f;
    float steering_sign = 0.0f;
    float drive_sign = 0.0f;
    float fixed_speed_sign = 0.0f;

    /* CH7：高位使能底盘电机，低位失能并停车，中位保持当前使能状态。 */
    if (SBUS_thoroughfare[6] > SBUS_HIGH_THRESHOLD) {
        Chassis_Motor_Enable();
    } else if (SBUS_thoroughfare[6] < SBUS_LOW_THRESHOLD) {
        Remote_ResetChassisRamp();
        Chassis_Motor_Disable();
        return;
    }

    if (Chassis_Motor_Is_Enabled() == 0) {
        Remote_ResetChassisRamp();
        Motor_Stop();
        return;
    }

    /* CH1 生成转向方向，CH2 生成行驶方向。 */
    if (SBUS_thoroughfare[0] < SBUS_LOW_THRESHOLD) {
        steering_sign = -1.0f;
    } else if (SBUS_thoroughfare[0] > SBUS_HIGH_THRESHOLD) {
        steering_sign = 1.0f;
    }

    if (SBUS_thoroughfare[1] < SBUS_LOW_THRESHOLD) {
        drive_sign = -1.0f;
    } else if (SBUS_thoroughfare[1] > SBUS_HIGH_THRESHOLD) {
        drive_sign = 1.0f;
    }

    /*
     * CH5 三段式持续行驶模式：高位前进、低位后退、中位退出。
     * 速度直接使用 CH8 选择的低/中/高档（车轮输出轴 1/2/3rad/s），
     * 因此 CH5 与 CH2 共用同一个速度挡位，不再保留固定 2rad/s 特例。
     */
    if (SBUS_thoroughfare[SBUS_FIXED_SPEED_CHANNEL_INDEX] < SBUS_LOW_THRESHOLD) {
        fixed_speed_sign = -1.0f;
    } else if (SBUS_thoroughfare[SBUS_FIXED_SPEED_CHANNEL_INDEX] > SBUS_HIGH_THRESHOLD) {
        fixed_speed_sign = 1.0f;
    }

    /*
     * 与 mag_ctrl_20260927 Keil 工程保持一致：CH1 优先于 CH2。
     * CH1 一旦离开死区，车体中心线速度立即置零，左右轮等速反向，
     * 执行原地转向；即使 CH2 同时有输入，也不混合成弧线转向。
     * 转向不经过线速度斜坡，避免由前后运动切换时出现短暂单侧转向。
     */
    if (steering_sign != 0.0f) {
        Remote_ResetChassisRamp();
        if (Robot_SetChassisTwist(&context, 0.0f,
                steering_sign * manual_angular_speed_radps, true) != ROBOT_OK) {
            Motor_Stop();
        }
        return;
    }

    /*
     * CH1 回中后，CH5 高/低位优先输出 CH8 当前挡位的持续速度；
     * CH5 回中即退出该模式，恢复原来的 CH2 前后控制。
     */
    if (fixed_speed_sign != 0.0f) {
        target_v = fixed_speed_sign * manual_speed_mps;
    } else {
        target_v = drive_sign * manual_speed_mps;
    }
    target_w = 0.0f;

    /* CH2 和 CH5 前后运动均经过速度斜坡，切换或回中时平滑改变速度。 */
    Remote_ApplyChassisRamp(target_v, target_w);
}


/**
 * @brief Sbus_Remote_Init：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void Sbus_Remote_Init(void)
{
    for (uint8_t i = 0; i < SBUS_CHANNEL_NUM; i++) {
        SBUS_thoroughfare[i] = SBUS_CENTER_MIN + ((SBUS_CENTER_MAX - SBUS_CENTER_MIN) / 2U);
        sbus_last_valid_channels[i] = SBUS_thoroughfare[i];
    }
    Sbus_Remote_ResetRxState();
    sbus_frame_ready = 0;
    param_frame_ready = 0;
    Remote_Param_ResetRxState();
    Ros2Control_ResetRx();
    sbus_remote_online = 0U;
    /* 上电默认锁住遥控输出，确认连续回中后才允许首次接管。 */
    sbus_rearm_required = 1U;
    sbus_neutral_frame_count = 0U;
    Remote_ResetReturnConfirmation();
    sbus_invalid_count = 0U;
    sbus_lost_remote_domains = 0U;
    sbus_last_valid_tick = HAL_GetTick();
    host_binary_last_byte_tick = HAL_GetTick();
    /* UART5: PD2 RX，100 kbit/s、8E2、标准反相 SBUS，只接收人工遥控器。 */
    HAL_UART_Receive_IT(&huart5, &sbus_rx_byte, 1);

    /* UART1：A5 参数帧与 B5 ros2_control 二进制协议。 */
    HAL_UART_Receive_IT(&huart1, &host_rx_byte, 1);
}

/**
 * @brief Sbus_Remote_Task：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void Sbus_Remote_Task(void)
{
    /*
     * 主循环任务：
     * 1. 先处理参数帧，保证上位机参数设置能尽快 ACK；
     * 2. 再处理 SBUS 控制帧；
     * 3. 没有新 SBUS 帧时，也用最后一帧数据持续推进状态机。
     */
    uint8_t frame_copy[SBUS_FRAME_LEN];
    uint8_t param_copy[PARAM_FRAME_LEN];
    uint32_t now = HAL_GetTick();

    if (((param_rx_init != 0U) ||
         (Ros2Control_IsRxInProgress() != 0U)) &&
        ((now - host_binary_last_byte_tick) > HOST_BINARY_FRAME_TIMEOUT_MS)) {
        __disable_irq();
        Sbus_Remote_ResetHostRxState();
        __enable_irq();
    }

    if (param_frame_ready != 0) {
        __disable_irq();
        for (uint8_t i = 0; i < PARAM_FRAME_LEN; i++) {
            param_copy[i] = param_frame[i];
        }
        param_frame_ready = 0;
        __enable_irq();

        Remote_ProcessParamFrame(param_copy);
    }

    if (sbus_frame_ready != 0U) {
        uint8_t signal_loss_flags;
        uint32_t received_tick;

        __disable_irq();
        for (uint8_t i = 0U; i < SBUS_FRAME_LEN; i++) {
            frame_copy[i] = sbus_frame[i];
        }
        received_tick = sbus_frame_received_tick;
        sbus_frame_ready = 0U;
        __enable_irq();

        /*
         * 接收机可能在遥控器关机后继续周期发送 SBUS failsafe 帧。
         * 必须先检查标志位；否则其中的 CH5/CH11 预置值会被误当成人工命令。
         */
        signal_loss_flags = frame_copy[SBUS_FLAGS_BYTE_INDEX] & SBUS_SIGNAL_LOSS_MASK;
        if (signal_loss_flags != 0U) {
            Remote_HandleSignalLoss((uint16_t)signal_loss_flags, now);
            return;
        }

        if ((uint32_t)(now - received_tick) > SBUS_LOST_TIMEOUT_MS) {
            Remote_HandleSignalLoss(0U, now);
            return;
        }

        Sbus_Data_Count(frame_copy);
        sbus_last_valid_tick = received_tick;
        sbus_remote_online = 1U;
        if (Remote_SbusValid()) {
            Remote_UpdateRearmState();
            Remote_UpdateReturnConfirmation();
        } else {
            Remote_ResetReturnConfirmation();
        }
    }

    /*
     * 先于 CH11 和人工接管逻辑检查超时，禁止最后一帧的 CH5/摇杆值在
     * 超时临界点再次取得控制权。200ms 内没有有效帧便立即停车并锁住重接管。
     */
    if ((sbus_remote_online != 0U) &&
        ((now - sbus_last_valid_tick) > SBUS_LOST_TIMEOUT_MS)) {
        Remote_HandleSignalLoss(0U, now);
        return;
    }

    /*
     * CH11 人工交还只在上面的新有效帧分支执行；持续高位不妨碍人工再次接管。
     */

    /*
     * 【安全特性：人工强制接管】
     * CH1/CH2/CH5 或 CH3/CH4 的显著动作表示人工接管意图。
     * 此时尝试获取动作所对应的控制域；
     * 如果之前系统正在由 ROS2 控制，这里抢占成功后会触发接管回调，
     * 主动截停自动流程，确保不会出现人机对抗。
     */
    if ((sbus_remote_online != 0U) &&
        (sbus_rearm_required == 0U) &&
        MC6RE_IsTakeoverRequested()) {
        const uint8_t chassis_takeover = MC6RE_IsChassisTakeoverRequested() ? 1U : 0U;
        const uint8_t probe_takeover = MC6RE_IsProbeTakeoverRequested() ? 1U : 0U;
        const uint8_t chassis_was_ros2 =
            (ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS) ==
             CONTROL_AUTH_ROS2_CHASSIS) ? 1U : 0U;
        uint8_t chassis_acquired = 0U;

        if (chassis_takeover != 0U) {
            chassis_acquired = ControlAuthority_TryAcquireDomain(
                CONTROL_DOMAIN_CHASSIS, CONTROL_AUTH_REMOTE, now) ? 1U : 0U;
        }
        if (probe_takeover != 0U && Robot_IsModuleEnabled(VEHICLE_MODULE_PROBE)) {
            (void)ControlAuthority_TryAcquireDomain(
                CONTROL_DOMAIN_PROBE, CONTROL_AUTH_REMOTE, now);
        }

        /* 只有底盘域真正由 ROS2 切换到遥控时才清理 ROS2 底盘命令。 */
        if ((chassis_acquired != 0U) && (chassis_was_ros2 != 0U)) {
            RobotCommandContext context = Remote_CommandContext();
            (void)Robot_Stop(&context, VEHICLE_MODULE_BIT(VEHICLE_MODULE_CHASSIS), false);
            Remote_ResetChassisRamp();
            Ros2Control_OnManualTakeover();
        }
    }

    /* 只有失联锁已由连续回中帧解除，才允许执行遥控命令。 */
    if ((sbus_remote_online != 0U) && (sbus_rearm_required == 0U)) {
        if (ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS) == CONTROL_AUTH_REMOTE) {
            ControlAuthority_TouchDomain(CONTROL_DOMAIN_CHASSIS, CONTROL_AUTH_REMOTE, now);
        }
        if (ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_PROBE) == CONTROL_AUTH_REMOTE) {
            ControlAuthority_TouchDomain(CONTROL_DOMAIN_PROBE, CONTROL_AUTH_REMOTE, now);
        }
        MC6RE();
    }
}

/**
************************************************************************
* @brief:       Sbus_Data_Count: 解析 25 字节 SBUS 格式数据帧
* @param:       buf: 以 0x0F 开头、0x00 结尾的 SBUS 数据帧
* @retval:      void
* @details:     按 SBUS 11bit 打包格式解析出 16 路通道值。
************************************************************************
**/
void Sbus_Data_Count(volatile uint8_t *buf)
{
    uint16_t raw[12];

    /* 未使用通道保持中位，避免空通道被误判为人工操作。 */
    for (uint8_t i = 0U; i < SBUS_CHANNEL_NUM; i++) {
        SBUS_thoroughfare[i] = 1500U;
    }

    raw[0]  = ((uint16_t)buf[1]       | ((uint16_t)buf[2]  << 8)) & 0x07FFU;
    raw[1]  = (((uint16_t)buf[2] >> 3) | ((uint16_t)buf[3]  << 5)) & 0x07FFU;
    raw[2]  = (((uint16_t)buf[3] >> 6) | ((uint16_t)buf[4]  << 2) | ((uint16_t)buf[5]  << 10)) & 0x07FFU;
    raw[3]  = (((uint16_t)buf[5] >> 1) | ((uint16_t)buf[6]  << 7)) & 0x07FFU;
    raw[4]  = (((uint16_t)buf[6] >> 4) | ((uint16_t)buf[7]  << 4)) & 0x07FFU;
    raw[5]  = (((uint16_t)buf[7] >> 7) | ((uint16_t)buf[8]  << 1) | ((uint16_t)buf[9]  << 9)) & 0x07FFU;
    raw[6]  = (((uint16_t)buf[9] >> 2) | ((uint16_t)buf[10] << 6)) & 0x07FFU;
    raw[7]  = (((uint16_t)buf[10] >> 5) | ((uint16_t)buf[11] << 3)) & 0x07FFU;
    raw[8]  = ((uint16_t)buf[12]      | ((uint16_t)buf[13] << 8)) & 0x07FFU;
    raw[9]  = (((uint16_t)buf[13] >> 3) | ((uint16_t)buf[14] << 5)) & 0x07FFU;
    raw[10] = (((uint16_t)buf[14] >> 6) | ((uint16_t)buf[15] << 2) | ((uint16_t)buf[16] << 10)) & 0x07FFU;
    raw[11] = (((uint16_t)buf[16] >> 1) | ((uint16_t)buf[17] << 7)) & 0x07FFU;

    /* 与 mag_ctrl_20260721 一致：raw * 5 / 8 + 874，中心值约为 1500。 */
    for (uint8_t i = 0U; i < 12U; i++) {
        SBUS_thoroughfare[i] = (uint16_t)(((uint32_t)raw[i] * 5U) / 8U + 874U);
    }
}

/**
 * @brief MC6RE_ChannelMoved：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static bool MC6RE_ChannelMoved(uint8_t index)
{
    return (SBUS_thoroughfare[index] < SBUS_LOW_THRESHOLD) ||
           (SBUS_thoroughfare[index] > SBUS_HIGH_THRESHOLD);
}

/**
 * @brief 检查遥控器通道是否发生偏离中位的显著移动，用以判断是否有“人工接管”请求
 * @return true 检测到了人工动作，false 遥控器处于自然回中状态
 */
static bool MC6RE_IsChassisTakeoverRequested(void)
{
    /* CH1/CH2 驾驶或 CH5 定速动作表示底盘接管；CH8 仅选择速度挡位。 */
    return (MC6RE_ChannelMoved(0U) != false) ||
           (MC6RE_ChannelMoved(1U) != false) ||
           (MC6RE_ChannelMoved(SBUS_FIXED_SPEED_CHANNEL_INDEX) != false);
}

/** @brief CH3/CH4 任一路动作时，只请求探头域的人工接管。 */
static bool MC6RE_IsProbeTakeoverRequested(void)
{
    return (MC6RE_ChannelMoved(2U) != false) ||
           (MC6RE_ChannelMoved(3U) != false);
}

bool MC6RE_IsTakeoverRequested(void)
{
    return MC6RE_IsChassisTakeoverRequested() || MC6RE_IsProbeTakeoverRequested();
}

/**
************************************************************************
* @brief:       MC6RE: 遥控器控制任务
* @param:       void
* @retval:      void
 * @details:     CH3 控制探头电机 1，CH4 控制探头电机 2；两路均回中停止。
 *               遥控失联或连续坏帧时，Remote_StopAll() 同时停止底盘和探头电机。
************************************************************************
**/
void MC6RE(void)
{
    if (Remote_SbusValid() == 0U) {
        if (sbus_invalid_count < SBUS_INVALID_FRAME_LIMIT) {
            sbus_invalid_count++;
        }

        if (sbus_invalid_count >= SBUS_INVALID_FRAME_LIMIT) {
            if (ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS) == CONTROL_AUTH_REMOTE)
                sbus_lost_remote_domains |= 1U;
            if (ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_PROBE) == CONTROL_AUTH_REMOTE)
                sbus_lost_remote_domains |= 2U;
            RobotSafety_ReportFault(ROBOT_FAULT_REMOTE_INVALID_FRAME,
                                    sbus_invalid_count, HAL_GetTick());
            Remote_StopAll();
            ControlAuthority_Release(CONTROL_AUTH_REMOTE);
            ControlAuthority_ReleaseAllDomains(CONTROL_AUTH_REMOTE);
            sbus_rearm_required = 1U;
            sbus_neutral_frame_count = 0U;
            Remote_ResetReturnConfirmation();
            Remote_ForceChannelsNeutral();
            return;
        }

        /* 无线串口偶发坏帧时，沿用上一帧有效数据，避免扫查轴被瞬间停机。 */
        for (uint8_t i = 0; i < SBUS_CHANNEL_NUM; i++) {
            SBUS_thoroughfare[i] = sbus_last_valid_channels[i];
        }
    } else {
        sbus_invalid_count = 0;
        for (uint8_t i = 0; i < SBUS_CHANNEL_NUM; i++) {
            sbus_last_valid_channels[i] = SBUS_thoroughfare[i];
        }
    }

    if (ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS) == CONTROL_AUTH_REMOTE) {
        Remote_ProcessChassisSpeed();
        Remote_ProcessChassis();
    }

    if (ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_PROBE) == CONTROL_AUTH_REMOTE) {
        /* 遥控器仍使用固定占空比：CH3 控制探头1，CH4 控制探头2。 */
        RobotCommandContext context = Remote_CommandContext();
        const int16_t duty[2] = {Remote_ProbeDuty(SBUS_thoroughfare[2]),
                                 Remote_ProbeDuty(SBUS_thoroughfare[3])};
        if (Robot_SetProbeDuty(&context, duty) != ROBOT_OK) ProbeLiftMotor_StopAll();
    }
}


/**
 * @brief HAL_UART_RxCpltCallback：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3) {
        Robot_OnUartRxComplete(huart);
        return;
    }
    if (huart->Instance == UART5) {
        if (sbus_init == 0U) {
            /* 当前接收的是单字节帧头。 */
            Sbus_Remote_SbusRxByte(sbus_rx_byte);
            if (sbus_init == 0U) {
                HAL_UART_Receive_IT(&huart5, &sbus_rx_byte, 1);
            }
        } else {
            /* 当前接收的是帧头之后的 24 字节数据。 */
            if (sbus_frame_ready == 0U) {
                for (uint8_t i = 0U; i < SBUS_FRAME_LEN; i++) {
                    sbus_frame[i] = sbus_data[i];
                }
                sbus_frame_received_tick = HAL_GetTick();
                sbus_frame_ready = 1U;
            }
            Sbus_Remote_ResetRxState();
            HAL_UART_Receive_IT(&huart5, &sbus_rx_byte, 1);
        }
    } else if (huart->Instance == USART1) {
        Sbus_Remote_HostRxByte(host_rx_byte);
        HAL_UART_Receive_IT(&huart1, &host_rx_byte, 1);
    }
}

/**
 * @brief HAL_UART_ErrorCallback：SBUS 遥控和 A5 参数协议层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3) {
        Robot_OnUartTxComplete(huart);
        return;
    }
    if (huart->Instance == USART1) {
        Ros2Control_OnTxComplete();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3) {
        Robot_OnUartError(huart);
        return;
    }
    if (huart->Instance == UART5) {
        Sbus_Remote_ResetRxState();
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        HAL_UART_AbortReceive(huart);
        HAL_UART_Receive_IT(&huart5, &sbus_rx_byte, 1);
    } else if (huart->Instance == USART1) {
        Sbus_Remote_ResetHostRxState();
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        HAL_UART_AbortReceive(huart);
        HAL_UART_Receive_IT(&huart1, &host_rx_byte, 1);
    }
}
