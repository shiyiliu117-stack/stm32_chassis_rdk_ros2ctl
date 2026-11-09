/*
 * ==============================================================================
 * @file    chassis_motor.c
 * @brief   底盘运动学控制与电机驱动层
 *
 *          底盘电机层职责：
 *          1. 初始化 FDCAN1 和 DM3520 驱动的底盘电机；
 *          2. 把“前进/后退/转向”等底盘动作转换为四个轮子的线速度；
 *          3. 将轮子线速度(m/s)转换成达妙速度模式需要的目标转速(rad/s)；
 *          4. 在 TIM3 的 1ms 中断中周期发送四个电机速度命令；
 *          5. 保留一套开环恒速的相对位移/旋转状态机供通用调用。
 *
 *          本文件只负责底盘轮式/履带达妙电机。
 * ==============================================================================
 */
#include "drivers/chassis/chassis_motor.h"

#include "bsp/bsp_fdcan.h"
#include "drivers/chassis/dm_motor_ctrl.h"
#include "drivers/chassis/dm_motor_drv.h"
#include "fdcan.h"
#include "tim.h"

/* 声明内部静态辅助函数 */
static void chassis_set_wheel_speed(float m1_mps, float m2_mps, float m3_mps, float m4_mps);
static void chassis_set_side_speed(float left_mps, float right_mps);
static uint8_t chassis_configure_active_motors(void);
static void chassis_apply_model_geometry_defaults(uint8_t model);

/* 底盘使能状态。失能时 TIM3 仍然进中断，但不会继续下发速度命令。 */
static uint8_t chassis_motor_enabled = 0;
static uint8_t chassis_motor_initialized = 0;

/* 上位机可调的手动速度，单位 mm/s；实际控制前会换算为 m/s。 */
static uint16_t chassis_manual_speed_mmps = (uint16_t)(CHASSIS_MANUAL_LINEAR_SPEED_MPS * 1000.0f);
/* 上位机可调的原地转向角速度，单位 mrad/s；实际控制前会换算为 rad/s。 */
static uint16_t chassis_manual_angular_speed_mradps = (uint16_t)(CHASSIS_MANUAL_ANGULAR_SPEED_RADPS * 1000.0f);

/* 当前配置的底盘模型：四轮独立驱动或两轮履带驱动（通过参数 0x0B 配置） */
static uint8_t chassis_model = CHASSIS_MODEL_TRACKED_2WD;
static uint16_t chassis_wheel_radius_mm = CHASSIS_TRACKED_WHEEL_RADIUS_MM;
static float chassis_track_width_mm = (float)CHASSIS_TRACKED_TRACK_WIDTH_MM;
/* 两电机履带模式转向时，内侧速度/外侧速度（千分比）。 */
static uint16_t chassis_tracked_turn_ratio_x1000 = CHASSIS_TRACKED_TURN_RATIO_DEFAULT_X1000;

/** 
 * @brief 底盘短距离相对运动状态机的数据结构 
 */
typedef struct {
    uint8_t active;             /*!< 当前是否正在执行短距离动作 */
    uint8_t done;               /*!< 是否已经成功到达目标位置 */
    uint8_t failed;             /*!< 是否因为超时或其它原因失败 */
    float start_left_rad;       /*!< 动作开始时，左侧平均角度 */
    float start_right_rad;      /*!< 动作开始时，右侧平均角度 */
    float start_motor_rad[4];   /*!< 记录每个电机在动作开始时的绝对物理转角 */
    float target_left_rad;      /*!< 当前动作目标需要转过的相对角度(左) */
    float target_right_rad;     /*!< 当前动作目标需要转过的相对角度(右) */
    float speed_mmps;           /*!< 该次动作配置的匀速运行速度 */
    uint32_t start_tick;        /*!< 动作开始的时间戳，用于超时判断 */
    uint32_t timeout_ms;        /*!< 预计超时时间 */
} ChassisRelativeMoveState;

/**
 * @brief 短距离相对运动状态实例
 * 
 * 在速度模式下，给定速度匀速运行，并通过累计编码器变化量判断是否到达目标位置。
 * 这保持了整体速度控制环路的统一性，无需在电机驱动层面频繁切换为位置模式。
 */
static ChassisRelativeMoveState rel_move = {0};

/**
 * @brief 将电机的目标速度限幅在 VMAX 以内，保护硬件。
 */
static float chassis_limit_abs(float value, float limit)
{
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

/**
 * @brief 获取当前车型的有效轮半径（毫米）。
 */
static float chassis_get_effective_wheel_radius_mm(void)
{
    return (float)chassis_wheel_radius_mm;
}

/**
 * @brief 根据车型装载对应的机械几何默认值。
 * @note 后续仍可通过 A5 参数 0x0C/0x0D 在运行时微调。
 */
static void chassis_apply_model_geometry_defaults(uint8_t model)
{
    if (model == CHASSIS_MODEL_TRACKED_2WD) {
        chassis_wheel_radius_mm = CHASSIS_TRACKED_WHEEL_RADIUS_MM;
        chassis_track_width_mm = (float)CHASSIS_TRACKED_TRACK_WIDTH_MM;
    } else {
        chassis_wheel_radius_mm = CHASSIS_FOUR_WHEEL_RADIUS_MM;
        chassis_track_width_mm = (float)CHASSIS_FOUR_WHEEL_TRACK_WIDTH_MM;
    }
}

/**
 * @brief chassis_get_wheel_radius_m：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static float chassis_get_wheel_radius_m(void)
{
    return chassis_get_effective_wheel_radius_mm() / 1000.0f;
}

/**
 * @brief chassis_get_track_width_m：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 本函数只在当前源文件内部使用；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
static float chassis_get_track_width_m(void)
{
    return ((float)chassis_track_width_mm) / 1000.0f;
}

/**
 * @brief chassis_absf：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static float chassis_absf(float value)
{
    return (value < 0.0f) ? -value : value;
}

/**
 * @brief chassis_abs_i32：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 本函数只在当前源文件内部使用；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
static int32_t chassis_abs_i32(int32_t value)
{
    return (value < 0) ? -value : value;
}

/**
 * @brief chassis_round_to_i32：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static int32_t chassis_round_to_i32(float value)
{
    return (int32_t)((value >= 0.0f) ? (value + 0.5f) : (value - 0.5f));
}

/**
 * @brief 根据轮径和减速比，把轮端线速度(m/s)转换成电机输出轴转速(rad/s)
 */
static float chassis_linear_to_motor_rad_s(float wheel_linear_mps)
{
    return (wheel_linear_mps / chassis_get_wheel_radius_m()) *
           CHASSIS_EXTERNAL_REDUCTION_RATIO;
}

/**
 * @brief 把实际车轮目标角速度换算为驱动器 19.2 减速比坐标中的速度指令。
 * @note 仅两电机 1:50 车型需要放大；四电机车型比例为 1，不改变原有行为。
 */
static float chassis_wheel_to_driver_speed_rad_s(float wheel_speed_rad_s)
{
    const float feedback_scale = Chassis_Motor_Get_DriverToWheelKinematicScale();

    if (feedback_scale <= 0.0f) {
        return 0.0f;
    }
    return wheel_speed_rad_s / feedback_scale;
}

/**
 * @brief 获取对应电机的物理安装方向系数
 * @note Motor2/Motor4 在四轮和履带车上的安装方向不同，按车型分开补偿。
 */
static float chassis_get_motor_dir_sign(uint8_t index)
{
    if (chassis_model == CHASSIS_MODEL_TRACKED_2WD) {
        if (index == Motor2) return CHASSIS_TRACKED_MOTOR2_DIR_SIGN;
        if (index == Motor4) return CHASSIS_TRACKED_MOTOR4_DIR_SIGN;
        return 1.0f;
    }

    switch (index) {
        case Motor1: return CHASSIS_FOUR_WHEEL_MOTOR1_DIR_SIGN;
        case Motor2: return CHASSIS_FOUR_WHEEL_MOTOR2_DIR_SIGN;
        case Motor3: return CHASSIS_FOUR_WHEEL_MOTOR3_DIR_SIGN;
        case Motor4: return CHASSIS_FOUR_WHEEL_MOTOR4_DIR_SIGN;
        default:     return 1.0f;
    }
}

/**
 * @brief 返回当前车型在驱动器坐标中的指令硬限速。
 * @note 两电机的真实车轮速度会在限幅前先转换到驱动器旧 19.2 坐标。
 */
static float chassis_get_command_speed_limit_rad_s(void)
{
    return (chassis_model == CHASSIS_MODEL_TRACKED_2WD) ?
           CHASSIS_S3519_COMMAND_LIMIT_RAD_S :
           CHASSIS_S2325_COMMAND_LIMIT_RAD_S;
}

/**
 * @brief 给指定的电机设置转速 (rad/s)，自动完成方向符号转换并限幅
 */
static void chassis_set_motor_speed(uint8_t index, float speed_rad_s)
{
    /*
     * 对外参数始终是实际车轮角速度。两电机车型先乘 50/19.2，转换为
     * DM3520 固件使用的旧减速比坐标，再执行安装方向修正和驱动器侧限幅。
     */
    float motor_speed = chassis_wheel_to_driver_speed_rad_s(speed_rad_s) *
                        chassis_get_motor_dir_sign(index);
    motor[index].ctrl.vel_set = chassis_limit_abs(
        motor_speed, chassis_get_command_speed_limit_rad_s());
}

/** @brief 按当前车型配置所有活动电机；车型切换后也必须重新执行。 */
static uint8_t chassis_configure_active_motors(void)
{
    uint8_t speed_config_ok = 1U;
    uint8_t active_motors[4];
    uint8_t active_motor_count;

    if (chassis_model == CHASSIS_MODEL_TRACKED_2WD) {
        active_motors[0] = Motor2;
        active_motors[1] = Motor4;
        active_motor_count = 2U;
    } else {
        active_motors[0] = Motor1;
        active_motors[1] = Motor2;
        active_motors[2] = Motor3;
        active_motors[3] = Motor4;
        active_motor_count = 4U;
    }

    for (uint8_t index = 0U; index < active_motor_count; index++) {
        uint8_t i = active_motors[index];

        /* 记录当前车型的实际内置减速比；RID_GR 回读后会以驱动器真实值覆盖。 */
        motor[i].tmp.Gr = Chassis_Motor_Get_GearRatio();

        if (!dm_motor_configure_speed_limits(&motor[i])) {
            speed_config_ok = 0U;
        }

        /* 写入速度模式，仅修改驱动器 RAM。 */
        write_motor_data(motor[i].id, RID_CMODE, spd_mode, 0, 0, 0);
        HAL_Delay(20U);

#if DM_COMMISSIONING_SAVE_PARAMS
        save_motor_data(motor[i].id);
        HAL_Delay(40U);
#endif

#if DM_UV_DIAGNOSTIC_ENABLE
        (void)dm_motor_set_uv_protection(
            &motor[i], DM_UV_DIAGNOSTIC_THRESHOLD_V);
        HAL_Delay(20U);
#endif
    }

    return speed_config_ok;
}

/**
 * @brief 读取指定电机的物理累计转角（统一转换为车体向前的基准方向）
 */
static float chassis_get_physical_motor_position(uint8_t index)
{
    /*
     * 依赖驱动层解算好的多圈绝对位置 pos_multi_turn，
     * 并应用安装方向系数，这样左右轮在车辆前进时都能得到正向的位置增量。
     */
    return motor[index].para.pos_multi_turn *
           Chassis_Motor_Get_DriverToWheelKinematicScale() *
           chassis_get_motor_dir_sign(index);
}

/**
 * @brief 获取底盘左右两侧的平均累计转角
 * @note 兼容四轮模式（求平均）和两轮履带模式（只取有动力的那一轮）
 */
static void chassis_get_side_position(float *left_rad, float *right_rad)
{
    if (chassis_model == CHASSIS_MODEL_TRACKED_2WD) {
        *left_rad = chassis_get_physical_motor_position(Motor2);
        *right_rad = chassis_get_physical_motor_position(Motor4);
        return;
    }

    *left_rad = (chassis_get_physical_motor_position(Motor1) +
                 chassis_get_physical_motor_position(Motor2)) * 0.5f;
    *right_rad = (chassis_get_physical_motor_position(Motor3) +
                  chassis_get_physical_motor_position(Motor4)) * 0.5f;
}

/**
 * @brief chassis_clamp_relative_speed：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static float chassis_clamp_relative_speed(float speed_mmps)
{
    if (speed_mmps < CHASSIS_REL_MOVE_MIN_SPEED_MMPS) {
        return CHASSIS_REL_MOVE_MIN_SPEED_MMPS;
    }
    if (speed_mmps > CHASSIS_REL_MOVE_MAX_SPEED_MMPS) {
        return CHASSIS_REL_MOVE_MAX_SPEED_MMPS;
    }
    return speed_mmps;
}

/**
 * @brief 判断一侧的相对角度是否到达目标位置
 */
static uint8_t chassis_side_target_reached(float delta_rad, float target_rad, float tolerance_rad)
{
    /* 情况1：当前误差直接落在容差范围内 */
    float error = target_rad - delta_rad;
    if (chassis_absf(error) <= tolerance_rad) {
        return 1U;
    }

    /* 
     * 情况2：控制周期较长，导致正好越过目标。
     * 只要实际位移超越了目标位移，就认为到达。
     */
    if (target_rad > 0.0f) {
        return (delta_rad >= target_rad) ? 1U : 0U;
    }
    if (target_rad < 0.0f) {
        return (delta_rad <= target_rad) ? 1U : 0U;
    }
    return 1U;
}

/**
 * @brief 内部调用：发起相对移动任务，初始化起始状态与超时
 */
static uint8_t chassis_start_relative_side_move(float target_left_rad, float target_right_rad, float speed_mmps)
{
    float max_target_rad = chassis_absf(target_left_rad);
    float right_abs = chassis_absf(target_right_rad);
    float estimated_distance_mm;

    if (rel_move.active != 0U) {
        return 0U;
    }
    if (right_abs > max_target_rad) {
        max_target_rad = right_abs;
    }
    if (max_target_rad < 0.0001f) {
        return 0U;
    }

    speed_mmps = chassis_clamp_relative_speed(speed_mmps);
    chassis_get_side_position(&rel_move.start_left_rad, &rel_move.start_right_rad);
    rel_move.start_motor_rad[Motor1] = chassis_get_physical_motor_position(Motor1);
    rel_move.start_motor_rad[Motor2] = chassis_get_physical_motor_position(Motor2);
    rel_move.start_motor_rad[Motor3] = chassis_get_physical_motor_position(Motor3);
    rel_move.start_motor_rad[Motor4] = chassis_get_physical_motor_position(Motor4);
    rel_move.target_left_rad = target_left_rad;
    rel_move.target_right_rad = target_right_rad;
    rel_move.speed_mmps = speed_mmps;
    rel_move.start_tick = HAL_GetTick();

    /* 
     * 超时时间(ms)估算：最大转动距离 / 给定速度 + 3000ms 抖动/加速余量 
     */
    estimated_distance_mm = max_target_rad * chassis_get_effective_wheel_radius_mm();
    rel_move.timeout_ms = (uint32_t)((estimated_distance_mm * 1000.0f) / speed_mmps) +
                          CHASSIS_REL_MOVE_TIMEOUT_MARGIN_MS;
    if (rel_move.timeout_ms < 1000U) {
        rel_move.timeout_ms = 1000U;
    }

    rel_move.done = 0U;
    rel_move.failed = 0U;
    rel_move.active = 1U;
    Chassis_Motor_Enable();
    return 1U;
}

/**
 * @brief 按左/右侧目标线速度来整体下发指令
 */
static void chassis_set_side_speed(float left_mps, float right_mps)
{
    if (chassis_model == CHASSIS_MODEL_TRACKED_2WD) {
        chassis_set_motor_speed(Motor2, chassis_linear_to_motor_rad_s(left_mps));
        chassis_set_motor_speed(Motor4, chassis_linear_to_motor_rad_s(right_mps));
        return;
    }

    /* 四轮模式下，同侧前、后轮下发相同的速度 */
    chassis_set_wheel_speed(left_mps, left_mps, right_mps, right_mps);
}

/**
 * @brief chassis_set_wheel_speed：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static void chassis_set_wheel_speed(float m1_mps, float m2_mps, float m3_mps, float m4_mps)
{
    if (chassis_model == CHASSIS_MODEL_TRACKED_2WD) {
        chassis_set_side_speed(m2_mps, m4_mps);
        return;
    }

    chassis_set_motor_speed(Motor1, chassis_linear_to_motor_rad_s(m1_mps));
    chassis_set_motor_speed(Motor2, chassis_linear_to_motor_rad_s(m2_mps));
    chassis_set_motor_speed(Motor3, chassis_linear_to_motor_rad_s(m3_mps));
    chassis_set_motor_speed(Motor4, chassis_linear_to_motor_rad_s(m4_mps));
}

/**
 * @brief chassis_get_manual_speed_mps：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static float chassis_get_manual_speed_mps(void)
{
    return ((float)chassis_manual_speed_mmps) / 1000.0f;
}

/**
 * @brief chassis_get_manual_angular_speed_radps：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 本函数只在当前源文件内部使用；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
static float chassis_get_manual_angular_speed_radps(void)
{
    return ((float)chassis_manual_angular_speed_mradps) / 1000.0f;
}

/**
 * @brief Chassis_Motor_Init：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void Chassis_Motor_Init(void)
{
    uint8_t speed_config_ok;

    /* FDCAN1 使用经典 CAN，波特率 1 Mbps，用于与达妙底盘电机通信。 */
    bsp_fdcan_set_baud(&hfdcan1, CAN_CLASS, CAN_BR_1M);
    bsp_can_init();

    /* 初始化电机对象，初始速度给定保持为 0。 */
    dm_motor_init();
    HAL_Delay(10);

    speed_config_ok = chassis_configure_active_motors();

    /*
     * TIM3 必须独立于驱动器参数回读结果启动。
     * CH7 使能命令是一次性 CAN 帧，而速度命令依赖 TIM3 周期下发；此前
     * 参数校验失败会在启动 TIM3 前直接返回，造成“可以使能但不能运动”。
     * 校验失败时仍保持底盘失能，只有人工 CH7 或其他明确控制源使能后，
     * 定时器回调才会真正发送 Motor2/Motor4 的速度命令。
     */
    if (HAL_TIM_Base_Start_IT(&htim3) != HAL_OK) {
        Motor_Stop();
        return;
    }

    chassis_motor_initialized = 1U;

    if (speed_config_ok == 0U) {
        Motor_Stop();
        return;
    }

    Chassis_Motor_Enable();
    HAL_Delay(1000);
}

/**
 * @brief Chassis_Motor_PeriodElapsedCallback：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void Chassis_Motor_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM3) {
        return;
    }

    if (chassis_motor_enabled == 0) {
        return;
    }

    if (chassis_model == CHASSIS_MODEL_TRACKED_2WD) {
        dm_motor_ctrl_send(&hfdcan1, &motor[Motor2]);
        dm_motor_ctrl_send(&hfdcan1, &motor[Motor4]);
        return;
    }

    for (uint8_t i = Motor1; i <= Motor4; i++) {
        dm_motor_ctrl_send(&hfdcan1, &motor[i]);
    }
}

/**
 * @brief Motor_Stop：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void Motor_Stop(void)
{
    /* 只清速度给定，不禁用电机；电机仍保持使能状态，下一次动作可以立即响应。 */
    for (uint8_t i = Motor1; i <= Motor4; i++) {
        motor[i].ctrl.vel_set = 0.0f;
    }
}

/**
 * @brief Chassis_Motor_Enable：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void Chassis_Motor_Enable(void)
{
    if (chassis_motor_enabled != 0) {
        return;
    }

    if (chassis_model == CHASSIS_MODEL_TRACKED_2WD) {
        dm_motor_enable(&hfdcan1, &motor[Motor2]);
        dm_motor_enable(&hfdcan1, &motor[Motor4]);
    } else {
        for (uint8_t i = Motor1; i <= Motor4; i++) {
            dm_motor_enable(&hfdcan1, &motor[i]);
        }
    }

    chassis_motor_enabled = 1;
}

/**
 * @brief Chassis_Motor_Disable：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void Chassis_Motor_Disable(void)
{
    /*
     * 这是显式“断使能”接口，不属于任何普通停止路径。
     * 爬壁运行时停止必须调用 Motor_Stop()，不能调用本函数，
     * 否则驱动器会失去保持力。保留本接口仅供维护、下电或明确的
     * 安全断使能操作使用。
     */
    if (chassis_motor_enabled == 0) {
        return;
    }

    Motor_Stop();
    if (chassis_model == CHASSIS_MODEL_TRACKED_2WD) {
        dm_motor_disable(&hfdcan1, &motor[Motor2]);
        dm_motor_disable(&hfdcan1, &motor[Motor4]);
    } else {
        for (uint8_t i = Motor1; i <= Motor4; i++) {
            dm_motor_disable(&hfdcan1, &motor[i]);
        }
    }

    chassis_motor_enabled = 0;
}

/**
 * @brief Chassis_Motor_Is_Enabled：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
uint8_t Chassis_Motor_Is_Enabled(void)
{
    return chassis_motor_enabled;
}

/**
 * @brief Chassis_Motor_Set_Speed：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 本函数是模块对外入口；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
void Chassis_Motor_Set_Speed(float m1_rad_s, float m2_rad_s, float m3_rad_s, float m4_rad_s)
{
    /*
     * 调试接口：直接按 rad/s 设置四个电机速度。
     * 常规遥控不要直接调用这个接口，优先使用 Forward/Backward/TurnLeft/TurnRight。
     */
    chassis_set_motor_speed(Motor1, m1_rad_s);
    chassis_set_motor_speed(Motor2, m2_rad_s);
    chassis_set_motor_speed(Motor3, m3_rad_s);
    chassis_set_motor_speed(Motor4, m4_rad_s);
}

/**
 * @brief Chassis_Motor_Set_TestSpeed：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void Chassis_Motor_Set_TestSpeed(float speed_rad_s)
{
    Chassis_Motor_Set_Speed(speed_rad_s, speed_rad_s, speed_rad_s, speed_rad_s);
}

/**
 * @brief 被 `ros2control_bridge.c` 等直接调用，直接设定两轮履带线速度
 */
void Chassis_Track_Speed_ControlRadps(float m2_radps, float m4_radps)
{
    /* 0x30 only serves tracked 2WD and maps to Motor2/Motor4. */
    if (chassis_model != CHASSIS_MODEL_TRACKED_2WD) {
        Motor_Stop();
        return;
    }

    chassis_set_motor_speed(Motor2, m2_radps);
    chassis_set_motor_speed(Motor4, m4_radps);
}

void Chassis_Wheel_Speed_ControlRadps(float m1_radps, float m2_radps,
                                      float m3_radps, float m4_radps)
{
    /* Four-wheel independent speed is valid only in four-wheel model. */
    if (chassis_model == CHASSIS_MODEL_TRACKED_2WD) {
        Motor_Stop();
        return;
    }

    chassis_set_motor_speed(Motor1, m1_radps);
    chassis_set_motor_speed(Motor2, m2_radps);
    chassis_set_motor_speed(Motor3, m3_radps);
    chassis_set_motor_speed(Motor4, m4_radps);
}

/**
 * @brief Chassis_Motor_Set_ManualSpeedMmps：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void Chassis_Motor_Set_ManualSpeedMmps(uint16_t speed_mmps)
{
    if (speed_mmps < CHASSIS_MANUAL_SPEED_MIN_MMPS) {
        speed_mmps = CHASSIS_MANUAL_SPEED_MIN_MMPS;
    } else if (speed_mmps > CHASSIS_MANUAL_SPEED_MAX_MMPS) {
        speed_mmps = CHASSIS_MANUAL_SPEED_MAX_MMPS;
    }

    /* 参数由上位机下发，单位为 mm/s，内部控制继续使用 m/s。 */
    chassis_manual_speed_mmps = speed_mmps;
}

/**
 * @brief Chassis_Motor_Get_ManualSpeedMmps：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
uint16_t Chassis_Motor_Get_ManualSpeedMmps(void)
{
    return chassis_manual_speed_mmps;
}

/**
 * @brief Chassis_Motor_Set_ManualAngularSpeedMradps：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 本函数是模块对外入口；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
void Chassis_Motor_Set_ManualAngularSpeedMradps(uint16_t angular_mradps)
{
    if (angular_mradps < CHASSIS_MANUAL_ANGULAR_MIN_MRADPS) {
        angular_mradps = CHASSIS_MANUAL_ANGULAR_MIN_MRADPS;
    } else if (angular_mradps > CHASSIS_MANUAL_ANGULAR_MAX_MRADPS) {
        angular_mradps = CHASSIS_MANUAL_ANGULAR_MAX_MRADPS;
    }

    /* 参数由上位机下发，单位为 mrad/s，内部差速模型继续使用 rad/s。 */
    chassis_manual_angular_speed_mradps = angular_mradps;
}

/**
 * @brief Chassis_Motor_Get_ManualAngularSpeedMradps：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
uint16_t Chassis_Motor_Get_ManualAngularSpeedMradps(void)
{
    return chassis_manual_angular_speed_mradps;
}

/**
 * @brief Chassis_Motor_Set_Model：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 本函数是模块对外入口；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
void Chassis_Motor_Set_Model(uint16_t model)
{
    if (model != CHASSIS_MODEL_TRACKED_2WD) {
        model = CHASSIS_MODEL_FOUR_WHEEL;
    }

    if (chassis_model == (uint8_t)model) {
        /* 同车型重新配置时也恢复该车型的标准几何参数。 */
        chassis_apply_model_geometry_defaults((uint8_t)model);
        return;
    }

    if (chassis_motor_initialized == 0U) {
        chassis_model = (uint8_t)model;
        chassis_apply_model_geometry_defaults(chassis_model);
        return;
    }

    uint8_t was_enabled = chassis_motor_enabled;
    if (was_enabled != 0U) {
        Chassis_Motor_Disable();
    } else {
        Motor_Stop();
    }

    chassis_model = (uint8_t)model;
    chassis_apply_model_geometry_defaults(chassis_model);

    if ((chassis_configure_active_motors() != 0U) && (was_enabled != 0U)) {
        Chassis_Motor_Enable();
    } else {
        Motor_Stop();
    }
}

/**
 * @brief Chassis_Motor_Get_Model：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
uint16_t Chassis_Motor_Get_Model(void)
{
    return chassis_model;
}

/**
 * @brief Chassis_Motor_Get_MotorModel：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 本函数是模块对外入口；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
uint16_t Chassis_Motor_Get_MotorModel(void)
{
    return (chassis_model == CHASSIS_MODEL_TRACKED_2WD) ?
           CHASSIS_MOTOR_MODEL_S3519 : CHASSIS_MOTOR_MODEL_S2325;
}

/**
 * @brief Chassis_Motor_Get_GearRatio：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
float Chassis_Motor_Get_GearRatio(void)
{
    /* 返回驱动器内部寄存器所使用的减速比；两轮实际机械比由独立宏记录。 */
    return (chassis_model == CHASSIS_MODEL_TRACKED_2WD) ?
           CHASSIS_S3519_DRIVER_GEAR_RATIO : CHASSIS_S2325_GEAR_RATIO;
}

/**
 * @brief 获取驱动器运动学量到实际车轮运动学量的换算比例。
 */
float Chassis_Motor_Get_DriverToWheelKinematicScale(void)
{
    return (chassis_model == CHASSIS_MODEL_TRACKED_2WD) ?
           CHASSIS_S3519_KINEMATIC_SCALE : 1.0f;
}

/**
 * @brief Chassis_Motor_Set_WheelRadiusMm：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void Chassis_Motor_Set_WheelRadiusMm(uint16_t radius_mm)
{
    if (radius_mm < CHASSIS_WHEEL_RADIUS_MIN_MM) {
        radius_mm = CHASSIS_WHEEL_RADIUS_MIN_MM;
    } else if (radius_mm > CHASSIS_WHEEL_RADIUS_MAX_MM) {
        radius_mm = CHASSIS_WHEEL_RADIUS_MAX_MM;
    }

    chassis_wheel_radius_mm = radius_mm;
}

/**
 * @brief Chassis_Motor_Get_WheelRadiusMm：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
uint16_t Chassis_Motor_Get_WheelRadiusMm(void)
{
    return chassis_wheel_radius_mm;
}

/**
 * @brief Chassis_Motor_Set_TrackWidthMm：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 本函数是模块对外入口；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
void Chassis_Motor_Set_TrackWidthMm(uint16_t width_mm)
{
    if (width_mm < CHASSIS_TRACK_WIDTH_MIN_MM) {
        width_mm = CHASSIS_TRACK_WIDTH_MIN_MM;
    } else if (width_mm > CHASSIS_TRACK_WIDTH_MAX_MM) {
        width_mm = CHASSIS_TRACK_WIDTH_MAX_MM;
    }

    chassis_track_width_mm = width_mm;
}

/**
 * @brief Chassis_Motor_Get_TrackWidthMm：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
uint16_t Chassis_Motor_Get_TrackWidthMm(void)
{
    return (uint16_t)(chassis_track_width_mm + 0.5f);
}

float Chassis_Motor_Get_TrackWidthMmPrecise(void)
{
    return chassis_track_width_mm;
}

/**
 * @brief Chassis_Motor_Set_TrackedTurnRatioX1000：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 本函数是模块对外入口；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
void Chassis_Motor_Set_TrackedTurnRatioX1000(uint16_t ratio_x1000)
{
    if (ratio_x1000 > CHASSIS_TRACKED_TURN_RATIO_MAX_X1000) {
        ratio_x1000 = CHASSIS_TRACKED_TURN_RATIO_MAX_X1000;
    }

    chassis_tracked_turn_ratio_x1000 = ratio_x1000;
}

/**
 * @brief Chassis_Motor_Get_TrackedTurnRatioX1000：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
uint16_t Chassis_Motor_Get_TrackedTurnRatioX1000(void)
{
    return chassis_tracked_turn_ratio_x1000;
}

/**
 * @brief Forward：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 本函数是模块对外入口；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
void Forward(void)
{
    /* 上位机 CH3 高位：按当前可调底盘速度前进。 */
    Chassis_Differential_Control(chassis_get_manual_speed_mps(), 0.0f);
}

/**
 * @brief Backward：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void Backward(void)
{
    /* 上位机 CH3 低位：按当前可调底盘速度后退。 */
    Chassis_Differential_Control(-chassis_get_manual_speed_mps(), 0.0f);
}

/**
 * @brief 根据角速度参数计算同向履带转弯时的外侧线速度。
 *
 * 0x05 给出期望角速度，0x0D 给出履带中心距，0x1D 给出内侧/外侧
 * 速度比。0x01 作为外侧履带的最大线速度，避免角速度或中心距设置过大
 * 时超出底盘允许速度。
 */
static float chassis_get_tracked_turn_outer_speed_mps(void)
{
    const float ratio = ((float)chassis_tracked_turn_ratio_x1000) / 1000.0f;
    const float denominator = 1.0f - ratio;
    const float requested_angular_speed = chassis_get_manual_angular_speed_radps();
    const float track_width_m = chassis_get_track_width_m();
    const float max_linear_speed = chassis_get_manual_speed_mps();

    if (denominator <= 0.0001f) {
        /* 0x1D=1.0 时两侧同速，无法产生角速度；保持停车更安全。 */
        return 0.0f;
    }

    const float requested_outer_speed =
        (requested_angular_speed * track_width_m) / denominator;
    return (requested_outer_speed < max_linear_speed) ?
        requested_outer_speed : max_linear_speed;
}

/**
 * @brief TurnLeft：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void TurnLeft(void)
{
    if (chassis_model == CHASSIS_MODEL_TRACKED_2WD) {
        const float outer_speed = CHASSIS_TRACKED_TURN_DRIVE_SIGN *
                                  chassis_get_tracked_turn_outer_speed_mps();
        const float inner_speed = outer_speed *
            ((float)chassis_tracked_turn_ratio_x1000 / 1000.0f);

        /* 左转：两侧同向，左侧为内侧低速，右侧为外侧高速。 */
        chassis_set_side_speed(inner_speed, outer_speed);
        return;
    }

    /*
     * 上位机 CH1 低位：原地左转。
     * 本工程约定 w 为负时左侧轮前进、右侧轮后退，保持原来的实车转向方向不变。
     */
    Chassis_Differential_Control(0.0f, -chassis_get_manual_angular_speed_radps());
}

/**
 * @brief TurnRight：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void TurnRight(void)
{
    if (chassis_model == CHASSIS_MODEL_TRACKED_2WD) {
        const float outer_speed = CHASSIS_TRACKED_TURN_DRIVE_SIGN *
                                  chassis_get_tracked_turn_outer_speed_mps();
        const float inner_speed = outer_speed *
            ((float)chassis_tracked_turn_ratio_x1000 / 1000.0f);

        /* 右转：两侧都向前，左侧为外侧高速，右侧为内侧低速。 */
        chassis_set_side_speed(outer_speed, inner_speed);
        return;
    }

    /*
     * 上位机 CH1 高位：原地右转。
     * 与 TurnLeft 符号相反，通过同一个差速模型完成速度分配。
     */
    Chassis_Differential_Control(0.0f, chassis_get_manual_angular_speed_radps());
}

/**
 * @brief PyLeft：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void PyLeft(void)
{
    if (chassis_model == CHASSIS_MODEL_TRACKED_2WD) {
        Motor_Stop();
        return;
    }

    float speed = chassis_get_manual_speed_mps();
    chassis_set_wheel_speed(-speed, speed, -speed, speed);
}

/**
 * @brief PyRight：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void PyRight(void)
{
    if (chassis_model == CHASSIS_MODEL_TRACKED_2WD) {
        Motor_Stop();
        return;
    }

    float speed = chassis_get_manual_speed_mps();
    chassis_set_wheel_speed(speed, -speed, speed, -speed);
}

/**
 * @brief 底盘差速运动学模型
 * @param v 车体中心线速度，单位 m/s
 * @param w 车体角速度，单位 rad/s
 */
void Chassis_Differential_Control(float v, float w)
{
    /*
     * 差速模型：
     * v 为车体中心线速度，w 为车体角速度。
     * 左右轮目标速度 = v +/- (w * 半轮距)。
     */
    float half_track = chassis_get_track_width_m() * 0.5f;
    float v_left = v - (w * half_track);
    float v_right = v + (w * half_track);

    /* 零速死区过滤，避免小浮点数扰动导致电机持续低声震动 */
    if ((v_left > -0.0001f && v_left < 0.0001f) &&
        (v_right > -0.0001f && v_right < 0.0001f)) {
        Motor_Stop();
        return;
    }

    chassis_set_side_speed(v_left, v_right);
}

/**
 * @brief Chassis_MoveRelativeMm：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
uint8_t Chassis_MoveRelativeMm(int32_t distance_mm, float speed_mmps)
{
    float target_rad;

    /*
     * 前后短距离移动：左右两侧目标轮角相同。
     * distance_mm 为车体坐标下的前后位移，正数前进、负数后退。
     */
    if (chassis_abs_i32(distance_mm) > CHASSIS_REL_MOVE_MAX_DISTANCE_MM) {
        return 0U;
    }

    target_rad = ((float)distance_mm) / chassis_get_effective_wheel_radius_mm();
    return chassis_start_relative_side_move(target_rad, target_rad, speed_mmps);
}

/**
 * @brief 发起短距离原地旋转
 */
uint8_t Chassis_TurnRelativeMdeg(int32_t yaw_mdeg, uint16_t angular_mradps)
{
    float yaw_rad;
    float side_distance_mm;
    float target_rad;
    uint16_t wheel_speed_mmps;

    /*
     * 原地转向：沿用现有 Chassis_Differential_Control() 的符号约定，
     * yaw_mdeg > 0 表示右转，yaw_mdeg < 0 表示左转。
     */
    if (chassis_abs_i32(yaw_mdeg) > CHASSIS_REL_TURN_MAX_MDEG) {
        return 0U;
    }
    if (angular_mradps < CHASSIS_MANUAL_ANGULAR_MIN_MRADPS) {
        angular_mradps = CHASSIS_MANUAL_ANGULAR_MIN_MRADPS;
    } else if (angular_mradps > CHASSIS_MANUAL_ANGULAR_MAX_MRADPS) {
        angular_mradps = CHASSIS_MANUAL_ANGULAR_MAX_MRADPS;
    }

    /* 角度换算为左右轮子需要的地面行驶距离 */
    yaw_rad = ((float)yaw_mdeg) * 0.001f * 0.01745329252f;
    side_distance_mm = yaw_rad * ((float)chassis_track_width_mm) * 0.5f;
    target_rad = side_distance_mm / chassis_get_effective_wheel_radius_mm();

    /* 把角速度换成单侧轮边线速度，最终仍作为固定速度执行。 */
    wheel_speed_mmps = (uint16_t)((((float)angular_mradps) / 1000.0f) *
                                  ((float)chassis_track_width_mm) * 0.5f);
    wheel_speed_mmps = chassis_clamp_relative_speed(wheel_speed_mmps);

    return chassis_start_relative_side_move(-target_rad, target_rad, wheel_speed_mmps);
}

/**
 * @brief Chassis_RelativeMove_Task：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void Chassis_RelativeMove_Task(void)
{
    float current_left_rad;
    float current_right_rad;
    float delta_left_rad;
    float delta_right_rad;
    uint32_t now = HAL_GetTick();

    if (rel_move.active == 0U) {
        return;
    }

    chassis_get_side_position(&current_left_rad, &current_right_rad);
    delta_left_rad = current_left_rad - rel_move.start_left_rad;
    delta_right_rad = current_right_rad - rel_move.start_right_rad;

    if ((now - rel_move.start_tick) >= rel_move.timeout_ms) {
        Motor_Stop();
        rel_move.active = 0U;
        rel_move.failed = 1U;
        return;
    }

    /*
     * 直线短移使用左右编码器累计转角的平均值判断整体距离。
     * 未到位时左右保持同速，平均距离到位时两侧同时停止。
     */
    if (chassis_absf(rel_move.target_left_rad - rel_move.target_right_rad) < 0.0001f) {
        float average_delta_rad = (delta_left_rad + delta_right_rad) * 0.5f;
        float tolerance_rad = CHASSIS_REL_MOVE_TOLERANCE_MM /
                              chassis_get_effective_wheel_radius_mm();
        float straight_speed_mps;

        if (chassis_side_target_reached(average_delta_rad, rel_move.target_left_rad,
                                        tolerance_rad) != 0U) {
            Motor_Stop();
            rel_move.active = 0U;
            rel_move.done = 1U;
            return;
        }

        straight_speed_mps = (rel_move.target_left_rad > 0.0f)
                                 ? ((rel_move.speed_mmps) / 1000.0f)
                                 : (-(rel_move.speed_mmps) / 1000.0f);
        chassis_set_side_speed(straight_speed_mps, straight_speed_mps);
        return;
    }

    /*
     * 原地转向根据左右编码器差值估算车体航向角：
     * yaw = (右轮累计位移 - 左轮累计位移) / 左右轮距。
     * 左右始终反向同速，达到角度容差时两侧同时停止，避免末段单侧补跑。
     */
    {
        float effective_radius_mm = chassis_get_effective_wheel_radius_mm();
        float encoder_yaw_rad = ((delta_right_rad - delta_left_rad) * effective_radius_mm) /
                                ((float)chassis_track_width_mm);
        float target_yaw_rad = ((rel_move.target_right_rad - rel_move.target_left_rad) *
                                effective_radius_mm) / ((float)chassis_track_width_mm);
        float yaw_tolerance_rad = CHASSIS_REL_TURN_TOLERANCE_MDEG *
                                  0.001f * 0.01745329252f;
        float turn_speed_mps = (rel_move.speed_mmps) / 1000.0f;

        if (chassis_side_target_reached(encoder_yaw_rad, target_yaw_rad,
                                        yaw_tolerance_rad) != 0U) {
            Motor_Stop();
            rel_move.active = 0U;
            rel_move.done = 1U;
            return;
        }

        if (target_yaw_rad > 0.0f) {
            chassis_set_side_speed(-turn_speed_mps, turn_speed_mps);
        } else {
            chassis_set_side_speed(turn_speed_mps, -turn_speed_mps);
        }
    }
}

/**
 * @brief Chassis_RelativeMove_IsBusy：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
uint8_t Chassis_RelativeMove_IsBusy(void)
{
    return rel_move.active;
}

/**
 * @brief Chassis_RelativeMove_IsDone：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 本函数是模块对外入口；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
uint8_t Chassis_RelativeMove_IsDone(void)
{
    return rel_move.done;
}

/**
 * @brief Chassis_RelativeMove_HasFailed：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
uint8_t Chassis_RelativeMove_HasFailed(void)
{
    return rel_move.failed;
}

void Chassis_RelativeMove_GetDebug(int32_t *target_mm, int32_t *left_mm,
                                   int32_t *right_mm, int32_t *average_mm)
{
    float current_left_rad;
    float current_right_rad;
    float left_delta_rad;
    float right_delta_rad;
    float radius_mm = chassis_get_effective_wheel_radius_mm();

    chassis_get_side_position(&current_left_rad, &current_right_rad);
    left_delta_rad = current_left_rad - rel_move.start_left_rad;
    right_delta_rad = current_right_rad - rel_move.start_right_rad;

    if (target_mm != 0) {
        *target_mm = chassis_round_to_i32(((rel_move.target_left_rad + rel_move.target_right_rad) * 0.5f) * radius_mm);
    }
    if (left_mm != 0) {
        *left_mm = chassis_round_to_i32(left_delta_rad * radius_mm);
    }
    if (right_mm != 0) {
        *right_mm = chassis_round_to_i32(right_delta_rad * radius_mm);
    }
    if (average_mm != 0) {
        *average_mm = chassis_round_to_i32(((left_delta_rad + right_delta_rad) * 0.5f) * radius_mm);
    }
}
void Chassis_RelativeMove_GetMotorDebug(int32_t *m1_mm, int32_t *m2_mm,
                                        int32_t *m3_mm, int32_t *m4_mm)
{
    float radius_mm = chassis_get_effective_wheel_radius_mm();

    if (m1_mm != 0) {
        *m1_mm = chassis_round_to_i32((chassis_get_physical_motor_position(Motor1) - rel_move.start_motor_rad[Motor1]) * radius_mm);
    }
    if (m2_mm != 0) {
        *m2_mm = chassis_round_to_i32((chassis_get_physical_motor_position(Motor2) - rel_move.start_motor_rad[Motor2]) * radius_mm);
    }
    if (m3_mm != 0) {
        *m3_mm = chassis_round_to_i32((chassis_get_physical_motor_position(Motor3) - rel_move.start_motor_rad[Motor3]) * radius_mm);
    }
    if (m4_mm != 0) {
        *m4_mm = chassis_round_to_i32((chassis_get_physical_motor_position(Motor4) - rel_move.start_motor_rad[Motor4]) * radius_mm);
    }
}
/**
 * @brief Chassis_RelativeMove_ClearResult：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void Chassis_RelativeMove_ClearResult(void)
{
    rel_move.done = 0U;
    rel_move.failed = 0U;
}

/**
 * @brief Chassis_RelativeMove_Cancel：底盘运动学与达妙轮速控制层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void Chassis_RelativeMove_Cancel(void)
{
    Motor_Stop();
    rel_move.active = 0U;
    rel_move.done = 0U;
    rel_move.failed = 0U;
}
