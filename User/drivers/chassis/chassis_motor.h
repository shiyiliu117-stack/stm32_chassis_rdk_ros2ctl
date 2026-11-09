/**
 * @file chassis_motor.h
 * @brief 底盘车型、几何、电机方向、速度限制和运动控制 API。
 * @note 所有 ROS2 轮速接口均使用实际车轮输出轴 rad/s；几何参数使用 m 或 mm。
 */
#ifndef __CHASSIS_MOTOR_H__
#define __CHASSIS_MOTOR_H__

#include "main.h"
#include "config/board_parameters.h"

/**
 * @brief 底盘几何与速度参数
 *
 * 说明：
 * 1. 上位机下发的底盘速度单位为 mm/s，固件内部会换算成 m/s，并最终转为 rad/s 下发给达妙电机。
 * 2. 达妙速度模式的最终指令单位为驱动器按其内置减速比换算的输出轴 rad/s。
 * 3. 四轮车型使用 DM-S2325（1:25），驱动器减速比与实际机械减速比一致。
 * 4. 两轮履带车型使用改为 1:50 的 DM-S3519，但驱动器固件仍固定按 3591/187
 *    （约 19.2）换算速度和位置，因此本模块负责命令与编码器反馈的双向补偿。
 */
#define CHASSIS_TRACKED_TRACK_WIDTH_MM       BOARD_TRACKED_TRACK_MM
#define CHASSIS_TRACKED_WHEEL_RADIUS_MM      BOARD_TRACKED_RADIUS_MM
#define CHASSIS_FOUR_WHEEL_TRACK_WIDTH_MM    BOARD_FOUR_WHEEL_TRACK_MM
#define CHASSIS_FOUR_WHEEL_RADIUS_MM         BOARD_FOUR_WHEEL_RADIUS_MM
#define CHASSIS_EXTERNAL_REDUCTION_RATIO   1.0f     /*!< 输出轴到车轮之间的额外减速比 */

/*
 * 驱动器坐标中的安全指令限速，与 DM3520 反馈编码 VMAX=200 rad/s 相互独立。
 * S2325 额定 380 rpm（39.79 rad/s）；S3519 的旧 19.2 坐标额定值为
 * 395 rpm（41.36 rad/s），经 1:50 补偿后对应真实车轮约 15.89 rad/s。
 * ROS 控制器仍可配置更低限速。
 */
#define CHASSIS_S2325_COMMAND_LIMIT_RAD_S  39.7935f
#define CHASSIS_S3519_COMMAND_LIMIT_RAD_S  41.3643f
#define CHASSIS_S2325_GEAR_RATIO            BOARD_FOUR_WHEEL_GEAR_RATIO
#define CHASSIS_S3519_DRIVER_GEAR_RATIO     BOARD_TRACKED_DRIVER_RATIO
#define CHASSIS_S3519_PHYSICAL_GEAR_RATIO   BOARD_TRACKED_PHYSICAL_RATIO
#define CHASSIS_S3519_KINEMATIC_SCALE       \
    (CHASSIS_S3519_DRIVER_GEAR_RATIO / CHASSIS_S3519_PHYSICAL_GEAR_RATIO)

#define CHASSIS_MOTOR_MODEL_S2325           2325U
#define CHASSIS_MOTOR_MODEL_S3519           3519U

/** 
 * @brief 底盘构型，由 UART1 参数 0x0B 选择 
 */
#define CHASSIS_MODEL_FOUR_WHEEL           0U       /*!< 0=四轮驱动 */
#define CHASSIS_MODEL_TRACKED_2WD          1U       /*!< 1=两轮履带（仅使用 Motor2, Motor4） */

/** 
 * @brief 运行时可通过参数修改的几何尺寸限制 
 */
#define CHASSIS_WHEEL_RADIUS_MIN_MM        5U
#define CHASSIS_WHEEL_RADIUS_MAX_MM        300U
#define CHASSIS_TRACK_WIDTH_MIN_MM         50U
#define CHASSIS_TRACK_WIDTH_MAX_MM         2000U

/** 
 * @brief 默认的手动控制（遥控）最大速度，运行时可通过 UART1 参数修改 
 */
#define CHASSIS_MANUAL_LINEAR_SPEED_MPS    0.05f    /*!< 默认线速度 0.05 m/s */
#define CHASSIS_MANUAL_ANGULAR_SPEED_RADPS 0.3f    /*!< 默认角速度 0.2 rad/s */
#define CHASSIS_MANUAL_STRAFE_SPEED_MPS    0.05f    /*!< 默认横移速度（平移） */
#define CHASSIS_MANUAL_SPEED_MIN_MMPS      1U
#define CHASSIS_MANUAL_SPEED_MAX_MMPS      300U
#define CHASSIS_MANUAL_ANGULAR_MIN_MRADPS  50U
#define CHASSIS_MANUAL_ANGULAR_MAX_MRADPS  3000U
/* 两电机履带转向时的内外侧速度比：300 表示 0.300。 */
#define CHASSIS_TRACKED_TURN_RATIO_DEFAULT_X1000 300U
#define CHASSIS_TRACKED_TURN_RATIO_MIN_X1000       0U
#define CHASSIS_TRACKED_TURN_RATIO_MAX_X1000    1000U
/* 上位机已将 CH3 前进方向反向映射时，转向也要沿用同一逻辑方向。 */
#define CHASSIS_TRACKED_TURN_DRIVE_SIGN        -1.0f

/**
 * @brief 电机方向极性补偿
 *
 * 四轮与两轮履带的电机安装方向不同，不能共用一组符号。
 * 四轮映射：Motor1=左前、Motor2=左后、Motor3=右前、Motor4=右后。
 * 以下系数使逻辑正速度一律表示车体向前。
 */
#define CHASSIS_FOUR_WHEEL_MOTOR1_DIR_SIGN  1.0f
#define CHASSIS_FOUR_WHEEL_MOTOR2_DIR_SIGN  1.0f
#define CHASSIS_FOUR_WHEEL_MOTOR3_DIR_SIGN -1.0f
#define CHASSIS_FOUR_WHEEL_MOTOR4_DIR_SIGN -1.0f

/* 两电机履带模式保持已验证的 Motor2/Motor4 方向。 */
#define CHASSIS_TRACKED_MOTOR2_DIR_SIGN     -1.0f
#define CHASSIS_TRACKED_MOTOR4_DIR_SIGN      1.0f

/**
 * @brief 兼容保留的短距离相对运动参数
 *
 * 相对运动（移动定长距离或旋转定角度）的特点：
 * - 仍然使用 DM2325 速度模式，不切换到电机位置模式。
 * - 调用方给出方向和目标距离/角度，STM32 以固定低速运行。
 * - 通过对 DM2325 反馈位置的积分来判断是否到达目标转角。
 *
 * 注意：由于履带/车轮在复杂地面（油污/灰尘）会打滑，编码器积分只能证明电机转过了指定角度，
 * 不能证明车体真实位移。因此上位机需要配合 MID360/深度相机进行闭环验收。
 */
#define CHASSIS_REL_MOVE_DEFAULT_SPEED_MMPS    10U
#define CHASSIS_REL_MOVE_MIN_SPEED_MMPS        1U
#define CHASSIS_REL_MOVE_MAX_SPEED_MMPS        100U
#define CHASSIS_REL_TURN_DEFAULT_MRADPS        100U
#define CHASSIS_REL_MOVE_TOLERANCE_MM          0.2f     /*!< 直线移动到位容差 (mm) */
#define CHASSIS_REL_TURN_TOLERANCE_MDEG        500.0f   /*!< 旋转移动到位容差 (0.001度) */
#define CHASSIS_REL_MOVE_MAX_DISTANCE_MM       1000     /*!< 单次最大相对移动距离 (mm) */
#define CHASSIS_REL_TURN_MAX_MDEG              90000    /*!< 单次最大相对旋转角度 (90度) */
#define CHASSIS_REL_MOVE_TIMEOUT_MARGIN_MS     3000U    /*!< 到位超时的安全余量时间 (ms) */

/** @brief 初始化底盘系统、FDCAN 及电机 */
void Chassis_Motor_Init(void);
/** @brief 定时器回调（1ms中轮询发送电机控制指令） */
void Chassis_Motor_PeriodElapsedCallback(TIM_HandleTypeDef *htim);
/** @brief 启用底盘电机驱动 */
void Chassis_Motor_Enable(void);
/** @brief 禁用底盘电机驱动 */
void Chassis_Motor_Disable(void);
/** @brief 查询底盘是否处于使能状态 */
uint8_t Chassis_Motor_Is_Enabled(void);

/** @brief 底盘控制底层 API，直接传入各轮目标转速(rad/s) */
void Chassis_Motor_Set_Speed(float m1_rad_s, float m2_rad_s, float m3_rad_s, float m4_rad_s);
/**
 * @brief Chassis_Motor_Set_TestSpeed：底盘配置、运动或状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void Chassis_Motor_Set_TestSpeed(float speed_rad_s);

/**
 * @brief ros2_control 原始电机角速度接口
 * @param m2_radps / m4_radps 两轮模式 Motor2、Motor4 目标角速度 (rad/s)
 * @param m1_radps～m4_radps 四轮模式 Motor1～Motor4 目标角速度 (rad/s)
 */
void Chassis_Track_Speed_ControlRadps(float m2_radps, float m4_radps);
void Chassis_Wheel_Speed_ControlRadps(float m1_radps, float m2_radps,
                                      float m3_radps, float m4_radps);

/**
 * @brief 固定速度相对运动接口。
 * @param distance_mm 车体前后方向目标位移，正数前进，负数后退。
 * @param speed_mmps 移动线速度 (mm/s)
 * @return 1 表示动作已经接受并开始执行；0 表示当前忙、参数越界或目标为 0。
 */
uint8_t Chassis_MoveRelativeMm(int32_t distance_mm, float speed_mmps);

/**
 * @brief 固定角速度相对旋转接口。
 * @param yaw_mdeg 原地旋转目标角度，单位 0.001 度；正数沿 TurnRight 方向旋转。
 * @param angular_mradps 转向角速度 (mrad/s)
 * @return 1 表示动作已经接受并开始执行；0 表示错误。
 */
uint8_t Chassis_TurnRelativeMdeg(int32_t yaw_mdeg, uint16_t angular_mradps);

/** @brief 相对运动状态机主任务（需放在主循环中） */
void Chassis_RelativeMove_Task(void);
/** @brief 查询相对运动是否正在执行 */
uint8_t Chassis_RelativeMove_IsBusy(void);
/** @brief 查询相对运动是否已成功到位 */
uint8_t Chassis_RelativeMove_IsDone(void);
/** @brief 查询相对运动是否因为超时等原因失败 */
uint8_t Chassis_RelativeMove_HasFailed(void);

/** @brief 获取相对移动的状态机调试信息（目标距离、实际左/右位移、平均位移） */
void Chassis_RelativeMove_GetDebug(int32_t *target_mm, int32_t *left_mm,
                                   int32_t *right_mm, int32_t *average_mm);
/** @brief 获取每个电机的编码器实际位移 (mm) */
void Chassis_RelativeMove_GetMotorDebug(int32_t *m1_mm, int32_t *m2_mm,
                                        int32_t *m3_mm, int32_t *m4_mm);
/** @brief 清除成功/失败的标志位 */
void Chassis_RelativeMove_ClearResult(void);
/** @brief 取消正在进行的相对运动 */
void Chassis_RelativeMove_Cancel(void);

/* ================= 上位机参数配置接口 ================= */
void Chassis_Motor_Set_ManualSpeedMmps(uint16_t speed_mmps);
/**
 * @brief Chassis_Motor_Get_ManualSpeedMmps：底盘配置、运动或状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
uint16_t Chassis_Motor_Get_ManualSpeedMmps(void);
/**
 * @brief Chassis_Motor_Set_ManualAngularSpeedMradps：底盘配置、运动或状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void Chassis_Motor_Set_ManualAngularSpeedMradps(uint16_t angular_mradps);
/**
 * @brief Chassis_Motor_Get_ManualAngularSpeedMradps：底盘配置、运动或状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
uint16_t Chassis_Motor_Get_ManualAngularSpeedMradps(void);
/**
 * @brief Chassis_Motor_Set_Model：底盘配置、运动或状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void Chassis_Motor_Set_Model(uint16_t model);
/**
 * @brief Chassis_Motor_Get_Model：底盘配置、运动或状态接口。
 * @details 调用前应满足本文件中定义的量程和状态约束；返回值用于判断请求是否被接受或数据是否有效。
 */
uint16_t Chassis_Motor_Get_Model(void);
/**
 * @brief Chassis_Motor_Get_MotorModel：底盘配置、运动或状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
uint16_t Chassis_Motor_Get_MotorModel(void);
/**
 * @brief Chassis_Motor_Get_GearRatio：底盘配置、运动或状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
float Chassis_Motor_Get_GearRatio(void);
/**
 * @brief 获取驱动器速度/位置反馈到实际车轮量的比例系数。
 * @return 四轮模式为 1；两轮模式为 (3591/187)/50，约 0.384064。
 * @note 该比例仅修正编码器运动学量，不直接修正电流推算的转矩。
 */
float Chassis_Motor_Get_DriverToWheelKinematicScale(void);
/**
 * @brief Chassis_Motor_Set_WheelRadiusMm：底盘配置、运动或状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void Chassis_Motor_Set_WheelRadiusMm(uint16_t radius_mm);
/**
 * @brief Chassis_Motor_Get_WheelRadiusMm：底盘配置、运动或状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
uint16_t Chassis_Motor_Get_WheelRadiusMm(void);
/**
 * @brief Chassis_Motor_Set_TrackWidthMm：底盘配置、运动或状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void Chassis_Motor_Set_TrackWidthMm(uint16_t width_mm);
/** @brief 返回未取整的实际轮距 mm；A5旧整数接口之外供统一配置读取使用。 */
float Chassis_Motor_Get_TrackWidthMmPrecise(void);
/**
 * @brief Chassis_Motor_Get_TrackWidthMm：底盘配置、运动或状态接口。
 * @details 调用前应满足本文件中定义的量程和状态约束；返回值用于判断请求是否被接受或数据是否有效。
 */
uint16_t Chassis_Motor_Get_TrackWidthMm(void);
/**
 * @brief Chassis_Motor_Set_TrackedTurnRatioX1000：底盘配置、运动或状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void Chassis_Motor_Set_TrackedTurnRatioX1000(uint16_t ratio_x1000);
/**
 * @brief Chassis_Motor_Get_TrackedTurnRatioX1000：底盘配置、运动或状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
uint16_t Chassis_Motor_Get_TrackedTurnRatioX1000(void);
/* 两电机 MAG 编码器实时线速度，单位 mm/s，上位机前进方向为正。 */

/* ================= 高层遥控移动接口 ================= */
/**
 * @brief Motor_Stop：底盘配置、运动或状态接口。
 * @details 调用前应满足本文件中定义的量程和状态约束；返回值用于判断请求是否被接受或数据是否有效。
 */
void Motor_Stop(void);
/**
 * @brief Forward：底盘配置、运动或状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void Forward(void);
/**
 * @brief Backward：底盘配置、运动或状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void Backward(void);
/**
 * @brief TurnLeft：底盘配置、运动或状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void TurnLeft(void);
/**
 * @brief TurnRight：底盘配置、运动或状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void TurnRight(void);
/**
 * @brief PyLeft：底盘配置、运动或状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void PyLeft(void);
/**
 * @brief PyRight：底盘配置、运动或状态接口。
 * @details 调用前应满足本文件中定义的量程和状态约束；返回值用于判断请求是否被接受或数据是否有效。
 */
void PyRight(void);

/**
 * @brief 底盘差速运动学模型
 * @param v 车体中心线速度 (m/s)
 * @param w 车体角速度 (rad/s)
 */
void Chassis_Differential_Control(float v, float w);

#endif /* __CHASSIS_MOTOR_H__ */
