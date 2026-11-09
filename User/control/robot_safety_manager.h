/**
 * @file robot_safety_manager.h
 * @brief 底盘故障码、安全状态位和故障锁存查询接口。
 */
#ifndef __ROBOT_SAFETY_MANAGER_H__
#define __ROBOT_SAFETY_MANAGER_H__

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    ROBOT_FAULT_NONE = 0U,
    ROBOT_FAULT_ROS2_CHASSIS_TIMEOUT = 1U,
    ROBOT_FAULT_ROS2_PROBE_TIMEOUT = 2U,
    ROBOT_FAULT_REMOTE_TIMEOUT = 4U,
    ROBOT_FAULT_REMOTE_INVALID_FRAME = 5U,
    ROBOT_FAULT_MOTOR_FAULT = 8U,
    ROBOT_FAULT_AUTO_TASK_TIMEOUT = 9U
} RobotFaultCode;

#define ROBOT_SAFETY_FLAG_ALARM             0x01U
#define ROBOT_SAFETY_FLAG_TAKEOVER_REQUEST 0x02U
#define ROBOT_SAFETY_FLAG_COMM_TIMEOUT     0x04U
#define ROBOT_SAFETY_FLAG_MOTOR_FAULT      0x10U

/**
 * @brief RobotSafety_Init：故障锁存与安全状态接口。
 * @details 调用前应满足本文件中定义的量程和状态约束；返回值用于判断请求是否被接受或数据是否有效。
 */
void RobotSafety_Init(void);
/**
 * @brief RobotSafety_Update：故障锁存与安全状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void RobotSafety_Update(uint32_t now);
/**
 * @brief RobotSafety_ReportFault：故障锁存与安全状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void RobotSafety_ReportFault(RobotFaultCode code, uint16_t detail, uint32_t now);
/**
 * @brief RobotSafety_ClearFault：故障锁存与安全状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void RobotSafety_ClearFault(void);
/**
 * @brief RobotSafety_IsAlarmActive：故障锁存与安全状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
bool RobotSafety_IsAlarmActive(void);
/**
 * @brief RobotSafety_IsTakeoverRequested：故障锁存与安全状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
bool RobotSafety_IsTakeoverRequested(void);
/**
 * @brief RobotSafety_GetFaultCode：故障锁存与安全状态接口。
 * @details 调用前应满足本文件中定义的量程和状态约束；返回值用于判断请求是否被接受或数据是否有效。
 */
RobotFaultCode RobotSafety_GetFaultCode(void);
/**
 * @brief RobotSafety_GetFaultDetail：故障锁存与安全状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
uint16_t RobotSafety_GetFaultDetail(void);
/**
 * @brief RobotSafety_GetStatusFlags：故障锁存与安全状态接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
uint16_t RobotSafety_GetStatusFlags(void);

#endif /* __ROBOT_SAFETY_MANAGER_H__ */
