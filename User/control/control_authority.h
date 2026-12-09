/**
 * @file control_authority.h
 * @brief 人工遥控、ROS2 和急停之间的执行器控制权仲裁接口。
 */
#ifndef __CONTROL_AUTHORITY_H__
#define __CONTROL_AUTHORITY_H__

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief 控制权来源枚举
 *
 * 底盘和探头电机分别仲裁，允许 ROS2 控制底盘的同时由遥控器控制探头，
 * 但同一个执行器域内仍只允许一个来源下发命令。
 *
 * @note EMERGENCY 只表示系统处于急停锁定状态，并不是普通的控制来源。
 */
typedef enum {
    CONTROL_AUTH_NONE = 0U,       /*!< 无任何控制权拥有者，处于空闲或释放状态 */
    CONTROL_AUTH_REMOTE,          /*!< 遥控端（SBUS/网页端） */
    CONTROL_AUTH_ROS2_CHASSIS,    /*!< ROS2 底盘控制端 */
    CONTROL_AUTH_ROS2_PROBE,      /*!< ROS2 探头直流电机开环占空比控制端 */
    CONTROL_AUTH_EMERGENCY,       /*!< 数值4保持旧协议兼容；急停不能作为普通来源。 */
    CONTROL_AUTH_ROS2_ACCESSORY   /*!< 数值5：扫查/升降/脉冲/舵机，由各执行域独立仲裁。 */
} ControlAuthoritySource;

typedef enum {
    CONTROL_DOMAIN_CHASSIS = 0U,  /*!< 底盘两轮/四轮行走电机 */
    CONTROL_DOMAIN_PROBE,         /*!< 探头直流电机1、2 */
    CONTROL_DOMAIN_SCAN,          /*!< 扫查电机 */
    CONTROL_DOMAIN_AUX_AXES,      /*!< YDMTMCA 辅助轴 M1/M2 */
    CONTROL_DOMAIN_PULSE,         /*!< 虚拟轴输出 */
    CONTROL_DOMAIN_SERVO,         /*!< 两路舵机 */
    CONTROL_DOMAIN_COUNT
} ControlAuthorityDomain;

bool ControlAuthority_TryAcquireDomain(ControlAuthorityDomain domain,
                                       ControlAuthoritySource source,
                                       uint32_t now);
void ControlAuthority_TouchDomain(ControlAuthorityDomain domain,
                                  ControlAuthoritySource source,
                                  uint32_t now);
void ControlAuthority_ReleaseDomain(ControlAuthorityDomain domain,
                                    ControlAuthoritySource source);
/**
 * @brief ControlAuthority_GetDomainOwner：底盘控制权仲裁接口。
 * @details 调用前应满足本文件中定义的量程和状态约束；返回值用于判断请求是否被接受或数据是否有效。
 */
ControlAuthoritySource ControlAuthority_GetDomainOwner(ControlAuthorityDomain domain);
/**
 * @brief ControlAuthority_TryAcquireAllDomains：底盘控制权仲裁接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
bool ControlAuthority_TryAcquireAllDomains(ControlAuthoritySource source, uint32_t now);
/**
 * @brief ControlAuthority_TouchAllDomains：底盘控制权仲裁接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void ControlAuthority_TouchAllDomains(ControlAuthoritySource source, uint32_t now);
/**
 * @brief ControlAuthority_ReleaseAllDomains：底盘控制权仲裁接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void ControlAuthority_ReleaseAllDomains(ControlAuthoritySource source);
/**
 * @brief ControlAuthority_ClearAutomaticDomains：底盘控制权仲裁接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void ControlAuthority_ClearAutomaticDomains(void);

/**
 * @brief 初始化控制权模块状态
 * @param now 当前系统 Tick（毫秒）
 */
void ControlAuthority_Init(uint32_t now);

/**
 * @brief 尝试获取控制权
 * @param source 请求控制权的来源
 * @param now    当前系统 Tick（毫秒），用于记录心跳时间戳
 * @note 人工遥控可以抢占 ROS2；ROS2 不得反向抢占遥控，不同 ROS2 源也不互抢。
 * @return true 获取成功，false 获取失败（已有更高优先级源占据或系统急停）
 */
bool ControlAuthority_TryAcquire(ControlAuthoritySource source, uint32_t now);

/**
 * @brief 刷新当前控制权拥有者的心跳时间（看门狗“喂狗”）
 * @param source 当前来源
 * @param now    当前系统 Tick（毫秒）
 */
void ControlAuthority_Touch(ControlAuthoritySource source, uint32_t now);

/**
 * @brief 主动释放当前拥有的控制权
 * @param source 当前来源
 */
void ControlAuthority_Release(ControlAuthoritySource source);

/**
 * @brief 周期检查控制源心跳超时情况
 * @param now 当前系统 Tick（毫秒）
 * @return 返回刚刚因超时而丢失控制权的来源，如果未发生超时则返回 CONTROL_AUTH_NONE
 */
ControlAuthoritySource ControlAuthority_Update(uint32_t now);

/**
 * @brief 获取当前系统控制权的拥有者
 * @return 当前占据控制权的源
 */
ControlAuthoritySource ControlAuthority_GetOwner(void);

/**
 * @brief 查询遥控信号是否允许向执行器发送命令
 * @return true 允许（当前无控制权或控制权属于遥控），false 不允许（被 ROS2 等抢占）
 */
bool ControlAuthority_IsRemoteAllowed(void);

/**
 * @brief 查询当前系统是否由任意一个 ROS2 节点控制
 * @return true 是由 ROS2 控制，false 否
 */
bool ControlAuthority_IsRos2Active(void);

/**
 * @brief 设置或解除系统的全局急停状态
 * @param active true 进入急停，false 退出急停
 * @param now    当前系统 Tick（毫秒）
 */
void ControlAuthority_SetEmergency(bool active, uint32_t now);

#endif /* __CONTROL_AUTHORITY_H__ */
