/*
 * ==============================================================================
 * @file    control_authority.c
 * @brief   控制权仲裁模块
 *
 *          负责遥控与 ROS2 对底盘域、探头域的控制权申请、保持和超时释放，
 *          防止两个来源同时改写同一组执行器。
 * ==============================================================================
 */

#include "control/control_authority.h"
#include "control/robot_safety_manager.h"

static RobotFaultCode robot_fault_code;
static uint16_t robot_fault_detail;
static uint8_t robot_fault_active;
static uint8_t robot_takeover_request;

/* 各控制权来源的心跳超时阈值（毫秒） */
#define CONTROL_AUTH_REMOTE_TIMEOUT_MS 2500U   /*!< 遥控通信心跳超时较长 */
#define CONTROL_AUTH_CHASSIS_TIMEOUT_MS 300U   /*!< 底盘高速运动，需要更短的超时防飞车 */
#define CONTROL_AUTH_PROBE_TIMEOUT_MS 300U     /*!< 探头开环命令中断后快速停止 */

static ControlAuthoritySource control_authority_owner; /*!< 当前控制权拥有者 */
static uint32_t control_authority_last_tick;           /*!< 上次喂狗（Touch）的时间戳 */

/**
 * @brief 根据不同的控制源获取相应的心跳超时阈值
 * @param source 控制源
 * @return 对应的超时时间(ms)
 */
static uint32_t ControlAuthority_GetTimeout(ControlAuthoritySource source)
{
    switch (source) {
        case CONTROL_AUTH_REMOTE:       return CONTROL_AUTH_REMOTE_TIMEOUT_MS;
        case CONTROL_AUTH_ROS2_CHASSIS: return CONTROL_AUTH_CHASSIS_TIMEOUT_MS;
        case CONTROL_AUTH_ROS2_PROBE:   return CONTROL_AUTH_PROBE_TIMEOUT_MS;
        case CONTROL_AUTH_ROS2_ACCESSORY: return 500U; /* 显式运动租约，查询反馈不续期。 */
        default:                        return 0U;
    }
}

/**
 * @brief 判断指定来源是否属于 ROS2 节点系列
 */
static bool ControlAuthority_IsRos2Source(ControlAuthoritySource source)
{
    return (source == CONTROL_AUTH_ROS2_CHASSIS) ||
           (source == CONTROL_AUTH_ROS2_PROBE) ||
           (source == CONTROL_AUTH_ROS2_ACCESSORY);
}

static ControlAuthoritySource control_domain_owner[CONTROL_DOMAIN_COUNT];
static uint32_t control_domain_last_tick[CONTROL_DOMAIN_COUNT];

bool ControlAuthority_TryAcquireDomain(ControlAuthorityDomain domain,
                                       ControlAuthoritySource source,
                                       uint32_t now)
{
    ControlAuthoritySource owner;
    if (((unsigned)domain >= CONTROL_DOMAIN_COUNT) ||
        ((unsigned)source > CONTROL_AUTH_ROS2_ACCESSORY) ||
        (source == CONTROL_AUTH_NONE) || (source == CONTROL_AUTH_EMERGENCY) ||
        (control_authority_owner == CONTROL_AUTH_EMERGENCY)) {
        return false;
    }
    owner = control_domain_owner[domain];
    if ((owner != CONTROL_AUTH_NONE) && (owner != source) &&
        !((source == CONTROL_AUTH_REMOTE) ||
          (ControlAuthority_IsRos2Source(owner) && (source == CONTROL_AUTH_REMOTE)))) {
        return false;
    }
    control_domain_owner[domain] = source;
    control_domain_last_tick[domain] = now;
    return true;
}

void ControlAuthority_TouchDomain(ControlAuthorityDomain domain,
                                  ControlAuthoritySource source,
                                  uint32_t now)
{
    if (((unsigned)domain < CONTROL_DOMAIN_COUNT) && (control_domain_owner[domain] == source)) {
        control_domain_last_tick[domain] = now;
    }
}

void ControlAuthority_ReleaseDomain(ControlAuthorityDomain domain,
                                    ControlAuthoritySource source)
{
    if (((unsigned)domain < CONTROL_DOMAIN_COUNT) && (control_domain_owner[domain] == source)) {
        control_domain_owner[domain] = CONTROL_AUTH_NONE;
    }
}

/**
 * @brief ControlAuthority_GetDomainOwner：底盘控制权和安全状态管理层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
ControlAuthoritySource ControlAuthority_GetDomainOwner(ControlAuthorityDomain domain)
{
    return ((unsigned)domain < CONTROL_DOMAIN_COUNT) ? control_domain_owner[domain] : CONTROL_AUTH_NONE;
}

/**
 * @brief ControlAuthority_TryAcquireAllDomains：底盘控制权和安全状态管理层中的专用函数。
 * @details 本函数是模块对外入口；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
bool ControlAuthority_TryAcquireAllDomains(ControlAuthoritySource source, uint32_t now)
{
    /* 全部获取必须原子成功：失败不能释放调用者原有域，也不能部分抢占其他来源。 */
    if (source == CONTROL_AUTH_NONE || source == CONTROL_AUTH_EMERGENCY ||
        (unsigned)source > CONTROL_AUTH_ROS2_ACCESSORY ||
        control_authority_owner == CONTROL_AUTH_EMERGENCY) return false;
    for (uint8_t i = 0U; i < CONTROL_DOMAIN_COUNT; i++) {
        if (control_domain_owner[i] != CONTROL_AUTH_NONE &&
            control_domain_owner[i] != source && source != CONTROL_AUTH_REMOTE)
            return false;
    }
    for (uint8_t i = 0U; i < CONTROL_DOMAIN_COUNT; i++) {
        if (!ControlAuthority_TryAcquireDomain((ControlAuthorityDomain)i, source, now)) {
            for (uint8_t j = 0U; j < CONTROL_DOMAIN_COUNT; j++) {
                ControlAuthority_ReleaseDomain((ControlAuthorityDomain)j, source);
            }
            return false;
        }
    }
    control_authority_owner = source;
    control_authority_last_tick = now;
    return true;
}

/**
 * @brief ControlAuthority_TouchAllDomains：底盘控制权和安全状态管理层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void ControlAuthority_TouchAllDomains(ControlAuthoritySource source, uint32_t now)
{
    for (uint8_t i = 0U; i < CONTROL_DOMAIN_COUNT; i++) {
        ControlAuthority_TouchDomain((ControlAuthorityDomain)i, source, now);
    }
}

/**
 * @brief ControlAuthority_ReleaseAllDomains：底盘控制权和安全状态管理层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void ControlAuthority_ReleaseAllDomains(ControlAuthoritySource source)
{
    for (uint8_t i = 0U; i < CONTROL_DOMAIN_COUNT; i++) {
        ControlAuthority_ReleaseDomain((ControlAuthorityDomain)i, source);
    }
    if (control_authority_owner == source) {
        control_authority_owner = CONTROL_AUTH_NONE;
    }
}

/**
 * @brief ControlAuthority_ClearAutomaticDomains：底盘控制权和安全状态管理层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void ControlAuthority_ClearAutomaticDomains(void)
{
    for (uint8_t i = 0U; i < CONTROL_DOMAIN_COUNT; i++) {
        if ((control_domain_owner[i] != CONTROL_AUTH_REMOTE) &&
            (control_domain_owner[i] != CONTROL_AUTH_EMERGENCY)) {
            control_domain_owner[i] = CONTROL_AUTH_NONE;
        }
    }
    if ((control_authority_owner != CONTROL_AUTH_REMOTE) &&
        (control_authority_owner != CONTROL_AUTH_EMERGENCY)) {
        control_authority_owner = CONTROL_AUTH_NONE;
    }
}

/**
 * @brief ControlAuthority_Init：底盘控制权和安全状态管理层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void ControlAuthority_Init(uint32_t now)
{
    control_authority_owner = CONTROL_AUTH_NONE;
    control_authority_last_tick = now;
    for (uint8_t i = 0U; i < CONTROL_DOMAIN_COUNT; i++) {
        control_domain_owner[i] = CONTROL_AUTH_NONE;
        control_domain_last_tick[i] = now;
    }
}

/**
 * @brief ControlAuthority_TryAcquire：底盘控制权和安全状态管理层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
bool ControlAuthority_TryAcquire(ControlAuthoritySource source, uint32_t now)
{
    /* 不允许请求空权限或将急停作为普通权限申请 */
    if ((source == CONTROL_AUTH_NONE) || (source == CONTROL_AUTH_EMERGENCY) ||
        ((unsigned)source > CONTROL_AUTH_ROS2_ACCESSORY)) {
        return false;
    }
    
    /* 如果当前处于急停锁定状态，拒绝任何普通控制申请 */
    if (control_authority_owner == CONTROL_AUTH_EMERGENCY) {
        return false;
    }

    /* 
     * 权限抢占规则：
     * 1. 人工遥控可以抢占 ROS2 自动控制，支持随时人工接管。
     * 2. 自动控制不能反向抢占已经主动接管的人工遥控。
     * 3. 如果当前有其他人占用控制权，则拒绝申请。
     */
    if ((control_authority_owner != CONTROL_AUTH_NONE) &&
        (control_authority_owner != source) &&
        !((ControlAuthority_IsRos2Source(control_authority_owner) &&
           (source == CONTROL_AUTH_REMOTE)))) {
        return false;
    }

    /* 成功取得控制权，重置心跳时间 */
    control_authority_owner = source;
    control_authority_last_tick = now;
    return true;
}

/**
 * @brief ControlAuthority_Touch：底盘控制权和安全状态管理层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void ControlAuthority_Touch(ControlAuthoritySource source, uint32_t now)
{
    /* 只有当调用者确实是当前控制权拥有者时，才允许喂狗 */
    if (control_authority_owner == source) {
        control_authority_last_tick = now;
    }
}

/**
 * @brief ControlAuthority_Release：底盘控制权和安全状态管理层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void ControlAuthority_Release(ControlAuthoritySource source)
{
    /* 主动释放控制权，只有自己能释放自己的控制权 */
    if (control_authority_owner == source) {
        control_authority_owner = CONTROL_AUTH_NONE;
    }
}

/**
 * @brief ControlAuthority_Update：底盘控制权和安全状态管理层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
ControlAuthoritySource ControlAuthority_Update(uint32_t now)
{
    ControlAuthoritySource expired = CONTROL_AUTH_NONE;
    uint32_t timeout = ControlAuthority_GetTimeout(control_authority_owner);

    if ((timeout != 0U) && ((now - control_authority_last_tick) > timeout)) {
        expired = control_authority_owner;
        control_authority_owner = CONTROL_AUTH_NONE;
    }

    /* 每次只释放并上报一个 domain，保证调用方不会漏掉停止处理。 */
    if (expired == CONTROL_AUTH_NONE) {
        for (uint8_t i = 0U; i < CONTROL_DOMAIN_COUNT; i++) {
            uint32_t domain_timeout = ControlAuthority_GetTimeout(control_domain_owner[i]);
            if ((domain_timeout != 0U) &&
                ((now - control_domain_last_tick[i]) > domain_timeout)) {
                expired = control_domain_owner[i];
                control_domain_owner[i] = CONTROL_AUTH_NONE;
                break;
            }
        }
    }
    return expired;
}

/**
 * @brief ControlAuthority_GetOwner：底盘控制权和安全状态管理层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
ControlAuthoritySource ControlAuthority_GetOwner(void)
{
    return control_authority_owner;
}

/**
 * @brief ControlAuthority_IsRemoteAllowed：底盘控制权和安全状态管理层中的专用函数。
 * @details 本函数是模块对外入口；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
bool ControlAuthority_IsRemoteAllowed(void)
{
    /* 空闲状态或者已经是遥控控制时，允许遥控器下发数据 */
    return (control_authority_owner == CONTROL_AUTH_NONE) ||
           (control_authority_owner == CONTROL_AUTH_REMOTE);
}

/**
 * @brief ControlAuthority_IsRos2Active：底盘控制权和安全状态管理层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
bool ControlAuthority_IsRos2Active(void)
{
    if (ControlAuthority_IsRos2Source(control_authority_owner)) {
        return true;
    }
    for (uint8_t i = 0U; i < CONTROL_DOMAIN_COUNT; i++) {
        if (ControlAuthority_IsRos2Source(control_domain_owner[i])) {
            return true;
        }
    }
    return false;
}

/**
 * @brief ControlAuthority_SetEmergency：底盘控制权和安全状态管理层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void ControlAuthority_SetEmergency(bool active, uint32_t now)
{
    if (active) {
        /* 进入急停：强制覆写拥有者，并记录时间戳 */
        control_authority_owner = CONTROL_AUTH_EMERGENCY;
        control_authority_last_tick = now;
        /* 清除旧运动租约，解除急停后必须由新的显式命令重新获取。 */
        for (uint8_t i = 0U; i < CONTROL_DOMAIN_COUNT; ++i)
            control_domain_owner[i] = CONTROL_AUTH_NONE;
    } else if (control_authority_owner == CONTROL_AUTH_EMERGENCY) {
        /* 解除急停：退回到空闲状态 */
        control_authority_owner = CONTROL_AUTH_NONE;
        control_authority_last_tick = now;
    }
}

/**
 * @brief 初始化机器人安全与报警管理器状态
 */
void RobotSafety_Init(void)
{
    robot_fault_code = ROBOT_FAULT_NONE;
    robot_fault_detail = 0U;
    robot_fault_active = 0U;
    robot_takeover_request = 0U;
}

/**
 * @brief 周期更新安全状态（当前预留给未来添加复杂的超时逻辑）
 */
void RobotSafety_Update(uint32_t now)
{
    (void)now;
}

/**
 * @brief 触发安全报警，记录故障代码并请求强制接管
 * @param code 故障类型代码（通信超时、驱动器报警等）
 * @param detail 故障的附加详细信息（如错误计数值等）
 * @param now 当前系统 Tick（毫秒）
 */
void RobotSafety_ReportFault(RobotFaultCode code, uint16_t detail, uint32_t now)
{
    (void)now;
    if (code == ROBOT_FAULT_NONE) return;
    /* 只记录第一次引发报警的故障，后续连带引发的故障不覆盖原故障码 */
    if (robot_fault_active == 0U) {
        robot_fault_code = code;
        robot_fault_detail = detail;
    }
    robot_fault_active = 1U;
    robot_takeover_request = 1U;
}

/**
 * @brief 清除当前所有的安全报警和接管请求标志
 */
void RobotSafety_ClearFault(void)
{
    robot_fault_code = ROBOT_FAULT_NONE;
    robot_fault_detail = 0U;
    robot_fault_active = 0U;
    robot_takeover_request = 0U;
}

/**
 * @brief 检查系统当前是否有未消除的安全报警
 */
bool RobotSafety_IsAlarmActive(void)
{
    return robot_fault_active != 0U;
}

/**
 * @brief 检查是否产生了安全接管请求
 */
bool RobotSafety_IsTakeoverRequested(void)
{
    return robot_takeover_request != 0U;
}

/**
 * @brief 获取当前的故障状态码
 */
RobotFaultCode RobotSafety_GetFaultCode(void)
{
    return robot_fault_code;
}

/**
 * @brief 获取当前故障的详细附加值
 */
uint16_t RobotSafety_GetFaultDetail(void)
{
    return robot_fault_detail;
}

/**
 * @brief 综合生成用于返回给上位机的安全状态标志字
 * @return 按位编码的安全标识（通信超时、电机故障等）
 */
uint16_t RobotSafety_GetStatusFlags(void)
{
    uint16_t flags = 0U;
    if (robot_fault_active != 0U) flags |= ROBOT_SAFETY_FLAG_ALARM;
    if (robot_takeover_request != 0U) flags |= ROBOT_SAFETY_FLAG_TAKEOVER_REQUEST;
    if ((robot_fault_code >= ROBOT_FAULT_ROS2_CHASSIS_TIMEOUT) &&
        (robot_fault_code <= ROBOT_FAULT_REMOTE_INVALID_FRAME)) {
        flags |= ROBOT_SAFETY_FLAG_COMM_TIMEOUT;
    }
    if (robot_fault_code == ROBOT_FAULT_MOTOR_FAULT) flags |= ROBOT_SAFETY_FLAG_MOTOR_FAULT;
    return flags;
}
