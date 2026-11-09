/**
 * @file vehicle_config.c
 * @brief 默认装配模板、独立模块配置、固定资源表和纯数据校验实现。
 *
 * 文件内只有常量表和无副作用的检查，不会初始化外设或发送动作命令。
 * 增减附件只改配置 modules，不必新增车型或修改附件驱动；profile 只是初始模板来源。
 * 新增底盘构型需扩展 chassis 模型校验；新增默认装配模板才扩展 profile 和 profiles 表。
 * 新增模块时还须扩展资源/依赖表，驱动实现完成后才能更新 compiled 能力位图。
 */
#include "config/vehicle_config.h"
#include "config/board_parameters.h"
#include "config/robot_boot_config.h"

#include <math.h>

/* 仅用于本文件静态表，避免反复书写模块枚举全名；参数必须是枚举后缀。 */
#define MOD(name) VEHICLE_MODULE_BIT(VEHICLE_MODULE_##name)
/* 四电机车当前默认未装 TB6612/舵机，不限制后续添加；两种设备共享 RS485 服务。 */
#define DUCT_MODULES (VEHICLE_MODULES_CORE | MOD(RS485) | MOD(SCAN) | \
                     MOD(AUX_AXES))

/*
 * 迁移基线，来自目标 RDK chassis_motor.h；目前不替代其运行时参数。
 * 初始化顺序：model、轮半径 m、轮距 m、驱动器比、机械比、型号、活动位图、CAN ID、方向。
 * 履带 0x0A=bit1|bit3，仅使用 M2/M4；四轮 0x0F 使用全部槽位。
 * 履带驱动器比/机械比≈0.384064：反馈乘此系数，指令乘倒数，均由 chassis 层处理。
 * 四轮两种减速比一致，无需额外缩放。这里不改变转矩标定或 CAN 编码 VMAX。
 */
#define TRACKED_CHASSIS { \
    VEHICLE_CHASSIS_TRACKED_2WD, BOARD_TRACKED_RADIUS_MM / 1000.0f, BOARD_TRACKED_TRACK_MM / 1000.0f, BOARD_TRACKED_DRIVER_RATIO, BOARD_TRACKED_PHYSICAL_RATIO, \
    3519U, 0x0AU, {1U, 2U, 3U, 4U}, {0, -1, 0, 1} }
#define FOUR_WHEEL_CHASSIS { \
    VEHICLE_CHASSIS_FOUR_WHEEL, BOARD_FOUR_WHEEL_RADIUS_MM / 1000.0f, BOARD_FOUR_WHEEL_TRACK_MM / 1000.0f, BOARD_FOUR_WHEEL_GEAR_RATIO, BOARD_FOUR_WHEEL_GEAR_RATIO, \
    2325U, 0x0FU, {1U, 2U, 3U, 4U}, {1, 1, -1, -1} }

/*
 * 数组索引必须与 VehicleProfile 枚举一致。required 当前保守地等于全部启用模块。
 * 0U 从站地址仅用于该车型未启用的附件，不代表允许广播运动指令。
 * review_required=false 只表示用户确认了装配组合，不表示驱动/实机验收通过。
 */
static const VehicleConfig profiles[VEHICLE_PROFILE_COUNT] = {
    {VEHICLE_PROFILE_RDK_TRACKED, "rdk_tracked", false,
     VEHICLE_MODULES_RDK_CURRENT, VEHICLE_MODULES_RDK_CURRENT,
     TRACKED_CHASSIS, 0U, 0U},
    /* 四电机默认启用扫查/升降；用户于本轮要求虚拟轴暂缓，不加入装配。
     * 两电机车的舵机暂不用，不加入启用位图；新舵机接线与虚拟轴冲突。
     * 模块组合确认不表示附件驱动已迁移或实车联调完成。 */
    {VEHICLE_PROFILE_DUCT_FOUR_WHEEL, "duct_four_wheel", false,
     DUCT_MODULES, DUCT_MODULES, FOUR_WHEEL_CHASSIS, 1U, 2U}
};

/*
 * 按模块编号索引，声明其独占资源及所需服务。固定接线来源为 Core/Src、Core/Inc。
 * TIM1 整体独占：舵机与虚拟轴共用 PE13/PE9，但时基和引脚模式不同，不能并存。
 * 不在两个 Modbus 设备上重复声明 UART3 独占位，否则会把合法共享误判成冲突。
 * 总线设备的应答互斥、超时、停止优先级属于后续 RS485 调度，不由这张表保证。
 */
static const VehicleModuleHardware hardware[VEHICLE_MODULE_COUNT] = {
    [VEHICLE_MODULE_POWER] = {"power", VEHICLE_RESOURCE_POWER_PC13_PC14_PC15,
        0U, "PC13/PC14 main power; PC15 5V"},
    [VEHICLE_MODULE_HOST_LINK] = {"host", VEHICLE_RESOURCE_USART1_PA9_PA10,
        0U, "USART1 PA9 TX / PA10 RX; 921600 8N1"},
    [VEHICLE_MODULE_REMOTE] = {"remote", VEHICLE_RESOURCE_UART5_PC12_PD2,
        0U, "UART5 PD2 RX / PC12 TX reserved; SBUS 100000"},
    [VEHICLE_MODULE_CHASSIS] = {"chassis",
        VEHICLE_RESOURCE_FDCAN1_PD0_PD1 | VEHICLE_RESOURCE_TIM3,
        MOD(POWER), "FDCAN1 PD0 RX / PD1 TX; classic CAN 1Mbps; TIM3"},
    [VEHICLE_MODULE_PROBE] = {"probe",
        VEHICLE_RESOURCE_TIM2_PA0_PA2 | VEHICLE_RESOURCE_PROBE_PC10_PC11_PE0_PE1,
        MOD(POWER), "M1 PA2 TIM2_CH3 PC11/PC10; M2 PA0 TIM2_CH1 PE1/PE0"},
    [VEHICLE_MODULE_RS485] = {"rs485", VEHICLE_RESOURCE_USART3_PD8_PD9_PB14,
        0U, "USART3 PD8 TX / PD9 RX; PB14 DE; 115200 8N1"},
    /* 设备通过依赖共享总线，不各自独占 UART3；事务互斥由总线调度实现。 */
    [VEHICLE_MODULE_SCAN] = {"scan", 0U, MOD(POWER) | MOD(RS485),
        "DMTP node 1; home switch on driver X1"},
    [VEHICLE_MODULE_AUX_AXES] = {"aux_axes", 0U, MOD(POWER) | MOD(RS485),
        "MD2202 node 2; axis 1 lift / axis 2 pushrod"},
    [VEHICLE_MODULE_PULSE] = {"pulse", VEHICLE_RESOURCE_TIM1_PE13_PE9,
        0U, "PE13 TIM1_CH3; PE9 DIR; TIM1_UP IRQ"},
    [VEHICLE_MODULE_SERVO] = {"servo", VEHICLE_RESOURCE_TIM1_PE13_PE9,
        MOD(POWER), "servo1 PE13 TIM1_CH3; servo2 PE9 TIM1_CH1; 50Hz"}
};

VehicleConfigResult VehicleConfig_GetBoot(VehicleConfig *config)
{
    if (config == NULL) return VEHICLE_CONFIG_INVALID_ARGUMENT;
    if (ROBOT_BOOT_CHASSIS_MODEL != VEHICLE_CHASSIS_TRACKED_2WD &&
        ROBOT_BOOT_CHASSIS_MODEL != VEHICLE_CHASSIS_FOUR_WHEEL)
        return VEHICLE_CONFIG_INVALID_CHASSIS;
    *config = *VehicleConfig_Get(ROBOT_BOOT_CHASSIS_MODEL == VEHICLE_CHASSIS_TRACKED_2WD ?
        VEHICLE_PROFILE_RDK_TRACKED : VEHICLE_PROFILE_DUCT_FOUR_WHEEL);
    config->modules = ROBOT_BOOT_MODULES;
    config->required_modules = ROBOT_BOOT_REQUIRED_MODULES;
    config->scan_node_id = ROBOT_BOOT_SCAN_NODE_ID;
    config->md2202_node_id = ROBOT_BOOT_LIFT_NODE_ID;
    config->review_required = ROBOT_BOOT_CONFIGURATION_CONFIRMED == 0U;
    return VehicleConfig_CheckBoot(config, VEHICLE_MODULES_COMPILED);
}

const VehicleConfig *VehicleConfig_Get(VehicleProfile profile)
{
    /* 转 unsigned 同时拦截负枚举和超上界值；通过后才可作为数组下标。 */
    return (unsigned)profile < VEHICLE_PROFILE_COUNT ? &profiles[profile] : NULL;
}

VehicleConfigResult VehicleConfig_SetModules(VehicleConfig *config,
                                           VehicleModuleMask modules,
                                           VehicleModuleMask required_modules)
{
    VehicleConfig candidate;
    VehicleConfigResult result;
    if (config == NULL) return VEHICLE_CONFIG_INVALID_ARGUMENT;

    /* 先检查副本，避免失败后留下只改了一半的模块/依赖组合。 */
    candidate = *config;
    candidate.modules = modules;
    candidate.required_modules = required_modules;
    result = VehicleConfig_Validate(&candidate);
    if (result != VEHICLE_CONFIG_OK) return result;

    /* 装配变化需重新确认，不能继承模板原有的已确认状态直接上电动作。 */
    if (candidate.modules != config->modules ||
        candidate.required_modules != config->required_modules) {
        candidate.review_required = true;
    }
    *config = candidate;
    return VEHICLE_CONFIG_OK;
}

bool VehicleConfig_HasModule(const VehicleConfig *config, VehicleModule module)
{
    /* 先检查编号再移位，防止负数或超位宽移位；只回答“配置启用”，无 IO。 */
    return config != NULL && (unsigned)module < VEHICLE_MODULE_COUNT &&
           (config->modules & VEHICLE_MODULE_BIT(module)) != 0U;
}

const VehicleModuleHardware *VehicleConfig_GetModuleHardware(VehicleModule module)
{
    /* 返回静态只读描述，调用者不需要释放，也不能修改表中的接线字符串。 */
    return (unsigned)module < VEHICLE_MODULE_COUNT ? &hardware[module] : NULL;
}

/**
 * @brief 检查当前两种底盘的机械数据与固定电机槽位。
 * @param c 必须非空，由外层 Validate 完成空指针检查后传入。
 * @return true 表示数据自洽，不代表几何已实测、驱动器在线或运动安全。
 * @note 固定地址必须与 dm_motor_ctrl.c 的 motor_cfg 一致，不支持仅改配置换 CAN ID。
 */
static bool valid_chassis(const VehicleChassisConfig *c)
{
    uint8_t expected_mask;
    /* 先确定构型要求，再检查共同几何约束，避免接受任意未知车型。 */
    if (c->model == VEHICLE_CHASSIS_FOUR_WHEEL) {
        expected_mask = 0x0FU;
        if (c->motor_model != 2325U) return false;
    } else if (c->model == VEHICLE_CHASSIS_TRACKED_2WD) {
        expected_mask = 0x0AU;
        if (c->motor_model != 3519U) return false;
    } else {
        return false;
    }
    /* 必须显式排除 NaN/Inf：仅用大小比较无法可靠拒绝 NaN。 */
    if (!isfinite(c->wheel_radius_m) || c->wheel_radius_m < 0.005f ||
        c->wheel_radius_m > 0.300f || !isfinite(c->track_width_m) ||
        c->track_width_m < 0.050f || c->track_width_m > 2.000f ||
        !isfinite(c->driver_gear_ratio) || c->driver_gear_ratio <= 0.0f ||
        !isfinite(c->physical_gear_ratio) || c->physical_gear_ratio <= 0.0f ||
        c->active_motor_mask != expected_mask) return false;
    for (unsigned i = 0U; i < 4U; ++i) {
        /* 现有驱动地址固定；改地址必须同时迁移底层驱动。 */
        if (c->motor_can_id[i] != i + 1U) return false;
        if ((expected_mask & (1U << i)) != 0U) {
            /* 活动槽位只能取 ±1；未使用槽位必须为 0，避免误发电机命令。 */
            if (c->motor_direction[i] != 1 && c->motor_direction[i] != -1)
                return false;
        } else if (c->motor_direction[i] != 0) return false;
    }
    return true;
}

VehicleConfigResult VehicleConfig_Validate(const VehicleConfig *config)
{
    uint32_t used_resources = 0U;
    /* 1. 指针/标签检查必须先执行，后面才可以安全解引用配置。 */
    if (config == NULL || config->name == NULL || config->name[0] == '\0' ||
        (unsigned)config->profile >= VEHICLE_PROFILE_COUNT)
        return VEHICLE_CONFIG_INVALID_ARGUMENT;
    /* 2. 拒绝未知模块位；必需集合不能越过启用集合，也不能遗漏核心服务。 */
    if ((config->modules & ~VEHICLE_MODULES_ALL) != 0U ||
        (config->required_modules & ~config->modules) != 0U ||
        (config->required_modules & VEHICLE_MODULES_CORE) != VEHICLE_MODULES_CORE)
        return VEHICLE_CONFIG_INVALID_MODULES;
    /* 3. 仅检查启用模块：依赖存在、必需依赖闭合、独占资源不重复。 */
    for (unsigned i = 0U; i < VEHICLE_MODULE_COUNT; ++i) {
        if ((config->modules & VEHICLE_MODULE_BIT(i)) == 0U) continue;
        if ((config->modules & hardware[i].dependencies) != hardware[i].dependencies)
            return VEHICLE_CONFIG_MISSING_DEPENDENCY;
        if ((config->required_modules & VEHICLE_MODULE_BIT(i)) != 0U &&
            (config->required_modules & hardware[i].dependencies) != hardware[i].dependencies)
            return VEHICLE_CONFIG_MISSING_DEPENDENCY;
        if ((used_resources & hardware[i].exclusive_resources) != 0U)
            return VEHICLE_CONFIG_RESOURCE_CONFLICT;
        used_resources |= hardware[i].exclusive_resources;
    }
    /* 4. 只检查底盘自身一致性。profile 是模板来源，不限制底盘或附件组合。 */
    if (!valid_chassis(&config->chassis)) return VEHICLE_CONFIG_INVALID_CHASSIS;
    /*
     * 5. 仅检查启用的附件地址，未装设备可保留 0 占位。
     * 工程统一限制 1..247；MD2202 手册更宽的范围不是本配置允许范围。
     * 两设备共享 UART3 时站号不得相同，否则同一请求可能引起应答冲突。
     */
    if (((config->modules & MOD(SCAN)) != 0U &&
         (config->scan_node_id == 0U || config->scan_node_id > 247U)) ||
        ((config->modules & MOD(AUX_AXES)) != 0U &&
         (config->md2202_node_id == 0U || config->md2202_node_id > 247U)) ||
        ((config->modules & (MOD(SCAN) | MOD(AUX_AXES))) == (MOD(SCAN) | MOD(AUX_AXES)) &&
         config->scan_node_id == config->md2202_node_id))
        return VEHICLE_CONFIG_INVALID_ADDRESS;
    return VEHICLE_CONFIG_OK;
}

VehicleConfigResult VehicleConfig_CheckBoot(const VehicleConfig *config,
                                          VehicleModuleMask compiled_modules)
{
    /* 保留具体配置错误，而不是一律折叠成“驱动缺失”，便于上层给出明确诊断。 */
    VehicleConfigResult result = VehicleConfig_Validate(config);
    if (result != VEHICLE_CONFIG_OK) return result;
    if ((compiled_modules & ~VEHICLE_MODULES_ALL) != 0U)
        return VEHICLE_CONFIG_INVALID_MODULES;
    /* 先确认装配，再判断实现能力；ALL 只适用于测试，不能代替真实编译能力。 */
    if (config->review_required) return VEHICLE_CONFIG_REVIEW_REQUIRED;
    if ((config->modules & ~compiled_modules) != 0U)
        return VEHICLE_CONFIG_DRIVER_MISSING;
    /* 当前RS485驱动按源工程为MD2202地址2执行80ms节流。
     * 通用Validate允许审查未来配置；实际开机必须符合已链接驱动的地址限制，
     * 避免先通过配置、打开公共电源后才在设备Init处失败。 */
    if (((config->modules & MOD(AUX_AXES)) != 0U && config->md2202_node_id != 2U) ||
        ((config->modules & MOD(SCAN)) != 0U && config->scan_node_id == 2U))
        return VEHICLE_CONFIG_INVALID_ADDRESS;
    return VEHICLE_CONFIG_OK;
}
