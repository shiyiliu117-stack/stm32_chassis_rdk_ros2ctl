/**
 * @file vehicle_config.h
 * @brief 整车配置、模块依赖和固定板级资源的公共类型与只读查询接口。
 *
 * 使用顺序：复制 Get(profile) 的默认值 -> SetModules() -> 人工确认 -> CheckBoot()。
 * Validate 负责检查配置本身，CheckBoot 再检查人工确认与编译支持。
 * 即使检查通过，仍需 Robot 实现层初始化设备并验证反馈，不能直接开始运动。
 *
 * 本模块不依赖 HAL，不访问 GPIO/CAN/UART，不修改现有底盘参数。
 * main 使用启动配置初始化模块；运行中不允许热切换附件组合。
 * 默认配置为静态只读对象，可在主机上单元测试；不要把结构体直接 memcpy 到串口。
 */
#ifndef VEHICLE_CONFIG_H
#define VEHICLE_CONFIG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 底盘构型：数值必须与既有 A5 参数 0x0B、Humble CHASSIS_MODEL_* 一致。 */
typedef enum {
    VEHICLE_CHASSIS_FOUR_WHEEL = 0,  /**< 四轮，Motor1～4 均参与驱动。 */
    VEHICLE_CHASSIS_TRACKED_2WD = 1  /**< 两电机，Motor2 左侧、Motor4 右侧。 */
} VehicleChassisModel;

/**
 * 默认配置模板：提供底盘和附件的初始值，仅供固件内部使用，不是模块使用白名单。
 * 从模板复制出配置后，可独立选择底盘和启用模块，无需新增车型枚举。
 * 特别注意：RDK_TRACKED 的 profile=0，但其线上 chassis_model=1。
 * COUNT 是数组边界，不是合法配置；不得将 profile 当成参数 0x0B 的值。
 */
typedef enum {
    VEHICLE_PROFILE_RDK_TRACKED = 0,
    VEHICLE_PROFILE_DUCT_FOUR_WHEEL,
    VEHICLE_PROFILE_COUNT
} VehicleProfile;

/** 模块编号兼作位图下标；不是 CAN 地址、Modbus 地址或执行轴编号。 */
typedef enum {
    VEHICLE_MODULE_POWER = 0,    /**< 公共电源控制，不是运动执行器。 */
    VEHICLE_MODULE_HOST_LINK,    /**< USART1 上位机 A5/B5 通信。 */
    VEHICLE_MODULE_REMOTE,       /**< UART5 SBUS 人工接管。 */
    VEHICLE_MODULE_CHASSIS,      /**< 达妙底盘电机整体。 */
    VEHICLE_MODULE_PROBE,        /**< 两路 TB6612 开环探头电机整体。 */
    VEHICLE_MODULE_RS485,        /**< USART3 扫查总线服务。 */
    VEHICLE_MODULE_SCAN,         /**< 扫查电机（设备协议为 DMTP）。 */
    VEHICLE_MODULE_AUX_AXES,     /**< USART2 上两台独立 YDMTMCA。 */
    VEHICLE_MODULE_PULSE,        /**< 预留编号；用户暂缓实现虚拟轴，当前不能启用。 */
    VEHICLE_MODULE_SERVO,        /**< 两路舵机；当前两种配置均不启用。 */
    VEHICLE_MODULE_COUNT         /**< 数组边界；当前位图最多允许 32 个模块。 */
} VehicleModule;

/** 一个置位位表示对应模块属于集合；configured/compiled/ready 必须分别保存。 */
typedef uint32_t VehicleModuleMask;
/** module 必须是 0..VEHICLE_MODULE_COUNT-1，宏本身不执行越界检查。 */
#define VEHICLE_MODULE_BIT(module) (UINT32_C(1) << (module))
/** 仅用于检查未知位，不表示所有模块能够共存或已编译。 */
#define VEHICLE_MODULES_ALL ((UINT32_C(1) << VEHICLE_MODULE_COUNT) - 1U)
/** 两种车型必须保留的基础服务；这些模块也必须列入 required_modules。 */
#define VEHICLE_MODULES_CORE \
    (VEHICLE_MODULE_BIT(VEHICLE_MODULE_POWER) | \
     VEHICLE_MODULE_BIT(VEHICLE_MODULE_HOST_LINK) | \
     VEHICLE_MODULE_BIT(VEHICLE_MODULE_REMOTE) | \
     VEHICLE_MODULE_BIT(VEHICLE_MODULE_CHASSIS))
/** 旧 RDK 基础装配，用于默认模板；不是完整编译能力集合。 */
#define VEHICLE_MODULES_RDK_CURRENT \
    (VEHICLE_MODULES_CORE | VEHICLE_MODULE_BIT(VEHICLE_MODULE_PROBE))
/** 此固件编译的模块；就绪状态必须通过各驱动另行查询。 */
#define VEHICLE_MODULES_COMPILED (VEHICLE_MODULES_RDK_CURRENT | \
    VEHICLE_MODULE_BIT(VEHICLE_MODULE_RS485) | VEHICLE_MODULE_BIT(VEHICLE_MODULE_SCAN) | \
    VEHICLE_MODULE_BIT(VEHICLE_MODULE_AUX_AXES) | \
    VEHICLE_MODULE_BIT(VEHICLE_MODULE_SERVO))

/** 底盘机械基线。后续接入时应消除与 chassis_motor.h 的重复参数来源。 */
typedef struct {
    VehicleChassisModel model;    /**< 底盘构型，影响槽位掩码和电机型号检查。 */
    float wheel_radius_m;        /**< 实际驱动轮半径，单位 m；配置范围 0.005～0.300。 */
    float track_width_m;         /**< 左右轮/履带中心距，单位 m；范围 0.050～2.000。 */
    float driver_gear_ratio;     /**< 驱动器解释输出轴速度时使用的减速比，必须有限且 >0。 */
    float physical_gear_ratio;   /**< 实际机构减速比，必须有限且 >0；与前者可能不同。 */
    uint16_t motor_model;         /* 2325 / 3519 */
    uint8_t active_motor_mask;    /* bit0..3 = Motor1..4 */
    uint8_t motor_can_id[4];      /* 固定槽位 M1,M2,M3,M4 */
    int8_t motor_direction[4];    /* 活动槽位 ±1，未使用槽位 0 */
} VehicleChassisConfig;

/**
 * 一份整车配置。所有成员均为描述数据，不含 HAL 句柄或执行器状态。
 * 模块启用不能代替设备在线/初始化成功。required 必须是 modules 的子集，
 * 且必需模块依赖的总线/电源服务也必须是必需项。
 */
typedef struct {
    VehicleProfile profile;      /**< 初始模板来源，不限制 chassis.model 或 modules；实际构型看 chassis。 */
    const char *name;             /**< 非空可读名称；返回的默认配置字符串为静态存储。 */
    bool review_required;         /* 未确认组合禁止启动；不是实车认证标志 */
    VehicleModuleMask modules;    /* 配置要启用的模块 */
    VehicleModuleMask required_modules; /* 激活时必须就绪，须为 modules 子集 */
    VehicleChassisConfig chassis; /**< 仅描述底盘，不包含未标定的扫描机构行程。 */
    uint8_t scan_node_id;         /* 扫查电机：共享 USART3 上的 Modbus 从站 */
    uint8_t ydmt_node_id[2];      /* 辅助轴 M1、M2 分别对应的 USART2 Modbus 地址。 */
} VehicleConfig;

/* 本板固定接线的资源组；独占整个 TIM2，避免只检查通道而漏掉时基冲突。 */
typedef enum {
    VEHICLE_RESOURCE_POWER_PC13_PC14_PC15 = 1U << 0,
    VEHICLE_RESOURCE_USART1_PA9_PA10 = 1U << 1,
    VEHICLE_RESOURCE_UART5_PC12_PD2 = 1U << 2,
    VEHICLE_RESOURCE_FDCAN1_PD0_PD1 = 1U << 3,
    VEHICLE_RESOURCE_TIM3 = 1U << 4,
    VEHICLE_RESOURCE_TIM2_PA0_PA2 = 1U << 5,
    VEHICLE_RESOURCE_PROBE_PC10_PC11_PE0_PE1 = 1U << 6,
    VEHICLE_RESOURCE_USART3_PD8_PD9_PB14 = 1U << 7,
    VEHICLE_RESOURCE_TIM1_PE13_PE9 = 1U << 8,
    VEHICLE_RESOURCE_USART2_PD4_PD5_PD6 = 1U << 9
} VehicleResource;

/**
 * 固定板级资源描述。exclusive_resources 位重叠即冲突。
 * USART3 扫查与 USART2 辅助轴使用独立总线，由各自的 RS485 实例调度。
 * wiring 是人工阅读的接线说明，改它不会改变 CubeMX GPIO/时钟配置。
 */
typedef struct {
    const char *name;              /**< 模块短名，静态只读字符串。 */
    uint32_t exclusive_resources;  /**< VehicleResource 位图，可同时占用多个资源组。 */
    VehicleModuleMask dependencies; /**< 本模块启用时必须同时启用的服务集合。 */
    const char *wiring;            /**< 引脚/外设/波特率说明，非可执行配置。 */
} VehicleModuleHardware;

/** 配置校验返回首个失败原因，不是线上 ACK；OK 不代表可安全运动。 */
typedef enum {
    VEHICLE_CONFIG_OK = 0,                /**< 本次检查通过。 */
    VEHICLE_CONFIG_INVALID_ARGUMENT,      /**< 空指针、空名称或无效 profile。 */
    VEHICLE_CONFIG_INVALID_MODULES,       /**< 未知位、required 越界或缺少核心服务。 */
    VEHICLE_CONFIG_MISSING_DEPENDENCY,    /**< 总线/电源依赖未启用或未列入必需项。 */
    VEHICLE_CONFIG_RESOURCE_CONFLICT,    /**< 两模块占用同一独占外设/引脚。 */
    VEHICLE_CONFIG_INVALID_CHASSIS,       /**< 底盘几何、型号、活动槽位或方向不合法。 */
    VEHICLE_CONFIG_INVALID_ADDRESS,       /**< 启用的执行轴从站地址非法或相互冲突。 */
    VEHICLE_CONFIG_REVIEW_REQUIRED,       /**< 组合尚待人工确认，禁止进入初始化。 */
    VEHICLE_CONFIG_DRIVER_MISSING         /**< 配置启用的模块没有对应已编译驱动。 */
} VehicleConfigResult;

/**
 * @brief 取得静态只读的默认整车配置。
 * @param profile 合法内部配置档，不能传线上车型值替代。
 * @return 有效指针或 NULL（越界，包括负值强转）。不分配内存、不改变硬件。
 */
const VehicleConfig *VehicleConfig_Get(VehicleProfile profile);
/** @brief 根据 robot_boot_config.h 生成可写上电配置并校验；无硬件操作。 */
VehicleConfigResult VehicleConfig_GetBoot(VehicleConfig *config);
/**
 * @brief 在可写配置副本上设置启用模块和必需模块，不按车型限制附件。
 * @param config 可写的启动配置，禁止强转并修改 Get 返回的 const 对象。
 * @param modules 期望的完整启用集合；调用方显式包含 RS485 等依赖。
 * @param required_modules 激活必需集合，必须包含核心服务和必需设备的依赖。
 * @return 仅候选配置校验通过才修改原对象；失败不改原配置。
 * @note 先设置新设备所需地址，再调用本函数。模块集合有变化时 review_required=true，
 *       提醒确认接线/装配后再启动；没有变化则保留原确认状态。
 *       不自动补依赖、不访问硬件、不改变底盘数据、不自动取得控制权。
 *       只允许用于未交给 Robot 的启动配置；不是在线热插拔或运行中重配置接口。
 */
VehicleConfigResult VehicleConfig_SetModules(VehicleConfig *config,
                                           VehicleModuleMask modules,
                                           VehicleModuleMask required_modules);
/**
 * @brief 查询配置是否启用了某模块；不检查车型，不代表驱动已编译或设备已就绪。
 * @return config=NULL 或 module 非法时 false；否则返回对应启用位。
 * @note Robot 实现时还须检查 compiled/ready/控制权/安全状态，不能仅据此执行运动。
 */
bool VehicleConfig_HasModule(const VehicleConfig *config, VehicleModule module);
/** @return 模块的静态只读资源描述；module 越界返回 NULL。 */
const VehicleModuleHardware *VehicleConfig_GetModuleHardware(VehicleModule module);
/**
 * @brief 检查配置结构、依赖、独占资源、底盘参数和 RS485 地址。
 * @param config 待检查对象，可为默认配置的本地副本，函数不修改它。
 * @return 第一个失败原因；允许未人工确认的草案通过内部一致性检查。
 * @note 无 IO。检查范围限于当前固定接线，不能发现未建模的外部硬件冲突。
 */
VehicleConfigResult VehicleConfig_Validate(const VehicleConfig *config);
/**
 * @brief 初始化前门禁：先 Validate，再检查人工确认和已编译驱动。
 * @param compiled_modules 当前固件真正实现的模块集合，不可直接填 ALL 绕过检查。
 * @return 缺失任意配置启用模块（包括非必需模块）均返回 DRIVER_MISSING。
 * @note required 用于运行时就绪判定，不允许把未编译的可选模块当作已有功能。
 *       本函数本身不查询设备，后续 Robot 仍需检查反馈、安全状态和控制权。
 */
VehicleConfigResult VehicleConfig_CheckBoot(const VehicleConfig *config,
                                          VehicleModuleMask compiled_modules);

#ifdef __cplusplus
}
#endif
#endif
