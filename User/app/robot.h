/**
 * @file robot.h
 * @brief 整车统一接口契约：生命周期、命令、反馈、停止与异步操作查询。
 *
 * robot.c 将本契约适配到各独立执行器；main 负责先完成底层初始化。
 * 禁止用始终成功的空实现填充。实现时：主循环上下文调用，不在 ISR 发起阻塞 IO；
 * 所有写操作经能力/参数/就绪/控制权/安全校验；停止拥有独立优先处理路径。
 *
 * 公共约定：
 * - 输入/输出指针均须非空，所有浮点输入须有限；违规返回 INVALID_ARGUMENT。
 * - 写命令携带本机生成的 context；source+request_id 用于关联异步结果。
 * - OK 表示同步处理完成，ACCEPTED 只表示已接纳；机械到位须后续反馈确认。
 * - Getter 读取缓存，不得同步等待串口；无样本返回 NOT_READY，过期返回 STALE_FEEDBACK。
 * - tick 均为本机单调毫秒，计算年龄用无符号差值处理回绕，不与 RDK 墙上时间直接相减。
 * - 未启用或未实现的能力返回 UNSUPPORTED；未就绪设备不能仅因已配置就接受运动。
 * - 本结构含 bool/枚举/内存对齐，不能直接作为串口报文；须由协议层逐字段编解码。
 * - 附件驱动与调用入口不得用“两轮/四轮”判断是否支持；按模块 enabled/compiled/ready
 *   判断。底盘类型仅用于轮数、几何、方向和运动学；profile 只是初始模板来源。
 */
#ifndef ROBOT_H
#define ROBOT_H

#include "config/vehicle_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 内部结果，不可直接强转成既有线上 ACK。ACCEPTED 不表示执行完成。 */
typedef enum {
    ROBOT_OK = 0,             /**< 同步操作完成，如成功读取缓存。 */
    ROBOT_ACCEPTED,           /**< 异步请求已接纳，不等于动作完成。 */
    ROBOT_INVALID_ARGUMENT,   /**< 指针、编号、数值或范围不合法。 */
    ROBOT_UNSUPPORTED,        /**< 当前配置未启用该模块，或驱动未实现能力；不是按车型拒绝。 */
    ROBOT_NOT_READY,          /**< 未初始化、未建立参考点或尚无有效反馈。 */
    ROBOT_BUSY,               /**< 普通动作正在执行；不得用来丢弃优先停止请求。 */
    ROBOT_NO_AUTHORITY,       /**< 当前来源没有目标执行域的写权限。 */
    ROBOT_SAFETY_LOCKED,      /**< 急停/安全故障禁止新动作，安全停止仍须可用。 */
    ROBOT_IO_ERROR,           /**< 总线发送/接收等失败。 */
    ROBOT_CONFIG_ERROR,       /**< 配置未确认、资源冲突、驱动缺失等。 */
    ROBOT_STALE_FEEDBACK      /**< 有缓存但已过期，不能作为到位依据。 */
} RobotResult;

/* 内部来源；由 bridge 映射既有 owner=0..4，不能改变旧协议枚举。 */
typedef enum { ROBOT_SOURCE_REMOTE, ROBOT_SOURCE_ROS2, ROBOT_SOURCE_INTERNAL } RobotSource;
/** 请求上下文由协议/遥控适配层创建；每个新动作分配可区分的请求号。 */
typedef struct {
    RobotSource source;
    uint32_t request_id;          /* 操作关联号，不等于只有 8bit 的串口 sequence */
    uint32_t received_tick_ms;    /* 本机接收时间；不能由上位机伪造新鲜度 */
} RobotCommandContext;

/** 异步操作状态；不能根据 ACK_ACCEPTED 直接跳到 SUCCEEDED。 */
typedef enum {
    ROBOT_OP_UNKNOWN,    /**< 无记录，或历史记录已淘汰。 */
    ROBOT_OP_PENDING,    /**< 已排队，尚未实际启动。 */
    ROBOT_OP_RUNNING,    /**< 已开始执行，等待反馈验证结果。 */
    ROBOT_OP_SUCCEEDED,  /**< 完成条件通过，且依赖的反馈有效/新鲜。 */
    ROBOT_OP_FAILED,     /**< 操作失败，result 给出原因。 */
    ROBOT_OP_CANCELLED   /**< 已由停止、人工接管或其他安全路径取消。 */
} RobotOperationState;
/** 查询一项操作的快照；不包含位置值，位置应从相应反馈入口读取。 */
typedef struct {
    RobotOperationState state;  /**< 当前生命周期状态。 */
    RobotResult result;         /**< 最近结果/失败原因；不能仅凭它判断动作完成。 */
    uint32_t updated_tick_ms;   /**< 此状态最后更新的本机单调毫秒时间。 */
} RobotOperation;

/** 整车状态：配置、编译能力、就绪和故障集合分开报告，避免一个 enabled 混淆语义。 */
typedef struct {
    VehicleProfile profile;              /**< 初始配置模板来源，不表示当前附件集合；不是线上0x0B。 */
    VehicleChassisModel chassis_model;    /**< 底盘 0=四轮、1=履带。 */
    VehicleModuleMask configured, compiled, ready, faulted; /**< 分别为启用、实现、就绪、故障模块。 */
    bool active, emergency_latched;       /**< 分别表示已激活、急停锁存；激活不等于正在运动。 */
} RobotStatus;

/**
 * 单轴反馈。各有效位分别判定，不能把“暂时读不到”填成“未触发/无故障”。
 * 实现层须组装时间一致的快照；若设备不提供某字段，保持对应有效位为 false。
 */
typedef struct {
    bool valid;                  /* 位置反馈有效；下列字段另有独立有效位 */
    uint32_t sample_tick_ms;      /**< 收到/采集本次有效样本的本机毫秒时间，非查询时刻。 */
    int32_t position_pulse;       /* MD2202 为驱动器脉冲计数，不证明机构真实位移 */
    bool home_valid, motion_valid, error_valid, limit_valid; /**< 各字段是否有可用依据。 */
    bool homed, moving, limit_active; /**< 依次为已建立原点、正在运动、限位触发。 */
    uint32_t error_code;          /**< 设备原始故障码；error_valid=false 时不可解释。 */
} RobotAxisFeedback;

/** 底盘反馈固定四槽位；两电机车型 M1/M3 的 valid 必须为 false。 */
typedef struct {
    bool valid[4];               /**< 每个槽位是否存在有效采样，不等同于电机使能。 */
    uint32_t sample_tick_ms[4];   /**< 各电机分别记录的源采样时间，不能用发布时刻刷新旧值。 */
    float position_rad[4], velocity_rad_s[4]; /* 实际轮轴，固定 M1..M4 顺序 */
} RobotWheelFeedback;

/** TB6612 没有编码器；该结构仅描述施加命令及其时间。 */
typedef struct {
    bool valid;                  /**< 该 duty 是否确实被接口接受并施加。 */
    uint32_t applied_tick_ms;     /**< 命令最后施加的本机毫秒时间，非真实运动测量时间。 */
    int16_t applied_duty[2];      /* 仅施加的命令，不是实测速度/位置 */
} RobotProbeFeedback;

/** 扫查电机运动曲线：rpm 为驱动器转速，不是底盘轮速或机械直线速度。 */
typedef struct {
    uint16_t start_speed_rpm, run_speed_rpm, accel_ms, decel_ms; /**< 起速、运行转速、加速/减速时间。 */
} RobotScanProfile;

/** 旧扫描遥测所需的缓存字段；不支持的字段必须保持对应有效位为 false。 */
typedef struct {
    int32_t position_pulse;
    int16_t speed_rpm;
    uint16_t raw_status;
    uint32_t sample_tick_ms;
    bool position_valid, speed_valid, status_valid;
    bool motion_valid, moving, in_position_valid, in_position;
    bool pulse_enabled, pulse_busy; /* 本阶段虚拟轴不实现，两者始终 false。 */
} RobotScanTelemetry;

/* 均为毫秒；新运动意图与控制权心跳是不同的看门狗。旧请求重放不续运动。 */
#define ROBOT_COMMAND_MAX_AGE_MS 500U
#define ROBOT_INTENT_TIMEOUT_MS 500U
#define ROBOT_FEEDBACK_MAX_AGE_MS 500U
#define ROBOT_OPERATION_TIMEOUT_MS 30000U
#define ROBOT_OPERATION_HISTORY_SIZE 32U

/** 已编译适配器集合；不表示配置启用或实物在线。PULSE 本阶段不支持。 */
VehicleModuleMask Robot_GetCapabilities(void);
bool Robot_IsModuleEnabled(VehicleModule module);
/** 只读门禁：不会激活、取权或刷新时间戳；启动尚未激活时仍可检查新意图来源。 */
bool Robot_CommandAllowedFor(VehicleModule module, RobotSource source);
/** v=m/s、w=rad/s，运动学由现有 chassis 实现；enable=true 可显式尝试首次激活。 */
RobotResult Robot_SetChassisTwist(const RobotCommandContext *context,
                                float v_m_s, float w_rad_s, bool enable);
/** 装配标定数据不能由“计数设零”推导。reference_verified 仅用于辅助轴的外部参考确认，
 * 不会修改反馈 homed；扫描轴必须仍有驱动实际回零证据。仅内部来源、未激活且静止时配置。 */
typedef struct {
    int32_t minimum_pulse, maximum_pulse;
    bool reference_verified;
    bool home_limit_verified; /**< 本次启动已人工确认 MD2202 零端限位接线/参数；默认 false。 */
} RobotAxisCalibration;
RobotResult Robot_ConfigureAxisCalibration(const RobotCommandContext *context,
    VehicleModule module, uint8_t axis_id, const RobotAxisCalibration *calibration);
/** 遥控新意图的门禁，验证新鲜度/就绪/安全并取得目标执行域；查询不得调用。 */
RobotResult Robot_CanCommand(const RobotCommandContext *context, VehicleModule module);
/** 只续已有相同来源控制权，不能取权、不能刷新持续运动的新意图超时。 */
RobotResult Robot_TouchLease(VehicleModuleMask modules, const RobotCommandContext *context);
RobotResult Robot_Heartbeat(const RobotCommandContext *context, VehicleModuleMask modules);
/** A5 构型入口：静止时可配置；同构型不重复初始化或清空编码器。 */
RobotResult Robot_ConfigureChassis(const RobotCommandContext *context, uint16_t model);
/** 返回配置副本，并以底盘当前构型/几何/补偿参数覆盖启动模板。 */
RobotResult Robot_GetConfig(VehicleConfig *config);
/** 兼容旧0x30/33：request_enable=false 保持使能状态，不表示失能。 */
RobotResult Robot_SetWheelSpeedsLegacy(const RobotCommandContext *context,
                                      const float wheel_rad_s[4], bool request_enable);
RobotResult Robot_GetScanTelemetry(RobotScanTelemetry *telemetry);
/** 显式清除故障或急停；仅静止、停止已确认、硬件故障已消除时允许，不恢复动作。 */
RobotResult Robot_ClearFault(const RobotCommandContext *context);
RobotResult Robot_ResetEmergency(const RobotCommandContext *context);
typedef struct {
    bool command_valid, output_enabled;
    float applied_angle_deg; /* 已接受的 PWM 目标，不是实测角度。 */
    uint32_t applied_tick_ms;
} RobotServoFeedback;
RobotResult Robot_GetServoFeedback(uint8_t servo_id, RobotServoFeedback *feedback);
/** 优先停止指定舵机PWM，不影响另一通道；完成仅指撤销输出，非机械停稳测量。 */
RobotResult Robot_ServoStop(const RobotCommandContext *context, uint8_t servo_id);

/**
 * @brief 建立配置并启动非运动性的设备初始化/探测。
 * @param config 已选定的整车配置；实现须调用配置门禁并检查当前驱动集合。
 * @return 配置不合法返回 CONFIG_ERROR；异步探测可以返回 ACCEPTED。
 * 初始化仅配置和探测，禁止自动回零/使能运动；返回后 Task 推进状态机。
 * 后续实现应拷贝配置或保持静态只读引用，并拒绝活动状态下重配置。
 * 配置不是在线能力报文；需要后续定义串口查询协议。 */
RobotResult Robot_Init(const VehicleConfig *config);
/** @brief 主循环周期调用，推进 IO/操作状态机和超时检查；now_ms 为本机毫秒。禁止阻塞等待轴到位。 */
void Robot_Task(uint32_t now_ms);
/** @brief 必需模块就绪且安全条件满足后激活命令入口；不隐式下发非零速度或回零。 */
RobotResult Robot_Activate(const RobotCommandContext *context);
/** @brief 停止当前运动并撤销活动控制；不切断公共电源。异步停止须可查询结果。 */
RobotResult Robot_Deactivate(const RobotCommandContext *context);
/** @brief 将当前整车状态写入非空 status；无硬件 IO，未初始化时应明确 NOT_READY。 */
RobotResult Robot_GetStatus(RobotStatus *status);

/**
 * @brief 设定四个固定电机槽位的实际轮轴角速度。
 * @param context 受控来源；底盘与探头/扫描机构分域仲裁。
 * @param wheel_rad_s 长度为4的数组，顺序 M1左前/M2左后/M3右前/M4右后。
 * @param enable 是否请求使能；false 时应停车并按底盘策略失能，而非执行非零给定。
 * 所有运动命令必须有受控来源。底盘、探头、扫查、辅助轴分别仲裁。
 * 履带模式 M1/M3 必须为零；补偿留在 chassis 模块，不在 Robot 再乘减速比。 */
RobotResult Robot_SetWheelSpeeds(const RobotCommandContext *context,
                               const float wheel_rad_s[4], bool enable);
/** @brief 设置探头1/2有符号 duty 千分比，范围 [-1000,1000]；0 停止，不表示位置控制。 */
RobotResult Robot_SetProbeDuty(const RobotCommandContext *context,
                              const int16_t duty_per_mille[2]);
/** @brief 读取轮轴位置/速度缓存，逐槽位检查 valid 和采样年龄，禁止返回目标值冒充反馈。 */
RobotResult Robot_GetWheelFeedback(RobotWheelFeedback *feedback);
/** @brief 只读检查底盘能否安全交还：无故障、反馈新鲜、停稳且停止事务已完成。
 * 不清故障、不改变控制权、不发送使能或运动命令；成功也不代表已交还。 */
RobotResult Robot_CheckChassisHandover(void);
/** @brief 读取 TB6612 最近施加的命令缓存；不要据此判断探头实际到位。 */
RobotResult Robot_GetProbeFeedback(RobotProbeFeedback *feedback);

/** @brief 设置扫查电机曲线，单位见 RobotScanProfile；非零decel_ms当前明确不支持。 */
RobotResult Robot_ScanSetProfile(const RobotCommandContext *context,
                                const RobotScanProfile *profile);
/** @brief 扫查轴移动到绝对 pulse；须检查已建立原点和已标定行程，ACCEPTED 不等于到位。 */
RobotResult Robot_ScanMoveAbsolute(const RobotCommandContext *context, int32_t pulse);
/** @brief 显式启动扫查电机机械回零；验证原点开关/停稳/位置读回，设30s超时，可被Stop取消。 */
RobotResult Robot_ScanHome(const RobotCommandContext *context);
/** @brief 仅改驱动器位置计数；禁止在运动中调用，也不能因此将 homed 置真。 */
RobotResult Robot_ScanSetCounter(const RobotCommandContext *context, int32_t pulse);
/** @brief 请求扫查电机使能/失能；失能前先停稳。
 * ACCEPTED后异步等待设备匹配寄存器和值的ACK，SUCCEEDED仅表示使能配置被驱动接受，
 * 不报告不存在的实测使能反馈；底层发包成功不算完成。 */
RobotResult Robot_ScanEnable(const RobotCommandContext *context, bool enable);
/** @brief 请求清扫查电机报警并读回验证；不能自动恢复运动或清除整车急停锁存。 */
RobotResult Robot_ScanClearAlarm(const RobotCommandContext *context);
/** @brief 读取扫查电机最近状态缓存；缺失/过期样本不得作为扫描完成依据。 */
RobotResult Robot_GetScanFeedback(RobotAxisFeedback *feedback);

/* axis_id: 1=MD2202 升降，2=MD2202 推杆。
 * 手册第9页说位置最大速度是脉冲频率，第19/22页寄存器表却标 rad/s；
 * 暂保留 raw (0..100000)，不能擅自换算 SI。绝对位置须 >=0 且不超过配置行程，
 * 相对位置为有符号 pulse；两种位置动作均需先确认限位配置/有效参考点。
 * 对应串口已接入0x50绝对定位、0x65相对定位、0x56速度及0x58回零。 */
/*
 * MD2202 接入核对，依据 LK-MD2202 使用说明 V2.0 第7～10、18～24页：
 * - 速度模式M1/M2为0x001C/0x003C起始的32位寄存器；位置模式最大速度为0x001E/0x003E。
 * - 相对脉冲0x0020/0x0040，绝对位置0x0022/0x0042，停止0x0024/0x0044，回零0x0025/0x0045。
 * - 限位状态0x0026/0x0046，运行状态0x0027/0x0047（0停、1正、2反），位置0x0028/0x0048。
 * - 32位量先高寄存器再低寄存器，每寄存器高字节在前，Modbus CRC低字节在前。
 * - 位置动作前须完成限位/行程配置并建立参考点；不在Init自动执行堵转寻零。
 * - 无独立enable寄存器；运行电流档8表示H桥关断，停止保持电流另有配置，不能伪造使能成功。
 * - 出厂地址1/9600；工程要求MD2202地址2/115200，与DMTP地址1区分。0x0051=7对应115200。
 *   地址/波特率须在接入共用总线前确认，禁止不辨设备地广播修改。
 * - 第8页脉冲角度为步距角/细分数，第20/22页备注却写乘细分数；不能照搬后者计算位移。
 *   最大速度单位冲突也仍待厂商/工装实测确认；不要在此阶段擅自改变Humble旧报文字段单位。
 */
/** @brief 辅助轴绝对定位；axis_id=1/2，pulse>=0，speed_raw 为位置模式最大速度原值。 */
RobotResult Robot_AuxMoveAbsolute(const RobotCommandContext *context, uint8_t axis_id,
                                 int32_t pulse, uint32_t speed_raw);
/** @brief 辅助轴相对移动；有符号增量叠加当前位置后仍须检查行程和整数溢出。 */
RobotResult Robot_AuxMoveRelative(const RobotCommandContext *context, uint8_t axis_id,
                                 int32_t delta_pulse, uint32_t speed_raw);
/* 手册第7页明确速度模式使用脉冲频率；寄存器范围 ±100000。
 * 0走优先停止路径。非零值需标定行程与实际参考，运行中按轴监视新意图/反馈年龄。
 * 软件提前停车距离包含反馈年龄、总线排队/超时/隔离和保守执行余量；不是实测
 * 机械制动模型，也不替代实体限位。现场须确认实测停车距离满足该余量。 */
RobotResult Robot_AuxSetVelocityPulseHz(const RobotCommandContext *context,
                                      uint8_t axis_id, int32_t signed_pulse_hz);
/* 显式复位/寻零请求，不在 Init 自动触发；不能只凭 position==0 宣告回零成功。 */
RobotResult Robot_AuxHome(const RobotCommandContext *context, uint8_t axis_id);
/** @brief 读取指定辅助轴的位置计数、限位、运动缓存；未提供的故障/原点字段保持无效。 */
RobotResult Robot_GetAuxFeedback(uint8_t axis_id, RobotAxisFeedback *feedback);

/**
 * @brief 保留的虚拟脉冲入口；本轮按用户要求暂缓实现，合法参数返回 UNSUPPORTED。
 * @param turns_x1000 千分比圈数，如1000表示1圈。
 * @param pulses_per_rev 每圈脉冲数，须非零；计算总数时使用足够位宽并检查溢出。
 * @param speed_hz 输出频率 Hz，须符合定时器分频能力与外部接收设备限制。
 * @param bidirectional 是否使用旧虚拟轴双向流程；具体换向时序由该模块定义。
 */
RobotResult Robot_PulseStart(const RobotCommandContext *context, uint16_t turns_x1000,
                            uint32_t pulses_per_rev, uint32_t speed_hz, bool bidirectional);
/** @brief 保留的虚拟轴使能入口；本轮无脉冲输出，true/false均明确返回 UNSUPPORTED。 */
RobotResult Robot_PulseEnable(const RobotCommandContext *context, bool enable);
/** @brief 设定舵机1/2目标角度 deg；按配置和驱动能力判断支持，与底盘类型无关。默认未启用。 */
RobotResult Robot_ServoSetAngle(const RobotCommandContext *context,
                               uint8_t servo_id, float angle_deg);

/**
 * @brief 优先停止指定模块的运动并取消其在途动作。
 * @param modules 执行器模块集合；不能用 POWER/HOST/REMOTE 等服务位代替运动模块。
 * @param emergency 是否按急停路径处理；不得以此切断吸附或保持所需的公共电源。
 * Stop 按模块停运动（AUX_AXES 表示两轴）；必须能中断普通操作。
 * 不得把 Stop 实现成 power(0)，吸附/供电的失效策略需另外确认。
 * 不活跃/故障时仍须允许安全停止；拒绝混入未知模块位的 mask。 */
RobotResult Robot_Stop(const RobotCommandContext *context,
                      VehicleModuleMask modules, bool emergency);
/* MD2202 位置模式无论 emergency 值如何都必须写 stop=1；速度模式才允许 0 减速停。
 * 模式未知时不得写 0 假定停止成功；停止不等于关闭 H 桥或取消保持电流。 */
RobotResult Robot_AuxStop(const RobotCommandContext *context, uint8_t axis_id, bool emergency);
/* 用 source+request_id 查询，来源间不互相覆盖。历史淘汰返回 UNKNOWN，不能伪成功。 */
RobotResult Robot_GetOperation(RobotSource source, uint32_t request_id, RobotOperation *operation);

#ifdef __cplusplus
}
#endif
#endif
