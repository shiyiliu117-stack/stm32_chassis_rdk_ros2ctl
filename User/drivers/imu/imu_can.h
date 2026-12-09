/**
 * @file imu_can.h
 * @brief DETA40-A 标准 CAN 周期反馈的纯软件解析接口（已实现，未接入硬件）。
 *
 * 当前阶段：
 * - 已实现 8 类报文解析和 5 个对外函数（含软件初始化），使用主机测试验证纯软件行为。
 * - 已编入固件，由app/imu_service在主循环出队后调用；CAN3接收由BSP管理。
 * - 不发送问答请求，不配置 IMU，不上传 ROS，不计算方向控制量。
 *
 * 分层约定：
 * - 板级层负责 FDCAN3 收帧；本模块只负责协议解析和反馈缓存。
 * - 本头文件不包含 HAL，避免解析逻辑与 H723 的外设类型绑死。
 * - 当前工程为 STM32H723；后续接入 FDCAN3，保持电机 FDCAN1 不变。
 *
 * 协议依据（CAN ID 按十六进制书写）：
 * https://doc.fdisystems.cn/developers/02-fdilink/FDI_Standard_Can_Link.html
 * 界面部分项目称 EKF，协议页面对应项目称 UKF，应按 ID/长度核对。
 * 旧 F407 示例的 0xFC...0xFD 分包不能直接作为本协议的解析实现。
 *
 * 注意：调用前须全零初始化软件对象；这里只验证解析功能，不代表硬件已联调。
 */
#ifndef IMU_CAN_H
#define IMU_CAN_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 已支持解析的反馈 ID；不包括问答请求或设备配置命令。 */
typedef enum {
    IMU_CAN_ID_STATUS01             = 0x256,  // 设备状态，可选
    IMU_CAN_ID_IMU_INFO             = 0x288,  // IMU 时间、状态、温度
    IMU_CAN_ID_ACCELERATION         = 0x289,  // 三轴加速度
    IMU_CAN_ID_GYRO                 = 0x290,  // 三轴角速度
    IMU_CAN_ID_ATTITUDE_INFO        = 0x304,  // 姿态解算时间信息
    IMU_CAN_ID_QUATERNION           = 0x305,  // 四元数
    IMU_CAN_ID_EULER                = 0x306,  // roll、pitch、yaw
    IMU_CAN_ID_ORIENTATION_ACCURACY = 0x307   // 姿态精度信息，可选
} ImuCan_MessageId;

/**
 * @brief 数据项索引，也用于生成 required_mask 中的位。
 * @note meta[] 中的接收时间/次数与对应数据项一一对应。
 *       例如 IMU_CAN_DATA_GYRO 只代表角速度，不能代表姿态也在更新。
 */
typedef enum {
    IMU_CAN_DATA_QUATERNION = 0,
    IMU_CAN_DATA_EULER,
    IMU_CAN_DATA_GYRO,
    IMU_CAN_DATA_ACCELERATION,
    IMU_CAN_DATA_ATTITUDE_INFO,
    IMU_CAN_DATA_IMU_INFO,
    IMU_CAN_DATA_ORIENTATION_ACCURACY,
    IMU_CAN_DATA_STATUS01,
    IMU_CAN_DATA_COUNT
} ImuCan_DataItem;

/** @brief 新鲜度查询位；多项可使用按位或，例如 QUATERNION | GYRO。 */
#define IMU_CAN_MASK_QUATERNION           (UINT32_C(1) << IMU_CAN_DATA_QUATERNION)
#define IMU_CAN_MASK_EULER                (UINT32_C(1) << IMU_CAN_DATA_EULER)
#define IMU_CAN_MASK_GYRO                 (UINT32_C(1) << IMU_CAN_DATA_GYRO)
#define IMU_CAN_MASK_ACCELERATION         (UINT32_C(1) << IMU_CAN_DATA_ACCELERATION)
#define IMU_CAN_MASK_ATTITUDE_INFO        (UINT32_C(1) << IMU_CAN_DATA_ATTITUDE_INFO)
#define IMU_CAN_MASK_IMU_INFO             (UINT32_C(1) << IMU_CAN_DATA_IMU_INFO)
#define IMU_CAN_MASK_ORIENTATION_ACCURACY (UINT32_C(1) << IMU_CAN_DATA_ORIENTATION_ACCURACY)
#define IMU_CAN_MASK_STATUS01             (UINT32_C(1) << IMU_CAN_DATA_STATUS01)
#define IMU_CAN_MASK_ALL                  ((UINT32_C(1) << IMU_CAN_DATA_COUNT) - UINT32_C(1))

/**
 * @brief 与 HAL 无关的一帧输入描述。
 * @note 适配层负责从 FDCAN 头部填写这些字段，不能仅传 ID 和数据，
 *       否则扩展帧、远程帧或 CAN FD 帧可能被误当成标准经典 CAN 数据帧。
 */
typedef struct {
    uint32_t id;             /**< 仲裁 ID；预期标准 ID 范围为 0..0x7FF。 */
    uint8_t length;          /**< 实际有效字节数 0..8，不是 HAL 编码后的 DLC。 */
    uint8_t data[8];         /**< 有效载荷；length 之后的字节不得参与解析。 */
    bool is_extended;       /**< true=扩展帧；本模块只处理标准帧。 */
    bool is_remote;         /**< true=远程帧；不是本模块需要的数据帧。 */
    bool is_fd;             /**< true=CAN FD 帧；当前设备使用经典 CAN。 */
} ImuCan_Frame;

/** @brief 解析返回值，区别“更新”“无关报文”“错误输入”。 */
typedef enum {
    IMU_CAN_RESULT_UPDATED = 0, /**< 已校验并更新一类数据；不等于全部数据完整。 */
    IMU_CAN_RESULT_IGNORED,     /**< 合法标准数据帧，但 ID 不在本模块支持范围。 */
    IMU_CAN_RESULT_BAD_ARGUMENT,/**< imu 或 frame 是空指针。 */
    IMU_CAN_RESULT_BAD_FRAME    /**< 帧类型、长度或数据内容不符合接口要求。 */
} ImuCan_Result;

/**
 * @brief 单类反馈的本地接收记录。
 * @note received 只表示曾经收到合法数据，不表示当前仍然新鲜。
 *       不以 received_ms==0 判断未收到：系统启动第 0 ms 也可能收帧。
 */
typedef struct {
    bool received;           /**< 初始 false；对应合法报文解析成功后才设 true。 */
    uint32_t received_ms;     /**< 该报文接收时的 STM32 毫秒 tick，可自然回绕。 */
    uint32_t update_count;    /**< 该类成功更新的累计次数，按 uint32_t 自然回绕。 */
} ImuCan_DataMeta;

/**
 * @brief 当前最新反馈；各字段属于不同报文，不保证来自同一采样时刻。
 *
 * 单位约定：角度 rad，角速度 rad/s，加速度 m/s^2，温度摄氏度。
 * 坐标约定：保留设备当前输出的坐标含义；此层不做 NED/ENU、安装角、
 *            航向清零、重力扣除或坐标旋转。各消息的轴向需台架验证。
 * 时间约定：设备时间原始位模式与 STM32 接收毫秒时间分开保存，
 *            不把“最近收到的 INFO 时间”自动套到其他报文上。
 */
typedef struct {
    float quaternion[4];     /**< 按厂家 Q0/Q1/Q2/Q3 原顺序保存，不改符号/归一化；轴向待实帧核对。 */
    float euler_rad[3];      /**< roll/pitch/yaw；不是墙面局部航向误差。 */
    float gyro_rad_s[3];     /**< X/Y/Z 三轴角速度；不是欧拉角数值。 */
    float acceleration_m_s2[3]; /**< X/Y/Z 加速度；不在底层擅自扣除重力。 */
    float orientation_accuracy_rad[3]; /**< roll/pitch/yaw 精度信息，不是加速度。 */
    float temperature_c;     /**< IMU_INFO 中的温度，只有该项收到后才可使用。 */

    uint32_t attitude_timestamp_raw; /**< 0x304 时间字段的原始 32 位位模式。 */
    uint32_t imu_timestamp_raw;      /**< 0x288 时间原始值；单位/因子待厂家与实帧核对，不擅自换算。 */
    uint16_t imu_status_raw;         /**< 0x288 状态原始位；不对状态位做猜测解释。 */
    uint32_t status01_timestamp_raw; /**< 0x256 时间原始值；不与本地 tick 混用。 */
    uint16_t general_status_raw;     /**< 0x256 GENERAL 原始状态位。 */
    uint16_t clock_status_raw;       /**< 0x256 CLOCK 原始状态位。 */

    ImuCan_DataMeta meta[IMU_CAN_DATA_COUNT]; /**< 每类独立的有效性、接收时间、次数。 */
} ImuCan_Feedback;

/**
 * @brief 软件接收/解析诊断，不等同于 FDCAN 硬件错误统计。
 * @note 下列计数按 uint32_t 自然回绕；硬件 FIFO 溢出、bus-off 等
 *       以后由板级层独立提供，不能根据本结构判断它们从未发生。
 */
typedef struct {
    uint32_t frame_count;    /**< 非空对象且非空帧传入时的累计处理次数。 */
    uint32_t updated_count;  /**< 成功更新反馈的帧数。 */
    uint32_t ignored_count;  /**< 格式合法但未支持 ID 的帧数。 */
    uint32_t bad_frame_count;/**< 帧类型/长度/内容不符合要求的帧数。 */
    uint32_t bad_argument_count; /**< 有效 imu 对象收到空 frame 的次数；空 imu 无处累计。 */
} ImuCan_Diagnostics;

/**
 * @brief 一个 IMU 实例的软件状态，不持有 CAN 外设，也不启动硬件。
 * @note 调用前必须全零初始化，例如 ImuCan imu = {0}; 表示所有数据未收到；
 *       全零 quaternion 不是合法姿态，必须先检查 meta。
 *       应通过接口读取，禁止业务层直接修改内部缓存。
 * @warning 当前无并发保护实现。当前要求单一任务拥有此对象；
 *          ISR 若负责收包，应先入队，再由同一任务解析和读取。
 *          在引入跨任务/中断共享前，必须单独实现同步，不可只加 volatile。
 */
typedef struct {
    ImuCan_Feedback feedback;       /**< 最新的逐项反馈缓存。 */
    ImuCan_Diagnostics diagnostics; /**< 软件解析诊断缓存。 */
} ImuCan;

/**
 * @brief 初始化IMU软件对象；清除所有反馈、有效标志、时间和诊断计数。
 * @param[out] imu 需要初始化的软件对象，不能为NULL。
 * @return 对象有效并完成初始化时true；NULL返回false。
 * @note 不初始化/启动CAN，不向设备发送配置，不复用硬件句柄。
 *       运行中重新调用会丢弃旧数据，必须先停止收包并确保无并发访问。
 */
bool ImuCan_Init(ImuCan *imu);

/**
 * @brief 校验并解析一帧 CAN 报文，只更新对应的一类数据。
 * @param[in,out] imu  IMU 对象；不得为空。
 * @param[in] frame    输入报文；函数返回后不保留该指针。
 * @param[in] now_ms   该帧实际接收时的 STM32 毫秒 tick。
 *                    如将来排队处理，应使用入队时刻，不是出队时刻。
 * @return UPDATED / IGNORED / BAD_ARGUMENT / BAD_FRAME。
 *
 * 实际行为：
 * 1. 校验指针、标准经典数据帧属性、ID 和实际长度。
 * 2. 按 ID 分发到内部解析函数，校验后再提交数据，禁止半更新。
 * 3. 只刷新该类 meta，并更新软件诊断；错误帧不能刷新有效时间。
 * 4. 四元数模平方须位于[0.99,1.01]，这是工程格式检查而非厂家精度指标；
 *    通过后保留换算值，不做归一化、安装角补偿或 q/-q 符号选择。
 *    本次解析器不含标准CAN中未定义的应用层CRC；传输校验由CAN控制器负责。
 * 不做：CAN 初始化、发查询、设备参数配置、坐标转换、电机控制。
 */
ImuCan_Result ImuCan_DecodeFrame(
    ImuCan *imu, const ImuCan_Frame *frame, uint32_t now_ms);

/**
 * @brief 将缓存复制给调用者，不返回内部可写指针。
 * @param[in] imu         IMU 对象。
 * @param[out] feedback   调用者提供的输出空间。
 * @return 指针合法并复制成功时 true；空指针时 false。
 * @note true 只代表复制成功，不代表已经收齐、新鲜或设备状态正常。
 *       尚未收帧时也可复制全零缓存，通过 meta[].received 判断未收到。
 *       必须遵守上述单任务访问约定；此接口不承诺跨中断原子快照。
 */
bool ImuCan_GetFeedback(const ImuCan *imu, ImuCan_Feedback *feedback);

/**
 * @brief 检查所要求的每类数据是否收到且未过期。
 * @param[in] imu           IMU 对象。
 * @param[in] required_mask  IMU_CAN_MASK_* 的按位或；不允许零或未知位。
 * @param[in] now_ms         当前 STM32 毫秒 tick，与接收时间同源。
 * @param[in] max_age_ms     最大允许年龄；0 表示同一个 tick；>=2^31 时返回 false。
 * @return 对象合法，掩码合法，且每个指定项均收到并未超时时 true。
 * @note 以 (uint32_t)(now_ms - received_ms) <= max_age_ms 判断，
 *       支持正常 tick 回绕；实际检查间隔及阈值必须小于 2^31 ms，
 *       不得跨越完整 32 位计时周期后继续信任旧记录。
 *       这是接收时间新鲜度，不包含采样冻结、同步性或设备健康判定。
 */
bool ImuCan_IsFresh(
    const ImuCan *imu, uint32_t required_mask,
    uint32_t now_ms, uint32_t max_age_ms);

/**
 * @brief 复制软件接收/解析计数，不清零、不打印、不上传。
 * @param[in] imu             IMU 对象。
 * @param[out] diagnostics    调用者提供的输出空间。
 * @return 指针合法并复制成功时 true，否则 false。
 * @note 与反馈读取一样，需遵守单任务访问约定。
 */
bool ImuCan_GetDiagnostics(
    const ImuCan *imu, ImuCan_Diagnostics *diagnostics);

#ifdef __cplusplus
}
#endif
#endif /* IMU_CAN_H */
