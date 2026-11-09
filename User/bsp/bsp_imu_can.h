/**
 * @file bsp_imu_can.h
 * @brief DETA40-A 的 FDCAN2 配置与启停接口，独立于电机 FDCAN1。
 *
 * 已实现初始化/启停与中断取帧队列；未在main消费/解析，无方向闭环或ROS。
 * BSP编入固件以连接ISR/回调，但不在main自动初始化/启用，通知和NVIC仍关闭。
 * 不向IMU写配置；设备应已经通过厂家上位机设为1Mbps、标准CAN周期输出。
 * Init/Start/Stop/Pop/诊断读取只允许单一主循环/任务调用；OnRx/OnError/IRQ仅供中断转发。
 */
#ifndef BSP_IMU_CAN_H
#define BSP_IMU_CAN_H

#include <stdbool.h>
#include <stdint.h>
#include "drivers/imu/imu_can.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 配置FDCAN2，但保持控制器未启动、接收通知及NVIC中断关闭。
 * @return 配置成功或已处于配置完成的停止状态返回true；失败返回false。
 *
 * 前提：系统时钟与电机FDCAN1已完成最终初始化；两路共用FDCAN时钟与RAM。
 * 本实现检查共享时钟已开启、核时钟为80MHz、CCU未额外分频，
 * 并确认CAN1实际RAM区间不与CAN2预留区重叠。不满足时返回false，
 * 不修改CAN1时钟/波特率，也不为凑波特率去重配PLL。
 *
 * 硬件：PB5=RX、PB6=TX，AF9；经典CAN、普通模式、1Mbps。
 * RAM：从512个32位字处开始，8条精确ID滤波，32项8字节RX FIFO0；
 *      没有TX缓冲、没有TX事件FIFO，不提供发送接口。
 * 已启动时重复Init返回false，不暗中停止通信或清除缓存。
 * HAL配置失败时只尝试清理本路外设和PB5/PB6，失败仍明确返回false。
 *
 * 注意：后续若重新初始化/反初始化CAN1，旧CAN1 MSP代码会关闭共享时钟；
 * 必须先停CAN2，再在CAN1最终配置完成后重新确认本路配置。
 */
bool BspImuCan_Init(void);

/**
 * @brief 启动已配置的FDCAN2；重复启动已运行的本路返回true。
 * @return 启动成功true；未初始化、共享资源变化或HAL失败返回false。
 *
 * 本阶段安全限制：不调用ActivateNotification，不启用NVIC。
 * 中断入口/队列已实现，主循环消费尚未接入，下一步才开放接收通知。
 * 当前控制器启动后只把匹配报文存进硬件FIFO，不自动取帧/解析/更新反馈；
 * FIFO满后会丢失新帧，因此此函数目前仅用于分阶段启停检查，
 * 不能宣称已具备持续数据接收能力。故障锁存后禁止Start，须Stop后显式Init。
 * 普通CAN模式会正常参与硬件ACK，但不会发送任何应用查询/控制命令。
 */
bool BspImuCan_Start(void);

/**
 * @brief 停止本路FDCAN2，屏蔽本路通知/NVIC；不关闭共享时钟。
 * @return 未初始化或已经停止时返回true；HAL停止失败时返回false。
 *
 * 不操作CAN1、公共电源、吸附系统，也不清除ImuCan软件反馈对象。
 * 旧反馈仍按ImuCan_IsFresh()的接收时间自然过期。
 * 没有自动bus-off恢复或重启；停止失败必须由调用者处理，不能当已停。
 */
bool BspImuCan_Stop(void);

/** @brief 软件接收队列容量；64槽全部可用，不使用动态内存。 */
#define BSP_IMU_CAN_RX_QUEUE_CAPACITY 64U

/** @brief 中断取出的原始帧与本机取帧时间，不包含解析后的姿态。 */
typedef struct {
    ImuCan_Frame frame;        /**< 保持ID、实际长度和原始载荷。 */
    uint32_t received_ms;      /**< HAL_GetTick()取帧时间，不是IMU采样/精确总线到达时间。 */
} BspImuCan_RxItem;

/**
 * @brief 接收统计；uint32计数自然回绕，不等于解算数据有效性。
 * @note full/lost为硬件事件次数，标志可能合并，不能据此声称精确丢失帧数。
 */
typedef struct {
    uint32_t irq_count;             /**< 进入有效CAN2中断包装的次数。 */
    uint32_t received_frames;       /**< 从硬件FIFO成功取出的帧数，包含格式非法帧。 */
    uint32_t queued_frames;         /**< 成功写入软件队列的累计帧数。 */
    uint32_t invalid_frames;        /**< 帧类型、ID范围或DLC不合法的帧数。 */
    uint32_t queue_overflow_count;  /**< 软件队列满，丢弃新帧的次数。 */
    uint32_t fifo_full_events;      /**< 硬件FIFO0满事件。 */
    uint32_t fifo_lost_events;      /**< 硬件FIFO0丢帧事件。 */
    uint32_t read_error_count;      /**< HAL取帧失败次数；锁存故障并屏蔽本路接收。 */
    uint32_t error_status_events;   /**< 警告、被动错误、bus-off等状态回调次数。 */
    uint32_t hal_error_events;      /**< HAL通用错误回调次数。 */
    uint32_t notification_disable_failures; /**< 故障停收时关闭HAL通知失败的次数。 */
    uint32_t last_error_status;     /**< 最近状态回调的原始标志位，不转换成设备状态。 */
    uint32_t last_hal_error;        /**< 最近一次HAL错误码。 */
    uint32_t queue_depth;           /**< 读取快照时的剩余帧数，不是累计值。 */
    bool faulted;                  /**< 接收故障锁存；Stop后显式Init才清除。 */
} BspImuCan_RxDiagnostics;

/**
 * @brief CAN2 IT0/IT1共用的中断包装，内部使用私有HAL句柄。
 * @note 只由中断入口调用；每次至多取32帧。无新消息标志但FIFO仍有数据时
 *       也会续取，避免软件置pending后因HAL不回调而遗留报文。
 *       不打印、不解析、不等待、不启用中断；尚未初始化或已停收时安全返回。
 */
void BspImuCan_IrqHandler(void);

/** @brief 由唯一HAL接收回调的CAN2分支调用；取帧、时间标记、入队，不解析。 */
void BspImuCan_OnRxFifo0(uint32_t events);

/** @brief CAN2状态回调；记录原始标志，bus-off锁存并屏蔽本路，不自动恢复。 */
void BspImuCan_OnErrorStatus(uint32_t events);

/** @brief CAN2通用HAL错误回调；锁存并停收，不操作CAN1或公共电源。 */
void BspImuCan_OnError(uint32_t error_code);

/**
 * @brief 取出最早的一帧，供后续主循环使用；本轮不在主循环调用。
 * @return 队列非空且item有效时true；否则false，输出空间不变。
 * @note 允许停止/故障后取出已有帧，时间戳不刷新；调用者必须检查故障、
 *       新鲜度和设备状态，不能把出队成功当成姿态有效。只允许一个任务消费。
 */
bool BspImuCan_PopFrame(BspImuCan_RxItem *item);

/** @brief 在短临界区内复制接收统计和队列深度；不清零、不打印、不上传。 */
bool BspImuCan_GetRxDiagnostics(BspImuCan_RxDiagnostics *diagnostics);

#ifdef __cplusplus
}
#endif
#endif /* BSP_IMU_CAN_H */
