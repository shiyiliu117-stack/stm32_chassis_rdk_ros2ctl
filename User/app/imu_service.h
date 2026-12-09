/**
 * @file imu_service.h
 * @brief 主循环中的IMU接收服务：原始队列 → 协议解析 → 反馈缓存。
 *
 * BSP只负责收原始帧，驱动只负责解释数据，本服务连接这两层。
 * 工程只接一台IMU，因此采用一个私有软件对象，不向业务层暴露可写指针。
 * Init、Start、ProcessRx和所有读取接口必须由同一个主循环/任务调用，不能在ISR调用。
 * 这不是跨任务同步接口；未来ROS/控制模块应在该主循环读取快照。
 *
 * main先初始化软件，再按启动开关显式Start，最后在主循环调度出队。
 * 未接IMU时也不等待数据；不发送设备配置、不做方向闭环、不上传ROS。
 */
#ifndef IMU_SERVICE_H
#define IMU_SERVICE_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp/bsp_imu_can.h"
#include "drivers/imu/imu_can.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 每次ProcessRx最多消费16帧；错误帧/故障丢弃帧也占用预算。 */
#define IMU_SERVICE_RX_BUDGET 16U

/**
 * @brief 连接层、解析层和接收层的诊断快照，各层计数不要混为一谈。
 * @note uint32计数自然回绕；不是线协议结构，不能直接memcpy上传。
 */
typedef struct {
    bool initialized;               /**< 仅表示软件Init已调用，不代表IMU在线。 */
    bool rx_fault_latched;          /**< 服务观察到接收故障或无法读取接收诊断后锁存。 */
    uint32_t consumed_frames;       /**< 已从BSP队列移除的帧数，包含故障丢弃帧。 */
    uint32_t fault_discarded_frames;/**< 因接收故障未提交解析结果的帧数。 */
    ImuCan_Diagnostics parser;      /**< 仅统计已提交给服务缓存的解析结果。 */
    BspImuCan_RxDiagnostics transport; /**< BSP原始接收统计和当前队列深度。 */
} ImuService_Diagnostics;

/**
 * @brief 只清除服务的软件缓存、计数和服务故障锁存；不操作CAN或原始队列。
 * @note 启动时先调用本函数，再允许主循环处理帧。重复调用会丢弃旧反馈。
 *       只能在停收且无并发访问时重新初始化。恢复流程还须显式处理BSP故障
 *       和软/硬件残留帧，不能只调用本函数就认为通信已经恢复。
 */
void ImuService_Init(void);

/**
 * @brief 主循环显式启动或重新启动所选IMU接收接口。常规构建使用UART7。
 * @return 软件已Init且接收启动成功true；任一步失败false并锁存服务故障。
 * @note 已正常运行时幂等，不重复清缓存。未接IMU不会等待/超时阻塞，不生成样本。
 *       CAN3诊断构建要求CAN1已完成最终初始化。接收初始化失败时保留IMU诊断。
 *       这也是显式恢复入口；ProcessRx不会代调用。重新启动会丢弃旧反馈/队列。
 *       成功仅表示接收已启动，在线/新鲜度须等待真实报文再检查。
 */
bool ImuService_Start(void);

#ifndef CAN3_RAW_DIAG
/** UART7 模式专用：从主循环发送 1～128 字节；调用者提供完整报文和所需行尾。
 * true 表示串口发送完成；设备应答需要单独解析。超时可能已发出部分字节。 */
bool ImuService_Uart7Transmit(const uint8_t *data, uint16_t length);
#endif

/**
 * @brief 从BSP取最早的原始帧，校验解析后提交到私有反馈缓存。
 * @return 本次消费的帧数，范围0..IMU_SERVICE_RX_BUDGET；未Init或空队列返回0。
 *
 * 使用item.received_ms作为解析时间，绝不把出队时刻填到旧数据上。
 * 各类数据的独立meta、单位和错误帧不覆盖规则沿用ImuCan解析器。
 * 不人为规定统一过期阈值；历史帧可保留在缓存，通过IsFresh按原接收时间判定。
 * 接收故障时仍有界排出旧队列，但不提交任何解析结果，也不刷新旧反馈时间。
 * 解析前后均核对接收故障；故障锁存不会因BSP诊断恢复正常而自动解除。
 * 本函数不等待新帧、不打印、不延时、不初始化/重启硬件。
 */
uint32_t ImuService_ProcessRx(void);

/**
 * @brief 复制最后提交的反馈，供主循环内的业务代码读取或排查。
 * @return 已软件初始化、输出指针有效且接收诊断可读时true；否则false且不修改输出。
 * @warning true仅表示复制成功；故障时也保留旧值，必须结合IsFresh/诊断使用。
 *          不返回内部指针，不在读取时刷新接收时间，不假定各报文同步。
 *          观察到BSP新generation时清空旧反馈有效位，不能跨重启复用姿态。
 */
bool ImuService_GetFeedback(ImuCan_Feedback *feedback);

/**
 * @brief 软件已初始化、接收正在运行且未锁存故障，所需各项收到并未过期时true。
 * @param required_mask IMU_CAN_MASK_*按位或，不能为0或包含未知位。
 * @param now_ms 当前本机毫秒tick；应在ProcessRx之后重新取时，不能复用旧循环时刻。
 * @param max_age_ms 最大接收年龄，小于2^31毫秒；年龄等于阈值时仍算新鲜。
 * @note 本接口叠加接收故障门禁，但仍不等于设备解算健康、安装轴向正确、
 *       设备采样未冻结或数据严格同步；这些需要后续实帧验证/上层判定。
 */
bool ImuService_IsFresh(uint32_t required_mask, uint32_t now_ms, uint32_t max_age_ms);

/**
 * @brief 读取三层诊断；未Init时也可读取initialized=false的状态。
 * @return 输出指针有效且BSP诊断可读时true；否则false且不修改输出。
 * @note 查询可以锁存故障、使跨generation旧反馈失效；不清计数、不清故障、不上传。
 *       BSP快照之后中断仍可能发生，返回值不承诺跨中断长期有效。
 */
bool ImuService_GetDiagnostics(ImuService_Diagnostics *diagnostics);

#ifdef __cplusplus
}
#endif
#endif /* IMU_SERVICE_H */
