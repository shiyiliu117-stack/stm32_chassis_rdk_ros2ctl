/**
 * @file ros2control_bridge.h
 * @brief ROS2 底盘串口桥的初始化、周期任务、接收与人工接管 API。
 */
#ifndef __ROS2CONTROL_BRIDGE_H__
#define __ROS2CONTROL_BRIDGE_H__

#include "main.h"
#include <stdint.h>
#ifdef CAN3_RAW_DIAG
#include "drivers/imu/imu_can.h"
/** 主循环非阻塞上报；计数跳变表示未连续转发。 */
void Ros2Control_ReportCan3Raw(const ImuCan_Frame *raw, uint32_t tick, uint32_t count);
#endif

/**
 * @brief ROS2 控制桥接与协议解析模块头文件
 *
 * UART1 作为下位机与 ROS 2 上位机硬件接口（ros2_control hardware interface）通信的桥梁。
 * 
 * 兼容性说明：
 * 原有的 A5 5A 参数配置协议继续由 sbus_remote.c 处理。
 * 本模块引入了以 B5 5B 开头的新二进制通信通道，支持：
 * 1. 连续的履带底盘速度控制指令 (SET_TRACK_SPEED)
 * 2. 周期性的底盘状态反馈上报 (FRAME_STATUS)
 * 3. 两电机/四电机的完整性能参数、寄存器和温度反馈
 */

/** @brief 初始化通信队列/解码器；Robot、权限及安全初始化由 main 统一拥有。 */
void Ros2Control_Init(void);

#ifndef CAN3_RAW_DIAG
#include "app/imu_service.h"
/** 主循环将本次采样的两条遥测一起入队，已满返回 false。 */
bool Ros2Control_BufferImuSample(ImuCan_DataItem first, ImuCan_DataItem second,
    const ImuCan_Feedback *feedback, const ImuService_Diagnostics *diagnostics);
#endif

/** @brief 通过 Robot 分发命令并发送反馈；Robot_Task 负责租约/动作超时。 */
void Ros2Control_Task(void);

/** @brief 人工接管时清空 RX 队列及半帧；调用者须经 Robot_Stop 停止被接管执行器。 */
void Ros2Control_OnManualTakeover(void);

/** 
 * @brief 接收中断数据送入接口
 * @param data 从 UART1 接收到的单字节数据
 * @return 1 表示字节已被 B5 5B 解析器消费，0 表示不属于当前 ROS2 帧
 * @note 16项有界队列；有效停止优先，丢弃同执行器旧动作并回复取消ACK。
 *       满队列回复BUSY；临界区保持调用前PRIMASK；ISR不执行Robot/设备操作。
 */
uint8_t Ros2Control_OnRxByte(uint8_t data);

/** @brief 非阻塞入队；为ACK/关联帧和查询应答预留4项，优先发送，满时返回0并计数。 */
uint8_t Ros2Control_QueueTx(const uint8_t *frame, uint8_t length);

/** 通信计数从Ros2Control_Init起累加；仅供本机诊断，不改变线上反馈格式。 */
typedef struct {
    uint32_t tx_priority_dropped;  /**< ACK/关联帧/查询应答因队列满而丢弃。 */
    uint32_t tx_telemetry_dropped; /**< 普通遥测因满或触及预留容量而丢弃。 */
    uint32_t tx_start_failed;     /**< HAL未能启动发送，该帧未发出。 */
    uint32_t rx_full;             /**< 普通命令因接收队列满而被拒绝。 */
    uint32_t rx_cancelled;        /**< 停止命令替换/取消的排队命令数。 */
} Ros2ControlDiagnostics;
/** 在保持PRIMASK的临界区读取一致快照；空指针不操作。 */
void Ros2Control_GetDiagnostics(Ros2ControlDiagnostics *diagnostics);

/** @brief USART1 中断发送完成后释放发送队列。 */
void Ros2Control_OnTxComplete(void);

/** @brief 丢弃尚未收完的 B5 5B 半帧，不影响已接收完整帧。 */
void Ros2Control_ResetRx(void);

/** @brief 查询 B5 5B 解析器是否正在接收一帧。 */
uint8_t Ros2Control_IsRxInProgress(void);

/** 
 * @brief 检查 ROS2 控制是否处于激活状态
 * @return 1 表示处于激活态，0 表示未激活或已超时
 * @note 用于传统的 SBUS 遥控任务进行互斥判断，避免两者同时驱动底盘。
 */
uint8_t Ros2Control_IsActive(void);

#endif /* __ROS2CONTROL_BRIDGE_H__ */
