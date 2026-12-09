/**
 * @file imu_service.c
 * @brief 主循环的IMU接入；显式Start委托BSP启停，不直接控制寄存器或电机。
 */
#include "app/imu_service.h"

#ifdef CAN3_RAW_DIAG
#include "communication/ros2/ros2control_bridge.h"
#endif
#include <stddef.h>

/* 只保留一份权威反馈：真正的数据和逐项meta都在decoder内。
 * ISR只写BSP原始队列，不访问这些变量，因而不需要用volatile伪装并发保护。
 */
static ImuCan decoder;
static bool initialized;
static bool rx_fault_latched;
static uint32_t consumed_frames;
static uint32_t fault_discarded_frames;
static uint32_t observed_generation;
static bool generation_observed;

/**
 * @brief 读取BSP诊断，并把观察到的故障锁存在服务层。
 * @note 诊断不可读也按不可用处理。故障只允许在显式软件Init时清除，
 *       防止底层被单独重配后，把故障前的旧缓存重新当成可用反馈。
 *       本函数返回的是本次快照，不能阻止下一条指令之后发生新中断。
 */
static bool read_transport(BspImuCan_RxDiagnostics *transport)
{
    if (!BspImuCan_GetRxDiagnostics(transport)) {
        rx_fault_latched = true;
        return false;
    }
    /* BSP开始新的接收会话后，立即撤销旧反馈有效位，防止重启后复用旧姿态。
     * 这里只清反馈，不抹掉本服务的历史诊断，也不自动解除已锁存故障。
     * GetFeedback/IsFresh/ProcessRx都会经过此处，不必等新帧到来才失效。
     */
    if (!generation_observed || observed_generation != transport->generation) {
        decoder.feedback = (ImuCan_Feedback){0};
        observed_generation = transport->generation;
        generation_observed = true;
    }
    if (transport->faulted) {
        rx_fault_latched = true;
    }
    return true;
}

static bool receive_healthy(void)
{
    BspImuCan_RxDiagnostics transport;
    return read_transport(&transport) && transport.running && !rx_fault_latched;
}

void ImuService_Init(void)
{
    /* 私有对象地址恒非空；这里只调用纯软件初始化，不调用BSP生命周期接口。 */
    (void)ImuCan_Init(&decoder);
    consumed_frames = 0U;
    fault_discarded_frames = 0U;
    rx_fault_latched = false;
    generation_observed = false;
    initialized = true;
}

/**
 * @brief 主循环显式启用/重新启用接收；无数据时也可以立即成功。
 * @note 只有调用者主动调用本函数才执行恢复，ProcessRx绝不自动重启。
 */
bool ImuService_Start(void)
{
    if (!initialized) {
        return false;
    }
    BspImuCan_RxDiagnostics transport;
    if (!read_transport(&transport)) {
        return false;
    }
    if (transport.running && !transport.faulted && !rx_fault_latched) {
        return true; /* 重复Start不清当前合法反馈，也不重复启停。 */
    }

    /* 先停收再重建本路；失败只锁存IMU不可用，不调用整车停止/错误复位。 */
    if (!BspImuCan_Stop() || !BspImuCan_Init()) {
        rx_fault_latched = true;
        return false;
    }
    ImuService_Init(); /* CAN3中断已关闭，此时安全清除软件反馈和服务锁存。 */
    if (!BspImuCan_Start()) {
        rx_fault_latched = true;
        return false;
    }
    return receive_healthy(); /* 仅表示接收链路已启动，绝不是已收到IMU数据。 */
}

uint32_t ImuService_ProcessRx(void)
{
    if (!initialized) {
        return 0U;
    }

    BspImuCan_RxDiagnostics transport;
    if (read_transport(&transport) && !transport.running && !rx_fault_latched) {
        return 0U; /* 正常停收时不处理旧队列；下次Start负责丢弃残留。 */
    }
    uint32_t count = 0U;
    for (; count < IMU_SERVICE_RX_BUDGET; ++count) {
        /* 即使队列为空也观察故障，不能等下一帧到来才发现bus-off。 */
        bool healthy_before_pop = receive_healthy();
        BspImuCan_RxItem item;
        if (!BspImuCan_PopFrame(&item)) {
            break;
        }
        ++consumed_frames;
#ifdef CAN3_RAW_DIAG
        Ros2Control_ReportCan3Raw(&item.frame, item.received_ms, consumed_frames);
        if (item.frame.is_extended) continue; /* 扩展帧仅用于诊断，不作为 IMU 反馈。 */
#endif

        /* Pop内部会短暂关中断，但返回后可能立刻发生CAN3错误中断。
         * 因此取帧后再检查一次；故障帧只记丢弃，不更新解析缓存/时间。
         */
        if (!healthy_before_pop || !receive_healthy()) {
            ++fault_discarded_frames;
            continue;
        }

        /* 在临时对象解析，只有解析期间也未观察到接收故障才提交。
         * 解析器自身保证错误帧不覆盖反馈；其错误/忽略计数也随对象一起提交。
         * 这里传入的是ISR取帧时刻，队列等待再久都不会被“洗成”刚收到。
         */
        ImuCan candidate = decoder;
        (void)ImuCan_DecodeFrame(&candidate, &item.frame, item.received_ms);
        if (!receive_healthy()) {
            ++fault_discarded_frames;
            continue;
        }
        decoder = candidate;
    }
    return count;
}

bool ImuService_GetFeedback(ImuCan_Feedback *feedback)
{
    if (!initialized || feedback == NULL) {
        return false;
    }
    BspImuCan_RxDiagnostics transport;
    return read_transport(&transport) && ImuCan_GetFeedback(&decoder, feedback);
}

bool ImuService_IsFresh(uint32_t required_mask, uint32_t now_ms, uint32_t max_age_ms)
{
    return initialized && receive_healthy() &&
        ImuCan_IsFresh(&decoder, required_mask, now_ms, max_age_ms);
}

bool ImuService_GetDiagnostics(ImuService_Diagnostics *diagnostics)
{
    if (diagnostics == NULL) {
        return false;
    }
    ImuService_Diagnostics snapshot = {0};
    if (!read_transport(&snapshot.transport)) {
        return false; /* 失败时不把半份快照交给调用者。 */
    }
    snapshot.initialized = initialized;
    snapshot.rx_fault_latched = rx_fault_latched;
    snapshot.consumed_frames = consumed_frames;
    snapshot.fault_discarded_frames = fault_discarded_frames;
    (void)ImuCan_GetDiagnostics(&decoder, &snapshot.parser);
    *diagnostics = snapshot;
    return true;
}
