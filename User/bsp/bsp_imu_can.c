/**
 * @file bsp_imu_can.c
 * @brief DETA40-A 的 FDCAN2 配置/启停与中断取帧；未自动启用，无业务解析。
 *
 * 保留CAN1行为；唯一HAL回调分发CAN2事件，Core中断只转发，私有句柄不外露。
 * 当前Core/Src/fdcan.c的MSP仅处理FDCAN1，FDCAN2引脚由本文件配置。
 * 资源依据：当前工程HAL的MessageRAMOffset以32位字为单位，
 * 整块RAM为2560字；当前CAN1使用[0,200)字，本路预留[512,648)字。
 * 启动前按CAN1实际msgRam地址检查，而不是永远假定CAN1只用200字。
 * PB5/PB6 AF9依据STM32H723数据手册，必须连接板级CAN收发器，非直接接CAN_H/L。
 */
#include "bsp/bsp_imu_can.h"
#include "drivers/imu/imu_can.h"
#include "fdcan.h"

#include <stddef.h>

#define IMU_CAN_KERNEL_CLOCK_HZ UINT32_C(80000000)
#define IMU_CAN_RAM_OFFSET_WORDS UINT32_C(512)
#define IMU_CAN_RAM_TOTAL_WORDS UINT32_C(2560)
#define IMU_CAN_FILTER_COUNT UINT32_C(8)
#define IMU_CAN_FIFO0_COUNT UINT32_C(32)
#define IMU_CAN_RAM_END_WORDS (IMU_CAN_RAM_OFFSET_WORDS + IMU_CAN_FILTER_COUNT + IMU_CAN_FIFO0_COUNT * 4U)
#define IMU_CAN_IRQ_PRIORITY UINT32_C(3)

/* 8字节元素含2字头+2字数据，共4个32位字。
 * 只配置8条标准滤波和FIFO0，其他RAM块数量全部为0。
 */
_Static_assert(IMU_CAN_RAM_END_WORDS < IMU_CAN_RAM_TOTAL_WORDS, "FDCAN2 RAM exceeds shared area");

/* 已实现接收入口，但本轮仍不开放通知/NVIC；待主循环消费接入后再启用。 */
#define IMU_CAN_NOTIFICATIONS (FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL | \
    FDCAN_IT_RX_FIFO0_MESSAGE_LOST | FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_WARNING | \
    FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ARB_PROTOCOL_ERROR | FDCAN_IT_DATA_PROTOCOL_ERROR | FDCAN_IT_RAM_ACCESS_FAILURE)

/* 本路私有句柄，不导出可写指针，防止其他模块绕过门禁重配共享资源。 */
static FDCAN_HandleTypeDef imu_fdcan;
static bool initialized;
/* 这里的volatile仅保证故障标志可见性，队列交接仍必须使用下方短临界区。 */
static volatile bool rx_faulted;
static BspImuCan_RxItem rx_queue[BSP_IMU_CAN_RX_QUEUE_CAPACITY];
static uint32_t rx_head, rx_tail;
static BspImuCan_RxDiagnostics rx_diagnostics;
static bool fifo0_serviced_in_irq;
static void reset_rx_state(void);
_Static_assert((BSP_IMU_CAN_RX_QUEUE_CAPACITY & (BSP_IMU_CAN_RX_QUEUE_CAPACITY - 1U)) == 0U,
               "RX queue capacity must be a power of two");

/** @brief 只读检查CAN1已完成初始化、共享时钟与RAM满足当前实现条件。 */
static bool shared_resources_valid(void)
{
    if (hfdcan1.Instance != FDCAN1 || !__HAL_RCC_FDCAN_IS_CLK_ENABLED()) {
        return false;
    }
    HAL_FDCAN_StateTypeDef state = HAL_FDCAN_GetState(&hfdcan1);
    if (state != HAL_FDCAN_STATE_READY && state != HAL_FDCAN_STATE_BUSY) {
        return false;
    }
    /* 不写RCC/PLL/CCU；发现时钟变化就拒绝，不影响正在运行的电机总线。
     * 本轮只支持工程当前80MHz、无额外分频的配置，公式：
     * 80MHz / (Prescaler=1 * (Sync=1 + Seg1=59 + Seg2=20)) = 1Mbps。
     */
    if (HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN) != IMU_CAN_KERNEL_CLOCK_HZ ||
        (FDCAN_CCU->CCFG & FDCANCCU_CCFG_CDIV) != 0U) {
        return false;
    }
    uint32_t begin = hfdcan1.msgRam.StandardFilterSA;
    uint32_t end = hfdcan1.msgRam.EndAddress; /* HAL计算的独占结束地址。 */
    uint32_t imu_begin = SRAMCAN_BASE + IMU_CAN_RAM_OFFSET_WORDS * 4U;
    uint32_t imu_end = SRAMCAN_BASE + IMU_CAN_RAM_END_WORDS * 4U;
    if (begin < SRAMCAN_BASE || end <= begin ||
        end > SRAMCAN_BASE + IMU_CAN_RAM_TOTAL_WORDS * 4U ||
        (begin & 3U) != 0U || (end & 3U) != 0U) {
        return false;
    }
    return end <= imu_begin || begin >= imu_end;
}

/** @brief 仅屏蔽本路两条NVIC线；不操作CAN1或共用FDCAN_CAL中断。 */
static void disable_imu_irq(void)
{
    HAL_NVIC_DisableIRQ(FDCAN2_IT0_IRQn);
    HAL_NVIC_DisableIRQ(FDCAN2_IT1_IRQn);
    HAL_NVIC_ClearPendingIRQ(FDCAN2_IT0_IRQn);
    HAL_NVIC_ClearPendingIRQ(FDCAN2_IT1_IRQn);
}

/** @brief 失败后的本路清理；HAL返回错误不伪装成功，不关闭共享时钟。 */
static bool init_failed(void)
{
    initialized = false;
    disable_imu_irq();
    (void)HAL_FDCAN_DeInit(&imu_fdcan);
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_5 | GPIO_PIN_6);
    return false;
}

/** @brief 8条精确ID白名单；协议字段解析仍由imu_can.c独立负责。 */
static bool configure_filters(void)
{
    static const uint32_t ids[] = {
        IMU_CAN_ID_QUATERNION, IMU_CAN_ID_EULER, IMU_CAN_ID_GYRO,
        IMU_CAN_ID_ACCELERATION, IMU_CAN_ID_ATTITUDE_INFO, IMU_CAN_ID_IMU_INFO,
        IMU_CAN_ID_ORIENTATION_ACCURACY, IMU_CAN_ID_STATUS01
    };
    _Static_assert(sizeof(ids) / sizeof(ids[0]) == IMU_CAN_FILTER_COUNT, "Filter table mismatch");
    for (uint32_t i = 0; i < IMU_CAN_FILTER_COUNT; ++i) {
        FDCAN_FilterTypeDef filter = {0};
        filter.IdType = FDCAN_STANDARD_ID;
        filter.FilterIndex = i;
        filter.FilterType = FDCAN_FILTER_MASK;
        filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
        filter.FilterID1 = ids[i];
        filter.FilterID2 = UINT32_C(0x7FF); /* 11位全匹配，非全收过滤器。 */
        if (HAL_FDCAN_ConfigFilter(&imu_fdcan, &filter) != HAL_OK) {
            return false;
        }
    }
    return HAL_FDCAN_ConfigGlobalFilter(&imu_fdcan, FDCAN_REJECT, FDCAN_REJECT,
        FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK;
}

bool BspImuCan_Init(void)
{
    /* 未满足前提时不触碰本路引脚，也不试图先初始化/重启CAN1。 */
    if (!shared_resources_valid()) {
        return false;
    }
    if (initialized) {
        HAL_FDCAN_StateTypeDef state = HAL_FDCAN_GetState(&imu_fdcan);
        if (state == HAL_FDCAN_STATE_BUSY) {
            return false; /* 禁止“初始化”暗中停止运行中的总线。 */
        }
        if (state == HAL_FDCAN_STATE_READY && !rx_faulted) {
            return true; /* 已配置且未启动，不重复清空FIFO/重写GPIO。 */
        }
        /* 先前Start/Stop错误后，允许调用者显式重新初始化本路。 */
        initialized = false;
        if (HAL_FDCAN_DeInit(&imu_fdcan) != HAL_OK) {
            return false;
        }
    }

    disable_imu_irq();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_5 | GPIO_PIN_6;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF9_FDCAN2;
    HAL_GPIO_Init(GPIOB, &gpio);
    HAL_NVIC_SetPriority(FDCAN2_IT0_IRQn, IMU_CAN_IRQ_PRIORITY, 0U);
    HAL_NVIC_SetPriority(FDCAN2_IT1_IRQn, IMU_CAN_IRQ_PRIORITY, 0U);

    imu_fdcan = (FDCAN_HandleTypeDef){0};
    imu_fdcan.Instance = FDCAN2;
    imu_fdcan.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    imu_fdcan.Init.Mode = FDCAN_MODE_NORMAL;
    imu_fdcan.Init.AutoRetransmission = DISABLE; /* 无发送缓冲，不做应用层发送。 */
    imu_fdcan.Init.TransmitPause = DISABLE;
    imu_fdcan.Init.ProtocolException = ENABLE;
    imu_fdcan.Init.NominalPrescaler = 1U;
    imu_fdcan.Init.NominalSyncJumpWidth = 20U;
    imu_fdcan.Init.NominalTimeSeg1 = 59U;
    imu_fdcan.Init.NominalTimeSeg2 = 20U;
    /* 经典CAN不使用独立数据相位；仍填写HAL允许的合法值。 */
    imu_fdcan.Init.DataPrescaler = 1U;
    imu_fdcan.Init.DataSyncJumpWidth = 2U;
    imu_fdcan.Init.DataTimeSeg1 = 13U;
    imu_fdcan.Init.DataTimeSeg2 = 2U;
    imu_fdcan.Init.MessageRAMOffset = IMU_CAN_RAM_OFFSET_WORDS;
    imu_fdcan.Init.StdFiltersNbr = IMU_CAN_FILTER_COUNT;
    imu_fdcan.Init.ExtFiltersNbr = 0U;
    imu_fdcan.Init.RxFifo0ElmtsNbr = IMU_CAN_FIFO0_COUNT;
    imu_fdcan.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
    imu_fdcan.Init.RxFifo1ElmtsNbr = 0U;
    imu_fdcan.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
    imu_fdcan.Init.RxBuffersNbr = 0U;
    imu_fdcan.Init.RxBufferSize = FDCAN_DATA_BYTES_8;
    imu_fdcan.Init.TxEventsNbr = 0U;
    imu_fdcan.Init.TxBuffersNbr = 0U;
    imu_fdcan.Init.TxFifoQueueElmtsNbr = 0U;
    imu_fdcan.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    imu_fdcan.Init.TxElmtSize = FDCAN_DATA_BYTES_8;

    if (HAL_FDCAN_Init(&imu_fdcan) != HAL_OK || !configure_filters() ||
        HAL_FDCAN_ConfigRxFifoOverwrite(&imu_fdcan, FDCAN_RX_FIFO0, FDCAN_RX_FIFO_BLOCKING) != HAL_OK ||
        HAL_FDCAN_ConfigInterruptLines(&imu_fdcan, IMU_CAN_NOTIFICATIONS, FDCAN_INTERRUPT_LINE0) != HAL_OK ||
        HAL_FDCAN_DeactivateNotification(&imu_fdcan, IMU_CAN_NOTIFICATIONS) != HAL_OK) {
        return init_failed();
    }
    reset_rx_state(); /* 完整初始化且NVIC关闭时，才清队列和故障锁存。 */
    initialized = true;
    return true;
}

bool BspImuCan_Start(void)
{
    if (!initialized || rx_faulted || !shared_resources_valid()) {
        return false;
    }
    HAL_FDCAN_StateTypeDef state = HAL_FDCAN_GetState(&imu_fdcan);
    if (state == HAL_FDCAN_STATE_BUSY) {
        return true;
    }
    if (state != HAL_FDCAN_STATE_READY) {
        return false;
    }
    /* 本轮仍不开放NVIC/通知：接收入口已写好，主循环消费尚未接入。
     * Start成功只能证明HAL接受了启动请求，不证明总线/设备通信已验收。
     */
    return HAL_FDCAN_Start(&imu_fdcan) == HAL_OK;
}

bool BspImuCan_Stop(void)
{
    if (!initialized) {
        return true; /* 没有本路资源，不干扰任何其他外设。 */
    }
    disable_imu_irq();
    if (!__HAL_RCC_FDCAN_IS_CLK_ENABLED()) {
        return false; /* 共享时钟已被其他代码关闭时，不访问未时钟化的外设寄存器。 */
    }
    HAL_FDCAN_StateTypeDef state = HAL_FDCAN_GetState(&imu_fdcan);
    if (state != HAL_FDCAN_STATE_READY && state != HAL_FDCAN_STATE_BUSY) {
        return false;
    }
    bool notifications_off = HAL_FDCAN_DeactivateNotification(&imu_fdcan, IMU_CAN_NOTIFICATIONS) == HAL_OK;
    /* 即使关闭通知失败也要尝试停止，不能因前一步出错就跳过停车动作。 */
    bool stopped = state == HAL_FDCAN_STATE_READY || HAL_FDCAN_Stop(&imu_fdcan) == HAL_OK;
    return notifications_off && stopped;
}

/* ===== 中断取帧与原始队列：不依赖解析器函数，不访问电机 ===== */

/** @brief 保存调用前PRIMASK，再进入短临界区，不因退出而误开原先关闭的中断。 */
static uint32_t rx_lock(void)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return key;
}

static void rx_unlock(uint32_t key)
{
    __DMB();
    __set_PRIMASK(key);
}

/** @brief 只在本路NVIC已关闭的完整初始化中调用；幂等Init和Stop不清队列。 */
static void reset_rx_state(void)
{
    uint32_t key = rx_lock();
    rx_head = 0U;
    rx_tail = 0U;
    rx_diagnostics = (BspImuCan_RxDiagnostics){0};
    rx_faulted = false;
    fifo0_serviced_in_irq = false;
    rx_unlock(key);
}

/**
 * @brief 单生产者入队；主循环Pop与此处都使用同一短临界区交接所有权。
 * @note head/tail是单调uint32计数，差值最多64；即使计数回绕仍可用全部64槽。
 *       满时不移动消费者tail，丢弃新帧；不能覆盖主循环正在读取的旧槽。
 */
static void queue_rx_frame(const BspImuCan_RxItem *item)
{
    uint32_t key = rx_lock();
    if ((uint32_t)(rx_head - rx_tail) >= BSP_IMU_CAN_RX_QUEUE_CAPACITY) {
        ++rx_diagnostics.queue_overflow_count;
    } else {
        rx_queue[rx_head & (BSP_IMU_CAN_RX_QUEUE_CAPACITY - 1U)] = *item;
        ++rx_head;
        ++rx_diagnostics.queued_frames;
    }
    rx_unlock(key);
}

/** @brief 已初始化、正在运行且未锁存接收故障时，才允许访问CAN2接收寄存器。 */
static bool can_receive(void)
{
    return initialized && !rx_faulted && __HAL_RCC_FDCAN_IS_CLK_ENABLED() &&
        HAL_FDCAN_GetState(&imu_fdcan) == HAL_FDCAN_STATE_BUSY;
}

/**
 * @brief ISR中的故障停收：只屏蔽通知/NVIC，不执行可能等待的Stop/DeInit。
 * @note 控制器未必已经停止；faulted必须向上层如实报告。禁止修改CCCR自动恢复。
 */
static void latch_rx_fault(void)
{
    rx_faulted = true;
    disable_imu_irq();
    if (__HAL_RCC_FDCAN_IS_CLK_ENABLED()) {
        HAL_FDCAN_StateTypeDef state = HAL_FDCAN_GetState(&imu_fdcan);
        if ((state == HAL_FDCAN_STATE_READY || state == HAL_FDCAN_STATE_BUSY) &&
            HAL_FDCAN_DeactivateNotification(&imu_fdcan, IMU_CAN_NOTIFICATIONS) != HAL_OK) {
            ++rx_diagnostics.notification_disable_failures;
        }
    }
}

/** @brief 显式映射HAL的DLC宏，不假定枚举值直接就是字节数，也不猜右移位数。 */
static bool classic_length(uint32_t dlc, uint8_t *length)
{
    switch (dlc) {
    case FDCAN_DLC_BYTES_0: *length = 0U; return true;
    case FDCAN_DLC_BYTES_1: *length = 1U; return true;
    case FDCAN_DLC_BYTES_2: *length = 2U; return true;
    case FDCAN_DLC_BYTES_3: *length = 3U; return true;
    case FDCAN_DLC_BYTES_4: *length = 4U; return true;
    case FDCAN_DLC_BYTES_5: *length = 5U; return true;
    case FDCAN_DLC_BYTES_6: *length = 6U; return true;
    case FDCAN_DLC_BYTES_7: *length = 7U; return true;
    case FDCAN_DLC_BYTES_8: *length = 8U; return true;
    default: return false;
    }
}

void BspImuCan_OnRxFifo0(uint32_t events)
{
    fifo0_serviced_in_irq = true;
    if (!can_receive()) {
        return;
    }
    if ((events & FDCAN_IT_RX_FIFO0_FULL) != 0U) {
        ++rx_diagnostics.fifo_full_events;
    }
    if ((events & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U) {
        ++rx_diagnostics.fifo_lost_events;
    }

    /* 有界取帧；不能while(非空)无限循环，避免低优先级IMU占住主循环。
     * 临时区64B是因为当前HAL按DLC复制，类型/长度只能在取出后检查。
     * 即使异常FD/DLC报文意外进来，也不让HAL把64B写进8B应用缓冲。
     */
    for (uint32_t count = 0U; count < IMU_CAN_FIFO0_COUNT; ++count) {
        if (HAL_FDCAN_GetRxFifoFillLevel(&imu_fdcan, FDCAN_RX_FIFO0) == 0U) {
            break;
        }
        FDCAN_RxHeaderTypeDef header = {0};
        uint8_t payload[64] = {0};
        if (HAL_FDCAN_GetRxMessage(&imu_fdcan, FDCAN_RX_FIFO0, &header, payload) != HAL_OK) {
            ++rx_diagnostics.read_error_count;
            rx_diagnostics.last_hal_error = HAL_FDCAN_GetError(&imu_fdcan);
            latch_rx_fault();
            return; /* 错误后不自旋、不重新初始化、不伪造成功入队。 */
        }
        ++rx_diagnostics.received_frames;
        BspImuCan_RxItem item = {0};
        item.received_ms = HAL_GetTick();
        if (header.IdType != FDCAN_STANDARD_ID || header.Identifier > UINT32_C(0x7FF) ||
            header.RxFrameType != FDCAN_DATA_FRAME || header.FDFormat != FDCAN_CLASSIC_CAN ||
            header.BitRateSwitch != FDCAN_BRS_OFF || !classic_length(header.DataLength, &item.frame.length)) {
            ++rx_diagnostics.invalid_frames;
            continue;
        }
        item.frame.id = header.Identifier;
        /* item全零初始化：类型标志均为false，未用的data尾部不泄漏栈内容。
         * 只做传输格式校验；各ID的精确载荷长度与物理字段留给主循环解析。
         */
        for (uint8_t i = 0U; i < item.frame.length; ++i) {
            item.frame.data[i] = payload[i];
        }
        queue_rx_frame(&item);
    }
    if (can_receive() && HAL_FDCAN_GetRxFifoFillLevel(&imu_fdcan, FDCAN_RX_FIFO0) != 0U) {
        HAL_NVIC_SetPendingIRQ(FDCAN2_IT0_IRQn);
    }
}

void BspImuCan_IrqHandler(void)
{
    if (!can_receive()) {
        disable_imu_irq(); /* 未初始化/停机/故障的残留中断不能继续访问FIFO。 */
        return;
    }
    ++rx_diagnostics.irq_count;
    fifo0_serviced_in_irq = false;
    HAL_FDCAN_IRQHandler(&imu_fdcan);
    /* HAL会先清硬件事件，再调用接收回调。软件置pending续取时可能没有新事件，
     * 所以仅在HAL本次未处理FIFO0时补一次；每次IRQ仍最多取32帧，不重复预算。
     */
    if (!fifo0_serviced_in_irq && can_receive()) {
        BspImuCan_OnRxFifo0(0U);
    }
}

void BspImuCan_OnErrorStatus(uint32_t events)
{
    if (!initialized || events == 0U) {
        return;
    }
    ++rx_diagnostics.error_status_events;
    rx_diagnostics.last_error_status = events;
    if ((events & FDCAN_IT_BUS_OFF) != 0U) {
        latch_rx_fault();
    }
}

void BspImuCan_OnError(uint32_t error_code)
{
    if (!initialized) {
        return;
    }
    ++rx_diagnostics.hal_error_events;
    rx_diagnostics.last_hal_error = error_code;
    latch_rx_fault();
}

bool BspImuCan_PopFrame(BspImuCan_RxItem *item)
{
    if (item == NULL) {
        return false;
    }
    uint32_t key = rx_lock();
    if (rx_head == rx_tail) {
        rx_unlock(key);
        return false;
    }
    *item = rx_queue[rx_tail & (BSP_IMU_CAN_RX_QUEUE_CAPACITY - 1U)];
    ++rx_tail;
    rx_unlock(key);
    return true;
}

bool BspImuCan_GetRxDiagnostics(BspImuCan_RxDiagnostics *diagnostics)
{
    if (diagnostics == NULL) {
        return false;
    }
    uint32_t key = rx_lock();
    *diagnostics = rx_diagnostics;
    diagnostics->queue_depth = (uint32_t)(rx_head - rx_tail);
    diagnostics->faulted = rx_faulted;
    rx_unlock(key);
    return true;
}
