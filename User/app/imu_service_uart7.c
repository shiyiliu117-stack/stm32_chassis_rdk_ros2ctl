/** @file imu_service_uart7.c
 * DETA40 TX1 -> PE7/UART7_RX，PE8/UART7_TX -> DETA40 RX1。DMA1 Stream0 循环接收，主循环校验及解包。
 * 使用既有逐项时间戳、有效位和遥测格式。未公开的 Main 帧仅计数。
 */
#include "app/imu_service.h"
#include "communication/ros2/ros2control_bridge.h"
#include "stm32h7xx_hal.h"
#include <math.h>
#include <string.h>

#define RING_SIZE 4096U
static volatile uint8_t dma_ring[RING_SIZE] __attribute__((section(".imu_dma"), aligned(32)));
static uint8_t frame[255U + 8U];
static size_t used;
static UART_HandleTypeDef uart;
static DMA_HandleTypeDef dma;
static ImuCan imu;
static ImuService_Diagnostics diag;
static uint32_t read_pos, last_poll, generation;

/** 采用 FDILink 的 Maxim CRC8（初值零）和大端 XMODEM CRC16。 */
static uint8_t header_crc(const uint8_t *p)
{
    uint8_t crc = 0;
    for (unsigned i = 0; i < 4; ++i) {
        crc ^= p[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ ((crc & 1U) ? 0x8CU : 0U);
    }
    return crc;
}

static uint16_t payload_crc(const uint8_t *p, unsigned length)
{
    uint16_t crc = 0;
    for (unsigned i = 0; i < length; ++i) {
        crc ^= (uint16_t)p[i] << 8;
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
    }
    return crc;
}

/** 每个量以包含它的整帧为更新单位，保留设备轴向、四元数顺序和 SI 单位。 */
static void update(ImuCan_DataItem item, float *dst, const float *src,
                   unsigned count, uint32_t tick)
{
    memcpy(dst, src, count * sizeof(float));
    ImuCan_DataMeta *meta = &imu.feedback.meta[item];
    meta->received = true;
    meta->received_ms = tick;
    ++meta->update_count;
}

static void decode(uint32_t tick)
{
    float v[10];
    unsigned count;
    ++diag.transport.received_frames;
    ++diag.consumed_frames;
    ++imu.diagnostics.frame_count;
    if (frame[1] == 0x40 && frame[2] == 56) count = 6;
    else if (frame[1] == 0x41 && frame[2] == 48) count = 10;
    else {
        ++imu.diagnostics.ignored_count;
        return;
    }
    memcpy(v, frame + 7, count * sizeof(float));
    for (unsigned i = 0; i < count; ++i) {
        if (!isfinite(v[i])) {
            ++imu.diagnostics.bad_frame_count;
            return;
        }
    }
    ImuCan_DataItem first, second;
    if (frame[1] == 0x40) {
        first = IMU_CAN_DATA_GYRO;
        second = IMU_CAN_DATA_ACCELERATION;
        update(IMU_CAN_DATA_GYRO, imu.feedback.gyro_rad_s, v, 3, tick);
        update(IMU_CAN_DATA_ACCELERATION, imu.feedback.acceleration_m_s2, v+3, 3, tick);
    } else {
        float norm = v[6]*v[6] + v[7]*v[7] + v[8]*v[8] + v[9]*v[9];
        if (!(norm >= 0.90f && norm <= 1.10f)) {
            ++imu.diagnostics.bad_frame_count;
            return;
        }
        first = IMU_CAN_DATA_QUATERNION;
        second = IMU_CAN_DATA_EULER;
        update(IMU_CAN_DATA_QUATERNION, imu.feedback.quaternion, v+6, 4, tick);
        update(IMU_CAN_DATA_EULER, imu.feedback.euler_rad, v+3, 3, tick);
        /* AHRS 的 RollSpeed/PitchSpeed/HeadingSpeed 是欧拉角速率；
           机体系陀螺仪只从 MSG_IMU 更新。 */
    }
    ++imu.diagnostics.updated_count;
    if (!Ros2Control_BufferImuSample(first, second, &imu.feedback, &diag))
        ++diag.transport.queue_overflow_count;
}

/** 失步后逐字节寻找下一个有效帧头，保留跨 DMA 边界的残帧。 */
static void accept_byte(uint8_t byte, uint32_t tick)
{
    if (!used && byte != 0xFC) return;
    frame[used++] = byte;
    while (used) {
        if (frame[0] == 0xFC) {
            if (used < 5) return;
            if (header_crc(frame) == frame[4]) {
                size_t n = frame[2] + 8U;
                if (used < n) return;
                if (frame[n-1] == 0xFD &&
                    payload_crc(frame+7, frame[2]) == ((unsigned)frame[5]<<8 | frame[6])) {
                    decode(tick);
                    memmove(frame,frame+n,used-n);
                    used -= n;
                    continue;
                }
            }
            ++diag.transport.read_error_count;
        }
        --used;
        memmove(frame,frame+1,used);
    }
}

void ImuService_Init(void)
{
    ImuCan_Init(&imu);
    memset(&diag,0,sizeof(diag));
    diag.initialized = true;
    used = 0;
}

bool ImuService_Start(void)
{
    if (!diag.initialized) return false;
    if (diag.transport.running) return true;
    if (diag.rx_fault_latched && dma.Instance) {
        CLEAR_BIT(UART7->CR3, USART_CR3_DMAR);
        (void)HAL_DMA_Abort(&dma);
        (void)HAL_DMA_DeInit(&dma);
    }
    used = 0;
    memset(imu.feedback.meta, 0, sizeof(imu.feedback.meta));
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_UART7_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_D2SRAM1_CLK_ENABLE();
    GPIO_InitTypeDef pin = {.Pin=GPIO_PIN_7 | GPIO_PIN_8, .Mode=GPIO_MODE_AF_PP, .Pull=GPIO_PULLUP,
                           .Speed=GPIO_SPEED_FREQ_VERY_HIGH, .Alternate=GPIO_AF7_UART7};
    HAL_GPIO_Init(GPIOE,&pin);
    uart.Instance = UART7;
    uart.Init.BaudRate = 921600;
    uart.Init.WordLength = UART_WORDLENGTH_8B;
    uart.Init.StopBits = UART_STOPBITS_1;
    uart.Init.Parity = UART_PARITY_NONE;
    uart.Init.Mode = UART_MODE_TX_RX;
    uart.Init.OverSampling = UART_OVERSAMPLING_16;
    dma.Instance = DMA1_Stream0;
    dma.Init.Request = DMA_REQUEST_UART7_RX;
    dma.Init.Direction = DMA_PERIPH_TO_MEMORY;
    dma.Init.MemInc = DMA_MINC_ENABLE;
    dma.Init.Mode = DMA_CIRCULAR;
    dma.Init.Priority = DMA_PRIORITY_HIGH;
    if (HAL_UART_Init(&uart) != HAL_OK || HAL_DMA_Init(&dma) != HAL_OK ||
        HAL_DMA_Start(&dma,(uint32_t)&UART7->RDR,(uint32_t)dma_ring,RING_SIZE) != HAL_OK) {
        diag.transport.faulted = diag.rx_fault_latched = true;
        return false;
    }
    SET_BIT(UART7->CR3,USART_CR3_DMAR);
    read_pos = 0;
    last_poll = HAL_GetTick();
    diag.transport.generation = ++generation;
    diag.transport.initialized = diag.transport.running = true;
    diag.transport.faulted = diag.rx_fault_latched = false;
    return true;
}

/** 主循环同步发送一条短指令；RX DMA 在发送期间持续接收。 */
bool ImuService_Uart7Transmit(const uint8_t *data, uint16_t length)
{
    if (!diag.transport.running || data == NULL || length == 0U || length > 128U)
        return false;
    /* 128 字节在 921600/8N1 下约需 1.4 ms，给 HAL 留出整数 tick 裕量。 */
    return HAL_UART_Transmit(&uart, data, length, 4U) == HAL_OK;
}

uint32_t ImuService_ProcessRx(void)
{
    if (!diag.transport.running) return 0;
    uint32_t now = HAL_GetTick();
    uint32_t end = (RING_SIZE - __HAL_DMA_GET_COUNTER(&dma)) % RING_SIZE;
    uint32_t tick = last_poll;
    last_poll = now;
    uint32_t errors = UART7->ISR & (USART_ISR_ORE|USART_ISR_FE|USART_ISR_NE|USART_ISR_PE);
    if (__HAL_DMA_GET_FLAG(&dma,DMA_FLAG_TEIF0_4)) {
        diag.transport.last_hal_error = HAL_DMA_ERROR_TE;
        diag.transport.faulted = diag.rx_fault_latched = true;
        diag.transport.running = false;
        return 0;
    }
    /* 921600/8N1 每 44ms 可写满一圈。长时间未调度则放弃积压，
       避免覆盖读指针或给历史样本重新打时间戳。 */
    if (errors || now-tick >= 40U) {
        if (errors) {
            UART7->ICR = errors;
            ++diag.transport.read_error_count;
            diag.transport.last_error_status = errors;
        } else {
            ++diag.transport.queue_overflow_count;
        }
        used = 0;
        read_pos = end;
        memset(imu.feedback.meta,0,sizeof(imu.feedback.meta));
        return 0;
    }
    uint32_t before = diag.consumed_frames;
    while (read_pos != end) {
        accept_byte(dma_ring[read_pos],tick);
        read_pos = (read_pos + 1U) % RING_SIZE;
    }
    return diag.consumed_frames-before;
}

bool ImuService_GetFeedback(ImuCan_Feedback *out)
{
    return diag.initialized && ImuCan_GetFeedback(&imu,out);
}

bool ImuService_IsFresh(uint32_t mask,uint32_t now,uint32_t age)
{
    return diag.transport.running && !diag.rx_fault_latched && ImuCan_IsFresh(&imu,mask,now,age);
}

bool ImuService_GetDiagnostics(ImuService_Diagnostics *out)
{
    if (!out) return false;
    *out = diag;
    out->parser = imu.diagnostics;
    return true;
}
