#include "bsp/rs485_bus.h"
#include <stddef.h>
#include <string.h>

static bool elapsed(uint32_t now, uint32_t then, uint32_t interval)
{
    uint32_t age = now - then;
    /* now来自Task入口，ISR可能在同一次Task中跨到下一个毫秒；未来样本不能当成超久。 */
    return age < 0x80000000UL && age >= interval;
}

uint16_t RS485_Bus_CRC16(const uint8_t *bytes, uint16_t length)
{
    uint16_t crc = 0xffffU;
    for (uint16_t i = 0U; i < length; ++i) {
        crc ^= bytes[i];
        for (unsigned bit = 0U; bit < 8U; ++bit)
            crc = (uint16_t)((crc >> 1U) ^ ((crc & 1U) ? 0xa001U : 0U));
    }
    return crc;
}

void RS485_Bus_DefaultConfig(RS485_BusConfig *c)
{
    if (c != NULL) *c = (RS485_BusConfig){2U, 100U, 80U, 1000U};
}

static bool config_ok(const RS485_BusConfig *c)
{
    return c != NULL && c->quiet_ms >= 2U && c->quiet_ms <= 1000U &&
        c->recovery_ms >= c->quiet_ms && c->recovery_ms <= 60000U &&
        c->node2_gap_ms >= c->quiet_ms && c->node2_gap_ms <= 1000U &&
        c->queue_timeout_ms >= 100U && c->queue_timeout_ms <= 60000U;
}

static bool hal_start(void *context, const uint8_t *frame, uint16_t length)
{
    RS485_Bus *b = context;
    HAL_GPIO_WritePin(b->direction_port, b->direction_pin, GPIO_PIN_SET);
    if (HAL_UART_Transmit_IT(b->uart, (uint8_t *)frame, length) != HAL_OK) {
        HAL_GPIO_WritePin(b->direction_port, b->direction_pin, GPIO_PIN_RESET);
        return false;
    }
    return true;
}

static void hal_abort(void *context)
{
    RS485_Bus *b = context;
    /* 没有DMA；HAL Abort仅关本UART的中断状态，不等待外部设备。 */
    (void)HAL_UART_AbortTransmit(b->uart);
    HAL_GPIO_WritePin(b->direction_port, b->direction_pin, GPIO_PIN_RESET);
}

RS485_Result RS485_Bus_InitTransport(RS485_Bus *b, const RS485_Transport *t,
                                    const RS485_BusConfig *c, uint32_t now)
{
    if (b == NULL || t == NULL || t->start == NULL || t->abort == NULL || !config_ok(c))
        return RS485_INVALID_ARGUMENT;
    memset(b, 0, sizeof(*b));
    b->config = *c;
    b->transport = *t;
    b->released_ms = b->last_rx_ms = now;
    b->guard_ms = c->quiet_ms;
    b->initialized = true;
    return RS485_OK;
}

RS485_Result RS485_Bus_Init(RS485_Bus *b, UART_HandleTypeDef *uart,
                           const RS485_BusConfig *c, uint32_t now)
{
    if (uart == NULL || uart->Instance != USART3) return RS485_NOT_READY;
    return RS485_Bus_InitWithDirection(b, uart, RS485_DE_GPIO_Port, RS485_DE_Pin, c, now);
}

RS485_Result RS485_Bus_InitWithDirection(RS485_Bus *b, UART_HandleTypeDef *uart,
                                        GPIO_TypeDef *direction_port, uint16_t direction_pin,
                                        const RS485_BusConfig *c, uint32_t now)
{
    RS485_Transport t = {hal_start, hal_abort, b};
    if (b == NULL || uart == NULL || direction_port == NULL || direction_pin == 0U || !config_ok(c))
        return RS485_INVALID_ARGUMENT;
    /* 初始化由板级代码完成，只在串口空闲时注册接收。 */
    if (uart->Init.BaudRate != 115200U ||
        uart->Init.WordLength != UART_WORDLENGTH_8B || uart->Init.Parity != UART_PARITY_NONE ||
        uart->Init.StopBits != UART_STOPBITS_1 || uart->Init.Mode != UART_MODE_TX_RX ||
        uart->Init.HwFlowCtl != UART_HWCONTROL_NONE ||
        uart->gState != HAL_UART_STATE_READY || uart->RxState != HAL_UART_STATE_READY)
        return RS485_NOT_READY;
    (void)RS485_Bus_InitTransport(b, &t, c, now);
    b->uart = uart;
    b->direction_port = direction_port;
    b->direction_pin = direction_pin;
    HAL_GPIO_WritePin(b->direction_port, b->direction_pin, GPIO_PIN_RESET);
    if (HAL_UART_Receive_IT(uart, &b->rx_byte, 1U) != HAL_OK) {
        b->initialized = false;
        return RS485_IO_ERROR;
    }
    return RS485_OK;
}

void RS485_Bus_RxISR(RS485_Bus *b, uint8_t byte, uint32_t now)
{
    if (b == NULL || !b->initialized) return;
    uint16_t next = (uint16_t)((b->write_index + 1U) % RS485_RX_RING_SIZE);
    b->last_rx_ms = now;
    if (next == b->read_index) { b->io_error = true; return; }
    b->ring[b->write_index] = byte;
    b->ring_time[b->write_index] = now;
    /* 单生产者ISR/单消费者Task；发布索引前确保数据写入可见。 */
    __DMB();
    b->write_index = next;
}

void RS485_Bus_TxDoneISR(RS485_Bus *b, uint32_t now)
{
    if (b == NULL || !b->initialized) return;
    b->tx_done_ms = now;
    __DMB();
    b->tx_done = true;
}

void RS485_Bus_ErrorISR(RS485_Bus *b)
{
    if (b != NULL && b->initialized) b->io_error = true;
}

void RS485_Bus_OnRxComplete(RS485_Bus *b, UART_HandleTypeDef *uart)
{
    if (b == NULL || !b->initialized || b->uart != uart) return;
    /* 发送阶段的本地回显不能被当作06写ACK。TC回调已拉低DE后才收事务数据。 */
    if (b->active == NULL || b->tx_done) RS485_Bus_RxISR(b, b->rx_byte, HAL_GetTick());
    if (HAL_UART_Receive_IT(uart, &b->rx_byte, 1U) != HAL_OK) b->io_error = true;
}

void RS485_Bus_OnTxComplete(RS485_Bus *b, UART_HandleTypeDef *uart)
{
    if (b == NULL || !b->initialized || b->uart != uart) return;
    /* HAL TxCplt在TC（最后停止位已发完）触发，绝不在TXE阶段释放DE。 */
    HAL_GPIO_WritePin(b->direction_port, b->direction_pin, GPIO_PIN_RESET);
    RS485_Bus_TxDoneISR(b, HAL_GetTick());
}

void RS485_Bus_OnError(RS485_Bus *b, UART_HandleTypeDef *uart)
{
    if (b != NULL && b->uart == uart) RS485_Bus_ErrorISR(b);
}

static void remove_queue(RS485_Bus *b, unsigned i)
{
    for (; i + 1U < RS485_QUEUE_MAX; ++i) b->queue[i] = b->queue[i + 1U];
    b->queue[RS485_QUEUE_MAX - 1U] = NULL;
}

RS485_Result RS485_Bus_Submit(RS485_Bus *b, RS485_Request *r, uint32_t now)
{
    if (b == NULL || r == NULL) return RS485_INVALID_ARGUMENT;
    if (!b->initialized) return RS485_NOT_READY;
    if (r->owner == NULL || r->node == 0U || r->node > 247U || r->count == 0U ||
        r->count > 8U || (uint32_t)r->reg + r->count > 65536U ||
        r->timeout_ms == 0U || r->timeout_ms > 60000U ||
        (r->priority != RS485_PRIORITY_STOP && r->priority != RS485_PRIORITY_COMMAND &&
         r->priority != RS485_PRIORITY_POLL) ||
        (r->function != 3U && r->function != 6U && r->function != 16U) ||
        (r->function == 6U && r->count != 1U)) return RS485_INVALID_ARGUMENT;
    if (b->active == r) return RS485_BUSY;
    unsigned n = 0U;
    while (n < RS485_QUEUE_MAX && b->queue[n] != NULL) {
        if (b->queue[n] == r) return RS485_BUSY;
        ++n;
    }
    /* 至少保留三个槽供scan、lift1、lift2停止；满队列也可淘汰普通项让STOP进入。 */
    if (r->priority != RS485_PRIORITY_STOP && n >= RS485_QUEUE_MAX - 3U) return RS485_BUSY;
    if (n == RS485_QUEUE_MAX) {
        unsigned i = n;
        while (i > 0U && b->queue[i - 1U]->priority == RS485_PRIORITY_STOP) --i;
        if (i == 0U) return RS485_BUSY;
        RS485_Request *victim = b->queue[i - 1U];
        victim->result = RS485_CANCELLED;
        victim->completed_ms = now;
        remove_queue(b, i - 1U);
        --n;
    }
    r->result = RS485_ACCEPTED;
    r->submitted_ms = now;
    r->started_ms = r->completed_ms = 0U;
    r->started = r->cancelled = false;
    r->exception_code = 0U;
    b->queue[n] = r;
    return RS485_ACCEPTED;
}

void RS485_Bus_CancelOwner(RS485_Bus *b, const void *owner, uint32_t now)
{
    if (b == NULL || owner == NULL || !b->initialized) return;
    for (unsigned i = 0U; i < RS485_QUEUE_MAX && b->queue[i] != NULL;) {
        RS485_Request *r = b->queue[i];
        if (r->owner != owner) { ++i; continue; }
        r->cancelled = true;
        r->result = RS485_CANCELLED;
        r->completed_ms = now;
        remove_queue(b, i);
    }
    if (b->active != NULL && b->active->owner == owner) b->active->cancelled = true;
}

static uint16_t get16(const uint8_t *p) { return (uint16_t)(((uint16_t)p[0] << 8U) | p[1]); }
static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8U); p[1] = (uint8_t)v; }

static uint16_t frame(RS485_Bus *b, const RS485_Request *r)
{
    uint16_t n = 6U;
    b->tx[0] = r->node;
    b->tx[1] = r->function;
    put16(&b->tx[2], r->reg);
    put16(&b->tx[4], r->function == 6U ? r->words[0] : r->count);
    if (r->function == 16U) {
        b->tx[6] = (uint8_t)(r->count * 2U);
        n = 7U;
        for (unsigned i = 0U; i < r->count; ++i) { put16(&b->tx[n], r->words[i]); n += 2U; }
    }
    uint16_t crc = RS485_Bus_CRC16(b->tx, n);
    b->tx[n++] = (uint8_t)crc;
    b->tx[n++] = (uint8_t)(crc >> 8U);
    return n;
}

static void finish(RS485_Bus *b, RS485_Result result, uint32_t now, bool quarantine)
{
    RS485_Request *r = b->active;
    if (r == NULL) return;
    if (!b->tx_done) b->transport.abort(b->transport.context);
    r->result = r->cancelled ? RS485_CANCELLED : result;
    r->completed_ms = now;
    b->active = NULL;
    b->released_ms = now;
    b->guard_ms = quarantine ? b->config.recovery_ms : b->config.quiet_ms;
    b->rx_length = 0U;
}

/** 按RTU静默间隔封帧再校验长度，拒绝CRC正确但多尾字节/错寄存器的回复。
 * 错帧并不释放所有权；继续等本请求的正常回复，至超时报告最后错误。 */
static void parse_reply(RS485_Bus *b, uint32_t sample_ms)
{
    RS485_Request *r = b->active;
    uint16_t n = b->rx_length;
    b->rx_length = 0U;
    if (r == NULL || n < 5U) { b->bad_reply = RS485_PROTOCOL_ERROR; return; }
    uint16_t crc = (uint16_t)(b->rx[n - 2U] | ((uint16_t)b->rx[n - 1U] << 8U));
    if (RS485_Bus_CRC16(b->rx, (uint16_t)(n - 2U)) != crc) { b->bad_reply = RS485_CRC_ERROR; return; }
    if (b->rx[0] != r->node) { b->bad_reply = RS485_PROTOCOL_ERROR; return; }
    if (b->rx[1] == (uint8_t)(r->function | 0x80U) && n == 5U && b->rx[2] != 0U) {
        r->exception_code = b->rx[2];
        finish(b, RS485_EXCEPTION, sample_ms, false);
        return;
    }
    if (b->rx[1] != r->function) { b->bad_reply = RS485_PROTOCOL_ERROR; return; }
    if (r->function == 3U) {
        if (n != 5U + 2U * r->count || b->rx[2] != 2U * r->count) {
            b->bad_reply = RS485_PROTOCOL_ERROR; return;
        }
        for (unsigned i = 0U; i < r->count; ++i) r->words[i] = get16(&b->rx[3U + 2U * i]);
    } else if (n != 8U || get16(&b->rx[2]) != r->reg ||
               get16(&b->rx[4]) != (r->function == 6U ? r->words[0] : r->count)) {
        b->bad_reply = RS485_PROTOCOL_ERROR; return;
    }
    finish(b, RS485_OK, sample_ms, false);
}

static void recover_rx(RS485_Bus *b)
{
    if (b->uart == NULL) return;
    (void)HAL_UART_AbortReceive(b->uart);
    __HAL_UART_CLEAR_OREFLAG(b->uart);
    __HAL_UART_CLEAR_FEFLAG(b->uart);
    __HAL_UART_CLEAR_NEFLAG(b->uart);
    __HAL_UART_CLEAR_PEFLAG(b->uart);
    if (HAL_UART_Receive_IT(b->uart, &b->rx_byte, 1U) != HAL_OK) b->io_error = true;
}

void RS485_Bus_Task(RS485_Bus *b, uint32_t now)
{
    if (b == NULL || !b->initialized) return;
    if (b->io_error) {
        b->io_error = false;
        b->bad_reply = RS485_IO_ERROR;
        b->rx_length = 0U;
        b->read_index = b->write_index;
        recover_rx(b);
        if (b->active == NULL) { b->released_ms = now; b->guard_ms = b->config.recovery_ms; }
    }
    /* 每次Task至多处理一个环形缓冲容量，不因持续噪声形成无限循环。 */
    for (unsigned i = 0U; i < RS485_RX_RING_SIZE && b->read_index != b->write_index; ++i) {
        uint16_t index = b->read_index;
        __DMB();
        uint8_t byte = b->ring[index];
        uint32_t tick = b->ring_time[index];
        b->read_index = (uint16_t)((index + 1U) % RS485_RX_RING_SIZE);
        if (b->active == NULL || !b->tx_done || b->bad_reply == RS485_IO_ERROR) continue;
        if (b->rx_length != 0U && elapsed(tick, b->rx_sample_ms, b->config.quiet_ms)) {
            parse_reply(b, b->rx_sample_ms);
            if (b->active == NULL) continue;
        }
        if (elapsed(tick, b->active->started_ms, b->active->timeout_ms)) continue;
        b->rx_sample_ms = tick;
        if (b->rx_length < RS485_FRAME_MAX) b->rx[b->rx_length++] = byte;
        else b->bad_reply = RS485_PROTOCOL_ERROR;
    }
    if (b->active != NULL && !b->io_error && b->rx_length != 0U && b->read_index == b->write_index &&
        elapsed(now, b->last_rx_ms, b->config.quiet_ms)) {
        /* 超长帧不截短为合法帧；长度上限32，最大合法回复21。 */
        parse_reply(b, b->rx_sample_ms);
    }
    if (b->active != NULL && elapsed(now, b->active->started_ms, b->active->timeout_ms)) {
        finish(b, b->bad_reply == RS485_IDLE ? RS485_TIMEOUT : b->bad_reply, now, true);
        recover_rx(b);
    }
    /* 即使当前事务占用，排队请求也有独立截止时间。 */
    for (unsigned i = 0U; i < RS485_QUEUE_MAX && b->queue[i] != NULL;) {
        RS485_Request *r = b->queue[i];
        if (!elapsed(now, r->submitted_ms, b->config.queue_timeout_ms)) { ++i; continue; }
        r->result = RS485_TIMEOUT;
        r->completed_ms = now;
        remove_queue(b, i);
    }
    if (b->active != NULL || b->io_error || !elapsed(now, b->released_ms, b->guard_ms) ||
        !elapsed(now, b->last_rx_ms, b->config.quiet_ms) || b->queue[0] == NULL) return;
    /* 在当前可发送项中选最高优先级，同级FIFO。设备2间隔不能卡住设备1。
     * 但只要STOP已排队，普通命令/轮询均不越过它（即便STOP仍在等待设备间隔）。 */
    bool stop_waiting = false;
    for (unsigned i = 0U; i < RS485_QUEUE_MAX && b->queue[i] != NULL; ++i)
        if (b->queue[i]->priority == RS485_PRIORITY_STOP) stop_waiting = true;
    unsigned best = RS485_QUEUE_MAX;
    for (unsigned i = 0U; i < RS485_QUEUE_MAX && b->queue[i] != NULL; ++i) {
        RS485_Request *candidate = b->queue[i];
        if (stop_waiting && candidate->priority != RS485_PRIORITY_STOP) continue;
        if (candidate->node == 2U && b->node2_sent &&
            !elapsed(now, b->node2_sent_ms, b->config.node2_gap_ms)) continue;
        if (best == RS485_QUEUE_MAX || candidate->priority < b->queue[best]->priority) best = i;
    }
    if (best == RS485_QUEUE_MAX) return;
    RS485_Request *r = b->queue[best];
    remove_queue(b, best);
    b->active = r;
    b->tx_done = false;
    b->rx_length = 0U;
    b->bad_reply = RS485_IDLE;
    b->read_index = b->write_index;
    r->started = true;
    r->started_ms = now;
    b->tx_length = frame(b, r);
    if (r->node == 2U) { b->node2_sent = true; b->node2_sent_ms = now; }
    if (!b->transport.start(b->transport.context, b->tx, b->tx_length))
        finish(b, RS485_IO_ERROR, now, true);
}
