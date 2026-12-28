/** 主机回归：真实总线/驱动实现 + 异步设备模拟，不连接硬件。
 * cc -std=c11 -Wall -Wextra -Werror -pedantic -Itests/rs485_stubs -IUser 
 * User/bsp/rs485_bus.c User/drivers/scan/scan_motor.c User/drivers/lift/lift_motor.c tests/test_rs485_motors.c -o /tmp/test_rs485_motors
 * 可增加 -fsanitize=address,undefined -fno-omit-frame-pointer。
 */
#include "drivers/scan/scan_motor.h"
#include "drivers/lift/lift_motor.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>

static uint32_t hal_tick;
static unsigned hal_rx_calls, hal_tx_calls, hal_abort_calls;
static uint8_t *hal_rx_byte;
static GPIO_PinState de_state;
static HAL_StatusTypeDef hal_tx_result = HAL_OK, hal_rx_result = HAL_OK;
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *u, uint8_t *d, uint16_t n)
{ (void)u; (void)d; assert(n != 0U); ++hal_tx_calls; return hal_tx_result; }
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *u, uint8_t *d, uint16_t n)
{ (void)u; assert(n == 1U); hal_rx_byte = d; ++hal_rx_calls; return hal_rx_result; }
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *u)
{ (void)u; ++hal_abort_calls; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *u) { (void)u; return HAL_OK; }
void HAL_GPIO_WritePin(void *p, uint16_t n, GPIO_PinState s)
{ (void)p; (void)n; de_state = s; }
uint32_t HAL_GetTick(void) { return hal_tick; }

typedef struct { uint8_t bytes[RS485_FRAME_MAX]; uint16_t length; uint32_t tick; } Sent;
typedef struct {
    RS485_Bus bus;
    ScanMotor scan;
    LiftMotor lift[2];
    uint32_t now;
    Sent sent[1024];
    unsigned sent_count, abort_count;
    bool pending, auto_reply, use_scan, use_lift, scan_home_auto, scan_zero_works;
    uint32_t scan_status;
    int32_t scan_position, speed_raw;
    uint16_t scan_alarm, lift_registers[2][142];
    uint32_t lift_motion[2];
    int32_t lift_position[2];
    uint16_t lift_limit[2];
} Fixture;

static uint16_t word(const uint8_t *p) { return (uint16_t)(((uint16_t)p[0] << 8U) | p[1]); }
static void putword(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8U); p[1] = (uint8_t)v; }
static uint16_t crc_append(uint8_t *p, uint16_t n)
{
    uint16_t crc = RS485_Bus_CRC16(p, n);
    p[n++] = (uint8_t)crc; p[n++] = (uint8_t)(crc >> 8U);
    return n;
}

static bool tx_start(void *context, const uint8_t *p, uint16_t n)
{
    Fixture *f = context;
    assert(f->sent_count < 1024U);
    Sent *s = &f->sent[f->sent_count++];
    memcpy(s->bytes, p, n); s->length = n; s->tick = f->now;
    assert(RS485_Bus_CRC16(p, (uint16_t)(n - 2U)) ==
        (uint16_t)(p[n - 2U] | ((uint16_t)p[n - 1U] << 8U)));
    f->pending = true;
    RS485_Bus_TxDoneISR(&f->bus, f->now);
    return true;
}
static void tx_abort(void *context) { Fixture *f = context; ++f->abort_count; }
static void init(Fixture *f, uint32_t now)
{
    memset(f, 0, sizeof(*f));
    f->now = now; f->auto_reply = true; f->scan_zero_works = true;
    f->scan_status = 2U; /* X1高=未触发；初始状态不造出原点。 */
    for (unsigned i = 0; i < 2U; ++i) {
        f->lift_registers[i][102] = (uint16_t)(i + 2U);
        f->lift_registers[i][112] = 0x8000U;
        f->lift_registers[i][114] = (uint16_t)360000U;
        f->lift_registers[i][115] = (uint16_t)(360000U >> 16U);
        f->lift_registers[i][116] = 7200U;
        f->lift_registers[i][118] = 10U;
        f->lift_registers[i][120] = 3200U;
    }
    RS485_BusConfig c; RS485_Bus_DefaultConfig(&c);
    RS485_Transport t = {tx_start, tx_abort, f};
    assert(RS485_Bus_InitTransport(&f->bus, &t, &c, now) == RS485_OK);
}
static void init_devices(Fixture *f, bool scan, bool lift)
{
    ScanMotor_Config sc; ScanMotor_DefaultConfig(&sc);
    assert(ScanMotor_Init(&f->scan, &f->bus, &sc, f->now) == RS485_OK);
    for (unsigned i = 0; i < 2; ++i) {
        LiftMotor_Config lc; LiftMotor_DefaultConfig(&lc, (uint8_t)(i + 1U));
        lc.home_limit_verified = true;
        assert(LiftMotor_Init(&f->lift[i], &f->bus, &lc, f->now) == RS485_OK);
    }
    f->use_scan = scan; f->use_lift = lift;
    assert(f->sent_count == 0U); /* 初始化零IO，更不可能自动运动。 */
}
static void feed(Fixture *f, const uint8_t *bytes, uint16_t n)
{
    for (uint16_t i = 0U; i < n; ++i) RS485_Bus_RxISR(&f->bus, bytes[i], f->now);
}

static uint16_t read_register(Fixture *f, uint8_t node, uint16_t reg)
{
    if (node == 1U) {
        switch (reg) {
        case 4: return (uint16_t)f->scan_position;
        case 5: return (uint16_t)((uint32_t)f->scan_position >> 16U);
        case 6: return (uint16_t)f->scan_status;
        case 7: return (uint16_t)(f->scan_status >> 16U);
        case 0xa3: return f->scan_alarm;
        case 0xd6: return (uint16_t)((uint32_t)f->speed_raw >> 16U);
        case 0xd7: return (uint16_t)f->speed_raw;
        default: return 0U;
        }
    }
    assert(node == 2U || node == 3U);
    unsigned axis = node - 2U;
    if (reg < 142U) return f->lift_registers[axis][reg];
    switch (reg) {
    case 250: return (uint16_t)f->lift_position[axis];
    case 251: return (uint16_t)((uint32_t)f->lift_position[axis] >> 16U);
    case 254: return 1U;
    case 252: return f->lift_limit[axis];
    case 255: return (uint16_t)f->lift_motion[axis];
    case 256: return (uint16_t)(f->lift_motion[axis] >> 16U);
    default: return 0U;
    }
}

static void answer(Fixture *f)
{
    assert(f->pending);
    f->pending = false;
    const uint8_t *tx = f->sent[f->sent_count - 1U].bytes;
    uint16_t reg = word(tx + 2U), count = word(tx + 4U), n;
    uint8_t reply[RS485_FRAME_MAX] = {0};
    if (tx[1] == 3U) {
        reply[0] = tx[0]; reply[1] = 3U; reply[2] = (uint8_t)(count * 2U);
        for (unsigned i = 0U; i < count; ++i)
            putword(reply + 3U + i * 2U, read_register(f, tx[0], (uint16_t)(reg + i)));
        n = crc_append(reply, (uint16_t)(3U + count * 2U));
    } else {
        memcpy(reply, tx, 6U); n = crc_append(reply, 6U);
        if (f->use_lift && tx[0] >= 2U && tx[0] <= 3U && tx[1] == 16U)
            for (unsigned i = 0; i < count; ++i)
                f->lift_registers[tx[0] - 2U][reg + i] = word(tx + 7U + i * 2U);
        if (tx[0] == 1U && reg == 0xd2U && f->scan_zero_works) f->scan_position = 0;
        if (tx[0] == 1U && reg == 0xc8U) f->scan_status &= ~0x300U;
        if (tx[0] == 1U && reg == 0xc9U) f->scan_status = f->scan_home_auto ? 0U : 0x302U;
        if (tx[0] == 1U && reg == 0xa4U) f->scan_alarm = 0U;
    }
    feed(f, reply, n);
}

static void tick(Fixture *f)
{
    ++f->now; hal_tick = f->now;
    RS485_Bus_Task(&f->bus, f->now);
    if (f->use_scan) ScanMotor_Task(&f->scan, f->now);
    if (f->use_lift) for (unsigned i = 0; i < 2; ++i) LiftMotor_Task(&f->lift[i], f->now);
    if (f->pending && f->auto_reply) answer(f);
}
static void run(Fixture *f, unsigned ms) { while (ms-- != 0U) tick(f); }
static unsigned writes(const Fixture *f, uint8_t node, uint16_t reg)
{
    unsigned n = 0;
    for (unsigned i = 0; i < f->sent_count; ++i)
        if (f->sent[i].bytes[0] == node && f->sent[i].bytes[1] != 3U &&
            word(f->sent[i].bytes + 2U) == reg) ++n;
    return n;
}
static RS485_Request request(const void *owner, uint8_t node, uint16_t reg, RS485_Priority priority)
{
    RS485_Request r = {.owner = owner, .node = node, .function = 6U, .reg = reg,
        .count = 1U, .words = {1U}, .priority = priority, .timeout_ms = 50U};
    return r;
}

static void test_bus_validation_and_ownership(void)
{
    for (unsigned damage = 0U; damage < 6U; ++damage) {
        Fixture f; init(&f, 0U); f.auto_reply = false;
        RS485_Request a = request(&f.scan, 1U, 0xc8U, RS485_PRIORITY_COMMAND);
        RS485_Request b = request(&f.lift, 2U, 0x24U, RS485_PRIORITY_STOP);
        assert(RS485_Bus_Submit(&f.bus, &a, 0U) == RS485_ACCEPTED);
        run(&f, 2U); assert(f.bus.active == &a);
        assert(RS485_Bus_Submit(&f.bus, &b, f.now) == RS485_ACCEPTED);
        uint8_t reply[16]; memcpy(reply, f.sent[0].bytes, 8U);
        uint16_t length = 8U;
        if (damage == 0U) reply[6] ^= 1U;
        if (damage == 1U) { reply[0] = 3U; crc_append(reply, 6U); }
        if (damage == 2U) { reply[3] ^= 1U; crc_append(reply, 6U); }
        if (damage == 3U) { reply[5] ^= 1U; crc_append(reply, 6U); }
        if (damage == 4U) { reply[6] = 0U; length = crc_append(reply, 7U); }
        if (damage == 5U) { reply[1] = 16U; crc_append(reply, 6U); }
        feed(&f, reply, length); f.pending = false;
        run(&f, 10U); assert(f.bus.active == &a); assert(a.result == RS485_ACCEPTED);
        run(&f, 40U);
        assert(a.result == (damage == 0U ? RS485_CRC_ERROR : RS485_PROTOCOL_ERROR));
        assert(f.sent_count == 1U); /* 错帧/超时不立即让STOP与迟到回包碰撞。 */
        run(&f, 99U); assert(f.sent_count == 1U);
        run(&f, 1U); assert(f.bus.active == &b);
    }
    Fixture f; init(&f, 0U); f.auto_reply = false;
    RS485_Request a = request(&f, 1U, 0xd4U, RS485_PRIORITY_COMMAND);
    assert(RS485_Bus_Submit(&f.bus, &a, 0U) == RS485_ACCEPTED); run(&f, 2U);
    uint8_t exception[5] = {1U, 0x86U, 2U}; crc_append(exception, 3U);
    feed(&f, exception, 5U); f.pending = false; run(&f, 2U);
    assert(a.result == RS485_EXCEPTION && a.exception_code == 2U);
}

static void test_read_length_cancel_wrap_and_timeout(void)
{
    Fixture f; init(&f, UINT32_MAX - 10U); f.auto_reply = false;
    RS485_Request a = request(&f.scan, 1U, 4U, RS485_PRIORITY_POLL);
    a.function = 3U; a.count = 2U;
    RS485_Request b = request(&f.lift, 2U, 0x24U, RS485_PRIORITY_STOP);
    assert(RS485_Bus_Submit(&f.bus, &a, f.now) == RS485_ACCEPTED); run(&f, 2U);
    RS485_Bus_CancelOwner(&f.bus, &f.scan, f.now);
    assert(a.result == RS485_ACCEPTED && f.bus.active == &a);
    assert(RS485_Bus_Submit(&f.bus, &b, f.now) == RS485_ACCEPTED);
    uint8_t wrong_length[7] = {1U, 3U, 2U, 0U, 0U}; crc_append(wrong_length, 5U);
    feed(&f, wrong_length, 7U); f.pending = false;
    run(&f, 50U); assert(a.result == RS485_CANCELLED); assert(f.sent_count == 1U);
    run(&f, 100U); assert(f.bus.active == &b);
    answer(&f); run(&f, 2U); assert(b.result == RS485_OK);

    init(&f, 0U); f.auto_reply = false;
    a = request(&f, 1U, 4U, RS485_PRIORITY_POLL); a.function = 3U; a.count = 2U;
    assert(RS485_Bus_Submit(&f.bus, &a, 0U) == RS485_ACCEPTED);
    run(&f, 2U); answer(&f); run(&f, 2U);
    assert(a.result == RS485_OK); /* 完整03长度和CRC匹配。 */
    a = request(&f, 1U, 4U, RS485_PRIORITY_POLL); a.function = 3U; a.count = 2U;
    assert(RS485_Bus_Submit(&f.bus, &a, f.now) == RS485_ACCEPTED);
    run(&f, 55U); assert(a.result == RS485_TIMEOUT);
}

static void test_stop_priority_and_node_gap(void)
{
    Fixture f; init(&f, 0U);
    RS485_Request first = request(&f, 2U, 0x24U, RS485_PRIORITY_COMMAND);
    assert(RS485_Bus_Submit(&f.bus, &first, 0U) == RS485_ACCEPTED); run(&f, 4U);
    RS485_Request md = request(&f.lift, 2U, 0x44U, RS485_PRIORITY_POLL);
    RS485_Request scan = request(&f.scan, 1U, 0xc8U, RS485_PRIORITY_POLL);
    assert(RS485_Bus_Submit(&f.bus, &md, f.now) == RS485_ACCEPTED);
    assert(RS485_Bus_Submit(&f.bus, &scan, f.now) == RS485_ACCEPTED);
    run(&f, 10U); assert(scan.result == RS485_OK && md.result == RS485_ACCEPTED);
    RS485_Bus_CancelOwner(&f.bus, &f.lift, f.now);
    md = request(&f.lift, 2U, 0x44U, RS485_PRIORITY_STOP);
    scan = request(&f.scan, 1U, 0xd0U, RS485_PRIORITY_COMMAND);
    assert(RS485_Bus_Submit(&f.bus, &md, f.now) == RS485_ACCEPTED);
    assert(RS485_Bus_Submit(&f.bus, &scan, f.now) == RS485_ACCEPTED);
    run(&f, 40U); assert(scan.result == RS485_ACCEPTED && f.sent_count == 2U);
    run(&f, 30U); assert(f.sent[2].bytes[0] == 2U && word(f.sent[2].bytes + 2U) == 0x44U);
    assert(f.sent[2].tick - f.sent[0].tick >= 80U);
}

static void test_scan_speed_profile_and_feedback(void)
{
    Fixture f; init(&f, 0U); init_devices(&f, true, false);
    f.scan_position = -123456; f.speed_raw = -12345;
    run(&f, 200U);
    ScanMotor_Status s;
    assert(ScanMotor_GetStatus(&f.scan, f.now, &s) == RS485_OK);
    assert(s.position_valid && s.position_pulse == -123456);
    assert(s.speed_valid && s.speed_rpm == -123);
    for (unsigned i = 0; i < f.sent_count; ++i)
        if (word(f.sent[i].bytes + 2U) == 0xd6U) assert(word(f.sent[i].bytes + 4U) == 2U);
    f.speed_raw = INT32_MAX; run(&f, 200U);
    ScanMotor_GetStatus(&f.scan, f.now, &s); assert(!s.speed_valid);
    f.speed_raw = INT32_MIN; run(&f, 200U);
    ScanMotor_GetStatus(&f.scan, f.now, &s); assert(!s.speed_valid);
    f.speed_raw = 3276700; run(&f, 200U);
    ScanMotor_GetStatus(&f.scan, f.now, &s); assert(s.speed_valid && s.speed_rpm == INT16_MAX);
    f.speed_raw = -3276800; run(&f, 200U);
    ScanMotor_GetStatus(&f.scan, f.now, &s); assert(s.speed_valid && s.speed_rpm == INT16_MIN);
    uint32_t sample = s.speed_ms;
    ScanMotor_GetStatus(&f.scan, f.now + 1000U, &s); assert(!s.speed_valid && s.speed_ms == sample);
    ScanMotor_Command c = {.kind = SCAN_COMMAND_PROFILE, .profile = ScanMotor_DefaultProfile()};
    assert(c.profile.run_speed_rpm == 10U && f.scan.config.home_speed_rpm == 60U);
    c.profile.decel_ms = 1U;
    assert(ScanMotor_CommandSubmit(&f.scan, &c, f.now) == RS485_UNSUPPORTED);
    c.profile.decel_ms = 0U;
    assert(ScanMotor_CommandSubmit(&f.scan, &c, f.now) == RS485_ACCEPTED);
    run(&f, 100U); assert(f.scan.status.command_result == RS485_OK);
    assert(writes(&f, 1U, 0x99U) == 1U);
    c.kind = SCAN_COMMAND_MOVE_ABSOLUTE; c.value = 0x12345678;
    assert(ScanMotor_CommandSubmit(&f.scan, &c, f.now) == RS485_ACCEPTED);
    run(&f, 100U); assert(f.scan.status.command_result == RS485_OK);
    for (unsigned i = 0; i < f.sent_count; ++i) if (word(f.sent[i].bytes + 2U) == 0xd0U) {
        const uint8_t expected[4] = {0x56U, 0x78U, 0x12U, 0x34U};
        assert(memcmp(f.sent[i].bytes + 7U, expected, 4U) == 0);
    }
    assert(f.scan.status.position_pulse == -123456); /* 不能把目标位置伪装成反馈。 */
}

static void assert_selected(const ScanMotor *m, ScanMotor_Profile p)
{
    assert(m->selected_profile.start_speed_rpm == p.start_speed_rpm);
    assert(m->selected_profile.run_speed_rpm == p.run_speed_rpm);
    assert(m->selected_profile.accel_ms == p.accel_ms);
    assert(m->selected_profile.decel_ms == p.decel_ms);
}

/* 检查实际总线写帧的顺序和值，不把驱动内部step作为通过依据。 */
static void assert_move_frames(const Fixture *f, unsigned begin, ScanMotor_Profile p)
{
    const uint16_t regs[5] = {0x96U, 0x98U, 0x99U, 0x9aU, 0xd0U};
    const uint16_t values[4] = {p.start_speed_rpm, p.accel_ms, p.decel_ms, p.run_speed_rpm};
    unsigned step = 0U;
    for (unsigned i = begin; i < f->sent_count; ++i) {
        const uint8_t *tx = f->sent[i].bytes;
        if (tx[1] == 3U) continue;
        assert(step < 5U && tx[0] == 1U && word(tx + 2U) == regs[step]);
        if (step < 4U) assert(tx[1] == 6U && word(tx + 4U) == values[step]);
        else assert(tx[1] == 16U && word(tx + 4U) == 2U);
        ++step;
    }
    assert(step == 5U);
}

static void test_scan_selected_profile(void)
{
    Fixture f; init(&f, 0U); init_devices(&f, true, false);
    ScanMotor_Profile baseline = ScanMotor_DefaultProfile();
    assert_selected(&f.scan, baseline);
    assert(f.sent_count == 0U && f.bus.active == NULL && f.bus.queue[0] == NULL);
    ScanMotor_Command move = {.kind = SCAN_COMMAND_MOVE_ABSOLUTE, .value = 123};
    assert(ScanMotor_CommandSubmit(&f.scan, &move, f.now) == RS485_ACCEPTED);
    run(&f, 100U);
    assert(f.scan.status.command_result == RS485_OK);
    assert_move_frames(&f, 0U, baseline);
    ScanMotor_Command profile = {.kind = SCAN_COMMAND_PROFILE, .profile = {3U, 27U, 240U, 0U}};
    assert(ScanMotor_CommandSubmit(&f.scan, &profile, f.now) == RS485_ACCEPTED);
    assert_selected(&f.scan, baseline); /* 接受命令不能提前更新缓存。 */
    run(&f, 100U);
    assert(f.scan.status.command_result == RS485_OK);
    assert_selected(&f.scan, profile.profile);
    for (unsigned repeat = 0U; repeat < 2U; ++repeat) {
        unsigned begin = f.sent_count;
        assert(ScanMotor_CommandSubmit(&f.scan, &move, f.now) == RS485_ACCEPTED);
        run(&f, 100U);
        assert(f.scan.status.command_result == RS485_OK);
        assert_move_frames(&f, begin, profile.profile);
    }
    assert(f.scan.config.home_speed_rpm == 60U);
}

static void wait_for_frame(Fixture *f)
{
    for (unsigned i = 0U; i < 100U && !f->pending; ++i) tick(f);
    assert(f->pending);
}

static void test_scan_profile_failure_and_cancel(void)
{
    const uint16_t regs[4] = {0x96U, 0x98U, 0x99U, 0x9aU};
    /* 四个曲线写各自覆盖超时、异常回复、收到ACK但尚未处理即STOP三种情况。
     * 同时覆盖显式PROFILE与MOVE前置曲线；下一次MOVE必须恢复此前完整已选值。 */
    for (unsigned kind = 0U; kind < 2U; ++kind)
    for (unsigned failed = 0U; failed < 4U; ++failed)
    for (unsigned failure = 0U; failure < 3U; ++failure) {
        Fixture f; init(&f, 0U); init_devices(&f, true, false);
        ScanMotor_Command prior = {.kind = SCAN_COMMAND_PROFILE, .profile = {2U, 19U, 150U, 0U}};
        assert(ScanMotor_CommandSubmit(&f.scan, &prior, f.now) == RS485_ACCEPTED);
        run(&f, 30U);
        assert_selected(&f.scan, prior.profile);
        /* 先完成已有只读轮询，再由手动回包精确控制后续曲线写的ACK。 */
        while (f.scan.polling) tick(&f);
        f.auto_reply = false;
        ScanMotor_Command c = {.kind = kind ? SCAN_COMMAND_MOVE_ABSOLUTE : SCAN_COMMAND_PROFILE,
            .value = 456, .profile = {4U, 35U, 250U, 0U}};
        assert(ScanMotor_CommandSubmit(&f.scan, &c, f.now) == RS485_ACCEPTED);
        for (unsigned step = 0U; step <= failed; ++step) {
            wait_for_frame(&f);
            const uint8_t *tx = f.sent[f.sent_count - 1U].bytes;
            assert(tx[1] == 6U && word(tx + 2U) == regs[step]);
            assert_selected(&f.scan, prior.profile);
            if (step < failed) answer(&f);
        }
        if (failure == 0U) {
            f.pending = false; /* 丢ACK：设备可能已部分应用，但不得继续发目标。 */
            run(&f, 55U);
        } else if (failure == 1U) {
            uint8_t exception[5] = {1U, 0x86U, 2U}; crc_append(exception, 3U);
            feed(&f, exception, 5U); f.pending = false; run(&f, 2U);
        } else {
            answer(&f);
            assert(ScanMotor_Stop(&f.scan, f.now) == RS485_ACCEPTED);
        }
        f.auto_reply = true;
        run(&f, 300U);
        if (failure != 2U)
            assert(f.scan.status.command_result == (failure == 0U ? RS485_TIMEOUT : RS485_EXCEPTION));
        assert(writes(&f, 1U, 0xd0U) == 0U);
        assert_selected(&f.scan, prior.profile);
        unsigned begin = f.sent_count;
        ScanMotor_Command move = {.kind = SCAN_COMMAND_MOVE_ABSOLUTE, .value = 789};
        assert(ScanMotor_CommandSubmit(&f.scan, &move, f.now) == RS485_ACCEPTED);
        run(&f, 100U);
        assert(f.scan.status.command_result == RS485_OK);
        assert_move_frames(&f, begin, prior.profile);
    }
}

static void test_scan_home(void)
{
    for (unsigned scenario = 0; scenario < 4; ++scenario) {
        Fixture f; init(&f, 0U); init_devices(&f, true, false);
        f.scan_status = scenario < 2U ? (scenario ? 0x300U : 0U) : 2U;
        f.scan_position = 314; f.scan_home_auto = true;
        if (scenario == 3U) f.scan_zero_works = false;
        ScanMotor_Command home = {.kind = SCAN_COMMAND_HOME};
        assert(ScanMotor_CommandSubmit(&f.scan, &home, f.now) == RS485_ACCEPTED);
        run(&f, 500U);
        assert(writes(&f, 1U, 0xc9U) == (scenario < 2U ? 0U : 1U));
        if (scenario == 1U) assert(writes(&f, 1U, 0xc8U) >= 1U);
        assert(writes(&f, 1U, 0xd2U) == 1U);
        if (scenario == 3U) assert(!f.scan.status.homed && f.scan.status.command_result == RS485_PROTOCOL_ERROR);
        else assert(f.scan.status.homed && f.scan.status.command_result == RS485_OK);
        assert((f.scan_status & 0x8000U) == 0U); /* bit15一直为0仍能用物理原点证据完成。 */
    }
    Fixture f; init(&f, 0U); init_devices(&f, true, false);
    f.scan.config.home_timeout_ms = 200U;
    ScanMotor_Command home = {.kind = SCAN_COMMAND_HOME};
    assert(ScanMotor_CommandSubmit(&f.scan, &home, 0U) == RS485_ACCEPTED);
    run(&f, 300U);
    assert(f.scan.status.command_result == RS485_TIMEOUT && !f.scan.status.homed);
    assert(writes(&f, 1U, 0xc8U) == 1U);
}

static void test_lift_boot_speed_and_park(void)
{
    Fixture f; init(&f, 0U); init_devices(&f, false, true);
    run(&f, 1500U);
    LiftMotor_Command c = {.kind = LIFT_COMMAND_HOME, .speed_raw = 3000U};
    for (unsigned i=0; i<2; ++i) {
        f.lift[i].config.home_limit_verified = true;
        assert(LiftMotor_CommandSubmit(&f.lift[i], &c, f.now) == RS485_ACCEPTED);
    }
    run(&f, 300U);
    for (unsigned i=0; i<2; ++i) {
        assert(f.lift_registers[i][138] == 500 && f.lift_registers[i][140] == 3000);
        assert(writes(&f, 2U+i, 137U) == 1U);
        f.lift_motion[i] = 0x10000001U;
        f.lift_position[i] = -20;
    }
    run(&f, 150U);
    f.lift_motion[0] = f.lift_motion[1] = 0U;
    run(&f, 200U);
    assert(!f.lift[0].status.homed && !f.lift[1].status.homed);
    f.lift_limit[0] = f.lift_limit[1] = 4U;
    run(&f, 250U);
    assert(!f.lift[0].status.homed && f.lift[1].status.homed);
    assert(f.lift[1].status.limit_valid && f.lift[1].status.limit_raw == 1U);
    assert(f.lift[1].status.position_pulse == -20 && f.lift_registers[1][140] == 1000);
    f.lift_position[0] = 0;
    run(&f, 250U);
    assert(f.lift[0].status.homed && f.lift_registers[0][140] == 1000);
}

static void test_lift_home_motion_and_cancel(void)
{
    Fixture f; init(&f, 0U); init_devices(&f, false, true);
    LiftMotor_Command c = {.kind = LIFT_COMMAND_HOME};
    assert(LiftMotor_CommandSubmit(&f.lift[0], &c, f.now) == RS485_NOT_READY);
    run(&f, 1500U);
    assert(writes(&f, 2U, 137U) == 0U && writes(&f, 3U, 137U) == 0U);
    f.lift[0].config.home_limit_verified = false;
    assert(LiftMotor_CommandSubmit(&f.lift[0], &c, f.now) == RS485_NOT_READY);
    f.lift[0].config.home_limit_verified = true;
    assert(LiftMotor_CommandSubmit(&f.lift[0], &c, f.now) == RS485_ACCEPTED);
    run(&f, 400U); assert(f.lift[0].status.command_result == RS485_ACCEPTED && !f.lift[0].status.homed);
    f.lift_motion[0] = 0x10000001U;
    run(&f, 200U); assert(!f.lift[0].status.homed);
    f.lift_motion[0] = 0U; f.lift_position[0] = 1;
    run(&f, 200U); assert(!f.lift[0].status.homed);
    f.lift_position[0] = 0;
    run(&f, 200U); assert(f.lift[0].status.homed && f.lift[0].status.command_result == RS485_OK);
    assert(writes(&f, 2U, 137U) == 1U);
    LiftMotor_Status s; LiftMotor_GetStatus(&f.lift[0], f.now, &s);
    assert(s.home_valid && s.limit_valid && s.limit_raw == 0U && s.motion_valid && s.position_valid);
    LiftMotor_GetStatus(&f.lift[0], f.now + 1000U, &s);
    assert(!s.home_valid && !s.limit_valid);
    c.kind = LIFT_COMMAND_VELOCITY;
    assert(LiftMotor_CommandSubmit(&f.lift[0], &c, f.now) == RS485_UNSUPPORTED);
    c.kind = LIFT_COMMAND_MOVE_ABSOLUTE; c.value = 20; c.speed_raw = 1000U;
    assert(LiftMotor_CommandSubmit(&f.lift[1], &c, f.now) == RS485_ACCEPTED);
    run(&f, 400U); assert(f.lift[1].status.command_result == RS485_OK);
    assert(writes(&f, 3U, 129U) == 1U && writes(&f, 3U, 128U) == 1U);
    const uint16_t expected[] = {0, 0, 0xffff, 0xffff, 0, 0x3f80, 0, 0x4248};
    assert(memcmp(&f.lift_registers[1][129], expected, sizeof(expected)) == 0);
    c.kind = LIFT_COMMAND_HOME;
    assert(LiftMotor_CommandSubmit(&f.lift[1], &c, f.now) == RS485_ACCEPTED);
    run(&f, 200U);
    assert(LiftMotor_Stop(&f.lift[1], f.now) == RS485_ACCEPTED);
    run(&f, 250U); assert(!f.lift[1].status.homed);
    assert(writes(&f, 3U, 101U) == 2U);
    unsigned stop_count = 0U;
    for (unsigned i = 0; i < f.sent_count; ++i)
        if (f.sent[i].bytes[0] == 3U && word(f.sent[i].bytes + 2U) == 101U)
            assert(word(f.sent[i].bytes + 4U) == (stop_count++ ? 4096U : 0U));
    f.lift[1].config.home_timeout_ms = 250U;
    assert(LiftMotor_CommandSubmit(&f.lift[1], &c, f.now) == RS485_ACCEPTED);
    run(&f, 450U);
    assert(f.lift[1].status.command_result == RS485_TIMEOUT && !f.lift[1].status.homed);
    assert(f.lift[1].status.stop_result == RS485_OK);
}

static bool persisted_speed_ok;
static unsigned speed_save_count;
static bool save_test_speed(uint8_t channel, uint16_t pps)
{
    assert(channel == 1U && (pps == 1250U || pps == 1500U));
    ++speed_save_count;
    return persisted_speed_ok;
}

static void test_lift_speed_config(void)
{
    Fixture f;
    init(&f, 0U);
    init_devices(&f, false, true);
    run(&f, 1500U);
    f.lift[0].config.persist_speed = save_test_speed;
    persisted_speed_ok = true;
    LiftMotor_Command c = {.kind = LIFT_COMMAND_SPEED_CONFIG, .speed_raw = 1250U};
    assert(LiftMotor_CommandSubmit(&f.lift[0], &c, f.now) == RS485_ACCEPTED);
    run(&f, 400U);
    assert(f.lift[0].status.command_result == RS485_OK && speed_save_count == 1U);
    assert(f.lift_registers[0][138] == 500U && f.lift_registers[0][140] == 1250U);
    assert(f.lift[0].config.speed_limit_pps == 1250U && f.lift[1].config.speed_limit_pps == 1000U);

    c.speed_raw = 1500U;
    persisted_speed_ok = false;
    assert(LiftMotor_CommandSubmit(&f.lift[0], &c, f.now) == RS485_ACCEPTED);
    run(&f, 1700U);
    assert(f.lift[0].status.command_result == RS485_IO_ERROR && speed_save_count == 2U);
    assert(f.lift[0].configured && f.lift[0].config.speed_limit_pps == 1250U);
    assert(f.lift_registers[0][140] == 1250U);
}

static void test_three_device_fairness(void)
{
    Fixture f; init(&f, 0U); init_devices(&f, true, true);
    for (unsigned ms = 0U; ms < 3000U; ++ms) {
        tick(&f);
        if (ms < 1500U) continue;
        ScanMotor_Status s; ScanMotor_GetStatus(&f.scan, f.now, &s);
        assert(s.position_valid && s.status_valid && s.speed_valid && s.alarm_valid);
        assert(f.now - s.position_ms < 500U && f.now - s.status_ms < 500U &&
               f.now - s.speed_ms < 500U && f.now - s.alarm_ms < 500U);
        for (unsigned i = 0U; i < 2U; ++i) {
            LiftMotor_Status l; LiftMotor_GetStatus(&f.lift[i], f.now, &l);
            assert(l.position_valid && l.motion_valid && l.limit_valid && l.limit_raw == 0U);
            assert(f.now - l.position_ms < 500U);
        }
    }
    uint32_t previous_md_tick = 0U; unsigned count = 0U;
    for (unsigned i = 0U; i < f.sent_count; ++i) if (f.sent[i].bytes[0] == 2U) {
        if (count++ != 0U) assert(f.sent[i].tick - previous_md_tick >= 80U);
        previous_md_tick = f.sent[i].tick;
    }
    assert(count > 25U);
    for (unsigned i = 0U; i < f.sent_count; ++i) if (f.sent[i].tick > 1500U) assert(f.sent[i].bytes[1] == 3U);
}

static void test_hal_callbacks_and_overflow(void)
{
    RS485_Bus b; RS485_BusConfig c; RS485_Bus_DefaultConfig(&c);
    UART_HandleTypeDef u = {.Instance = USART3,
        .Init = {.BaudRate = 115200U, .WordLength = UART_WORDLENGTH_8B, .StopBits = UART_STOPBITS_1,
                 .Parity = UART_PARITY_NONE, .Mode = UART_MODE_TX_RX, .HwFlowCtl = UART_HWCONTROL_NONE},
        .gState = HAL_UART_STATE_READY, .RxState = HAL_UART_STATE_READY};
    assert(RS485_Bus_Init(&b, &u, &c, 0U) == RS485_OK);
    assert(de_state == GPIO_PIN_RESET && hal_rx_byte == &b.rx_byte);
    RS485_Request r = request(&b, 1U, 0xc8U, RS485_PRIORITY_COMMAND);
    assert(RS485_Bus_Submit(&b, &r, 0U) == RS485_ACCEPTED);
    hal_tick = 2U; RS485_Bus_Task(&b, 2U);
    assert(de_state == GPIO_PIN_SET && !b.tx_done && hal_tx_calls != 0U);
    unsigned calls = hal_rx_calls;
    *hal_rx_byte = 1U; RS485_Bus_OnRxComplete(&b, &u);
    assert(b.write_index == b.read_index && hal_rx_calls == calls + 1U); /* 过滤本地回显。 */
    RS485_Bus_OnTxComplete(&b, &u); assert(de_state == GPIO_PIN_RESET && b.tx_done);
    uint8_t ack[8] = {1U, 6U, 0U, 0xc8U, 0U, 1U}; crc_append(ack, 6U);
    for (unsigned i = 0; i < 8; ++i) { *hal_rx_byte = ack[i]; RS485_Bus_OnRxComplete(&b, &u); }
    RS485_Bus_Task(&b, 4U); assert(r.result == RS485_OK);
    r = request(&b, 1U, 0xc8U, RS485_PRIORITY_COMMAND);
    assert(RS485_Bus_Submit(&b, &r, 4U) == RS485_ACCEPTED); RS485_Bus_Task(&b, 4U);
    RS485_Bus_OnTxComplete(&b, &u);
    for (unsigned i = 0; i < RS485_RX_RING_SIZE + 1U; ++i) RS485_Bus_RxISR(&b, 0U, 5U);
    RS485_Bus_Task(&b, 6U); assert(r.result == RS485_ACCEPTED);
    RS485_Bus_Task(&b, 54U); assert(r.result == RS485_IO_ERROR);
    assert(hal_rx_calls > calls);
}

static void test_irq_time_and_failed_write(void)
{
    Fixture f; init(&f, 0U); f.auto_reply = false;
    RS485_Request r = request(&f, 1U, 0xc8U, RS485_PRIORITY_COMMAND);
    assert(RS485_Bus_Submit(&f.bus, &r, 0U) == RS485_ACCEPTED); run(&f, 2U);
    f.now = 3U; answer(&f);
    RS485_Bus_Task(&f.bus, 2U); /* ISR采样时间比当前Task入口now新1ms。 */
    assert(r.result == RS485_ACCEPTED);
    f.now = 5U; RS485_Bus_Task(&f.bus, f.now); assert(r.result == RS485_OK);

    init(&f, 0U); init_devices(&f, false, true); run(&f, 1500U); f.auto_reply = false;
    LiftMotor_Command move = {.kind = LIFT_COMMAND_MOVE_ABSOLUTE, .value = 123, .speed_raw = 1000U};
    assert(LiftMotor_CommandSubmit(&f.lift[0], &move, f.now) == RS485_ACCEPTED);
    run(&f, 150U);
    assert(f.lift[0].status.command_result == RS485_TIMEOUT);
    assert(writes(&f, 2U, 128U) == 0U); /* 最大速度写ACK失败，不继续运动。 */
    assert(!f.lift[0].status.motion_valid && !f.lift[0].status.homed);
    assert(f.lift[0].status.stop_result == RS485_ACCEPTED);
    f.auto_reply = true; f.pending = false; run(&f, 250U);
    assert(f.lift[0].status.command_result == RS485_TIMEOUT); /* STOP成功不能洗掉原失败。 */
    assert(f.lift[0].status.stop_result == RS485_OK && writes(&f, 2U, 101U) == 2U);
}

int main(void)
{
    static const uint8_t known[] = {1U, 3U, 0U, 0U, 0U, 10U};
    assert(RS485_Bus_CRC16(known, sizeof(known)) == 0xcdc5U);
    test_bus_validation_and_ownership();
    test_read_length_cancel_wrap_and_timeout();
    test_stop_priority_and_node_gap();
    test_scan_speed_profile_and_feedback();
    test_scan_selected_profile();
    test_scan_profile_failure_and_cancel();
    test_scan_home();
    test_lift_boot_speed_and_park();
    test_lift_home_motion_and_cancel();
    test_lift_speed_config();
    test_three_device_fairness();
    test_hal_callbacks_and_overflow();
    test_irq_time_and_failed_write();
    puts("rs485/scan/lift: all regression tests passed");
    return 0;
}
