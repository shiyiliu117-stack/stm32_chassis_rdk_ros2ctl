#include "drivers/scan/scan_motor.h"
#include <stddef.h>
#include <string.h>
#include <limits.h>

enum { REG_POSITION = 0x0004, REG_STATUS = 0x0006, REG_START_SPEED = 0x0096,
       REG_ACCEL = 0x0098, REG_DECEL = 0x0099, REG_RUN_SPEED = 0x009a,
       REG_HOME_INPUT = 0x009c, REG_ALARM = 0x00a3, REG_CLEAR = 0x00a4,
       REG_STOP = 0x00c8, REG_HOME = 0x00c9, REG_TARGET = 0x00d0,
       REG_COUNTER = 0x00d2, REG_ENABLE = 0x00d4, REG_SPEED = 0x00d6 };
enum { HOME_CONFIG, HOME_CHECK, HOME_ENABLE, HOME_START, HOME_WAIT,
       HOME_STOP, HOME_WAIT_STOP, HOME_ALARM, HOME_ZERO, HOME_VERIFY, HOME_FINISHED };

void ScanMotor_DefaultConfig(ScanMotor_Config *c)
{
    if (c == NULL) return;
    *c = (ScanMotor_Config){.node_id = 1U, .timeout_ms = 50U, .poll_ms = 40U,
        .stale_ms = 1000U, .home_timeout_ms = 30000U, .home_input = 1U,
        .home_active_high = false, .home_reverse = true, .home_speed_rpm = 60U};
}

ScanMotor_Profile ScanMotor_DefaultProfile(void)
{
    /* 源工程普通遥控扫查10rpm；60rpm仅属于内置回零，不混为正常运动默认值。 */
    return (ScanMotor_Profile){0U, 10U, 100U, 0U};
}

RS485_Result ScanMotor_Init(ScanMotor *m, RS485_Bus *b, const ScanMotor_Config *c, uint32_t now)
{
    if (m == NULL || b == NULL || c == NULL || c->node_id == 0U || c->node_id > 247U ||
        c->node_id == 2U || c->timeout_ms == 0U || c->timeout_ms > 1000U ||
        c->poll_ms < 2U || c->poll_ms > 1000U || c->stale_ms < c->poll_ms ||
        c->stale_ms > 60000U || c->home_timeout_ms == 0U || c->home_timeout_ms > 60000U ||
        c->home_input > 7U || c->home_speed_rpm == 0U || c->home_speed_rpm > 511U)
        return RS485_INVALID_ARGUMENT;
    if (!b->initialized) return RS485_NOT_READY;
    memset(m, 0, sizeof(*m));
    m->bus = b;
    m->config = *c;
    m->selected_profile = ScanMotor_DefaultProfile(); /* 仅内存默认值，初始化不写设备。 */
    m->last_poll_ms = now - c->poll_ms;
    m->initialized = true;
    return RS485_OK;
}

static void prepare(ScanMotor *m, RS485_Request *r, uint8_t function,
                    uint16_t reg, uint16_t count, RS485_Priority priority)
{
    memset(r, 0, sizeof(*r));
    r->owner = m;
    r->node = m->config.node_id;
    r->function = function;
    r->reg = reg;
    r->count = count;
    r->priority = priority;
    r->timeout_ms = m->config.timeout_ms;
}

static void done(ScanMotor *m, RS485_Result result, uint32_t now)
{
    m->status.command_result = result;
    m->status.command_completed_ms = now;
    m->status.busy = false;
    m->command_pending = m->home_wait = false;
}

static void stop(ScanMotor *m, uint32_t now, bool user_command)
{
    RS485_Bus_CancelOwner(m->bus, m, now);
    m->command_pending = m->home_wait = false;
    prepare(m, &m->stop_request, 6U, REG_STOP, 1U, RS485_PRIORITY_STOP);
    m->stop_request.words[0] = 256U; /* 源设备经过验证的立即停车，不失能、不切公共电源。 */
    m->stop_pending = true;
    m->stop_started_ms = now;
    m->stop_is_command = user_command;
    m->status.stop_result = RS485_ACCEPTED;
    m->status.status_valid = m->status.speed_valid = false;
    m->status.busy = true;
    RS485_Result result = RS485_Bus_Submit(m->bus, &m->stop_request, now);
    if (result != RS485_ACCEPTED) m->stop_request.result = result;
}

RS485_Result ScanMotor_Stop(ScanMotor *m, uint32_t now)
{
    if (m == NULL) return RS485_INVALID_ARGUMENT;
    if (!m->initialized) return RS485_NOT_READY;
    if (m->stop_pending) return RS485_ACCEPTED; /* 合并重复STOP，不重新排队延后截止。 */
    m->status.command = SCAN_COMMAND_STOP;
    ++m->status.command_sequence;
    m->status.command_result = RS485_ACCEPTED;
    m->status.command_started_ms = now;
    m->status.command_completed_ms = 0U;
    stop(m, now, true);
    return RS485_ACCEPTED;
}

RS485_Result ScanMotor_CommandSubmit(ScanMotor *m, const ScanMotor_Command *c, uint32_t now)
{
    if (m == NULL || c == NULL) return RS485_INVALID_ARGUMENT;
    if (!m->initialized) return RS485_NOT_READY;
    if (c->kind == SCAN_COMMAND_STOP) return ScanMotor_Stop(m, now);
    if ((unsigned)c->kind > SCAN_COMMAND_STOP ||
        (c->kind == SCAN_COMMAND_ENABLE && c->value != 0 && c->value != 1))
        return RS485_INVALID_ARGUMENT;
    /* 保持源项目固定0ms减速契约，明确拒绝非零，不能悄悄改变请求或硬件行为。 */
    if (c->kind == SCAN_COMMAND_PROFILE && c->profile.decel_ms != 0U) return RS485_UNSUPPORTED;
    if (m->status.busy) return RS485_BUSY;
    /* 写计数器不会建立物理原点，且必须先有新鲜静止证据。 */
    if (c->kind == SCAN_COMMAND_SET_COUNTER &&
        (!m->status.status_valid || now - m->status.status_ms >= m->config.stale_ms ||
         m->status.running_state != 0U)) return RS485_NOT_READY;
    /* 接受新命令时可以取消本模块轮询，但在途读仍由总线持有到回复/超时。 */
    if (m->polling) RS485_Bus_CancelOwner(m->bus, m, now);
    m->command = *c;
    m->command_pending = true;
    m->step = 0U;
    m->home_seen = false;
    m->status.command = c->kind;
    m->status.command_result = RS485_ACCEPTED;
    ++m->status.command_sequence;
    m->status.command_started_ms = now;
    m->status.command_completed_ms = 0U;
    m->status.busy = true;
    if (c->kind == SCAN_COMMAND_HOME || c->kind == SCAN_COMMAND_SET_COUNTER ||
        (c->kind == SCAN_COMMAND_ENABLE && c->value == 0)) {
        m->status.homed = false;
        m->status.home_valid = false;
    }
    return RS485_ACCEPTED;
}

static bool make_profile_step(ScanMotor *m, const ScanMotor_Profile *profile)
{
    uint16_t reg, value;
    switch (m->step) {
    case 0: reg = REG_START_SPEED; value = profile->start_speed_rpm; break;
    case 1: reg = REG_ACCEL; value = profile->accel_ms; break;
    case 2: reg = REG_DECEL; value = profile->decel_ms; break;
    case 3: reg = REG_RUN_SPEED; value = profile->run_speed_rpm; break;
    default: return false;
    }
    prepare(m, &m->request, 6U, reg, 1U, RS485_PRIORITY_COMMAND);
    m->request.words[0] = value;
    return true;
}

static bool make_command(ScanMotor *m)
{
    RS485_Request *r = &m->request;
    uint16_t reg = 0U, value = 0U;
    switch (m->command.kind) {
    case SCAN_COMMAND_PROFILE:
        return make_profile_step(m, &m->command.profile);
    case SCAN_COMMAND_HOME:
        if (m->step == HOME_CONFIG) {
            reg = REG_HOME_INPUT;
            value = (uint16_t)(0x20U | (m->config.home_active_high ? 0x10U : 0U) | m->config.home_input);
        } else if (m->step == HOME_CHECK || m->step == HOME_WAIT || m->step == HOME_WAIT_STOP) {
            prepare(m, r, 3U, REG_STATUS, 2U, RS485_PRIORITY_POLL);
            return true;
        } else if (m->step == HOME_ENABLE) { reg = REG_ENABLE; value = 0U; }
        else if (m->step == HOME_START) {
            reg = REG_HOME;
            value = (uint16_t)((m->config.home_reverse ? 0x8000U : 0U) |
                               (m->config.home_speed_rpm << 6U) | 0x20U);
        } else if (m->step == HOME_STOP) {
            prepare(m, r, 6U, REG_STOP, 1U, RS485_PRIORITY_STOP);
            r->words[0] = 256U;
            return true;
        } else if (m->step == HOME_ALARM) {
            prepare(m, r, 3U, REG_ALARM, 1U, RS485_PRIORITY_COMMAND);
            return true;
        } else if (m->step == HOME_ZERO) {
            prepare(m, r, 16U, REG_COUNTER, 2U, RS485_PRIORITY_COMMAND);
            r->words[0] = r->words[1] = 0U;
            return true;
        } else if (m->step == HOME_VERIFY) {
            /* 写零ACK后一起读位置和状态；不能把写入值当成位置反馈。 */
            prepare(m, r, 3U, REG_POSITION, 4U, RS485_PRIORITY_COMMAND);
            return true;
        } else return false;
        break;
    case SCAN_COMMAND_CLEAR_ALARM:
        if (m->step == 0U) { reg = REG_CLEAR; value = 0U; }
        else if (m->step == 1U) {
            prepare(m, r, 3U, REG_ALARM, 1U, RS485_PRIORITY_COMMAND);
            return true;
        } else return false;
        break;
    case SCAN_COMMAND_ENABLE:
        if (m->step != 0U) return false;
        reg = REG_ENABLE;
        value = m->command.value != 0 ? 0U : 1U;
        break;
    case SCAN_COMMAND_MOVE_ABSOLUTE:
    case SCAN_COMMAND_SET_COUNTER: {
        /* MOVE每次重写完整缓存，覆盖设备断电保留值及此前失败PROFILE的部分写入。
         * step仅在严格匹配ACK后前进；任一失败或STOP取消都不能到达目标写阶段。 */
        if (m->command.kind == SCAN_COMMAND_MOVE_ABSOLUTE && m->step < 4U)
            return make_profile_step(m, &m->selected_profile);
        if (m->step != (m->command.kind == SCAN_COMMAND_MOVE_ABSOLUTE ? 4U : 0U)) return false;
        reg = m->command.kind == SCAN_COMMAND_MOVE_ABSOLUTE ? REG_TARGET : REG_COUNTER;
        prepare(m, r, 16U, reg, 2U, RS485_PRIORITY_COMMAND);
        uint32_t bits = (uint32_t)m->command.value;
        /* 扫查设备CDAB字序：低16位先发，每字内部仍是大端。 */
        r->words[0] = (uint16_t)bits;
        r->words[1] = (uint16_t)(bits >> 16U);
        return true;
    }
    default: return false;
    }
    prepare(m, r, 6U, reg, 1U, RS485_PRIORITY_COMMAND);
    r->words[0] = value;
    return true;
}

static uint32_t low_first(const uint16_t *w) { return (uint32_t)w[0] | ((uint32_t)w[1] << 16U); }

static void update_status(ScanMotor *m, uint32_t raw, uint32_t sample_ms)
{
    ScanMotor_Status *s = &m->status;
    s->raw_status = raw;
    s->running_state = (uint8_t)((raw >> 8U) & 3U);
    s->running = s->running_state == 3U;
    s->reached = (raw & 0x1000U) != 0U;
    s->home_input_active = (((raw >> m->config.home_input) & 1U) != 0U) == m->config.home_active_high;
    s->status_ms = sample_ms; s->status_valid = true;
    s->home_valid = s->homed;
}

/** HOME是单一有截止时间的状态机；当前已压住限位时，绝不再次发送寻零运动。 */
static RS485_Result advance_home(ScanMotor *m, uint32_t now)
{
    RS485_Request *r = &m->request;
    ScanMotor_Status *s = &m->status;
    if (r->function == 3U && now - r->completed_ms >= m->config.stale_ms) return RS485_TIMEOUT;
    switch (m->step) {
    case HOME_CHECK:
    case HOME_WAIT:
    case HOME_WAIT_STOP:
        update_status(m, low_first(r->words), r->completed_ms);
        if (s->home_input_active) m->home_seen = true;
        if (m->step == HOME_CHECK) {
            if (s->home_input_active) m->step = s->running_state == 0U ? HOME_ALARM : HOME_STOP;
            else m->step = HOME_ENABLE;
        } else if (m->home_seen && s->running_state == 0U) m->step = HOME_ALARM;
        /* 源设备bit15并不可靠。使用已看到的X1有效和停稳，允许限位触点轻微回弹。 */
        break;
    case HOME_ALARM:
        s->alarm = r->words[0]; s->alarm_ms = r->completed_ms; s->alarm_valid = true;
        if (s->alarm != 0U) return RS485_PROTOCOL_ERROR;
        m->step = HOME_ZERO;
        break;
    case HOME_ZERO:
        s->position_valid = false;
        m->step = HOME_VERIFY;
        break;
    case HOME_VERIFY: {
        uint32_t value = low_first(r->words);
        memcpy(&s->position_pulse, &value, sizeof(value));
        s->position_ms = r->completed_ms; s->position_valid = true;
        update_status(m, low_first(&r->words[2]), r->completed_ms);
        if (!m->home_seen || s->position_pulse != 0 || s->running_state != 0U)
            return RS485_PROTOCOL_ERROR;
        s->homed = s->home_valid = true;
        m->step = HOME_FINISHED;
        done(m, RS485_OK, r->completed_ms);
        break;
    }
    default: ++m->step; break;
    }
    m->last_poll_ms = now;
    return RS485_OK;
}

static void consume_poll(ScanMotor *m)
{
    RS485_Request *r = &m->request;
    ScanMotor_Status *s = &m->status;
    s->last_poll_result = r->result;
    if (r->result == RS485_OK) {
        switch (m->poll_kind) {
        case 0: {
            uint32_t value = low_first(r->words);
            memcpy(&s->position_pulse, &value, sizeof(value));
            s->position_valid = true; s->position_ms = r->completed_ms;
            break;
        }
        case 1:
            update_status(m, low_first(r->words), r->completed_ms);
            break;
        case 2: {
            /* 0xD6例外：ABCD有符号32位，单位0.01rpm；不是位置的CDAB字序。 */
            uint32_t bits = ((uint32_t)r->words[0] << 16U) | r->words[1];
            int32_t raw;
            memcpy(&raw, &bits, sizeof(raw));
            int32_t rpm = raw / 100;
            if (rpm < INT16_MIN || rpm > INT16_MAX) {
                s->speed_valid = false;
                s->last_poll_result = RS485_PROTOCOL_ERROR;
                break;
            }
            s->speed_rpm = (int16_t)rpm;
            s->speed_ms = r->completed_ms; s->speed_valid = true;
            break;
        }
        default:
            s->alarm = r->words[0]; s->alarm_ms = r->completed_ms; s->alarm_valid = true;
            if (s->alarm != 0U) { s->homed = false; s->home_valid = false; }
            break;
        }
    } else if (r->result != RS485_CANCELLED) {
        switch (m->poll_kind) {
        case 0: s->position_valid = false; break;
        case 1: s->status_valid = s->home_valid = s->homed = false; break;
        case 2: s->speed_valid = false; break;
        default: s->alarm_valid = false; break;
        }
    }
    m->poll_kind = (uint8_t)((m->poll_kind + 1U) % 4U);
    m->polling = false;
    r->result = RS485_IDLE;
}

void ScanMotor_Task(ScanMotor *m, uint32_t now)
{
    if (m == NULL || !m->initialized) return;
    if (m->stop_pending) {
        RS485_Result result = m->stop_request.result;
        if (result == RS485_ACCEPTED) return;
        if (result == RS485_BUSY || result == RS485_IDLE) {
            if (now - m->stop_started_ms >= m->bus->config.queue_timeout_ms) {
                m->stop_request.result = RS485_TIMEOUT;
                m->stop_request.completed_ms = now;
                return;
            }
            m->stop_request.result = RS485_Bus_Submit(m->bus, &m->stop_request, now);
            return;
        }
        m->status.stop_result = result;
        m->stop_pending = false;
        m->status.busy = false;
        if (m->stop_is_command) done(m, result, m->stop_request.completed_ms);
    }
    /* 整体截止也覆盖队列满时的重试；普通命令最多5s，HOME使用显式配置。 */
    uint32_t deadline = m->command.kind == SCAN_COMMAND_HOME ? m->config.home_timeout_ms : 5000U;
    if ((m->command_pending || m->home_wait) && now - m->status.command_started_ms >= deadline) {
        done(m, RS485_TIMEOUT, now);
        m->status.homed = m->status.home_valid = false;
        stop(m, now, false);
        return;
    }
    if (m->request.result == RS485_ACCEPTED) return;
    if (m->polling) consume_poll(m);
    else if (m->command_pending && m->request.result != RS485_IDLE) {
        RS485_Result result = m->request.result;
        uint32_t completed = m->request.completed_ms;
        if (result == RS485_OK && m->command.kind == SCAN_COMMAND_CLEAR_ALARM && m->step == 1U) {
            m->status.alarm = m->request.words[0];
            m->status.alarm_ms = completed; m->status.alarm_valid = true;
            if (m->status.alarm != 0U) result = RS485_PROTOCOL_ERROR;
        }
        if (result == RS485_OK && m->command.kind == SCAN_COMMAND_HOME) result = advance_home(m, now);
        m->request.result = RS485_IDLE;
        if (result != RS485_OK) {
            bool may_move = m->command.kind == SCAN_COMMAND_HOME || m->command.kind == SCAN_COMMAND_MOVE_ABSOLUTE;
            done(m, result, completed);
            if (may_move) stop(m, now, false);
            return;
        }
        if (m->command.kind != SCAN_COMMAND_HOME) ++m->step;
    } else if (!m->command_pending) m->request.result = RS485_IDLE;
    if (m->command_pending) {
        if (m->command.kind == SCAN_COMMAND_HOME &&
            (m->step == HOME_WAIT || m->step == HOME_WAIT_STOP) &&
            now - m->last_poll_ms < m->config.poll_ms) return;
        if (!make_command(m)) {
            /* 只有四个PROFILE写全部ACK后才提交缓存；失败和取消路径均不会经过此处。 */
            if (m->command.kind == SCAN_COMMAND_PROFILE) m->selected_profile = m->command.profile;
            done(m, RS485_OK, now);
            return;
        }
        RS485_Result result = RS485_Bus_Submit(m->bus, &m->request, now);
        if (result == RS485_BUSY) { m->request.result = RS485_IDLE; return; }
        if (result != RS485_ACCEPTED) done(m, result, now);
        return;
    }
    if (now - m->last_poll_ms < m->config.poll_ms) return;
    static const uint16_t registers[4] = {REG_POSITION, REG_STATUS, REG_SPEED, REG_ALARM};
    prepare(m, &m->request, 3U, registers[m->poll_kind], m->poll_kind < 3U ? 2U : 1U, RS485_PRIORITY_POLL);
    if (RS485_Bus_Submit(m->bus, &m->request, now) == RS485_ACCEPTED) {
        m->polling = true;
        m->last_poll_ms = now;
    }
}

RS485_Result ScanMotor_GetStatus(const ScanMotor *m, uint32_t now, ScanMotor_Status *s)
{
    if (m == NULL || s == NULL) return RS485_INVALID_ARGUMENT;
    if (!m->initialized) return RS485_NOT_READY;
    *s = m->status;
    if (now - s->position_ms >= m->config.stale_ms) s->position_valid = false;
    if (now - s->status_ms >= m->config.stale_ms) s->status_valid = s->home_valid = false;
    if (!s->status_valid) s->home_valid = false;
    if (now - s->speed_ms >= m->config.stale_ms) s->speed_valid = false;
    if (now - s->alarm_ms >= m->config.stale_ms) s->alarm_valid = false;
    return RS485_OK;
}
