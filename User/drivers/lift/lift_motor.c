#include "drivers/lift/lift_motor.h"
#include <stddef.h>
#include <string.h>

void LiftMotor_DefaultConfig(LiftMotor_Config *c, uint8_t channel)
{
    if (c == NULL) return;
    *c = (LiftMotor_Config){.node_id = 2U, .channel = channel, .timeout_ms = 60U,
        .poll_ms = 100U, .stale_ms = 1000U, .home_timeout_ms = 30000U,
        .home_limit_verified = false};
}

RS485_Result LiftMotor_Init(LiftMotor *m, RS485_Bus *b, const LiftMotor_Config *c, uint32_t now)
{
    if (m == NULL || b == NULL || c == NULL || c->node_id != 2U ||
        (c->channel != 1U && c->channel != 2U) || c->timeout_ms == 0U ||
        c->timeout_ms > 1000U || c->poll_ms < 2U || c->poll_ms > 1000U ||
        c->stale_ms < c->poll_ms || c->stale_ms > 60000U ||
        c->home_timeout_ms == 0U || c->home_timeout_ms > 60000U)
        return RS485_INVALID_ARGUMENT;
    if (!b->initialized) return RS485_NOT_READY;
    memset(m, 0, sizeof(*m));
    m->bus = b; m->config = *c; m->initialized = true;
    m->last_poll_ms = now - c->poll_ms;
    return RS485_OK;
}

static uint16_t reg_for(const LiftMotor *m, uint16_t first_channel_reg)
{
    return (uint16_t)(first_channel_reg + (m->config.channel == 2U ? 0x20U : 0U));
}

static void prepare(LiftMotor *m, RS485_Request *r, uint8_t function,
                    uint16_t reg, uint16_t count, RS485_Priority priority)
{
    memset(r, 0, sizeof(*r));
    r->owner = m; r->node = m->config.node_id; r->function = function;
    r->reg = reg_for(m, reg); r->count = count; r->priority = priority;
    r->timeout_ms = m->config.timeout_ms;
}

static void done(LiftMotor *m, RS485_Result result, uint32_t now)
{
    m->status.command_result = result;
    m->status.command_completed_ms = now;
    m->status.busy = false;
    m->command_pending = m->home_wait = false;
}

static void stop(LiftMotor *m, uint32_t now, bool user_command)
{
    RS485_Bus_CancelOwner(m->bus, m, now);
    m->command_pending = m->home_wait = false;
    prepare(m, &m->stop_request, 6U, 0x0024U, 1U, RS485_PRIORITY_STOP);
    /* 位置模式只接受1；模式未知时也选1。不能沿用旧代码emergency=false写0。 */
    m->stop_request.words[0] = 1U;
    m->stop_pending = true; m->stop_is_command = user_command;
    m->stop_started_ms = now;
    m->status.busy = true; m->status.stop_result = RS485_ACCEPTED;
    m->status.motion_valid = false;
    RS485_Result result = RS485_Bus_Submit(m->bus, &m->stop_request, now);
    if (result != RS485_ACCEPTED) m->stop_request.result = result;
}

RS485_Result LiftMotor_Stop(LiftMotor *m, uint32_t now)
{
    if (m == NULL) return RS485_INVALID_ARGUMENT;
    if (!m->initialized) return RS485_NOT_READY;
    if (m->stop_pending) return RS485_ACCEPTED;
    m->status.command = LIFT_COMMAND_STOP;
    ++m->status.command_sequence;
    m->status.command_result = RS485_ACCEPTED;
    m->status.command_started_ms = now; m->status.command_completed_ms = 0U;
    stop(m, now, true);
    return RS485_ACCEPTED;
}

RS485_Result LiftMotor_CommandSubmit(LiftMotor *m, const LiftMotor_Command *c, uint32_t now)
{
    if (m == NULL || c == NULL) return RS485_INVALID_ARGUMENT;
    if (!m->initialized) return RS485_NOT_READY;
    if (c->kind == LIFT_COMMAND_STOP) return LiftMotor_Stop(m, now);
    if (c->kind == LIFT_COMMAND_ENABLE) return RS485_UNSUPPORTED;
    if ((unsigned)c->kind > LIFT_COMMAND_ENABLE ||
        (c->kind == LIFT_COMMAND_MOVE_ABSOLUTE && c->value < 0) ||
        ((c->kind == LIFT_COMMAND_MOVE_ABSOLUTE || c->kind == LIFT_COMMAND_MOVE_RELATIVE) &&
         c->speed_raw > 100000U) ||
        (c->kind == LIFT_COMMAND_VELOCITY && (c->value < -100000 || c->value > 100000)))
        return RS485_INVALID_ARGUMENT;
    if (m->status.busy) return RS485_BUSY;
    /* 总线无法证明安装了哪个限位，必须由上层每次启动确认零点端的物理配置。 */
    if (c->kind == LIFT_COMMAND_HOME && !m->config.home_limit_verified) return RS485_NOT_READY;
    if (m->polling) RS485_Bus_CancelOwner(m->bus, m, now);
    m->command = *c; m->command_pending = true; m->step = 0U;
    m->status.command = c->kind;
    ++m->status.command_sequence;
    m->status.command_result = RS485_ACCEPTED;
    m->status.command_started_ms = now; m->status.command_completed_ms = 0U;
    m->status.busy = true;
    if (c->kind == LIFT_COMMAND_HOME) m->status.homed = m->status.home_valid = false;
    return RS485_ACCEPTED;
}

static bool make_command(LiftMotor *m)
{
    RS485_Request *r = &m->request;
    uint16_t reg;
    uint32_t bits;
    switch (m->command.kind) {
    case LIFT_COMMAND_MOVE_ABSOLUTE:
    case LIFT_COMMAND_MOVE_RELATIVE:
        if (m->step > 1U) return false;
        if (m->step == 0U) { reg = 0x001eU; bits = m->command.speed_raw; }
        else {
            reg = m->command.kind == LIFT_COMMAND_MOVE_ABSOLUTE ? 0x0022U : 0x0020U;
            bits = (uint32_t)m->command.value;
        }
        break;
    case LIFT_COMMAND_VELOCITY:
        if (m->step != 0U) return false;
        reg = 0x001cU; bits = (uint32_t)m->command.value;
        break;
    case LIFT_COMMAND_HOME:
        if (m->step != 0U) return false;
        prepare(m, r, 6U, 0x0025U, 1U, RS485_PRIORITY_COMMAND);
        r->words[0] = 1U;
        return true;
    default: return false;
    }
    prepare(m, r, 16U, reg, 2U, RS485_PRIORITY_COMMAND);
    /* MD2202为ABCD字序，与同总线扫查设备不同；必须高16位在前。 */
    r->words[0] = (uint16_t)(bits >> 16U); r->words[1] = (uint16_t)bits;
    return true;
}

static void consume_poll(LiftMotor *m, uint32_t now)
{
    RS485_Request *r = &m->request;
    LiftMotor_Status *s = &m->status;
    RS485_Result result = r->result;
    /* 0x26..29一次读取：限位、运行、位置高/低字。同一回复确保回零判据同一采样。 */
    if (result == RS485_OK && (r->words[0] > 1U || r->words[1] > 2U)) result = RS485_PROTOCOL_ERROR;
    s->last_poll_result = result;
    if (result == RS485_OK) {
        s->limit_raw = r->words[0]; s->motion_raw = r->words[1];
        s->moving = s->motion_raw != 0U;
        uint32_t bits = ((uint32_t)r->words[2] << 16U) | r->words[3];
        memcpy(&s->position_pulse, &bits, sizeof(bits));
        s->position_valid = s->motion_valid = s->limit_valid = true;
        s->position_ms = s->motion_ms = s->limit_ms = r->completed_ms;
        s->home_valid = s->homed;
        /* ACK仅证明驱动器接受寻零；绝不能用缓存0或普通目标到位宣告回零成功。 */
        if (m->home_wait && r->started &&
            (uint32_t)(r->started_ms - m->home_started_ms) < 0x80000000UL &&
            now - r->completed_ms < m->config.stale_ms &&
            s->motion_raw == 0U && s->position_pulse == 0 && s->limit_raw == 1U) {
            s->homed = s->home_valid = true;
            s->home_ms = r->completed_ms;
            done(m, RS485_OK, r->completed_ms);
        }
    } else if (result != RS485_CANCELLED) {
        s->position_valid = s->motion_valid = s->limit_valid = s->home_valid = false;
        /* 通信中断无法排除设备重启/参考点丢失，保守要求重新确认原点。 */
        s->homed = false;
    }
    m->polling = false; r->result = RS485_IDLE;
}

void LiftMotor_Task(LiftMotor *m, uint32_t now)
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
        m->status.stop_result = result; m->stop_pending = false; m->status.busy = false;
        if (m->stop_is_command) done(m, result, m->stop_request.completed_ms);
    }
    uint32_t deadline = m->command.kind == LIFT_COMMAND_HOME ? m->config.home_timeout_ms : 5000U;
    if ((m->command_pending || m->home_wait) && now - m->status.command_started_ms >= deadline) {
        done(m, RS485_TIMEOUT, now);
        m->status.homed = m->status.home_valid = false;
        stop(m, now, false);
        return;
    }
    if (m->request.result == RS485_ACCEPTED) return;
    if (m->polling) consume_poll(m, now);
    else if (m->command_pending && m->request.result != RS485_IDLE) {
        RS485_Result result = m->request.result;
        uint32_t completed = m->request.completed_ms;
        m->request.result = RS485_IDLE;
        if (result != RS485_OK) {
            done(m, result, completed);
            /* 写超时不代表驱动器未动作；停止另报ACK结果，原命令仍保持失败。 */
            stop(m, now, false);
            return;
        }
        ++m->step;
        if (m->command.kind == LIFT_COMMAND_HOME) {
            m->home_wait = true; m->command_pending = false; m->home_started_ms = completed;
            m->last_poll_ms = now - m->config.poll_ms;
        }
    } else if (!m->command_pending) m->request.result = RS485_IDLE;
    if (m->command_pending) {
        if (!make_command(m)) { done(m, RS485_OK, now); return; }
        RS485_Result result = RS485_Bus_Submit(m->bus, &m->request, now);
        if (result == RS485_BUSY) { m->request.result = RS485_IDLE; return; }
        if (result != RS485_ACCEPTED) done(m, result, now);
        return;
    }
    if (now - m->last_poll_ms < m->config.poll_ms) return;
    prepare(m, &m->request, 3U, 0x0026U, 4U, RS485_PRIORITY_POLL);
    if (RS485_Bus_Submit(m->bus, &m->request, now) == RS485_ACCEPTED) {
        m->polling = true; m->last_poll_ms = now;
    }
}

RS485_Result LiftMotor_GetStatus(const LiftMotor *m, uint32_t now, LiftMotor_Status *s)
{
    if (m == NULL || s == NULL) return RS485_INVALID_ARGUMENT;
    if (!m->initialized) return RS485_NOT_READY;
    *s = m->status;
    if (now - s->position_ms >= m->config.stale_ms) s->position_valid = false;
    if (now - s->motion_ms >= m->config.stale_ms) s->motion_valid = false;
    if (now - s->limit_ms >= m->config.stale_ms) s->limit_valid = false;
    if (!s->position_valid || !s->motion_valid || !s->limit_valid) s->home_valid = false;
    return RS485_OK;
}
