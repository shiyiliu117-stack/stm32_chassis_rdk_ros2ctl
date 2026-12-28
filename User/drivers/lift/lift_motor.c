#include "drivers/lift/lift_motor.h"

#include <string.h>

/* YDMTMCA: Modbus 每个寄存器内高字节在前；32 位值的低寄存器在前。 */
enum {
    REG_STOP_TRIGGER = 101U, REG_STATION = 102U, REG_CURRENT = 106U,
    REG_CURRENT_FLAGS = 108U, REG_CONFIG = 112U, REG_MAX_PPS = 120U,
    REG_MOVE_TRIGGER = 128U, REG_MOVE_PARAMS = 129U, REG_HOME_TRIGGER = 137U,
    REG_HOME_SPEED = 138U, REG_FEEDBACK = 250U,
    MOTOR_PPR = 160U, MAX_PPS = 3200U, MAX_POSITION = 32000000
};

typedef enum {
    SETUP_STATION, SETUP_IDLE, SETUP_CURRENT_FLAGS, SETUP_CURRENT_WRITE, SETUP_CURRENT_VERIFY,
    SETUP_CONFIG, SETUP_MAX_PPS, SETUP_CONFIG_WRITE, SETUP_CONFIG_VERIFY,
    SETUP_HOME_SPEED_WRITE, SETUP_HOME_SPEED_VERIFY, SETUP_DONE
} SetupStep;

static uint32_t join(const uint16_t *words)
{
    return (uint32_t)words[0] | ((uint32_t)words[1] << 16U);
}

static void split(uint16_t *words, uint32_t bits)
{
    words[0] = (uint16_t)bits;
    words[1] = (uint16_t)(bits >> 16U);
}

static void real_words(uint16_t *words, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    split(words, bits);
}

static bool fresh(uint32_t now, uint32_t sampled, uint32_t max_age)
{
    return now - sampled < max_age;
}

void LiftMotor_DefaultConfig(LiftMotor_Config *config, uint8_t channel)
{
    if (config == NULL) return;
    *config = (LiftMotor_Config){
        .node_id = (uint8_t)(channel + 1U), .channel = channel, .timeout_ms = 60U,
        .poll_ms = 100U, .stale_ms = 1000U, .home_timeout_ms = 30000U,
        .speed_limit_pps = 1000U
    };
}

RS485_Result LiftMotor_Init(LiftMotor *motor, RS485_Bus *bus,
                           const LiftMotor_Config *config, uint32_t now)
{
    if (!motor || !bus || !config || config->node_id == 0U || config->node_id > 247U ||
        config->channel < 1U || config->channel > 2U ||
        config->timeout_ms == 0U || config->timeout_ms > 1000U ||
        config->poll_ms < 2U || config->stale_ms < config->poll_ms ||
        config->home_timeout_ms == 0U || config->home_timeout_ms > 60000U ||
        config->speed_limit_pps < 10U || config->speed_limit_pps > MAX_PPS)
        return RS485_INVALID_ARGUMENT;
    if (!bus->initialized) return RS485_NOT_READY;
    memset(motor, 0, sizeof(*motor));
    motor->bus = bus;
    motor->config = *config;
    motor->initialized = true;
    motor->next_setup_ms = now;
    motor->last_poll_ms = now - config->poll_ms;
    return RS485_OK;
}

static void prepare(LiftMotor *motor, RS485_Request *request, uint8_t function,
                    uint16_t reg, uint16_t count, RS485_Priority priority)
{
    *request = (RS485_Request){
        .owner = motor, .node = motor->config.node_id, .function = function,
        .reg = reg, .count = count, .priority = priority, .timeout_ms = motor->config.timeout_ms
    };
}

static void done(LiftMotor *motor, RS485_Result result, uint32_t now)
{
    motor->status.command_result = result;
    motor->status.command_completed_ms = now;
    motor->status.busy = false;
    motor->command_pending = false;
    motor->home_wait = false;
}

static void restore_speed(LiftMotor *motor, uint32_t now)
{
    /* 回读、保存或传输失败后，从已保存值重新配置。恢复前停止接受运动。 */
    motor->configured = false;
    motor->setup_pending = false;
    motor->setup_step = SETUP_STATION;
    motor->next_setup_ms = now;
    motor->status.position_valid = false;
}

static void begin_stop(LiftMotor *motor, uint32_t now, bool user_command)
{
    RS485_Bus_CancelOwner(motor->bus, motor, now);
    if (motor->command_pending && motor->command.kind == LIFT_COMMAND_SPEED_CONFIG)
        restore_speed(motor, now);
    if (motor->home_wait || (motor->command_pending && motor->command.kind == LIFT_COMMAND_HOME))
        motor->status.homed = motor->status.home_valid = false;
    motor->command_pending = motor->home_wait = false;
    motor->stop_pending = true;
    motor->stop_is_command = user_command;
    motor->stop_step = 0U;
    motor->stop_started_ms = now;
    motor->status.busy = true;
    motor->status.stop_result = RS485_ACCEPTED;
    motor->status.motion_valid = false;
    prepare(motor, &motor->stop_request, 6U, REG_STOP_TRIGGER, 1U, RS485_PRIORITY_STOP);
    (void)RS485_Bus_Submit(motor->bus, &motor->stop_request, now);
}

RS485_Result LiftMotor_Stop(LiftMotor *motor, uint32_t now)
{
    if (!motor) return RS485_INVALID_ARGUMENT;
    if (!motor->initialized) return RS485_NOT_READY;
    if (motor->stop_pending) return RS485_ACCEPTED;
    motor->status.command = LIFT_COMMAND_STOP;
    ++motor->status.command_sequence;
    motor->status.command_result = RS485_ACCEPTED;
    motor->status.command_started_ms = now;
    motor->status.command_completed_ms = 0U;
    begin_stop(motor, now, true);
    return RS485_ACCEPTED;
}

RS485_Result LiftMotor_CommandSubmit(LiftMotor *motor, const LiftMotor_Command *command, uint32_t now)
{
    if (!motor || !command) return RS485_INVALID_ARGUMENT;
    if (!motor->initialized) return RS485_NOT_READY;
    if (command->kind == LIFT_COMMAND_STOP) return LiftMotor_Stop(motor, now);
    if (command->kind == LIFT_COMMAND_ENABLE || command->kind == LIFT_COMMAND_VELOCITY)
        return RS485_UNSUPPORTED;
    if ((unsigned)command->kind > LIFT_COMMAND_SPEED_CONFIG || command->speed_raw > 100000U ||
        ((command->kind == LIFT_COMMAND_SPEED_CONFIG ||
           (command->kind == LIFT_COMMAND_HOME && command->speed_raw != 0U)) &&
         (command->speed_raw < 10U || command->speed_raw > MAX_PPS)))
        return RS485_INVALID_ARGUMENT;
    if (motor->status.busy) return RS485_BUSY;

    LiftMotor_Status status;
    (void)LiftMotor_GetStatus(motor, now, &status);
    if (!motor->configured || !status.position_valid || !status.motion_valid) return RS485_NOT_READY;
    if (status.moving) return RS485_BUSY;
    if (command->kind == LIFT_COMMAND_HOME && !motor->config.home_limit_verified)
        return RS485_NOT_READY;

    int64_t target = command->value;
    if (command->kind == LIFT_COMMAND_MOVE_RELATIVE) target += status.position_pulse;
    if (target < 0 || target > MAX_POSITION) return RS485_INVALID_ARGUMENT;
    if (motor->polling) RS485_Bus_CancelOwner(motor->bus, motor, now);
    motor->command = *command;
    motor->command.value = (int32_t)target;
    motor->command_pending = true;
    motor->step = 0U;
    motor->status.command = command->kind;
    ++motor->status.command_sequence;
    motor->status.command_result = RS485_ACCEPTED;
    motor->status.command_started_ms = now;
    motor->status.command_completed_ms = 0U;
    motor->status.busy = true;
    if (command->kind == LIFT_COMMAND_HOME) {
        motor->status.homed = motor->status.home_valid = false;
        motor->home_seen = motor->home_limit_seen = false;
        motor->offset_samples = 0U;
        if (!motor->command.speed_raw) motor->command.speed_raw = motor->config.speed_limit_pps;
    }
    return RS485_ACCEPTED;
}

static void home_speed_words(uint16_t *words, uint16_t speed)
{
    split(words, speed < 500U ? speed : 500U);
    split(words + 2, speed);
}

static void make_command(LiftMotor *motor)
{
    RS485_Request *request = &motor->request;
    /* HOME: 0/1 写入并核对本次速度，2 触发，3/4 按需恢复并核对原速度。 */
    if (motor->command.kind == LIFT_COMMAND_SPEED_CONFIG ||
        (motor->command.kind == LIFT_COMMAND_HOME && motor->step != 2U)) {
        bool write = motor->step == 0U || motor->step == 3U;
        prepare(motor, request, write ? 16U : 3U, REG_HOME_SPEED, 4U, RS485_PRIORITY_COMMAND);
        if (write) home_speed_words(request->words, motor->step == 3U ?
            motor->config.speed_limit_pps : (uint16_t)motor->command.speed_raw);
        return;
    }
    if (motor->command.kind == LIFT_COMMAND_HOME || motor->step == 1U) {
        uint16_t reg = motor->command.kind == LIFT_COMMAND_HOME ? REG_HOME_TRIGGER : REG_MOVE_TRIGGER;
        prepare(motor, request, 6U, reg, 1U, RS485_PRIORITY_COMMAND);
        request->words[0] = 1U;
        return;
    }
    prepare(motor, request, 16U, REG_MOVE_PARAMS, 8U, RS485_PRIORITY_COMMAND);
    uint32_t speed = motor->config.speed_limit_pps;
    if (motor->command.speed_raw != 0U) {
        uint32_t requested = (uint32_t)((float)motor->command.speed_raw * MOTOR_PPR / 6.2831853f + .5f);
        if (requested < speed) speed = requested;
    }
    /* PULSES=0 选择绝对位置，DSTSPD=-1 选择位置模式；POS 和速度以 0.05 换算为 REAL。 */
    split(request->words + 2, UINT32_MAX);
    real_words(request->words + 4, (float)motor->command.value * .05f);
    real_words(request->words + 6, (float)speed * .05f);
}

static void make_setup_request(LiftMotor *motor)
{
    RS485_Request *request = &motor->request;
    SetupStep step = motor->setup_step;
    const uint16_t regs[] = {REG_STATION, REG_FEEDBACK, REG_CURRENT_FLAGS, REG_CURRENT, REG_CURRENT,
        REG_CONFIG, REG_MAX_PPS, REG_CONFIG, REG_CONFIG, REG_HOME_SPEED, REG_HOME_SPEED};
    const uint8_t counts[] = {1U, 7U, 1U, 4U, 4U, 8U, 2U, 2U, 2U, 4U, 4U};
    bool write = step == SETUP_CURRENT_WRITE || step == SETUP_CONFIG_WRITE ||
        step == SETUP_HOME_SPEED_WRITE;
    prepare(motor, request, write ? 16U : 3U, regs[step], counts[step], RS485_PRIORITY_POLL);
    if (step == SETUP_HOME_SPEED_WRITE)
        home_speed_words(motor->setup_words, motor->config.speed_limit_pps);
    if (write) memcpy(request->words, motor->setup_words, counts[step] * sizeof(uint16_t));
}

static bool verify_setup_reply(LiftMotor *motor)
{
    const uint16_t *words = motor->request.words;
    switch ((SetupStep)motor->setup_step) {
    case SETUP_STATION:
        return words[0] == motor->config.node_id;
    case SETUP_IDLE:
        return (words[4] & 4U) == 0U && (join(words + 5) & 0xf00000ffUL) == 0U;
    case SETUP_CURRENT_FLAGS:
        motor->setup_words[0] = 700U;
        motor->setup_words[1] = 400U;
        motor->setup_words[2] = (uint16_t)((words[0] & ~0x0709U) | 0x0301U);
        motor->setup_words[3] = 200U;
        return true;
    case SETUP_CONFIG:
        if ((words[0] & 0x8007U) != 0x8000U || join(words + 2) != 360000U ||
            join(words + 4) != 7200U || join(words + 6) != 10U) return false;
        motor->setup_words[0] = (uint16_t)((words[0] | 0x100U) & ~0x80U);
        motor->setup_words[1] = words[1];
        return true;
    case SETUP_MAX_PPS:
        return join(words) == MAX_PPS;
    case SETUP_CURRENT_VERIFY:
    case SETUP_CONFIG_VERIFY:
    case SETUP_HOME_SPEED_VERIFY:
        return memcmp(words, motor->setup_words, motor->request.count * sizeof(uint16_t)) == 0;
    default:
        return true;
    }
}

static void setup_task(LiftMotor *motor, uint32_t now)
{
    if (motor->setup_pending) {
        RS485_Result result = motor->request.result;
        motor->setup_pending = false;
        if (result == RS485_OK && !verify_setup_reply(motor)) result = RS485_PROTOCOL_ERROR;
        motor->status.last_poll_result = result;
        if (result != RS485_OK) {
            motor->setup_step = SETUP_STATION;
            motor->next_setup_ms = now + 1000U;
            return;
        }
        if (++motor->setup_step == SETUP_DONE) {
            motor->configured = true;
            return;
        }
    }
    if ((int32_t)(now - motor->next_setup_ms) < 0) return;
    make_setup_request(motor);
    motor->setup_pending = RS485_Bus_Submit(motor->bus, &motor->request, now) == RS485_ACCEPTED;
}

static void consume_poll(LiftMotor *motor, uint32_t now)
{
    RS485_Request *request = &motor->request;
    LiftMotor_Status *status = &motor->status;
    RS485_Result result = request->result;
    uint32_t motion = join(request->words + 5);
    if (result == RS485_OK && ((request->words[4] & 5U) != 1U || (motion & 255U) > 4U))
        result = RS485_IO_ERROR;
    status->last_poll_result = result;
    if (result == RS485_OK) {
        uint32_t bits = join(request->words);
        memcpy(&status->position_pulse, &bits, sizeof(bits));
        status->limit_raw = (request->words[2] & 4U) != 0U;
        status->limit_valid = true;
        status->limit_ms = request->completed_ms;
        status->motion_raw = (uint16_t)(motion & 255U);
        status->moving = (motion & 0xf00000ffUL) != 0U;
        status->position_valid = status->motion_valid = true;
        status->position_ms = status->motion_ms = request->completed_ms;
        status->home_valid = status->homed;
        /* ACK 之后必须先观察到驱动器进入回零，再用后续静止的零位置确认。 */
        if (motor->home_wait && request->started &&
            (int32_t)(request->started_ms - motor->home_started_ms) >= 0 &&
            fresh(now, request->completed_ms, motor->config.stale_ms)) {
            if ((motion >> 28U) == 1U && (motion & 255U) == 1U) motor->home_seen = true;
            motor->home_limit_seen |= status->limit_raw != 0U;
            bool stopped = motor->home_seen && !status->moving;
            /* M2 零端退让仅接受本轮见过 L0 后连续三次停稳在 -20，保留真实坐标。 */
            if (stopped && motor->config.channel == 2U && motor->home_limit_seen &&
                status->position_pulse == -20) ++motor->offset_samples;
            else motor->offset_samples = 0U;
            if (stopped && (status->position_pulse == 0 || motor->offset_samples >= 3U)) {
                status->home_ms = request->completed_ms;
                if (motor->command.speed_raw != motor->config.speed_limit_pps) {
                    motor->home_wait = false;
                    motor->command_pending = true;
                    motor->step = 3U;
                } else {
                    status->homed = status->home_valid = true;
                    done(motor, RS485_OK, request->completed_ms);
                }
            }
        }
    } else if (result != RS485_CANCELLED) {
        motor->offset_samples = 0U;
        status->limit_valid = false;
        status->position_valid = status->motion_valid = status->home_valid = status->homed = false;
    }
    motor->polling = false;
    request->result = RS485_IDLE;
}

static bool service_stop(LiftMotor *motor, uint32_t now)
{
    RS485_Request *request = &motor->stop_request;
    RS485_Result result = request->result;
    if (result == RS485_ACCEPTED) return true;
    if (result == RS485_OK && motor->stop_step == 0U) {
        motor->stop_step = 1U;
        motor->stop_started_ms = now;
        prepare(motor, request, 6U, REG_STOP_TRIGGER, 1U, RS485_PRIORITY_STOP);
        request->words[0] = 4096U;
        result = RS485_IDLE;
    }
    if (result == RS485_BUSY || result == RS485_IDLE) {
        if (now - motor->stop_started_ms < motor->bus->config.queue_timeout_ms) {
            result = RS485_Bus_Submit(motor->bus, request, now);
            if (result == RS485_ACCEPTED || result == RS485_BUSY) return true;
        } else {
            result = RS485_TIMEOUT;
        }
    }
    motor->status.stop_result = result;
    motor->stop_pending = motor->status.busy = false;
    if (motor->stop_is_command) done(motor, result, now);
    motor->last_poll_ms = now - motor->config.poll_ms;
    return false;
}

void LiftMotor_Task(LiftMotor *motor, uint32_t now)
{
    if (!motor || !motor->initialized) return;
    if (motor->stop_pending && service_stop(motor, now)) return;
    uint32_t deadline = motor->command.kind == LIFT_COMMAND_HOME ? motor->config.home_timeout_ms : 5000U;
    if ((motor->command_pending || motor->home_wait) &&
        now - motor->status.command_started_ms >= deadline) {
        if (motor->command.kind == LIFT_COMMAND_SPEED_CONFIG) restore_speed(motor, now);
        done(motor, RS485_TIMEOUT, now);
        motor->status.homed = motor->status.home_valid = false;
        begin_stop(motor, now, false);
        return;
    }
    RS485_Request *request = &motor->request;
    if (request->result == RS485_ACCEPTED) return;
    if (!motor->configured) {
        setup_task(motor, now);
        return;
    }
    if (motor->polling) {
        consume_poll(motor, now);
    } else if (motor->command_pending && request->result != RS485_IDLE) {
        RS485_Result result = request->result;
        uint32_t completed = request->completed_ms;
        request->result = RS485_IDLE;
        if (result != RS485_OK) {
            if (motor->command.kind == LIFT_COMMAND_SPEED_CONFIG) restore_speed(motor, now);
            done(motor, result, completed);
            /* 写失败可能发生在从站已执行之后，停止事务独立报告。 */
            begin_stop(motor, now, false);
            return;
        }
        if (motor->command.kind == LIFT_COMMAND_HOME) {
            if (motor->step == 2U) {
                motor->home_wait = true;
                motor->command_pending = false;
                motor->home_started_ms = completed;
                motor->last_poll_ms = now - 20U;
            } else {
                if (motor->step == 1U || motor->step == 4U) {
                    uint16_t expected[4];
                    home_speed_words(expected, motor->step == 4U ?
                        motor->config.speed_limit_pps : (uint16_t)motor->command.speed_raw);
                    if (memcmp(request->words, expected, sizeof(expected)) != 0) {
                        restore_speed(motor, now);
                        done(motor, RS485_PROTOCOL_ERROR, completed);
                        begin_stop(motor, now, false);
                        return;
                    }
                }
                if (motor->step == 4U) {
                    motor->status.homed = motor->status.home_valid = true;
                    done(motor, RS485_OK, completed);
                    motor->last_poll_ms = now - motor->config.poll_ms;
                } else ++motor->step;
            }
        } else if (++motor->step == 2U) {
            if (motor->command.kind == LIFT_COMMAND_SPEED_CONFIG) {
                uint16_t speed = (uint16_t)motor->command.speed_raw;
                uint16_t expected[4];
                home_speed_words(expected, speed);
                if (memcmp(request->words, expected, sizeof(expected)) != 0)
                    result = RS485_PROTOCOL_ERROR;
                else if (motor->config.persist_speed && speed != motor->config.speed_limit_pps &&
                         !motor->config.persist_speed(motor->config.channel, speed))
                    result = RS485_IO_ERROR;
                if (result == RS485_OK) motor->config.speed_limit_pps = speed;
                else restore_speed(motor, now);
            }
            done(motor, result, completed);
            motor->last_poll_ms = now - motor->config.poll_ms;
        }
    } else if (!motor->command_pending) {
        request->result = RS485_IDLE;
    }
    if (motor->command_pending) {
        make_command(motor);
        RS485_Result result = RS485_Bus_Submit(motor->bus, request, now);
        if (result != RS485_ACCEPTED && result != RS485_BUSY) {
            if (motor->command.kind == LIFT_COMMAND_SPEED_CONFIG) restore_speed(motor, now);
            done(motor, result, now);
            begin_stop(motor, now, false);
        }
        return;
    }
    if (!motor->configured) return;
    uint32_t interval = motor->home_wait ? 20U : motor->config.poll_ms;
    if (now - motor->last_poll_ms < interval) return;
    prepare(motor, request, 3U, REG_FEEDBACK, 7U, RS485_PRIORITY_POLL);
    if (RS485_Bus_Submit(motor->bus, request, now) == RS485_ACCEPTED) {
        motor->polling = true;
        motor->last_poll_ms = now;
    }
}

RS485_Result LiftMotor_GetStatus(const LiftMotor *motor, uint32_t now, LiftMotor_Status *status)
{
    if (!motor || !status) return RS485_INVALID_ARGUMENT;
    if (!motor->initialized) return RS485_NOT_READY;
    *status = motor->status;
    if (!fresh(now, status->position_ms, motor->config.stale_ms)) status->position_valid = false;
    if (!fresh(now, status->motion_ms, motor->config.stale_ms)) status->motion_valid = false;
    if (!fresh(now, status->limit_ms, motor->config.stale_ms)) status->limit_valid = false;
    if (!status->position_valid || !status->motion_valid) status->home_valid = false;
    return RS485_OK;
}
