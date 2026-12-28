/** @file lift_motor.h @brief YDMTMCA 辅助轴驱动，M1/M2 各占一个 Modbus 站号。
 * 主循环调度配置、移动、回零和反馈查询。回零由上层确认物理原点后显式触发。
 */
#ifndef LIFT_MOTOR_H
#define LIFT_MOTOR_H
#include "bsp/rs485_bus.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    uint8_t node_id, channel;
    uint32_t timeout_ms, poll_ms, stale_ms;
    uint32_t home_timeout_ms;
    uint16_t speed_limit_pps; /**< 机构标定的电机速度上限，现用配置为 1000 pulse/s。 */
    bool (*persist_speed)(uint8_t channel, uint16_t speed_pps); /**< 写入成功且读回一致后保存。 */
    bool home_limit_verified;    /**< 默认false；人工确认该限位是零点限位，非堵转/另一端限位。 */
} LiftMotor_Config;
typedef enum {
    LIFT_COMMAND_MOVE_ABSOLUTE, LIFT_COMMAND_MOVE_RELATIVE,
    LIFT_COMMAND_VELOCITY, LIFT_COMMAND_STOP, LIFT_COMMAND_HOME, LIFT_COMMAND_ENABLE, LIFT_COMMAND_SPEED_CONFIG
} LiftMotor_CommandKind;
typedef struct {
    LiftMotor_CommandKind kind;
    int32_t value;               /**< 绝对/相对位置，单位为驱动器脉冲。 */
    uint32_t speed_raw;          /**< 位置模式为 rad/s，回零和速度设置为 pulse/s，0 使用已配置速度。 */
} LiftMotor_Command;
typedef struct {
    RS485_Result command_result, last_poll_result;
    LiftMotor_CommandKind command;
    uint32_t command_sequence, command_started_ms, command_completed_ms;
    bool busy, position_valid, motion_valid, limit_valid, home_valid, homed;
    uint32_t position_ms, motion_ms, limit_ms, home_ms;
    int32_t position_pulse;
    uint16_t motion_raw, limit_raw; /**< limit_raw 为寄存器 252 bit 2 的 L0 状态。 */
    bool moving;
    RS485_Result stop_result;
} LiftMotor_Status;
typedef struct {
    RS485_Bus *bus;
    LiftMotor_Config config;
    LiftMotor_Status status;
    LiftMotor_Command command;
    RS485_Request request, stop_request;
    uint32_t last_poll_ms, home_started_ms, stop_started_ms;
    uint32_t next_setup_ms;
    uint16_t setup_words[4];
    uint8_t step, setup_step, stop_step;
    bool configured, setup_pending, home_seen, home_limit_seen;
    uint8_t offset_samples;
    bool initialized, command_pending, polling, stop_pending, stop_is_command, home_wait;
} LiftMotor;
void LiftMotor_DefaultConfig(LiftMotor_Config *config, uint8_t channel);
RS485_Result LiftMotor_Init(LiftMotor *motor, RS485_Bus *bus,
                           const LiftMotor_Config *config, uint32_t now_ms);
RS485_Result LiftMotor_CommandSubmit(LiftMotor *motor, const LiftMotor_Command *command,
                                    uint32_t now_ms);
/** 优先写触发寄存器 0 → 4096，保留保持电流。 */
RS485_Result LiftMotor_Stop(LiftMotor *motor, uint32_t now_ms);
void LiftMotor_Task(LiftMotor *motor, uint32_t now_ms);
RS485_Result LiftMotor_GetStatus(const LiftMotor *motor, uint32_t now_ms, LiftMotor_Status *status);
#ifdef __cplusplus
}
#endif
#endif
