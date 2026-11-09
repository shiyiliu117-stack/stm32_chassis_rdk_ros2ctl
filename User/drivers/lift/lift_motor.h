/** @file lift_motor.h @brief MD2202辅助轴：node2/channel1升降、channel2推杆。
 * 一个物理设备的两路各建一个LiftMotor；同一共享RS485_Bus保证事务互斥。
 * 位置/速度为驱动器计数，不是外置编码器测得的机构位移。位置最大速度保留raw。
 * 未实现独立enable/H桥电流控制，ENABLE明确返回UNSUPPORTED。
 * HOME必须由上层在每次启动确认原点物理限位配置：home_limit_verified=true。
 * ACK之后的新鲜样本同时满足motion=0/position=0/limit=1才确认回零成功，
 * 否则等待至30s超时并排优先STOP。普通写ACK不等于机械到位。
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
    bool home_limit_verified;    /**< 默认false；人工确认该限位是零点限位，非堵转/另一端限位。 */
} LiftMotor_Config;
typedef enum {
    LIFT_COMMAND_MOVE_ABSOLUTE, LIFT_COMMAND_MOVE_RELATIVE,
    LIFT_COMMAND_VELOCITY, LIFT_COMMAND_STOP, LIFT_COMMAND_HOME, LIFT_COMMAND_ENABLE
} LiftMotor_CommandKind;
typedef struct {
    LiftMotor_CommandKind kind;
    int32_t value;               /**< 绝对/相对pulse；速度模式为有符号pulse/s。 */
    uint32_t speed_raw;          /**< 位置模式最大速度0..100000，单位待厂商确认。 */
} LiftMotor_Command;
typedef struct {
    RS485_Result command_result, last_poll_result;
    LiftMotor_CommandKind command;
    uint32_t command_sequence, command_started_ms, command_completed_ms;
    bool busy, position_valid, motion_valid, limit_valid, home_valid, homed;
    uint32_t position_ms, motion_ms, limit_ms, home_ms;
    int32_t position_pulse;
    uint16_t motion_raw, limit_raw; /**< limit保留原始值，不能臆测位定义。 */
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
    uint8_t step;
    bool initialized, command_pending, polling, stop_pending, stop_is_command, home_wait;
} LiftMotor;
void LiftMotor_DefaultConfig(LiftMotor_Config *config, uint8_t channel);
RS485_Result LiftMotor_Init(LiftMotor *motor, RS485_Bus *bus,
                           const LiftMotor_Config *config, uint32_t now_ms);
RS485_Result LiftMotor_CommandSubmit(LiftMotor *motor, const LiftMotor_Command *command,
                                    uint32_t now_ms);
/** 位置/未知模式一律写stop=1；不关闭保持电流，不改目标位置。 */
RS485_Result LiftMotor_Stop(LiftMotor *motor, uint32_t now_ms);
void LiftMotor_Task(LiftMotor *motor, uint32_t now_ms);
RS485_Result LiftMotor_GetStatus(const LiftMotor *motor, uint32_t now_ms, LiftMotor_Status *status);
#ifdef __cplusplus
}
#endif
#endif
