/** @file scan_motor.h @brief 扫查轴；外部名称统一使用 scan。
 * Init 仅建立上下文，Task 自动轮询真实位置/状态/转速/报警，不自动使能或回零。
 * Command=ACCEPTED 表示排队；status.command_result=OK 对普通写仅代表设备ACK，
 * MOVE 到位必须用新鲜position/status另判。HOME例外：原点开关有效、停稳、写零并读回才成功。
 * Init仅缓存默认曲线；每次MOVE先逐项写入缓存曲线，四项ACK齐全后才写目标。
 * 显式PROFILE全部ACK成功才替换缓存；部分失败/取消不会改变后续MOVE所选曲线。
 * 上层负责行程、控制权、电源、使能和命令失联门禁。所有位置单位为pulse。
 */
#ifndef SCAN_MOTOR_H
#define SCAN_MOTOR_H
#include "bsp/rs485_bus.h"
#ifdef __cplusplus
extern "C" {
#endif
/** decel_ms必须为0，非零明确返回UNSUPPORTED；不改变源项目固定0ms减速策略。 */
typedef struct { uint16_t start_speed_rpm, run_speed_rpm, accel_ms, decel_ms; } ScanMotor_Profile;
typedef struct {
    uint8_t node_id;             /**< 默认1；本实现保留地址2给MD2202，禁止scan使用2。 */
    uint32_t timeout_ms, poll_ms, stale_ms, home_timeout_ms;
    uint8_t home_input;
    bool home_active_high, home_reverse;
    uint16_t home_speed_rpm;
} ScanMotor_Config;
typedef enum {
    SCAN_COMMAND_PROFILE, SCAN_COMMAND_MOVE_ABSOLUTE, SCAN_COMMAND_HOME,
    SCAN_COMMAND_SET_COUNTER, SCAN_COMMAND_ENABLE, SCAN_COMMAND_CLEAR_ALARM,
    SCAN_COMMAND_STOP
} ScanMotor_CommandKind;
typedef struct {
    ScanMotor_CommandKind kind;
    int32_t value;               /**< MOVE/COUNTER=pulse；ENABLE只接受0或1。 */
    ScanMotor_Profile profile;
} ScanMotor_Command;
typedef struct {
    RS485_Result command_result, last_poll_result;
    ScanMotor_CommandKind command;
    uint32_t command_sequence, command_started_ms, command_completed_ms;
    bool busy, position_valid, status_valid, speed_valid, alarm_valid;
    uint32_t position_ms, status_ms, speed_ms, alarm_ms;
    int32_t position_pulse;
    int16_t speed_rpm;
    uint32_t raw_status;
    uint16_t alarm;
    uint8_t running_state;
    bool running, reached, homed, home_valid, home_input_active;
    RS485_Result stop_result;    /**< 超时保护STOP单独记录，不覆盖原动作失败。 */
} ScanMotor_Status;
typedef struct {
    RS485_Bus *bus;
    ScanMotor_Config config;
    ScanMotor_Status status;
    ScanMotor_Command command;
    ScanMotor_Profile selected_profile; /**< 默认10rpm/100ms；仅成功PROFILE更新，不代表实测反馈。 */
    RS485_Request request, stop_request;
    uint32_t last_poll_ms, home_started_ms, stop_started_ms;
    uint8_t step, poll_kind;
    bool initialized, command_pending, polling, home_wait, home_seen;
    bool stop_pending, stop_is_command;
} ScanMotor;
void ScanMotor_DefaultConfig(ScanMotor_Config *config);
ScanMotor_Profile ScanMotor_DefaultProfile(void); /**< 起速0/正常运行10rpm/加速100ms/减速0ms；回零60rpm。 */
RS485_Result ScanMotor_Init(ScanMotor *motor, RS485_Bus *bus,
                           const ScanMotor_Config *config, uint32_t now_ms);
RS485_Result ScanMotor_CommandSubmit(ScanMotor *motor, const ScanMotor_Command *command,
                                    uint32_t now_ms);
RS485_Result ScanMotor_Stop(ScanMotor *motor, uint32_t now_ms);
void ScanMotor_Task(ScanMotor *motor, uint32_t now_ms);
/** 无IO快照；按now_ms清除过期有效位，时间戳不刷新。 */
RS485_Result ScanMotor_GetStatus(const ScanMotor *motor, uint32_t now_ms, ScanMotor_Status *status);
#ifdef __cplusplus
}
#endif
#endif
