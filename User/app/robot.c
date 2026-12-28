/**
 * @file robot.c
 * @brief 整车运行时：主循环单线程调度、执行域仲裁和可追溯操作记录。
 *
 * main 先初始化 GPIO、条件 TIM2/USART3、底盘，再调用本模块；本模块绝不重复
 * 初始化底盘或改变已有几何。附件只初始化/轮询，不自动使能、回零或开始运动。
 * HAL 回调只交给总线的接收环形缓冲；所有业务命令均在主循环执行。
 */
#include "app/robot.h"
#include "app/imu_service.h"
#include "control/imu_rotation.h"
#include "config/imu_rotation_config.h"
#ifdef ROBOT_HOST_TEST
#include "test_robot_adapters.h"
#else
#include "app/robot_io.h"
#include "drivers/chassis/chassis_motor.h"
#include "drivers/chassis/dm_motor_ctrl.h"
#include "drivers/probe/probe_lift_motor.h"
#include "usart.h"
#endif
#include "bsp/bsp_aux_rs485.h"
#include "control/control_authority.h"
#include "control/robot_safety_manager.h"
#include "drivers/scan/scan_motor.h"
#include "drivers/lift/lift_motor.h"
#include "drivers/lift/ydmt_speed_store.h"
#include "drivers/servo/servo_control.h"
#include <math.h>
#include <string.h>
#include <limits.h>

#define BIT(n) VEHICLE_MODULE_BIT(VEHICLE_MODULE_##n)
#define ACTUATORS (BIT(CHASSIS)|BIT(PROBE)|BIT(SCAN)|BIT(AUX_AXES)|BIT(PULSE)|BIT(SERVO))
typedef enum { OP_SYNC, OP_STREAM, OP_SCAN, OP_AUX, OP_STOP, OP_IMU_ROTATE } OperationKind;
typedef struct {
    bool used;
    RobotCommandContext context;
    RobotOperation public;
    OperationKind kind;
    VehicleModuleMask modules;
    uint8_t axes; /* bit0/1；辅助轴停止与命令均保持单轴归属。 */
    uint32_t started, sequence;
    uint32_t confirmed_position_ms, confirmed_status_ms;
    uint8_t scan_confirmations;
    int32_t target;
    unsigned command;
    bool deferred; /* 失能必须先完成优先停止，再排使能寄存器写。 */
} OperationRecord;
typedef struct {
    bool live, stream;
    RobotSource source;
    uint32_t intent_tick;
} IntentLease;
static VehicleConfig configuration;
static bool initialized, active, probe_ready;
static VehicleModuleMask init_faults, stopping;
static uint8_t stopping_axes;
static uint32_t stop_tick[VEHICLE_MODULE_COUNT], aux_stop_tick[2];
static RobotProbeFeedback probe_feedback;
static RS485_Bus axis_bus;
static RS485_Bus aux_bus;
static ScanMotor scan;
static LiftMotor aux[2];
static RobotAxisCalibration calibration[3]; /* scan、升降、推杆。 */
static bool calibrated[3];
typedef enum { BOOT_IDLE, BOOT_WAIT, BOOT_AUX, BOOT_SCAN, BOOT_DONE, BOOT_ABORTED } BootPhase;
static BootPhase boot_phase;
static uint32_t boot_started;
static bool boot_running(void)
{ return boot_phase == BOOT_WAIT || boot_phase == BOOT_AUX || boot_phase == BOOT_SCAN; }
static OperationRecord history[ROBOT_OPERATION_HISTORY_SIZE];
static unsigned history_cursor;
static ImuRotation rotation;
static uint32_t rotation_generation, rotation_heartbeat_ms, rotation_stop_ms;
/* 不把IMU重启后的新姿态继续接到旧动作上；仅显式旋转依赖IMU。 */
static bool rotation_feedback(ImuCan_Feedback *feedback, uint32_t *generation)
{
    ImuService_Diagnostics diagnostics;
    const uint32_t required=IMU_CAN_MASK_QUATERNION|IMU_CAN_MASK_GYRO;
    if (!ImuService_IsFresh(required,HAL_GetTick(),100U) ||
        !ImuService_GetFeedback(feedback) || !ImuService_GetDiagnostics(&diagnostics) ||
        diagnostics.rx_fault_latched || diagnostics.transport.faulted ||
        !diagnostics.transport.running) return false;
    *generation=diagnostics.transport.generation;
    return true;
}
static IntentLease leases[VEHICLE_MODULE_COUNT];
/* YDMTMCA 共享辅助轴仲裁域，但两个电机的运动意图与超时必须独立。 */
static IntentLease aux_leases[2];
static bool source_valid(RobotSource source) { return (unsigned)source <= ROBOT_SOURCE_INTERNAL; }
static bool fresh(uint32_t now, uint32_t sample) { return (uint32_t)(now-sample) <= ROBOT_FEEDBACK_MAX_AGE_MS; }
/* 差值小于半个计数周期才表示时间在基准之后，避免回绕时错误判断。 */
static bool after(uint32_t tick, uint32_t base) { return tick != base && (uint32_t)(tick-base) < UINT32_C(0x80000000); }
static RobotResult context_check(const RobotCommandContext *c, bool stop)
{
    if (c == NULL || !source_valid(c->source)) return ROBOT_INVALID_ARGUMENT;
    if (!stop && (uint32_t)(HAL_GetTick()-c->received_tick_ms) > ROBOT_COMMAND_MAX_AGE_MS)
        return ROBOT_STALE_FEEDBACK;
    return ROBOT_OK;
}
static ControlAuthorityDomain domain(VehicleModule m)
{
    switch (m) {
    case VEHICLE_MODULE_CHASSIS: return CONTROL_DOMAIN_CHASSIS;
    case VEHICLE_MODULE_PROBE: return CONTROL_DOMAIN_PROBE;
    case VEHICLE_MODULE_SCAN: return CONTROL_DOMAIN_SCAN;
    case VEHICLE_MODULE_AUX_AXES: return CONTROL_DOMAIN_AUX_AXES;
    case VEHICLE_MODULE_PULSE: return CONTROL_DOMAIN_PULSE;
    case VEHICLE_MODULE_SERVO: return CONTROL_DOMAIN_SERVO;
    default: return CONTROL_DOMAIN_COUNT;
    }
}
static ControlAuthoritySource owner_for(RobotSource source, VehicleModule m)
{
    if (source == ROBOT_SOURCE_REMOTE) return CONTROL_AUTH_REMOTE;
    if (source == ROBOT_SOURCE_INTERNAL) return CONTROL_AUTH_NONE;
    if (m == VEHICLE_MODULE_CHASSIS) return CONTROL_AUTH_ROS2_CHASSIS;
    if (m == VEHICLE_MODULE_PROBE) return CONTROL_AUTH_ROS2_PROBE;
    return CONTROL_AUTH_ROS2_ACCESSORY;
}
static bool locked(void)
{
    return RobotSafety_IsAlarmActive() || RobotSafety_IsTakeoverRequested() ||
           ControlAuthority_GetOwner() == CONTROL_AUTH_EMERGENCY;
}
static RobotResult bus_result(RS485_Result r)
{
    switch (r) {
    case RS485_OK: return ROBOT_OK;
    case RS485_ACCEPTED: return ROBOT_ACCEPTED;
    case RS485_BUSY: return ROBOT_BUSY;
    case RS485_INVALID_ARGUMENT: return ROBOT_INVALID_ARGUMENT;
    case RS485_UNSUPPORTED: return ROBOT_UNSUPPORTED;
    case RS485_IDLE: case RS485_NOT_READY: return ROBOT_NOT_READY;
    default: return ROBOT_IO_ERROR;
    }
}
static RobotResult timer_result(TimerAccessoryResult r)
{
    switch (r) {
    case TIMER_ACCESSORY_OK: return ROBOT_OK;
    case TIMER_ACCESSORY_INVALID_ARGUMENT: return ROBOT_INVALID_ARGUMENT;
    case TIMER_ACCESSORY_NOT_INITIALIZED: case TIMER_ACCESSORY_DISABLED: return ROBOT_NOT_READY;
    case TIMER_ACCESSORY_BUSY: return ROBOT_BUSY;
    case TIMER_ACCESSORY_CONFLICT: case TIMER_ACCESSORY_CLOCK_ERROR: return ROBOT_CONFIG_ERROR;
    default: return ROBOT_IO_ERROR;
    }
}
VehicleModuleMask Robot_GetCapabilities(void)
{
    /* 显式列出真正链接的适配器；PULSE 保留声明但本轮没有驱动。 */
    return VEHICLE_MODULES_CORE | BIT(PROBE)|BIT(RS485)|BIT(SCAN)|BIT(AUX_AXES)|BIT(SERVO);
}
bool Robot_IsModuleEnabled(VehicleModule m)
{
    return initialized && (unsigned)m < VEHICLE_MODULE_COUNT &&
        (configuration.modules & Robot_GetCapabilities() & VEHICLE_MODULE_BIT(m)) != 0U;
}
static RobotResult module_check(VehicleModule m)
{
    if ((unsigned)m >= VEHICLE_MODULE_COUNT) return ROBOT_INVALID_ARGUMENT;
    if (!initialized) return ROBOT_NOT_READY;
    return Robot_IsModuleEnabled(m) ? ROBOT_OK : ROBOT_UNSUPPORTED;
}
static bool running(const OperationRecord *r)
{
    return r->used && (r->public.state == ROBOT_OP_PENDING || r->public.state == ROBOT_OP_RUNNING);
}
static OperationRecord *find_record(RobotSource source, uint32_t id)
{
    for (unsigned i=0; i<ROBOT_OPERATION_HISTORY_SIZE; ++i)
        if (history[i].used && history[i].context.source == source && history[i].context.request_id == id)
            return &history[i];
    return NULL;
}
static void finish(OperationRecord *r, RobotOperationState state, RobotResult result, uint32_t now)
{
    r->public.state=state; r->public.result=result; r->public.updated_tick_ms=now;
}
static void cancel_records(VehicleModuleMask mask, uint8_t axes, uint32_t now)
{
    for (unsigned i=0; i<ROBOT_OPERATION_HISTORY_SIZE; ++i) {
        OperationRecord *r=&history[i];
        if (running(r) && r->kind != OP_STOP && (r->modules & mask) != 0U &&
            ((r->modules & BIT(AUX_AXES)) == 0U || (r->axes & axes) != 0U))
            finish(r, ROBOT_OP_CANCELLED, ROBOT_OK, now);
    }
}
/* 活动记录绝不被历史环覆盖；容量不足时必须在发出新命令前返回 BUSY。 */
static OperationRecord *reserve(const RobotCommandContext *c)
{
    if (find_record(c->source,c->request_id) != NULL) return NULL;
    for (unsigned i=0; i<ROBOT_OPERATION_HISTORY_SIZE; ++i) {
        unsigned at=(history_cursor+i)%ROBOT_OPERATION_HISTORY_SIZE;
        if (!running(&history[at])) {
            OperationRecord *r=&history[at]; memset(r,0,sizeof(*r));
            r->used=true; r->context=*c; r->started=HAL_GetTick();
            finish(r,ROBOT_OP_PENDING,ROBOT_ACCEPTED,r->started);
            history_cursor=(at+1U)%ROBOT_OPERATION_HISTORY_SIZE; return r;
        }
    }
    return NULL;
}
static OperationRecord *active_rotation(void)
{
    for (unsigned i=0;i<ROBOT_OPERATION_HISTORY_SIZE;++i)
        if (running(&history[i]) && history[i].kind==OP_IMU_ROTATE) return &history[i];
    return NULL;
}
static bool operation_busy(VehicleModule m, uint8_t axes)
{
    for (unsigned i=0; i<ROBOT_OPERATION_HISTORY_SIZE; ++i)
        if (running(&history[i]) && history[i].kind != OP_STREAM &&
            !(history[i].kind==OP_AUX && history[i].command==LIFT_COMMAND_VELOCITY) &&
            (history[i].modules & VEHICLE_MODULE_BIT(m)) != 0U &&
            (m != VEHICLE_MODULE_AUX_AXES || (history[i].axes & axes) != 0U)) return true;
    return false;
}
static void lease(const RobotCommandContext *c, VehicleModule m, bool stream)
{
    leases[m]=(IntentLease){true,stream,c->source,c->received_tick_ms};
}
static float wheel_sign(unsigned i, bool tracked)
{
    static const float four[4]={CHASSIS_FOUR_WHEEL_MOTOR1_DIR_SIGN,CHASSIS_FOUR_WHEEL_MOTOR2_DIR_SIGN,
        CHASSIS_FOUR_WHEEL_MOTOR3_DIR_SIGN,CHASSIS_FOUR_WHEEL_MOTOR4_DIR_SIGN};
    return tracked ? (i==1U ? CHASSIS_TRACKED_MOTOR2_DIR_SIGN : CHASSIS_TRACKED_MOTOR4_DIR_SIGN) : four[i];
}
RobotResult Robot_GetWheelFeedback(RobotWheelFeedback *out)
{
    if (out==NULL) return ROBOT_INVALID_ARGUMENT;
    memset(out,0,sizeof(*out));
    RobotResult r=module_check(VEHICLE_MODULE_CHASSIS); if (r!=ROBOT_OK) return r;
    bool missing=false, stale=false;
    uint32_t irq=__get_PRIMASK(); __disable_irq();
    uint32_t now=HAL_GetTick();
    bool tracked=Chassis_Motor_Get_Model()==CHASSIS_MODEL_TRACKED_2WD;
    float scale=Chassis_Motor_Get_DriverToWheelKinematicScale();
    for (unsigned i=0; i<4U; ++i) {
        if (tracked && (i==0U || i==2U)) continue;
        bool seen=dm_motor_get_sample_tick((uint8_t)i,&out->sample_tick_ms[i]);
        if (!seen || !motor[i].para.p_total_initialized) { missing=true; continue; }
        out->position_rad[i]=motor[i].para.pos_multi_turn*scale*wheel_sign(i,tracked);
        out->velocity_rad_s[i]=motor[i].para.vel*scale*wheel_sign(i,tracked);
        bool age_ok=fresh(now,out->sample_tick_ms[i]);
        out->valid[i]=age_ok && isfinite(out->position_rad[i]) && isfinite(out->velocity_rad_s[i]);
        if (!age_ok) stale=true;
        else if (!out->valid[i]) missing=true;
    }
    __set_PRIMASK(irq);
    return stale ? ROBOT_STALE_FEEDBACK : missing ? ROBOT_NOT_READY : ROBOT_OK;
}
static bool wheels_stationary(void)
{
    RobotWheelFeedback f;
    if (Robot_GetWheelFeedback(&f)!=ROBOT_OK || Chassis_RelativeMove_IsBusy()) return false;
    for (unsigned i=0; i<4U; ++i)
        if (f.valid[i] && (fabsf(f.velocity_rad_s[i])>0.05f || fabsf(motor[i].ctrl.vel_set)>0.001f)) return false;
    return true;
}
RobotResult Robot_GetConfig(VehicleConfig *out)
{
    if (out==NULL) return ROBOT_INVALID_ARGUMENT;
    if (!initialized) { memset(out,0,sizeof(*out)); return ROBOT_NOT_READY; }
    *out=configuration;
    bool tracked=Chassis_Motor_Get_Model()==CHASSIS_MODEL_TRACKED_2WD;
    out->chassis.model=tracked ? VEHICLE_CHASSIS_TRACKED_2WD : VEHICLE_CHASSIS_FOUR_WHEEL;
    out->chassis.active_motor_mask=tracked ? 0x0AU : 0x0FU;
    out->chassis.wheel_radius_m=(float)Chassis_Motor_Get_WheelRadiusMm()/1000.0f;
    out->chassis.track_width_m=Chassis_Motor_Get_TrackWidthMmPrecise()/1000.0f;
    out->chassis.motor_model=Chassis_Motor_Get_MotorModel();
    out->chassis.driver_gear_ratio=tracked ? CHASSIS_S3519_DRIVER_GEAR_RATIO : CHASSIS_S2325_GEAR_RATIO;
    out->chassis.physical_gear_ratio=tracked ? CHASSIS_S3519_PHYSICAL_GEAR_RATIO : CHASSIS_S2325_GEAR_RATIO;
    for (unsigned i=0;i<4U;++i) {
        out->chassis.motor_direction[i]=(out->chassis.active_motor_mask&(1U<<i)) ? (int8_t)wheel_sign(i,tracked) : 0;
        out->chassis.motor_can_id[i]=(uint8_t)motor[i].id;
    }
    return ROBOT_OK;
}
RobotResult Robot_GetStatus(RobotStatus *out)
{
    if (out==NULL) return ROBOT_INVALID_ARGUMENT;
    memset(out,0,sizeof(*out)); if (!initialized) return ROBOT_NOT_READY;
    out->profile=configuration.profile;
    out->chassis_model=(VehicleChassisModel)Chassis_Motor_Get_Model();
    out->configured=configuration.modules; out->compiled=Robot_GetCapabilities();
    out->active=active; out->emergency_latched=ControlAuthority_GetOwner()==CONTROL_AUTH_EMERGENCY;
    out->faulted=init_faults;
    out->ready=configuration.modules & (BIT(POWER)|BIT(HOST_LINK)|BIT(REMOTE));
    RobotWheelFeedback wheel;
    if (Robot_GetWheelFeedback(&wheel)==ROBOT_OK) out->ready|=BIT(CHASSIS);
    for (unsigned i=0;i<4U;++i) if (wheel.valid[i] && motor[i].para.state>1) out->faulted|=BIT(CHASSIS);
    if (Robot_IsModuleEnabled(VEHICLE_MODULE_PROBE) && probe_ready) out->ready|=BIT(PROBE);
    if (Robot_IsModuleEnabled(VEHICLE_MODULE_RS485) && axis_bus.initialized) out->ready|=BIT(RS485);
    if (Robot_IsModuleEnabled(VEHICLE_MODULE_SCAN)) {
        ScanMotor_Status s={0}; (void)ScanMotor_GetStatus(&scan,HAL_GetTick(),&s);
        if (s.position_valid && s.status_valid) out->ready|=BIT(SCAN);
        if (s.alarm_valid && s.alarm!=0U) out->faulted|=BIT(SCAN);
    }
    if (Robot_IsModuleEnabled(VEHICLE_MODULE_AUX_AXES)) {
        bool ready=true;
        for (unsigned i=0;i<2U;++i) { LiftMotor_Status s={0}; (void)LiftMotor_GetStatus(&aux[i],HAL_GetTick(),&s);
            if (!s.position_valid || !s.motion_valid) ready=false; }
        if (ready) out->ready|=BIT(AUX_AXES);
    }
    if (Robot_IsModuleEnabled(VEHICLE_MODULE_SERVO)) {
        ServoControlStatus s={0};
        if (Servo_Control_GetStatus(&s)==TIMER_ACCESSORY_OK && s.initialized && s.fault==TIMER_ACCESSORY_OK) out->ready|=BIT(SERVO);
        if (s.fault!=TIMER_ACCESSORY_OK) out->faulted|=BIT(SERVO);
    }
    out->ready &= ~out->faulted;
    return ROBOT_OK;
}
bool Robot_CommandAllowedFor(VehicleModule m, RobotSource source)
{
    if (boot_running() && source!=ROBOT_SOURCE_INTERNAL) return false;
    if (!source_valid(source) || domain(m)==CONTROL_DOMAIN_COUNT || !Robot_IsModuleEnabled(m) || locked() ||
        (stopping&VEHICLE_MODULE_BIT(m))!=0U) return false;
    ControlAuthoritySource owner=ControlAuthority_GetDomainOwner(domain(m));
    return owner==CONTROL_AUTH_NONE || owner==owner_for(source,m) || source==ROBOT_SOURCE_REMOTE;
}
RobotResult Robot_CanCommand(const RobotCommandContext *c, VehicleModule m)
{
    RobotResult r=context_check(c,false); if (r!=ROBOT_OK) return r;
    r=module_check(m); if (r!=ROBOT_OK) return r;
    if (domain(m)==CONTROL_DOMAIN_COUNT) return ROBOT_INVALID_ARGUMENT;
    if (boot_running() && c->source!=ROBOT_SOURCE_INTERNAL) return ROBOT_BUSY;
    if (locked()) return ROBOT_SAFETY_LOCKED;
    if ((stopping&VEHICLE_MODULE_BIT(m))!=0U) return ROBOT_BUSY;
    RobotStatus status; (void)Robot_GetStatus(&status);
    if ((status.faulted&VEHICLE_MODULE_BIT(m))!=0U) return ROBOT_SAFETY_LOCKED;
    if ((status.ready&VEHICLE_MODULE_BIT(m))==0U) return ROBOT_NOT_READY;
    if (c->source==ROBOT_SOURCE_INTERNAL)
        return ControlAuthority_GetDomainOwner(domain(m))==CONTROL_AUTH_NONE ? ROBOT_OK : ROBOT_NO_AUTHORITY;
    return ControlAuthority_TryAcquireDomain(domain(m),owner_for(c->source,m),c->received_tick_ms) ? ROBOT_OK : ROBOT_NO_AUTHORITY;
}
RobotResult Robot_Activate(const RobotCommandContext *c)
{
    RobotResult r=context_check(c,false); if (r!=ROBOT_OK) return r;
    if (!initialized) return ROBOT_NOT_READY;
    if (locked()) return ROBOT_SAFETY_LOCKED;
    if (stopping!=0U) return ROBOT_BUSY;
    RobotStatus s; (void)Robot_GetStatus(&s);
    if ((s.faulted&configuration.required_modules)!=0U) return ROBOT_SAFETY_LOCKED;
    if ((s.ready&configuration.required_modules)!=configuration.required_modules) return ROBOT_NOT_READY;
    /* 激活不抢占执行域，也不发送任何使能/速度。真正命令仍必须逐域仲裁。 */
    active=true; return ROBOT_OK;
}
static RobotResult command_gate(const RobotCommandContext *c, VehicleModule m, bool activate)
{
    RobotResult r=Robot_CanCommand(c,m); if (r!=ROBOT_OK) return r;
    if (!active) { if (!activate) return ROBOT_NOT_READY; r=Robot_Activate(c); }
    return r;
}
RobotResult Robot_TouchLease(VehicleModuleMask modules, const RobotCommandContext *c)
{
    RobotResult r=context_check(c,false); if (r!=ROBOT_OK) return r;
    if (modules==0U || (modules&~ACTUATORS)!=0U) return ROBOT_INVALID_ARGUMENT;
    if (!initialized) return ROBOT_NOT_READY;
    if ((modules&~configuration.modules)!=0U || (modules&~Robot_GetCapabilities())!=0U) return ROBOT_UNSUPPORTED;
    if (locked()) return ROBOT_SAFETY_LOCKED;
    /* 先验证整个集合，避免部分续租后才发现另一域没有权限。 */
    for (unsigned i=0;i<VEHICLE_MODULE_COUNT;++i) if ((modules&(1U<<i))!=0U)
        if (c->source==ROBOT_SOURCE_INTERNAL || ControlAuthority_GetDomainOwner(domain((VehicleModule)i))!=owner_for(c->source,(VehicleModule)i))
            return ROBOT_NO_AUTHORITY;
    for (unsigned i=0;i<VEHICLE_MODULE_COUNT;++i) if ((modules&(1U<<i))!=0U)
        ControlAuthority_TouchDomain(domain((VehicleModule)i),owner_for(c->source,(VehicleModule)i),c->received_tick_ms);
    /* 只有显式任务心跳延长定角动作；普通零轮速不具备这一语义。 */
    OperationRecord *rot=active_rotation();
    if (rot && (modules&BIT(CHASSIS)) && rot->context.source==c->source)
        rotation_heartbeat_ms=HAL_GetTick();
    return ROBOT_OK;
}
RobotResult Robot_Heartbeat(const RobotCommandContext *c, VehicleModuleMask modules) { return Robot_TouchLease(modules,c); }
static bool save_aux_speed(uint8_t axis_id, uint16_t speed_pps)
{
    uint16_t speeds[] = {aux[0].config.speed_limit_pps, aux[1].config.speed_limit_pps};
    speeds[axis_id - 1U] = speed_pps;
    return YdmtSpeed_Save(speeds);
}

RobotResult Robot_Init(const VehicleConfig *config)
{
    if (config==NULL) return ROBOT_INVALID_ARGUMENT;
    /* 不允许把再初始化当作解除急停、清除历史或撤销在途动作的后门。 */
    if (initialized) return ROBOT_BUSY;
    if (VehicleConfig_CheckBoot(config,Robot_GetCapabilities())!=VEHICLE_CONFIG_OK) return ROBOT_CONFIG_ERROR;
    configuration=*config;
    ImuRotation_Cancel(&rotation);
    uint32_t now=HAL_GetTick();
    ControlAuthority_Init(now); RobotSafety_Init();
    initialized=true; active=false; boot_phase=BOOT_IDLE;
    if (Robot_IsModuleEnabled(VEHICLE_MODULE_PROBE)) {
        probe_ready=ProbeLiftMotor_Init();
        if (!probe_ready) init_faults|=BIT(PROBE);
        else { probe_feedback.valid=true; probe_feedback.applied_tick_ms=now; }
    }
    if (Robot_IsModuleEnabled(VEHICLE_MODULE_RS485)) {
        RS485_BusConfig b; RS485_Bus_DefaultConfig(&b);
        if (RS485_Bus_Init(&axis_bus,&huart3,&b,now)!=RS485_OK) init_faults|=BIT(RS485);
    }
    if (Robot_IsModuleEnabled(VEHICLE_MODULE_SCAN)) {
        ScanMotor_Config s; ScanMotor_DefaultConfig(&s); s.node_id=config->scan_node_id; s.stale_ms=ROBOT_FEEDBACK_MAX_AGE_MS;
        if (ScanMotor_Init(&scan,&axis_bus,&s,now)!=RS485_OK) init_faults|=BIT(SCAN);
    }
    if ((config->modules&BIT(AUX_AXES))!=0U && BSP_AuxRS485_Init(&aux_bus,now)!=RS485_OK)
        init_faults|=BIT(AUX_AXES);
    uint16_t aux_speeds[2] = {1000U, 1000U};
    if (Robot_IsModuleEnabled(VEHICLE_MODULE_AUX_AXES)) YdmtSpeed_Load(aux_speeds);
    if (Robot_IsModuleEnabled(VEHICLE_MODULE_AUX_AXES)) for (unsigned i=0;i<2U;++i) {
        LiftMotor_Config a; LiftMotor_DefaultConfig(&a,(uint8_t)(i+1U)); a.node_id=config->ydmt_node_id[i]; a.stale_ms=ROBOT_FEEDBACK_MAX_AGE_MS;
        a.speed_limit_pps=aux_speeds[i]; a.persist_speed=save_aux_speed;
        if (LiftMotor_Init(&aux[i],&aux_bus,&a,now)!=RS485_OK) init_faults|=BIT(AUX_AXES);
    }
    if (Robot_IsModuleEnabled(VEHICLE_MODULE_SERVO) && Servo_Control_Init()!=TIMER_ACCESSORY_OK) init_faults|=BIT(SERVO);
    return init_faults!=0U ? ROBOT_IO_ERROR : ROBOT_OK;
}
void Robot_OnUartRxComplete(UART_HandleTypeDef *uart) { RS485_Bus_OnRxComplete(&axis_bus,uart); RS485_Bus_OnRxComplete(&aux_bus,uart); }
void Robot_OnUartTxComplete(UART_HandleTypeDef *uart) { RS485_Bus_OnTxComplete(&axis_bus,uart); RS485_Bus_OnTxComplete(&aux_bus,uart); }
void Robot_OnUartError(UART_HandleTypeDef *uart) { RS485_Bus_OnError(&axis_bus,uart); RS485_Bus_OnError(&aux_bus,uart); }

static RobotResult wheel_command(const RobotCommandContext *c, const float wheels[4], bool enable, bool legacy,
                                bool twist, float v, float w)
{
    if (wheels==NULL) return ROBOT_INVALID_ARGUMENT;
    for (unsigned i=0;i<4U;++i) if (!isfinite(wheels[i])) return ROBOT_INVALID_ARGUMENT;
    bool tracked=Chassis_Motor_Get_Model()==CHASSIS_MODEL_TRACKED_2WD;
    if (tracked && (wheels[0]!=0.0f || wheels[2]!=0.0f)) return ROBOT_INVALID_ARGUMENT;
    /* 独占旋转期间，ros2_control硬件适配器仍可能周期发送零轮速。
     * 零值不覆盖旋转，也不续旋转心跳；非零ROS轮速明确BUSY，停止位仍走Robot_Stop。
     * 遥控命令保留原抢占路径，下面取消旋转记录后直接执行人工输出。 */
    OperationRecord *rot=active_rotation();
    if (rot && c && c->source!=ROBOT_SOURCE_REMOTE) {
        RobotResult checked=context_check(c,false);
        if (checked!=ROBOT_OK) return checked;
        if (!enable && !legacy) return ROBOT_BUSY;
        if (v!=0.0f || w!=0.0f) return ROBOT_BUSY;
        for (unsigned i=0;i<4U;++i) if (wheels[i]!=0.0f) return ROBOT_BUSY;
        return ROBOT_OK;
    }
    RobotResult r=command_gate(c,VEHICLE_MODULE_CHASSIS,enable); if (r!=ROBOT_OK) return r;
    if (find_record(c->source,c->request_id)) return ROBOT_INVALID_ARGUMENT;
    cancel_records(BIT(CHASSIS),3U,HAL_GetTick());
    ImuRotation_Cancel(&rotation);
    OperationRecord *op=reserve(c); if (!op) return ROBOT_BUSY;
    op->modules=BIT(CHASSIS); op->kind=OP_STREAM;
    Chassis_RelativeMove_Cancel();
    if (!enable && !legacy) { Motor_Stop(); Chassis_Motor_Disable(); }
    else {
        if (enable) Chassis_Motor_Enable();
        if (twist) Chassis_Differential_Control(v,w);
        else if (tracked) Chassis_Track_Speed_ControlRadps(wheels[1],wheels[3]);
        else Chassis_Wheel_Speed_ControlRadps(wheels[0],wheels[1],wheels[2],wheels[3]);
    }
    /* 同步完成仅指更新底盘速度给定，不声明机械到位；租约独立于终态历史。 */
    finish(op,ROBOT_OP_SUCCEEDED,ROBOT_OK,HAL_GetTick());
    lease(c,VEHICLE_MODULE_CHASSIS,true); return ROBOT_OK;
}
RobotResult Robot_SetWheelSpeeds(const RobotCommandContext *c,const float w[4],bool e) { return wheel_command(c,w,e,false,false,0,0); }
RobotResult Robot_SetWheelSpeedsLegacy(const RobotCommandContext *c,const float w[4],bool e) { return wheel_command(c,w,e,true,false,0,0); }
RobotResult Robot_SetChassisTwist(const RobotCommandContext *c,float v,float w,bool enable)
{
    if (!isfinite(v)||!isfinite(w)) return ROBOT_INVALID_ARGUMENT;
    const float zero[4]={0}; return wheel_command(c,zero,enable,false,true,v,w);
}

RobotResult Robot_RotateRelativeDeg(const RobotCommandContext *context,
                                  float angle_deg, float max_omega_rad_s)
{
    if (!isfinite(angle_deg) || angle_deg==0.0f || fabsf(angle_deg)>180.0f ||
        !isfinite(max_omega_rad_s) || max_omega_rad_s<0.05f || max_omega_rad_s>0.5f)
        return ROBOT_INVALID_ARGUMENT;
    RobotResult checked=context_check(context,false);
    if (checked!=ROBOT_OK) return checked;
    if (!initialized) return ROBOT_NOT_READY;
    if (context->request_id==0U) return ROBOT_INVALID_ARGUMENT;
    if (context->source==ROBOT_SOURCE_INTERNAL) return ROBOT_NO_AUTHORITY;
    if (!isfinite(IMU_ROTATION_MOTOR_SIGN) || fabsf(IMU_ROTATION_MOTOR_SIGN)!=1.0f)
        return ROBOT_CONFIG_ERROR;
    if (find_record(context->source,context->request_id)) return ROBOT_INVALID_ARGUMENT;
    if (operation_busy(VEHICLE_MODULE_CHASSIS,3U) || !wheels_stationary()) return ROBOT_BUSY;
    ImuCan_Feedback feedback;
    uint32_t generation;
    if (!rotation_feedback(&feedback,&generation)) return ROBOT_STALE_FEEDBACK;
    ImuRotationConfig config;
    ImuRotation_DefaultConfig(&config);
    ImuRotation candidate={0};
    if (!ImuRotation_Start(&candidate,&config,&feedback,HAL_GetTick(),angle_deg,max_omega_rad_s))
        return ROBOT_NOT_READY;
    checked=command_gate(context,VEHICLE_MODULE_CHASSIS,true);
    if (checked!=ROBOT_OK) return checked;
    OperationRecord *op=reserve(context);
    if (!op) return ROBOT_BUSY;
    cancel_records(BIT(CHASSIS),3U,HAL_GetTick());
    /* 本条记录尚无modules，不参与旧动作取消；现在明确建立旋转动作。 */
    op->kind=OP_IMU_ROTATE; op->modules=BIT(CHASSIS);
    finish(op,ROBOT_OP_RUNNING,ROBOT_ACCEPTED,HAL_GetTick());
    rotation=candidate;
    rotation_generation=generation;
    rotation_heartbeat_ms=HAL_GetTick();
    Chassis_RelativeMove_Cancel(); Motor_Stop(); Chassis_Motor_Enable();
    lease(context,VEHICLE_MODULE_CHASSIS,false);
    return ROBOT_ACCEPTED;
}

RobotResult Robot_SetProbeDuty(const RobotCommandContext *c,const int16_t duty[2])
{
    if (!duty || duty[0]<-1000 || duty[0]>1000 || duty[1]<-1000 || duty[1]>1000) return ROBOT_INVALID_ARGUMENT;
    RobotResult r=command_gate(c,VEHICLE_MODULE_PROBE,true); if (r!=ROBOT_OK) return r;
    if (find_record(c->source,c->request_id)) return ROBOT_INVALID_ARGUMENT;
    cancel_records(BIT(PROBE),3U,HAL_GetTick());
    OperationRecord *op=reserve(c); if (!op) return ROBOT_BUSY;
    op->modules=BIT(PROBE); op->kind=OP_SYNC;
    bool ok=ProbeLiftMotor_SetSignedDuty(probe_motor_1,duty[0]) && ProbeLiftMotor_SetSignedDuty(probe_motor_2,duty[1]);
    if (!ok) ProbeLiftMotor_StopAll();
    probe_feedback.valid=ok; probe_feedback.applied_tick_ms=HAL_GetTick();
    probe_feedback.applied_duty[0]=ok ? duty[0] : 0; probe_feedback.applied_duty[1]=ok ? duty[1] : 0;
    finish(op,ok?ROBOT_OP_SUCCEEDED:ROBOT_OP_FAILED,ok?ROBOT_OK:ROBOT_IO_ERROR,HAL_GetTick());
    if (ok) lease(c,VEHICLE_MODULE_PROBE,true);
    return ok ? ROBOT_OK : ROBOT_IO_ERROR;
}
RobotResult Robot_GetProbeFeedback(RobotProbeFeedback *out)
{
    if (!out) return ROBOT_INVALID_ARGUMENT;
    memset(out,0,sizeof(*out)); RobotResult r=module_check(VEHICLE_MODULE_PROBE); if (r!=ROBOT_OK) return r;
    *out=probe_feedback;
    /* 若旧旁路改变过输出，不能把 Robot 缓存继续冒充最后施加的命令。 */
    if (ProbeLiftMotor_GetSignedDuty(probe_motor_1)!=out->applied_duty[0] ||
        ProbeLiftMotor_GetSignedDuty(probe_motor_2)!=out->applied_duty[1]) { out->valid=false; return ROBOT_NOT_READY; }
    if (!out->valid) return ROBOT_NOT_READY;
    if (!fresh(HAL_GetTick(),out->applied_tick_ms)) { out->valid=false; return ROBOT_STALE_FEEDBACK; }
    return ROBOT_OK;
}

RobotResult Robot_ConfigureChassis(const RobotCommandContext *c,uint16_t model)
{
    RobotResult r=context_check(c,false); if (r!=ROBOT_OK) return r;
    if (model!=CHASSIS_MODEL_TRACKED_2WD && model!=CHASSIS_MODEL_FOUR_WHEEL) return ROBOT_INVALID_ARGUMENT;
    if (!initialized) return ROBOT_NOT_READY;
    /* A5启动握手常重复同构型；不能调用旧setter重置用户已设置的几何。 */
    if (model==Chassis_Motor_Get_Model()) return ROBOT_OK;
    if (locked()) return ROBOT_SAFETY_LOCKED;
    if (active || stopping!=0U || ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS)!=CONTROL_AUTH_NONE || !wheels_stationary())
        return ROBOT_BUSY;
    Chassis_Motor_Set_Model(model);
    return Chassis_Motor_Get_Model()==model ? ROBOT_OK : ROBOT_IO_ERROR;
}
RobotResult Robot_ConfigureAxisCalibration(const RobotCommandContext *c,VehicleModule m,uint8_t id,const RobotAxisCalibration *value)
{
    RobotResult r=context_check(c,false); if (r!=ROBOT_OK) return r;
    if (!value || value->minimum_pulse<0 || value->maximum_pulse<=value->minimum_pulse ||
        (m!=VEHICLE_MODULE_SCAN && m!=VEHICLE_MODULE_AUX_AXES) || id<1U || id>2U ||
        (m==VEHICLE_MODULE_SCAN && id!=1U)) return ROBOT_INVALID_ARGUMENT;
    r=module_check(m); if (r!=ROBOT_OK) return r;
    if (c->source!=ROBOT_SOURCE_INTERNAL) return ROBOT_NO_AUTHORITY;
    if (locked()) return ROBOT_SAFETY_LOCKED;
    if (active || (stopping&VEHICLE_MODULE_BIT(m)) || operation_busy(m,3U) ||
        ControlAuthority_GetDomainOwner(domain(m))!=CONTROL_AUTH_NONE) return ROBOT_BUSY;
    unsigned slot=m==VEHICLE_MODULE_SCAN ? 0U : id;
    calibration[slot]=*value; calibrated[slot]=true;
    if (m==VEHICLE_MODULE_AUX_AXES) aux[id-1U].config.home_limit_verified=value->home_limit_verified;
    return ROBOT_OK;
}
RobotResult Robot_GetScanFeedback(RobotAxisFeedback *out)
{
    if (!out) return ROBOT_INVALID_ARGUMENT;
    memset(out,0,sizeof(*out)); RobotResult r=module_check(VEHICLE_MODULE_SCAN); if (r!=ROBOT_OK) return r;
    ScanMotor_Status s={0}; (void)ScanMotor_GetStatus(&scan,HAL_GetTick(),&s);
    out->valid=s.position_valid; out->sample_tick_ms=s.position_ms; out->position_pulse=s.position_pulse;
    out->motion_valid=s.status_valid; out->moving=s.running_state!=0U;
    out->home_valid=s.home_valid && s.status_valid; out->homed=out->home_valid && s.homed;
    out->limit_valid=s.status_valid; out->limit_active=s.home_input_active;
    out->error_valid=s.alarm_valid; out->error_code=s.alarm;
    if (s.position_valid) return ROBOT_OK;
    return scan.status.position_valid ? ROBOT_STALE_FEEDBACK : ROBOT_NOT_READY;
}
RobotResult Robot_GetScanTelemetry(RobotScanTelemetry *out)
{
    if (!out) return ROBOT_INVALID_ARGUMENT;
    memset(out,0,sizeof(*out)); RobotResult r=module_check(VEHICLE_MODULE_SCAN); if (r!=ROBOT_OK) return r;
    ScanMotor_Status s={0}; (void)ScanMotor_GetStatus(&scan,HAL_GetTick(),&s);
    out->position_pulse=s.position_pulse; out->speed_rpm=s.speed_rpm; out->raw_status=(uint16_t)s.raw_status;
    out->position_valid=s.position_valid; out->speed_valid=s.speed_valid; out->status_valid=s.status_valid;
    out->motion_valid=s.status_valid; out->moving=s.running_state!=0U;
    out->in_position_valid=s.status_valid; out->in_position=s.reached;
    /* 旧线上仅一个时间戳；选择有效字段中最老的真实采样时刻，不能用查询时刻刷新。 */
    uint32_t now=HAL_GetTick(), age=0U;
    const bool valid[3]={s.position_valid,s.speed_valid,s.status_valid};
    const uint32_t ticks[3]={s.position_ms,s.speed_ms,s.status_ms};
    for (unsigned i=0;i<3U;++i) if (valid[i] && (out->sample_tick_ms==0U || now-ticks[i]>=age)) {
        out->sample_tick_ms=ticks[i]; age=now-ticks[i];
    }
    if (s.position_valid && s.speed_valid && s.status_valid) return ROBOT_OK;
    if ((scan.status.position_valid&&!s.position_valid)||(scan.status.speed_valid&&!s.speed_valid)||
        (scan.status.status_valid&&!s.status_valid)) return ROBOT_STALE_FEEDBACK;
    return ROBOT_NOT_READY;
}
RobotResult Robot_GetAuxFeedback(uint8_t id,RobotAxisFeedback *out)
{
    if (!out || id<1U || id>2U) return ROBOT_INVALID_ARGUMENT;
    memset(out,0,sizeof(*out)); RobotResult r=module_check(VEHICLE_MODULE_AUX_AXES); if (r!=ROBOT_OK) return r;
    LiftMotor_Status s={0}; (void)LiftMotor_GetStatus(&aux[id-1U],HAL_GetTick(),&s);
    out->valid=s.position_valid; out->sample_tick_ms=s.position_ms; out->position_pulse=s.position_pulse;
    out->motion_valid=s.motion_valid; out->moving=s.moving;
    out->home_valid=s.home_valid; out->homed=s.home_valid && s.homed;
    /* 原始值只有0/1的已知定义可转为布尔值；未知编码不冒充“未触发”。 */
    out->limit_valid=s.limit_valid && s.limit_raw<=1U; out->limit_active=s.limit_raw==1U;
    if (s.position_valid) return ROBOT_OK;
    return aux[id-1U].status.position_valid ? ROBOT_STALE_FEEDBACK : ROBOT_NOT_READY;
}
static bool in_travel(unsigned slot,int64_t target)
{
    return calibrated[slot] && target>=calibration[slot].minimum_pulse && target<=calibration[slot].maximum_pulse;
}
static RobotResult scan_command(const RobotCommandContext *c,const ScanMotor_Command *command)
{
    RobotResult r=command_gate(c,VEHICLE_MODULE_SCAN,true); if (r!=ROBOT_OK) return r;
    if (operation_busy(VEHICLE_MODULE_SCAN,3U)) return ROBOT_BUSY;
    if (find_record(c->source,c->request_id)) return ROBOT_INVALID_ARGUMENT;
    ScanMotor_Status s={0}; (void)ScanMotor_GetStatus(&scan,HAL_GetTick(),&s);
    if (!s.status_valid || !s.position_valid) return ROBOT_NOT_READY;
    if (s.running_state!=0U) return ROBOT_BUSY;
    if (command->kind==SCAN_COMMAND_MOVE_ABSOLUTE) {
        if (!calibrated[0] || !s.home_valid || !s.homed) return ROBOT_NOT_READY;
        if (!in_travel(0,command->value)) return ROBOT_INVALID_ARGUMENT;
    }
    if (command->kind==SCAN_COMMAND_HOME && !calibrated[0]) return ROBOT_NOT_READY;
    OperationRecord *op=reserve(c); if (!op) return ROBOT_BUSY;
    op->kind=OP_SCAN; op->modules=BIT(SCAN); op->command=(unsigned)command->kind; op->target=command->value;
    r=bus_result(ScanMotor_CommandSubmit(&scan,command,HAL_GetTick()));
    op->sequence=scan.status.command_sequence;
    if (r!=ROBOT_ACCEPTED && r!=ROBOT_OK) { finish(op,ROBOT_OP_FAILED,r,HAL_GetTick()); return r; }
    finish(op,ROBOT_OP_RUNNING,ROBOT_ACCEPTED,HAL_GetTick()); lease(c,VEHICLE_MODULE_SCAN,false);
    return ROBOT_ACCEPTED;
}
RobotResult Robot_ScanSetProfile(const RobotCommandContext *c,const RobotScanProfile *p)
{
    if (!p || p->run_speed_rpm==0U || p->start_speed_rpm>p->run_speed_rpm) return ROBOT_INVALID_ARGUMENT;
    ScanMotor_Command command={0}; command.kind=SCAN_COMMAND_PROFILE;
    command.profile=(ScanMotor_Profile){p->start_speed_rpm,p->run_speed_rpm,p->accel_ms,p->decel_ms};
    return scan_command(c,&command);
}
RobotResult Robot_ScanMoveAbsolute(const RobotCommandContext *c,int32_t pulse)
{ ScanMotor_Command x={0}; x.kind=SCAN_COMMAND_MOVE_ABSOLUTE; x.value=pulse; return scan_command(c,&x); }
RobotResult Robot_ScanHome(const RobotCommandContext *c)
{ ScanMotor_Command x={0}; x.kind=SCAN_COMMAND_HOME; return scan_command(c,&x); }
RobotResult Robot_ScanSetCounter(const RobotCommandContext *c,int32_t pulse)
{ ScanMotor_Command x={0}; x.kind=SCAN_COMMAND_SET_COUNTER; x.value=pulse; return scan_command(c,&x); }
RobotResult Robot_ScanEnable(const RobotCommandContext *c,bool enable)
{
    if (enable) { ScanMotor_Command x={0}; x.kind=SCAN_COMMAND_ENABLE; x.value=1; return scan_command(c,&x); }
    /* 失能作为安全降低动作允许越过活动/报警门禁，仍先让在途动作停稳。 */
    RobotResult r=Robot_Stop(c,BIT(SCAN),false);
    if (r!=ROBOT_OK && r!=ROBOT_ACCEPTED) return r;
    OperationRecord *op=find_record(c->source,c->request_id);
    if (!op || op->kind!=OP_STOP) return ROBOT_BUSY;
    op->kind=OP_SCAN; op->command=SCAN_COMMAND_ENABLE; op->target=0; op->deferred=true;
    finish(op,ROBOT_OP_RUNNING,ROBOT_ACCEPTED,HAL_GetTick()); return ROBOT_ACCEPTED;
}
RobotResult Robot_ScanClearAlarm(const RobotCommandContext *c)
{
    /* 扫描驱动会执行清除后读回；允许在报警锁定期间执行这一恢复操作，但不激活。 */
    RobotResult r=context_check(c,false); if (r!=ROBOT_OK) return r;
    r=module_check(VEHICLE_MODULE_SCAN); if (r!=ROBOT_OK) return r;
    if (stopping || operation_busy(VEHICLE_MODULE_SCAN,3U)) return ROBOT_BUSY;
    ControlAuthoritySource owner=ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_SCAN);
    if (owner!=CONTROL_AUTH_NONE && owner!=owner_for(c->source,VEHICLE_MODULE_SCAN)) return ROBOT_NO_AUTHORITY;
    ScanMotor_Status s={0}; (void)ScanMotor_GetStatus(&scan,HAL_GetTick(),&s);
    if (!s.status_valid) return ROBOT_NOT_READY;
    if (s.running_state!=0U) return ROBOT_BUSY;
    OperationRecord *op=reserve(c); if (!op) return ROBOT_BUSY;
    ScanMotor_Command x={0}; x.kind=SCAN_COMMAND_CLEAR_ALARM;
    op->kind=OP_SCAN; op->modules=BIT(SCAN); op->command=(unsigned)x.kind;
    r=bus_result(ScanMotor_CommandSubmit(&scan,&x,HAL_GetTick())); op->sequence=scan.status.command_sequence;
    finish(op,r==ROBOT_ACCEPTED?ROBOT_OP_RUNNING:ROBOT_OP_FAILED,r,HAL_GetTick());
    return r;
}
static RobotResult aux_command(const RobotCommandContext *c,uint8_t id,LiftMotor_Command *command)
{
    if (id<1U || id>2U || command->speed_raw>100000U) return ROBOT_INVALID_ARGUMENT;
    RobotResult r=command_gate(c,VEHICLE_MODULE_AUX_AXES,true); if (r!=ROBOT_OK) return r;
    if (command->kind==LIFT_COMMAND_VELOCITY) return ROBOT_UNSUPPORTED;
    if (operation_busy(VEHICLE_MODULE_AUX_AXES,(uint8_t)(1U<<(id-1U)))) return ROBOT_BUSY;
    if (find_record(c->source,c->request_id)) return ROBOT_INVALID_ARGUMENT;
    LiftMotor_Status s={0}; (void)LiftMotor_GetStatus(&aux[id-1U],HAL_GetTick(),&s);
    if (s.busy) return ROBOT_BUSY; /* 寄存器写尚未ACK时不能覆盖底层事务。 */
    bool config_speed=command->kind==LIFT_COMMAND_SPEED_CONFIG;
    if (!s.position_valid || !s.motion_valid || (!config_speed && !calibrated[id])) return ROBOT_NOT_READY;
    if (config_speed && !wheels_stationary()) return ROBOT_BUSY;
    if (s.moving) return ROBOT_BUSY;
    if (command->kind==LIFT_COMMAND_HOME) {
        if (!calibration[id].home_limit_verified) return ROBOT_NOT_READY;
    } else if (!config_speed) {
        if (!(s.home_valid && s.homed) && !calibration[id].reference_verified) return ROBOT_NOT_READY;
        int64_t target=command->value;
        if (command->kind==LIFT_COMMAND_MOVE_RELATIVE) target=(int64_t)s.position_pulse+command->value;
        if (target < 0 || target > INT32_MAX || !in_travel(id,target)) return ROBOT_INVALID_ARGUMENT;
    }
    cancel_records(BIT(AUX_AXES),(uint8_t)(1U<<(id-1U)),HAL_GetTick());
    OperationRecord *op=reserve(c); if (!op) return ROBOT_BUSY;
    op->kind=OP_AUX; op->modules=BIT(AUX_AXES); op->axes=(uint8_t)(1U<<(id-1U)); op->command=(unsigned)command->kind;
    op->target=command->kind==LIFT_COMMAND_MOVE_RELATIVE ? (int32_t)((int64_t)s.position_pulse+command->value) : command->value;
    r=bus_result(LiftMotor_CommandSubmit(&aux[id-1U],command,HAL_GetTick())); op->sequence=aux[id-1U].status.command_sequence;
    if (r!=ROBOT_ACCEPTED && r!=ROBOT_OK) { finish(op,ROBOT_OP_FAILED,r,HAL_GetTick()); return r; }
    finish(op,ROBOT_OP_RUNNING,ROBOT_ACCEPTED,HAL_GetTick());
    aux_leases[id-1U]=(IntentLease){true,false,c->source,c->received_tick_ms};
    return ROBOT_ACCEPTED;
}
RobotResult Robot_AuxMoveAbsolute(const RobotCommandContext *c,uint8_t id,int32_t pulse,uint32_t speed)
{ if (pulse<0) return ROBOT_INVALID_ARGUMENT; LiftMotor_Command x={LIFT_COMMAND_MOVE_ABSOLUTE,pulse,speed}; return aux_command(c,id,&x); }
RobotResult Robot_AuxMoveRelative(const RobotCommandContext *c,uint8_t id,int32_t delta,uint32_t speed)
{ LiftMotor_Command x={LIFT_COMMAND_MOVE_RELATIVE,delta,speed}; return aux_command(c,id,&x); }
RobotResult Robot_AuxSetVelocityPulseHz(const RobotCommandContext *c,uint8_t id,int32_t speed)
{ if (speed==0) return Robot_AuxStop(c,id,false); LiftMotor_Command x={LIFT_COMMAND_VELOCITY,speed,0}; return aux_command(c,id,&x); }
RobotResult Robot_AuxConfigureSpeed(const RobotCommandContext *c,uint8_t id,uint16_t speed)
{
    if (speed<10U || speed>3200U) return ROBOT_INVALID_ARGUMENT;
    LiftMotor_Command x={LIFT_COMMAND_SPEED_CONFIG,0,speed}; return aux_command(c,id,&x);
}
uint16_t Robot_GetAuxConfiguredSpeed(uint8_t id)
{
    if (id<1U || id>2U || !aux[id-1U].configured) return 0U;
    LiftMotor_Status status={0};
    if (LiftMotor_GetStatus(&aux[id-1U],HAL_GetTick(),&status)!=RS485_OK ||
        !status.motion_valid) return 0U;
    return aux[id-1U].config.speed_limit_pps;
}
RobotResult Robot_AuxHome(const RobotCommandContext *c,uint8_t id)
{ LiftMotor_Command x={LIFT_COMMAND_HOME,0,0}; return aux_command(c,id,&x); }
RobotResult Robot_PulseStart(const RobotCommandContext *c,uint16_t turns,uint32_t ppr,uint32_t speed,bool both)
{
    (void)both;
    if (!c || !source_valid(c->source) || !turns || !ppr || !speed) return ROBOT_INVALID_ARGUMENT;
    /* 用户明确暂停虚拟轴；不初始化TIM1脉冲模式、不记录假的成功操作。 */
    return ROBOT_UNSUPPORTED;
}
RobotResult Robot_PulseEnable(const RobotCommandContext *c,bool enabled)
{ (void)enabled; return !c || !source_valid(c->source) ? ROBOT_INVALID_ARGUMENT : ROBOT_UNSUPPORTED; }
RobotResult Robot_ServoSetAngle(const RobotCommandContext *c,uint8_t id,float angle)
{
    if (id<1U || id>2U || !isfinite(angle) || angle<0 || angle>180) return ROBOT_INVALID_ARGUMENT;
    RobotResult r=command_gate(c,VEHICLE_MODULE_SERVO,true); if (r!=ROBOT_OK) return r;
    OperationRecord *op=reserve(c); if (!op) return ROBOT_BUSY;
    op->kind=OP_SYNC; op->modules=BIT(SERVO);
    r=timer_result(Servo_Control_ApplyAngle(id,angle));
    /* 此同步动作完成条件只是PWM目标已施加；舵机没有角度传感器，不报告机械到位。 */
    finish(op,r==ROBOT_OK?ROBOT_OP_SUCCEEDED:ROBOT_OP_FAILED,r,HAL_GetTick());
    if (r==ROBOT_OK) lease(c,VEHICLE_MODULE_SERVO,false);
    return r;
}
RobotResult Robot_GetServoFeedback(uint8_t id,RobotServoFeedback *out)
{
    if (!out || id<1U || id>2U) return ROBOT_INVALID_ARGUMENT;
    memset(out,0,sizeof(*out)); RobotResult r=module_check(VEHICLE_MODULE_SERVO); if (r!=ROBOT_OK) return r;
    ServoControlStatus s={0}; r=timer_result(Servo_Control_GetStatus(&s)); if (r!=ROBOT_OK) return r;
    out->output_enabled=(s.enabled_mask&(1U<<(id-1U)))!=0U;
    out->command_valid=out->output_enabled && s.fault==TIMER_ACCESSORY_OK;
    out->applied_angle_deg=s.target_deg[id-1U]; out->applied_tick_ms=s.command_tick_ms[id-1U];
    if (!out->command_valid) return ROBOT_NOT_READY;
    if (!fresh(HAL_GetTick(),out->applied_tick_ms)) { out->command_valid=false; return ROBOT_STALE_FEEDBACK; }
    return ROBOT_OK;
}
RobotResult Robot_ServoStop(const RobotCommandContext *c,uint8_t id)
{
    if (id<1U || id>2U) return ROBOT_INVALID_ARGUMENT;
    RobotResult r=context_check(c,true); if (r!=ROBOT_OK) return r;
    r=module_check(VEHICLE_MODULE_SERVO); if (r!=ROBOT_OK) return r;
    /* 停止不受普通活动/权限门禁阻挡；驱动只撤销指定通道，保留另一通道时基。 */
    r=timer_result(Servo_Control_StopChannel(id));
    OperationRecord *op=reserve(c);
    if (op) { op->kind=OP_SYNC;op->modules=BIT(SERVO);
        finish(op,r==ROBOT_OK?ROBOT_OP_SUCCEEDED:ROBOT_OP_FAILED,r,HAL_GetTick()); }
    ServoControlStatus s={0};
    if (Servo_Control_GetStatus(&s)==TIMER_ACCESSORY_OK && !s.enabled) {
        leases[VEHICLE_MODULE_SERVO].live=false;
        ControlAuthoritySource owner=ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_SERVO);
        if (owner!=CONTROL_AUTH_NONE) ControlAuthority_ReleaseDomain(CONTROL_DOMAIN_SERVO,owner);
    }
    return r;
}

/* 优先停止独立于普通运动门禁：失联、急停、未激活均不能阻止撤销输出。
 * RS485停止只接受一次，随后必须等实际新样本停稳；不能按发包成功立刻解除门禁。
 * 公共电源与底盘保持使能不在此处切断。 */
static RobotResult request_stop(VehicleModuleMask modules,uint8_t axes,uint32_t now)
{
    RobotResult result=ROBOT_OK;
    /* 上电回零期间任何停止都撤销整组，不允许余下轴自动接续。 */
    if (boot_running()) {
        if (boot_phase==BOOT_AUX) { modules|=BIT(AUX_AXES); axes=3U; }
        if (boot_phase==BOOT_SCAN) modules|=BIT(SCAN);
        boot_phase=BOOT_ABORTED;
        active=false;
    }
    cancel_records(modules,axes,now);
    for (unsigned i=0;i<VEHICLE_MODULE_COUNT;++i) if ((modules&(1U<<i))!=0U) {
        VehicleModule m=(VehicleModule)i;
        if (m==VEHICLE_MODULE_AUX_AXES) {
            for (unsigned a=0;a<2U;++a) if ((axes&(1U<<a))!=0U) aux_leases[a].live=false;
            if (aux_leases[0].live || aux_leases[1].live) continue; /* 另一轴仍受同域控制权保护。 */
        }
        leases[i].live=false;
        ControlAuthoritySource owner=ControlAuthority_GetDomainOwner(domain(m));
        /* 停车与交还是两件事。遥控接管后的清零、ROS 迟到的停止帧、
         * 旧运动意图失权/超时都必须撤销输出，但不能顺便释放遥控域。
         * 遥控权只能由 SBUS 的 CH11 安全交还或明确的失联/故障路径释放；
         * 否则 ROS 下一帧零速即可重新占用，导致 owner=ROS2 而交还计数未增加。
         * 急停在进入此函数之前已由 SetEmergency 独立撤销全部域。 */
        if (owner!=CONTROL_AUTH_NONE && owner!=CONTROL_AUTH_REMOTE)
            ControlAuthority_ReleaseDomain(domain(m),owner);
    }
    if ((modules&BIT(CHASSIS))!=0U) {
        ImuRotation_Cancel(&rotation);
        Chassis_RelativeMove_Cancel(); Motor_Stop();
        if ((stopping&BIT(CHASSIS))==0U) stop_tick[VEHICLE_MODULE_CHASSIS]=now;
        stopping|=BIT(CHASSIS); result=ROBOT_ACCEPTED;
    }
    if ((modules&BIT(PROBE))!=0U) {
        ProbeLiftMotor_StopAll();
        probe_feedback=(RobotProbeFeedback){.valid=probe_ready,.applied_tick_ms=now,.applied_duty={0,0}};
    }
    if ((modules&BIT(SERVO))!=0U) {
        RobotResult r=timer_result(Servo_Control_Stop());
        if (r!=ROBOT_OK) { init_faults|=BIT(SERVO); result=r; }
    }
    if ((modules&BIT(SCAN))!=0U) {
        if ((stopping&BIT(SCAN))==0U) {
            stop_tick[VEHICLE_MODULE_SCAN]=now;
            RobotResult r=bus_result(ScanMotor_Stop(&scan,now));
            if (r!=ROBOT_OK && r!=ROBOT_ACCEPTED) result=r;
        }
        stopping|=BIT(SCAN); if (result==ROBOT_OK) result=ROBOT_ACCEPTED;
    }
    if ((modules&BIT(AUX_AXES))!=0U) {
        for (unsigned i=0;i<2U;++i) if ((axes&(1U<<i))!=0U && (stopping_axes&(1U<<i))==0U) {
            aux_stop_tick[i]=now;
            RobotResult r=bus_result(LiftMotor_Stop(&aux[i],now));
            if (r!=ROBOT_OK && r!=ROBOT_ACCEPTED) result=r;
            stopping_axes|=(uint8_t)(1U<<i);
        }
        stopping|=BIT(AUX_AXES); if (result==ROBOT_OK) result=ROBOT_ACCEPTED;
    }
    return result;
}
static RobotResult stop_command(const RobotCommandContext *c,VehicleModuleMask mask,uint8_t axes,bool emergency)
{
    RobotResult r=context_check(c,true); if (r!=ROBOT_OK) return r;
    if (!mask || (mask&~ACTUATORS)!=0U) return ROBOT_INVALID_ARGUMENT;
    if (!initialized) return ROBOT_NOT_READY;
    if ((mask&~configuration.modules)!=0U || (mask&~Robot_GetCapabilities())!=0U) return ROBOT_UNSUPPORTED;
    if (emergency) {
        ControlAuthority_SetEmergency(true,HAL_GetTick()); active=false;
        /* 全局锁存同时撤销其他已启用运动域，避免“锁了却仍在运行”。 */
        mask=configuration.modules&ACTUATORS&Robot_GetCapabilities(); axes=3U;
    }
    /* 重复停止必须仍执行，不能因历史容量/请求号而拒绝安全动作。 */
    r=request_stop(mask,axes,HAL_GetTick());
    OperationRecord *op=find_record(c->source,c->request_id);
    if (op && op->kind!=OP_STOP) { op=NULL; }
    if (!op) op=reserve(c);
    if (op) {
        op->kind=OP_STOP; op->modules=mask; op->axes=axes;
        finish(op,r==ROBOT_ACCEPTED ? ROBOT_OP_RUNNING : r==ROBOT_OK ? ROBOT_OP_SUCCEEDED : ROBOT_OP_FAILED,r,HAL_GetTick());
    }
    return r;
}
RobotResult Robot_Stop(const RobotCommandContext *c,VehicleModuleMask mask,bool emergency)
{ return stop_command(c,mask,3U,emergency); }
RobotResult Robot_AuxStop(const RobotCommandContext *c,uint8_t id,bool emergency)
{
    if (id<1U || id>2U) return ROBOT_INVALID_ARGUMENT;
    return stop_command(c,BIT(AUX_AXES),(uint8_t)(1U<<(id-1U)),emergency);
}
RobotResult Robot_Deactivate(const RobotCommandContext *c)
{
    RobotResult r=context_check(c,true); if (r!=ROBOT_OK) return r;
    if (!initialized) return ROBOT_NOT_READY;
    active=false; return stop_command(c,configuration.modules&ACTUATORS&Robot_GetCapabilities(),3U,false);
}
RobotResult Robot_GetOperation(RobotSource source,uint32_t id,RobotOperation *out)
{
    if (!out || !source_valid(source)) return ROBOT_INVALID_ARGUMENT;
    memset(out,0,sizeof(*out));
    if (!initialized) { out->result=ROBOT_NOT_READY; return ROBOT_NOT_READY; }
    OperationRecord *r=find_record(source,id);
    if (r) *out=r->public;
    else { out->state=ROBOT_OP_UNKNOWN; out->result=ROBOT_NOT_READY; }
    return ROBOT_OK;
}
RobotResult Robot_CheckChassisHandover(void)
{
    if (!initialized) return ROBOT_NOT_READY;
    if (locked()) return ROBOT_SAFETY_LOCKED;
    if ((stopping&BIT(CHASSIS))!=0U) return ROBOT_BUSY;
    RobotStatus status;
    RobotResult r=Robot_GetStatus(&status); if (r!=ROBOT_OK) return r;
    if (status.emergency_latched || status.faulted!=0U) return ROBOT_SAFETY_LOCKED;
    if ((status.ready&BIT(CHASSIS))==0U) return ROBOT_NOT_READY;
    return wheels_stationary() ? ROBOT_OK : ROBOT_BUSY;
}

static RobotResult recovery_check(const RobotCommandContext *c)
{
    RobotResult r=context_check(c,false); if (r!=ROBOT_OK) return r;
    if (!initialized) return ROBOT_NOT_READY;
    if (active || stopping || !wheels_stationary()) return ROBOT_BUSY;
    RobotStatus s; (void)Robot_GetStatus(&s);
    if (s.faulted) return ROBOT_SAFETY_LOCKED;
    if ((s.ready&configuration.required_modules)!=configuration.required_modules) return ROBOT_NOT_READY;
    for (unsigned i=0;i<VEHICLE_MODULE_COUNT;++i) if ((configuration.modules&ACTUATORS&(1U<<i))!=0U) {
        ControlAuthoritySource owner=ControlAuthority_GetDomainOwner(domain((VehicleModule)i));
        if (owner!=CONTROL_AUTH_NONE && owner!=owner_for(c->source,(VehicleModule)i)) return ROBOT_NO_AUTHORITY;
    }
    if (Robot_IsModuleEnabled(VEHICLE_MODULE_PROBE) &&
        (ProbeLiftMotor_GetSignedDuty(probe_motor_1)!=0 || ProbeLiftMotor_GetSignedDuty(probe_motor_2)!=0)) return ROBOT_BUSY;
    if (Robot_IsModuleEnabled(VEHICLE_MODULE_SCAN)) {
        ScanMotor_Status a={0}; (void)ScanMotor_GetStatus(&scan,HAL_GetTick(),&a);
        if (!a.status_valid || !a.alarm_valid) return ROBOT_NOT_READY;
        if (a.running_state!=0U || a.busy) return ROBOT_BUSY;
        if (a.alarm) return ROBOT_SAFETY_LOCKED;
    }
    if (Robot_IsModuleEnabled(VEHICLE_MODULE_AUX_AXES)) for (unsigned i=0;i<2U;++i) {
        LiftMotor_Status a={0}; (void)LiftMotor_GetStatus(&aux[i],HAL_GetTick(),&a);
        if (!a.motion_valid) return ROBOT_NOT_READY;
        if (a.moving || a.busy) return ROBOT_BUSY;
    }
    if (Robot_IsModuleEnabled(VEHICLE_MODULE_SERVO)) {
        ServoControlStatus a={0}; if (Servo_Control_GetStatus(&a)!=TIMER_ACCESSORY_OK) return ROBOT_NOT_READY;
        if (a.enabled) return ROBOT_BUSY;
    }
    return ROBOT_OK;
}
RobotResult Robot_ClearFault(const RobotCommandContext *c)
{
    RobotResult r=recovery_check(c); if (r!=ROBOT_OK) return r;
    RobotSafety_ClearFault(); return ROBOT_OK;
}
RobotResult Robot_ResetEmergency(const RobotCommandContext *c)
{
    RobotResult r=recovery_check(c); if (r!=ROBOT_OK) return r;
    if (RobotSafety_IsAlarmActive()) return ROBOT_SAFETY_LOCKED;
    ControlAuthority_SetEmergency(false,HAL_GetTick()); return ROBOT_OK;
}
static void poll_stops(uint32_t now)
{
    if ((stopping&BIT(CHASSIS))!=0U) {
        RobotWheelFeedback f; bool done=Robot_GetWheelFeedback(&f)==ROBOT_OK;
        for (unsigned i=0;i<4U;++i) if (f.valid[i] &&
            (!after(f.sample_tick_ms[i],stop_tick[VEHICLE_MODULE_CHASSIS]) || fabsf(f.velocity_rad_s[i])>0.05f)) done=false;
        if (done) stopping&=~BIT(CHASSIS);
    }
    if ((stopping&BIT(SCAN))!=0U) {
        ScanMotor_Status s={0}; (void)ScanMotor_GetStatus(&scan,now,&s);
        if (s.status_valid && s.running_state==0U && after(s.status_ms,stop_tick[VEHICLE_MODULE_SCAN]) && s.stop_result==RS485_OK)
            stopping&=~BIT(SCAN);
        else if (!s.busy && s.stop_result!=RS485_ACCEPTED && s.stop_result!=RS485_OK)
            (void)ScanMotor_Stop(&scan,now);
    }
    if ((stopping&BIT(AUX_AXES))!=0U) {
        for (unsigned i=0;i<2U;++i) if ((stopping_axes&(1U<<i))!=0U) {
            LiftMotor_Status s={0}; (void)LiftMotor_GetStatus(&aux[i],now,&s);
            if (s.motion_valid && !s.moving && after(s.motion_ms,aux_stop_tick[i]) && s.stop_result==RS485_OK)
                stopping_axes&=(uint8_t)~(1U<<i);
            else if (!s.busy && s.stop_result!=RS485_ACCEPTED && s.stop_result!=RS485_OK)
                (void)LiftMotor_Stop(&aux[i],now);
        }
        if (!stopping_axes) stopping&=~BIT(AUX_AXES);
    }
}
static void fail_operation(OperationRecord *op,RobotResult why,uint32_t now)
{
    /* 先记录真实失败再发安全停止，防止停止取消路径覆盖失败原因。 */
    finish(op,ROBOT_OP_FAILED,why,now);
    (void)request_stop(op->modules,op->axes?op->axes:3U,now);
}
/* 每轮处理旋转，确认到位后仍监测新姿态，等待新轮速证实停稳。 */
static void poll_rotation(uint32_t now)
{
    OperationRecord *op=active_rotation();
    if (!op) return;
    if (now-rotation_heartbeat_ms>IMU_ROTATION_COMMAND_TIMEOUT_MS) {
        fail_operation(op,ROBOT_STALE_FEEDBACK,now); return;
    }
    ImuCan_Feedback feedback;
    uint32_t generation;
    if (!rotation_feedback(&feedback,&generation) || generation!=rotation_generation) {
        fail_operation(op,ROBOT_STALE_FEEDBACK,now); return;
    }
    if (!ImuRotation_Update(&rotation,&feedback,now)) {
        fail_operation(op,ROBOT_IO_ERROR,now); return;
    }
    if (rotation.state==IMU_ROTATION_SETTLED) {
        Motor_Stop();
        if (!op->deferred) { op->deferred=true; rotation_stop_ms=now; }
        RobotWheelFeedback wheels;
        bool stopped=Robot_GetWheelFeedback(&wheels)==ROBOT_OK;
        for (unsigned i=0;i<4U;++i) if (wheels.valid[i] &&
            (!after(wheels.sample_tick_ms[i],rotation_stop_ms) || fabsf(wheels.velocity_rad_s[i])>0.05f))
            stopped=false;
        if (stopped) {
            finish(op,ROBOT_OP_SUCCEEDED,ROBOT_OK,now);
            (void)request_stop(BIT(CHASSIS),3U,now);
        } else if (now-rotation_stop_ms>2000U) fail_operation(op,ROBOT_IO_ERROR,now);
        return;
    }
    op->deferred=false; /* 若停稳期间被扰动，重新纠偏并重新计算下一次停稳时间。 */
    Chassis_Differential_Control(0.0f,rotation.omega_rad_s*IMU_ROTATION_MOTOR_SIGN);
}
static void poll_operations(uint32_t now)
{
    for (unsigned i=0;i<ROBOT_OPERATION_HISTORY_SIZE;++i) {
        OperationRecord *op=&history[i]; if (!running(op)) continue;
        if (op->kind==OP_STOP) {
            VehicleModuleMask pending=stopping&op->modules;
            if ((pending&BIT(AUX_AXES)) && !(stopping_axes&op->axes)) pending&=~BIT(AUX_AXES);
            if (!pending) finish(op,ROBOT_OP_SUCCEEDED,ROBOT_OK,now);
            else if (now-op->started>ROBOT_OPERATION_TIMEOUT_MS) finish(op,ROBOT_OP_FAILED,ROBOT_IO_ERROR,now);
            continue;
        }
        if (op->kind!=OP_IMU_ROTATE && now-op->started>ROBOT_OPERATION_TIMEOUT_MS && !(op->kind==OP_AUX && op->command==LIFT_COMMAND_VELOCITY)) {
            fail_operation(op,ROBOT_IO_ERROR,now); continue;
        }
        if (op->kind==OP_SCAN) {
            if (op->deferred) {
                if ((stopping&BIT(SCAN))!=0U) continue;
                ScanMotor_Command x={0}; x.kind=SCAN_COMMAND_ENABLE; x.value=op->target;
                RobotResult r=bus_result(ScanMotor_CommandSubmit(&scan,&x,now));
                if (r==ROBOT_BUSY) continue;
                if (r!=ROBOT_ACCEPTED && r!=ROBOT_OK) { fail_operation(op,r,now); continue; }
                op->deferred=false; op->sequence=scan.status.command_sequence;
            }
            ScanMotor_Status s={0}; (void)ScanMotor_GetStatus(&scan,now,&s);
            if (s.command_sequence!=op->sequence) { finish(op,ROBOT_OP_CANCELLED,ROBOT_OK,now); continue; }
            if (s.command_result==RS485_ACCEPTED || s.command_result==RS485_IDLE) continue;
            if (s.command_result!=RS485_OK) { fail_operation(op,bus_result(s.command_result),now); continue; }
            bool done=false;
            switch ((ScanMotor_CommandKind)op->command) {
            case SCAN_COMMAND_MOVE_ABSOLUTE: {
                const int64_t error = (int64_t)s.position_pulse - op->target;
                if (!s.position_valid || !s.status_valid || s.running_state != 0U || !s.reached ||
                    (s.raw_status & (1UL << 21)) || (s.alarm_valid && s.alarm) ||
                    error < -30 || error > 30) {
                    op->scan_confirmations = 0U;
                    break;
                }
                uint32_t position_base = op->scan_confirmations ? op->confirmed_position_ms : s.command_completed_ms;
                uint32_t status_base = op->scan_confirmations ? op->confirmed_status_ms : s.command_completed_ms;
                if (after(s.position_ms, position_base) && after(s.status_ms, status_base)) {
                    op->confirmed_position_ms = s.position_ms;
                    op->confirmed_status_ms = s.status_ms;
                    done = ++op->scan_confirmations >= 2U;
                }
                break;
            }
            case SCAN_COMMAND_HOME:
                done=s.home_valid && s.homed && s.position_valid && s.status_valid && s.running_state==0U; break;
            case SCAN_COMMAND_SET_COUNTER:
                done=s.position_valid && s.position_pulse==op->target && after(s.position_ms,s.command_completed_ms); break;
            case SCAN_COMMAND_CLEAR_ALARM:
                done=s.alarm_valid && s.alarm==0U && (after(s.alarm_ms,op->started)); break;
            case SCAN_COMMAND_PROFILE:
                done=true; /* 寄存器设置的同步完成是设备逐项写ACK，非机械动作完成。 */ break;
            case SCAN_COMMAND_ENABLE:
                done=true; /* 设备已匹配寄存器/值的ACK，证实配置已接收；不伪造实测使能位。 */ break;
            default: break;
            }
            if (done) finish(op,ROBOT_OP_SUCCEEDED,ROBOT_OK,now);
        } else if (op->kind==OP_AUX) {
            unsigned slot=op->axes==1U ? 0U : 1U;
            LiftMotor_Status s={0}; (void)LiftMotor_GetStatus(&aux[slot],now,&s);
            if (s.command_sequence!=op->sequence) { finish(op,ROBOT_OP_CANCELLED,ROBOT_OK,now); continue; }
            if (s.command_result==RS485_ACCEPTED || s.command_result==RS485_IDLE) continue;
            if (s.command_result!=RS485_OK) { fail_operation(op,bus_result(s.command_result),now); continue; }
            bool done=false;
            if (op->command==LIFT_COMMAND_HOME) done=s.home_valid && s.homed && s.position_valid && s.motion_valid && !s.moving;
            else if (op->command==LIFT_COMMAND_SPEED_CONFIG)
                done=true; /* 驱动器写入、读回及掉电保存均已由驱动确认。 */
            else {
                /* 只放宽到位判据；命令仍按真实行程校验，并等待新鲜停稳反馈。 */
                int64_t error=(int64_t)s.position_pulse-op->target;
                done=s.position_valid && s.motion_valid && !s.moving && error>=-8 && error<=8 &&
                    after(s.position_ms,s.command_completed_ms) && after(s.motion_ms,s.command_completed_ms);
            }
            if (done) { finish(op,ROBOT_OP_SUCCEEDED,ROBOT_OK,now); aux_leases[slot].live=false; }
        }
    }
}
RobotResult Robot_StartBootHoming(void)
{
    if (!initialized) return ROBOT_NOT_READY;
    if (configuration.chassis.model!=VEHICLE_CHASSIS_FOUR_WHEEL ||
        !Robot_IsModuleEnabled(VEHICLE_MODULE_AUX_AXES) || !Robot_IsModuleEnabled(VEHICLE_MODULE_SCAN))
        return ROBOT_UNSUPPORTED;
    if (boot_phase!=BOOT_IDLE || active || stopping) return ROBOT_BUSY;
    if (locked()) return ROBOT_SAFETY_LOCKED;
    if (!calibrated[0] || !calibrated[1] || !calibrated[2] ||
        !calibration[1].home_limit_verified || !calibration[2].home_limit_verified)
        return ROBOT_NOT_READY;
    boot_started=HAL_GetTick();
    boot_phase=BOOT_WAIT;
    return ROBOT_ACCEPTED;
}

static void poll_boot_homing(uint32_t now, const RobotStatus *s)
{
    if (!boot_running()) return;
    if (locked() || s->faulted || stopping || ControlAuthority_GetOwner()!=CONTROL_AUTH_NONE ||
        configuration.chassis.model!=VEHICLE_CHASSIS_FOUR_WHEEL ||
        Chassis_Motor_Get_Model()!=VEHICLE_CHASSIS_FOUR_WHEEL) goto abort_boot;
    if (boot_phase==BOOT_WAIT) {
        if (now-boot_started >= 10000U) goto abort_boot;
        VehicleModuleMask required=configuration.required_modules|BIT(CHASSIS)|BIT(AUX_AXES)|BIT(SCAN);
        if ((s->ready&required)!=required) return;
        if (!wheels_stationary() || aux[0].status.moving || aux[1].status.moving ||
            scan.status.running_state!=0U) goto abort_boot;
        boot_phase=BOOT_AUX;
        for (uint8_t id=1U;id<=2U;++id) {
            RobotCommandContext c={ROBOT_SOURCE_INTERNAL,id,now};
            LiftMotor_Command cmd={LIFT_COMMAND_HOME,0,3000U};
            if (aux_command(&c,id,&cmd)!=ROBOT_ACCEPTED) goto abort_boot;
        }
        return;
    }
    if (!wheels_stationary() || !(s->ready&BIT(AUX_AXES))) goto abort_boot;
    bool waiting=false;
    for (unsigned i=0;i<2U;++i) {
        OperationRecord *op=find_record(ROBOT_SOURCE_INTERNAL,i+1U);
        if (!op) goto abort_boot;
        if (running(op)) { waiting=true; continue; }
        LiftMotor_Status a={0};
        (void)LiftMotor_GetStatus(&aux[i],now,&a);
        if (op->public.state!=ROBOT_OP_SUCCEEDED || !a.home_valid || !a.homed ||
            !a.motion_valid || a.moving || !a.position_valid) goto abort_boot;
    }
    if (waiting) return;
    if (boot_phase==BOOT_AUX) {
        RobotCommandContext c={ROBOT_SOURCE_INTERNAL,3U,now};
        if (Robot_ScanHome(&c)!=ROBOT_ACCEPTED) goto abort_boot;
        boot_phase=BOOT_SCAN;
        return;
    }
    OperationRecord *op=find_record(ROBOT_SOURCE_INTERNAL,3U);
    if (!op) goto abort_boot;
    if (running(op)) return;
    if (op->public.state!=ROBOT_OP_SUCCEEDED) goto abort_boot;
    leases[VEHICLE_MODULE_SCAN].live=false;
    active=false;
    boot_phase=BOOT_DONE;
    return;
abort_boot:
    (void)request_stop(0U,3U,now);
}

void Robot_Task(uint32_t now)
{
    if (!initialized) return;
    /* 在通用租约失效路径前记录定角任务的心跳失败原因，再执行既有域级安全停车。 */
    OperationRecord *rot=active_rotation();
    if (rot && now-rotation_heartbeat_ms>IMU_ROTATION_COMMAND_TIMEOUT_MS)
        fail_operation(rot,ROBOT_STALE_FEEDBACK,now);
    (void)ControlAuthority_Update(now); RobotSafety_Update(now);
    if (Robot_IsModuleEnabled(VEHICLE_MODULE_RS485)) RS485_Bus_Task(&axis_bus,now);
    if (Robot_IsModuleEnabled(VEHICLE_MODULE_SCAN)) ScanMotor_Task(&scan,now);
    if (Robot_IsModuleEnabled(VEHICLE_MODULE_AUX_AXES)) {
        RS485_Bus_Task(&aux_bus,now);
        for (unsigned i=0;i<2U;++i) LiftMotor_Task(&aux[i],now);
    }
    if (Robot_IsModuleEnabled(VEHICLE_MODULE_SERVO)) (void)Servo_Control_Task();
    poll_stops(now);
    RobotStatus status; (void)Robot_GetStatus(&status);
    if (status.faulted && !RobotSafety_IsAlarmActive()) RobotSafety_ReportFault(ROBOT_FAULT_MOTOR_FAULT,(uint16_t)status.faulted,now);
    if (locked()) {
        if (active) { active=false; (void)request_stop(configuration.modules&ACTUATORS&Robot_GetCapabilities(),3U,now); }
        for (unsigned i=0;i<VEHICLE_MODULE_COUNT;++i) if (leases[i].live) (void)request_stop((1U<<i),3U,now);
        if (aux_leases[0].live || aux_leases[1].live) (void)request_stop(BIT(AUX_AXES),3U,now);
    } else {
        for (unsigned i=0;i<VEHICLE_MODULE_COUNT;++i) {
            IntentLease *l=&leases[i]; if (!l->live) continue;
            VehicleModule m=(VehicleModule)i;
            bool lost=ControlAuthority_GetDomainOwner(domain(m))!=owner_for(l->source,m);
            bool expired=l->stream && now-l->intent_tick>ROBOT_INTENT_TIMEOUT_MS;
            bool unavailable=(status.ready&(1U<<i))==0U;
            if (m==VEHICLE_MODULE_SCAN) {
                /* 回零期间驱动有意停止普通位置轮询，并在写零后清position_valid。
                 * 此时必须持续检查真实状态/开关；不要求本阶段不存在的位置样本。
                 * 驱动与运行时各自保留整体30s期限，最终必须重新读回位置+停稳。 */
                bool homing=false;
                for (unsigned j=0;j<ROBOT_OPERATION_HISTORY_SIZE;++j)
                    if (running(&history[j]) && history[j].kind==OP_SCAN && history[j].command==SCAN_COMMAND_HOME) homing=true;
                if (homing) { ScanMotor_Status s={0}; (void)ScanMotor_GetStatus(&scan,now,&s);
                    unavailable=!s.status_valid || (s.alarm_valid && s.alarm!=0U); }
            }
            if (lost || expired || unavailable) {
                (void)request_stop(1U<<i,3U,now);
                /* 只停止受影响域；显式安全报警由现有遥控失联/电机故障入口锁存。 */
            }
        }
        for (unsigned i=0;i<2U;++i) {
            IntentLease *l=&aux_leases[i]; if (!l->live) continue;
            bool lost=ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_AUX_AXES)!=owner_for(l->source,VEHICLE_MODULE_AUX_AXES);
            LiftMotor_Status s={0}; (void)LiftMotor_GetStatus(&aux[i],now,&s);
            /* 每个站号单独用自己的反馈决定是否停车。 */
            if (lost || !s.position_valid || !s.motion_valid)
                (void)request_stop(BIT(AUX_AXES),(uint8_t)(1U<<i),now);
        }
    }
    poll_rotation(now);
    poll_operations(now);
    poll_boot_homing(now,&status);
}
