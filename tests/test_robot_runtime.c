/** Robot运行时行为测试。包含实现是为了给模拟设备注入真实采样和ACK并检查内部租约，
 * 生产编译不包含此文件；不得把这里的硬件替身作为固件驱动链接。
 * 运行：bash tests/test_robot_runtime.sh；可选 ROBOT_SANITIZERS=1。
 */
#define ROBOT_HOST_TEST
#include "../User/app/robot.c"
#include <assert.h>
#include <stdio.h>

TestRobotMotor motor[4];
UART_HandleTypeDef huart3;
static uint32_t now_ms, irq_mask, wheel_ticks[4], next_id;
static uint8_t seen_mask;
static unsigned chassis_init_count, model_set_count, scan_writes, aux_writes[2], stop_calls[2];
static unsigned probe_init_count, scan_stop_count;
static uint16_t chassis_model;
static bool enabled, probe_init_ok=true;
static int16_t probe_duty[2];
static ServoControlStatus servo_status;
static ImuCan_Feedback imu_feedback;
static bool imu_online;
static uint32_t imu_generation=1U;
bool ImuService_IsFresh(uint32_t mask,uint32_t now,uint32_t max_age)
{ (void)mask; return imu_online && ImuRotation_SampleValid(&imu_feedback,now,max_age); }
bool ImuService_GetFeedback(ImuCan_Feedback *out) { *out=imu_feedback; return imu_online; }
bool ImuService_GetDiagnostics(ImuService_Diagnostics *out)
{ memset(out,0,sizeof(*out));out->transport.running=imu_online;out->transport.generation=imu_generation;return true; }
uint32_t HAL_GetTick(void) { return now_ms; }
uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void) { irq_mask=1U; }
void __set_PRIMASK(uint32_t value) { irq_mask=value; }
bool dm_motor_get_sample_tick(uint8_t index,uint32_t *tick) { *tick=wheel_ticks[index]; return (seen_mask&(1U<<index))!=0U; }
void Chassis_Motor_Init(void) { ++chassis_init_count; }
void Chassis_Motor_Set_Model(uint16_t m) { ++model_set_count; chassis_model=m; }
uint16_t Chassis_Motor_Get_Model(void) { return chassis_model; }
uint16_t Chassis_Motor_Get_MotorModel(void) { return chassis_model?3519:2325; }
uint16_t Chassis_Motor_Get_WheelRadiusMm(void) { return chassis_model?20:39; }
float Chassis_Motor_Get_TrackWidthMmPrecise(void) { return chassis_model?215.0f:301.4f; }
float Chassis_Motor_Get_DriverToWheelKinematicScale(void) { return chassis_model?CHASSIS_S3519_KINEMATIC_SCALE:1.0f; }
uint8_t Chassis_Motor_Is_Enabled(void) { return enabled; }
void Chassis_Motor_Enable(void) { enabled=true; }
void Chassis_Motor_Disable(void) { enabled=false; }
void Motor_Stop(void) { for (unsigned i=0;i<4U;++i) motor[i].ctrl.vel_set=0; }
void Chassis_RelativeMove_Cancel(void) { }
uint8_t Chassis_RelativeMove_IsBusy(void) { return 0; }
void Chassis_Track_Speed_ControlRadps(float a,float b) { motor[1].ctrl.vel_set=a; motor[3].ctrl.vel_set=b; }
void Chassis_Wheel_Speed_ControlRadps(float a,float b,float c,float d)
{ motor[0].ctrl.vel_set=a; motor[1].ctrl.vel_set=b; motor[2].ctrl.vel_set=c; motor[3].ctrl.vel_set=d; }
void Chassis_Differential_Control(float v,float w) { motor[1].ctrl.vel_set=v-w; motor[3].ctrl.vel_set=v+w; }
bool ProbeLiftMotor_Init(void) { ++probe_init_count; return probe_init_ok; }
bool ProbeLiftMotor_SetSignedDuty(ProbeLiftMotor_TypeDef id,int16_t value) { probe_duty[id]=value; return probe_init_ok; }
void ProbeLiftMotor_StopAll(void) { probe_duty[0]=probe_duty[1]=0; }
int16_t ProbeLiftMotor_GetSignedDuty(ProbeLiftMotor_TypeDef id) { return probe_duty[id]; }
void RS485_Bus_DefaultConfig(RS485_BusConfig *c) { memset(c,0,sizeof(*c)); }
RS485_Result RS485_Bus_Init(RS485_Bus *b,UART_HandleTypeDef *u,const RS485_BusConfig *c,uint32_t n)
{ (void)c;(void)n; b->initialized=true;b->uart=u; return RS485_OK; }
void YdmtSpeed_Load(uint16_t speed[2]) { (void)speed; }
bool YdmtSpeed_Save(const uint16_t speed[2]) { (void)speed; return true; }
RS485_Result BSP_AuxRS485_Init(RS485_Bus *b,uint32_t n)
{ (void)n; assert(b==&aux_bus); b->initialized=true; return RS485_OK; }
void RS485_Bus_Task(RS485_Bus *b,uint32_t n) { (void)b;(void)n; }
void RS485_Bus_OnRxComplete(RS485_Bus *b,UART_HandleTypeDef *u) { if (b->uart==u) assert(b==&axis_bus && u==&huart3); }
void RS485_Bus_OnTxComplete(RS485_Bus *b,UART_HandleTypeDef *u) { if (b->uart==u) assert(b==&axis_bus && u==&huart3); }
void RS485_Bus_OnError(RS485_Bus *b,UART_HandleTypeDef *u) { if (b->uart==u) assert(b==&axis_bus && u==&huart3); }
void ScanMotor_DefaultConfig(ScanMotor_Config *c) { memset(c,0,sizeof(*c)); c->stale_ms=1000; }
RS485_Result ScanMotor_Init(ScanMotor *m,RS485_Bus *b,const ScanMotor_Config *c,uint32_t n)
{ (void)n; m->bus=b;m->config=*c;m->initialized=true;return RS485_OK; }
void ScanMotor_Task(ScanMotor *m,uint32_t n) { (void)m;(void)n; }
RS485_Result ScanMotor_GetStatus(const ScanMotor *m,uint32_t n,ScanMotor_Status *s)
{
    if (!m->initialized) return RS485_NOT_READY;
    *s=m->status;
    if (n-s->position_ms>=m->config.stale_ms) s->position_valid=false;
    if (n-s->status_ms>=m->config.stale_ms) s->status_valid=s->home_valid=false;
    if (n-s->speed_ms>=m->config.stale_ms) s->speed_valid=false;
    if (n-s->alarm_ms>=m->config.stale_ms) s->alarm_valid=false;
    return RS485_OK;
}
RS485_Result ScanMotor_CommandSubmit(ScanMotor *m,const ScanMotor_Command *c,uint32_t n)
{
    if (m->status.busy) return RS485_BUSY;
    if (c->kind==SCAN_COMMAND_PROFILE && c->profile.decel_ms) return RS485_UNSUPPORTED;
    ++scan_writes; m->command=*c; m->status.command=c->kind; ++m->status.command_sequence;
    m->status.command_result=RS485_ACCEPTED;m->status.busy=true;m->status.command_started_ms=n;
    return RS485_ACCEPTED;
}
RS485_Result ScanMotor_Stop(ScanMotor *m,uint32_t n)
{
    ++scan_stop_count; ++m->status.command_sequence; m->status.command=SCAN_COMMAND_STOP;
    m->status.command_started_ms=n;m->status.command_result=RS485_ACCEPTED;
    m->status.stop_result=RS485_ACCEPTED;m->status.status_valid=false; m->status.busy=true; return RS485_ACCEPTED;
}
void LiftMotor_DefaultConfig(LiftMotor_Config *c,uint8_t id) { memset(c,0,sizeof(*c)); c->channel=id; c->stale_ms=1000; }
RS485_Result LiftMotor_Init(LiftMotor *m,RS485_Bus *b,const LiftMotor_Config *c,uint32_t n)
{ (void)n;m->config=*c;m->bus=b;m->initialized=true;return RS485_OK; }
void LiftMotor_Task(LiftMotor *m,uint32_t n) { (void)m;(void)n; }
RS485_Result LiftMotor_GetStatus(const LiftMotor *m,uint32_t n,LiftMotor_Status *s)
{
    if (!m->initialized) return RS485_NOT_READY;
    *s=m->status;
    if (n-s->position_ms>=m->config.stale_ms) s->position_valid=false;
    if (n-s->motion_ms>=m->config.stale_ms) s->motion_valid=s->home_valid=false;
    if (n-s->limit_ms>=m->config.stale_ms) s->limit_valid=false;
    return RS485_OK;
}
RS485_Result LiftMotor_CommandSubmit(LiftMotor *m,const LiftMotor_Command *c,uint32_t n)
{
    if (m->status.busy) return RS485_BUSY;
    ++aux_writes[m->config.channel-1U];m->command=*c;m->status.command=c->kind;++m->status.command_sequence;
    m->status.command_result=RS485_ACCEPTED;m->status.busy=true;m->status.command_started_ms=n;return RS485_ACCEPTED;
}
RS485_Result LiftMotor_Stop(LiftMotor *m,uint32_t n)
{
    ++stop_calls[m->config.channel-1U];++m->status.command_sequence;m->status.command=LIFT_COMMAND_STOP;
    m->status.command_started_ms=n;m->status.stop_result=m->status.command_result=RS485_ACCEPTED;
    m->status.motion_valid=false;m->status.busy=true;return RS485_ACCEPTED;
}
TimerAccessoryResult Servo_Control_Init(void) { servo_status.initialized=1;return TIMER_ACCESSORY_OK; }
TimerAccessoryResult Servo_Control_Task(void) { return TIMER_ACCESSORY_OK; }
TimerAccessoryResult Servo_Control_GetStatus(ServoControlStatus *s) { *s=servo_status;return TIMER_ACCESSORY_OK; }
TimerAccessoryResult Servo_Control_Stop(void) { servo_status.enabled_mask=servo_status.enabled=0;return TIMER_ACCESSORY_OK; }
TimerAccessoryResult Servo_Control_StopChannel(uint8_t id)
{ servo_status.enabled_mask&=(uint8_t)~(1U<<(id-1U));servo_status.enabled=servo_status.enabled_mask!=0U;return TIMER_ACCESSORY_OK; }
TimerAccessoryResult Servo_Control_ApplyAngle(uint8_t id,float angle)
{
    servo_status.enabled_mask|=(uint8_t)(1U<<(id-1U));servo_status.enabled=1;servo_status.target_deg[id-1U]=angle;
    servo_status.command_tick_ms[id-1U]=now_ms; return TIMER_ACCESSORY_OK;
}

static RobotCommandContext ctx(RobotSource s) { return (RobotCommandContext){s,++next_id,now_ms}; }
static void samples(void)
{
    for (unsigned i=0;i<4U;++i) wheel_ticks[i]=now_ms;
    scan.status.position_valid=scan.status.status_valid=scan.status.speed_valid=scan.status.alarm_valid=true;
    scan.status.position_ms=scan.status.status_ms=scan.status.speed_ms=scan.status.alarm_ms=now_ms;
    for (unsigned i=0;i<2U;++i) {
        aux[i].status.position_valid=aux[i].status.motion_valid=aux[i].status.limit_valid=true;
        aux[i].status.position_ms=aux[i].status.motion_ms=aux[i].status.limit_ms=now_ms;
    }
}
static void setup(bool accessories)
{
    imu_online=false; memset(&imu_feedback,0,sizeof(imu_feedback));imu_generation=1U;
    initialized=active=probe_ready=false; init_faults=stopping=0; stopping_axes=0; history_cursor=0;
    memset(history,0,sizeof(history));memset(leases,0,sizeof(leases));memset(aux_leases,0,sizeof(aux_leases));
    memset(calibrated,0,sizeof(calibrated));memset(calibration,0,sizeof(calibration));
    memset(&axis_bus,0,sizeof(axis_bus));memset(&scan,0,sizeof(scan));memset(aux,0,sizeof(aux));
    memset(&probe_feedback,0,sizeof(probe_feedback));memset(&servo_status,0,sizeof(servo_status));
    memset(motor,0,sizeof(motor));memset(stop_calls,0,sizeof(stop_calls));memset(aux_writes,0,sizeof(aux_writes));
    probe_duty[0]=probe_duty[1]=0;now_ms=1000;next_id=0;irq_mask=0;seen_mask=0x0F;enabled=true;chassis_model=1;
    chassis_init_count=model_set_count=scan_writes=scan_stop_count=probe_init_count=0;probe_init_ok=true;
    for (unsigned i=0;i<4U;++i) { motor[i].id=i+1U;motor[i].para.p_total_initialized=1; }
    VehicleConfig config=*VehicleConfig_Get(VEHICLE_PROFILE_RDK_TRACKED);
    if (accessories) { config.modules=Robot_GetCapabilities();config.scan_node_id=1;config.ydmt_node_id[0]=2;config.ydmt_node_id[1]=3; }
    config.review_required=false;
    assert(Robot_Init(&config)==ROBOT_OK);samples();
    assert(!active && enabled && chassis_init_count==0 && model_set_count==0);
    assert(probe_init_count==1 && scan_writes==0 && aux_writes[0]==0 && aux_writes[1]==0 && servo_status.enabled==0);
}
static void calibrate(void)
{
    RobotCommandContext c=ctx(ROBOT_SOURCE_INTERNAL);
    RobotAxisCalibration a={0,1500,false,true};
    assert(Robot_ConfigureAxisCalibration(&c,VEHICLE_MODULE_AUX_AXES,1,&a)==ROBOT_OK);
    assert(Robot_ConfigureAxisCalibration(&c,VEHICLE_MODULE_AUX_AXES,2,&a)==ROBOT_OK);
    a.maximum_pulse=30000;
    assert(Robot_ConfigureAxisCalibration(&c,VEHICLE_MODULE_SCAN,1,&a)==ROBOT_OK);
    assert(!aux[0].status.homed && aux[0].config.home_limit_verified);
}
static void ack_aux(unsigned i) { aux[i].status.command_result=RS485_OK;aux[i].status.command_completed_ms=now_ms;aux[i].status.busy=false; }
static void home_known(void)
{
    for (unsigned i=0;i<2U;++i) { aux[i].status.homed=aux[i].status.home_valid=true;aux[i].status.position_pulse=500; }
    scan.status.homed=scan.status.home_valid=true;
}
static void test_core(void)
{
    setup(false); RobotStatus status; assert(Robot_GetStatus(&status)==ROBOT_OK && !status.active);
    assert(!(Robot_GetCapabilities()&BIT(PULSE)));
    RobotCommandContext c=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_PulseStart(&c,1000,2000,100,false)==ROBOT_UNSUPPORTED);
    assert(Robot_Init(&configuration)==ROBOT_BUSY);
    const float wheels[4]={0,1,0,2};
    assert(Robot_SetWheelSpeedsLegacy(&c,wheels,false)==ROBOT_NOT_READY);
    c=ctx(ROBOT_SOURCE_ROS2);assert(Robot_SetWheelSpeedsLegacy(&c,wheels,true)==ROBOT_OK && active);
    assert(motor[1].ctrl.vel_set==1 && motor[3].ctrl.vel_set==2);
    assert(Robot_SetWheelSpeedsLegacy(&c,wheels,true)==ROBOT_INVALID_ARGUMENT);
    RobotOperation op;assert(Robot_GetOperation(c.source,c.request_id,&op)==ROBOT_OK && op.state==ROBOT_OP_SUCCEEDED);
    assert(Robot_GetOperation(ROBOT_SOURCE_REMOTE,c.request_id,&op)==ROBOT_OK && op.state==ROBOT_OP_UNKNOWN);
    uint32_t old=now_ms;now_ms+=200;
    RobotWheelFeedback f;motor[1].para.pos_multi_turn=10;motor[1].para.vel=2;irq_mask=1;
    assert(Robot_GetWheelFeedback(&f)==ROBOT_OK && irq_mask==1 && f.sample_tick_ms[1]==old);
    assert(!f.valid[0] && !f.valid[2]);assert(fabsf(f.position_rad[1]+10*CHASSIS_S3519_KINEMATIC_SCALE)<0.0001f);
    now_ms=old+501;assert(Robot_GetWheelFeedback(&f)==ROBOT_STALE_FEEDBACK && !f.valid[1]);
    samples();Robot_Task(now_ms);assert(motor[1].ctrl.vel_set==0 && enabled);
    c=ctx(ROBOT_SOURCE_ROS2);assert(Robot_SetWheelSpeedsLegacy(&c,wheels,true)==ROBOT_BUSY);
    motor[1].para.vel=0;now_ms++;samples();Robot_Task(now_ms);assert(!(stopping&BIT(CHASSIS)));
    c=ctx(ROBOT_SOURCE_INTERNAL);assert(Robot_ConfigureChassis(&c,1)==ROBOT_OK && model_set_count==0);
    assert(Robot_ConfigureChassis(&c,0)==ROBOT_BUSY);
}
static void test_fresh_intent_and_heartbeat(void)
{
    setup(false);RobotCommandContext c=ctx(ROBOT_SOURCE_REMOTE);uint32_t received=now_ms;
    assert(Robot_CanCommand(&c,VEHICLE_MODULE_CHASSIS)==ROBOT_OK);
    assert(Robot_SetChassisTwist(&c,0.1f,0,true)==ROBOT_OK);
    now_ms+=400;samples();c=ctx(ROBOT_SOURCE_REMOTE);c.received_tick_ms=received;
    assert(Robot_SetChassisTwist(&c,0.1f,0,true)==ROBOT_OK);
    c=ctx(ROBOT_SOURCE_REMOTE);assert(Robot_TouchLease(BIT(CHASSIS),&c)==ROBOT_OK);
    now_ms=received+501;samples();Robot_Task(now_ms);assert(motor[1].ctrl.vel_set==0);
    c=ctx(ROBOT_SOURCE_ROS2);assert(Robot_TouchLease(BIT(PROBE),&c)==ROBOT_NO_AUTHORITY);
    c.received_tick_ms=now_ms+1;assert(Robot_CanCommand(&c,VEHICLE_MODULE_CHASSIS)==ROBOT_STALE_FEEDBACK);
    c.received_tick_ms=0;assert(Robot_Stop(&c,BIT(PROBE),false)==ROBOT_OK);
    assert(Robot_Stop(&c,BIT(POWER),false)==ROBOT_INVALID_ARGUMENT);
    assert(Robot_Stop(&c,BIT(PROBE)|(1U<<31),false)==ROBOT_INVALID_ARGUMENT);
    setup(false);now_ms=UINT32_MAX-100U;samples();c=ctx(ROBOT_SOURCE_REMOTE);
    assert(Robot_SetChassisTwist(&c,0.1f,0,true)==ROBOT_OK);
    now_ms=50U;samples();Robot_Task(now_ms);assert(motor[1].ctrl.vel_set!=0);
    now_ms=401U;samples();Robot_Task(now_ms);assert(motor[1].ctrl.vel_set==0);
}
static void test_aux_independent_leases(void)
{
    setup(true);calibrate();home_known();RobotCommandContext c=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_AuxSetVelocityPulseHz(&c,1,100)==ROBOT_UNSUPPORTED);
    c=ctx(ROBOT_SOURCE_ROS2);assert(Robot_AuxMoveAbsolute(&c,1,100,20)==ROBOT_ACCEPTED);ack_aux(0);
    c=ctx(ROBOT_SOURCE_ROS2);assert(Robot_AuxMoveAbsolute(&c,2,200,20)==ROBOT_ACCEPTED);ack_aux(1);
    c=ctx(ROBOT_SOURCE_ROS2);assert(Robot_AuxStop(&c,1,false)==ROBOT_ACCEPTED);
    assert(!aux_leases[0].live && aux_leases[1].live && stop_calls[0]==1 && stop_calls[1]==0);
    assert(ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_AUX_AXES)==CONTROL_AUTH_ROS2_ACCESSORY);
    now_ms+=501;samples();Robot_Task(now_ms);assert(stop_calls[1]==1 && !aux_leases[1].live);
}
static void test_no_fake_completion(void)
{
    setup(true);calibrate();home_known();RobotCommandContext c=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_ScanMoveAbsolute(&c,200)==ROBOT_ACCEPTED);
    scan.status.command_result=RS485_OK;scan.status.command_completed_ms=now_ms;scan.status.busy=false;
    Robot_Task(now_ms);RobotOperation op;
    assert(Robot_GetOperation(c.source,c.request_id,&op)==ROBOT_OK && op.state==ROBOT_OP_RUNNING);
    scan.status.position_pulse=258;scan.status.reached=true;
    for (int sample=0;sample<3;++sample) {
        now_ms++;samples();Robot_Task(now_ms);
        assert(Robot_GetOperation(c.source,c.request_id,&op)==ROBOT_OK && op.state==ROBOT_OP_RUNNING);
    }
    scan.status.position_pulse=201;
    now_ms++;samples();scan.status.status_valid=false;poll_operations(now_ms);
    assert(Robot_GetOperation(c.source,c.request_id,&op)==ROBOT_OK && op.state==ROBOT_OP_RUNNING);
    now_ms++;samples();Robot_Task(now_ms);
    Robot_Task(now_ms);assert(Robot_GetOperation(c.source,c.request_id,&op)==ROBOT_OK && op.state==ROBOT_OP_RUNNING);
    now_ms++;samples();Robot_Task(now_ms);
    assert(Robot_GetOperation(c.source,c.request_id,&op)==ROBOT_OK && op.state==ROBOT_OP_SUCCEEDED);
    c=ctx(ROBOT_SOURCE_ROS2);assert(Robot_Stop(&c,BIT(SCAN),false)==ROBOT_ACCEPTED);
    scan.status.stop_result=RS485_OK;scan.status.busy=false;scan.status.running_state=2;scan.status.running=false;
    now_ms++;samples();Robot_Task(now_ms);assert(stopping&BIT(SCAN)); /* state2并非停稳。 */
    scan.status.running_state=0;now_ms++;samples();Robot_Task(now_ms);assert(!(stopping&BIT(SCAN)));
    setup(true);calibrate();c=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_AuxMoveAbsolute(&c,1,100,100)==ROBOT_NOT_READY);
    assert(Robot_AuxHome(&c,1)==ROBOT_ACCEPTED);
    ack_aux(0);Robot_Task(now_ms);assert(Robot_GetOperation(c.source,c.request_id,&op)==ROBOT_OK && op.state==ROBOT_OP_RUNNING);
    aux[0].status.homed=aux[0].status.home_valid=true;now_ms++;samples();Robot_Task(now_ms);
    assert(Robot_GetOperation(c.source,c.request_id,&op)==ROBOT_OK && op.state==ROBOT_OP_SUCCEEDED);
    c=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_AuxMoveAbsolute(&c,1,100,0)==ROBOT_ACCEPTED);
    ack_aux(0);
    aux[0].status.position_pulse=109;now_ms++;samples();Robot_Task(now_ms);
    assert(Robot_GetOperation(c.source,c.request_id,&op)==ROBOT_OK && op.state==ROBOT_OP_RUNNING);
    aux[0].status.position_pulse=108;aux[0].status.moving=true;now_ms++;samples();Robot_Task(now_ms);
    assert(Robot_GetOperation(c.source,c.request_id,&op)==ROBOT_OK && op.state==ROBOT_OP_RUNNING);
    aux[0].status.moving=false;now_ms++;samples();Robot_Task(now_ms);
    assert(Robot_GetOperation(c.source,c.request_id,&op)==ROBOT_OK && op.state==ROBOT_OP_SUCCEEDED);
}
static void test_emergency_and_faults(void)
{
    setup(false);RobotCommandContext c=ctx(ROBOT_SOURCE_ROS2);assert(Robot_SetChassisTwist(&c,0.1f,0,true)==ROBOT_OK);
    c=ctx(ROBOT_SOURCE_INTERNAL);assert(Robot_Stop(&c,BIT(CHASSIS),true)==ROBOT_ACCEPTED && !active && enabled);
    c=ctx(ROBOT_SOURCE_REMOTE);assert(Robot_SetChassisTwist(&c,0.1f,0,true)==ROBOT_SAFETY_LOCKED);
    assert(Robot_ResetEmergency(&c)==ROBOT_BUSY);now_ms++;samples();Robot_Task(now_ms);
    RobotSafety_ReportFault(ROBOT_FAULT_REMOTE_TIMEOUT,0,now_ms);
    assert(Robot_ResetEmergency(&c)==ROBOT_SAFETY_LOCKED);
    assert(Robot_ClearFault(&c)==ROBOT_OK);assert(ControlAuthority_GetOwner()==CONTROL_AUTH_EMERGENCY);
    assert(Robot_ResetEmergency(&c)==ROBOT_OK && !active && enabled);
    setup(false);RobotServoFeedback sf;assert(Robot_GetServoFeedback(1,&sf)==ROBOT_UNSUPPORTED);
    assert(Robot_GetWheelFeedback(NULL)==ROBOT_INVALID_ARGUMENT);
    assert(Robot_GetOperation((RobotSource)99,0,NULL)==ROBOT_INVALID_ARGUMENT);
}
static void test_home_phase_and_sibling_feedback(void)
{
    setup(true);calibrate();RobotCommandContext c=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_ScanHome(&c)==ROBOT_ACCEPTED);
    now_ms+=100;samples();scan.status.position_valid=false; /* HOME写零后等新位置读回。 */
    Robot_Task(now_ms);assert(scan_stop_count==0 && leases[VEHICLE_MODULE_SCAN].live);
    now_ms+=100;scan.status.status_ms=now_ms;wheel_ticks[1]=wheel_ticks[3]=now_ms;
    c=ctx(ROBOT_SOURCE_ROS2);assert(Robot_TouchLease(BIT(SCAN),&c)==ROBOT_OK);
    Robot_Task(now_ms);assert(scan_stop_count==0);
    /* 状态也断流时仍须停车；回零豁免只能覆盖暂时缺失的位置。 */
    now_ms+=501;c=ctx(ROBOT_SOURCE_ROS2);assert(Robot_TouchLease(BIT(SCAN),&c)==ROBOT_OK);
    Robot_Task(now_ms);assert(scan_stop_count==1);
    setup(true);calibrate();home_known();c=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_AuxMoveAbsolute(&c,2,100,20)==ROBOT_ACCEPTED);ack_aux(1);
    c=ctx(ROBOT_SOURCE_ROS2);assert(Robot_AuxStop(&c,1,false)==ROBOT_ACCEPTED);
    now_ms++;aux[1].status.position_ms=aux[1].status.motion_ms=aux[1].status.limit_ms=now_ms;
    assert(!aux[0].status.motion_valid);Robot_Task(now_ms);
    assert(stop_calls[1]==0 && aux_leases[1].live);
}
static void test_advance_stop_and_accessory_completion(void)
{
    setup(true);calibrate();home_known();RobotCommandContext c=ctx(ROBOT_SOURCE_ROS2);
    aux[0].status.position_pulse=1490;
    assert(Robot_AuxMoveAbsolute(&c,1,1501,20)==ROBOT_INVALID_ARGUMENT);
    assert(aux_writes[0]==0);
    aux[0].status.position_pulse=500;c=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_AuxMoveAbsolute(&c,1,100,20)==ROBOT_ACCEPTED);ack_aux(0);
    now_ms++;samples();aux[0].status.position_valid=false;Robot_Task(now_ms);
    assert(stop_calls[0]==1 && aux[0].status.position_pulse<calibration[1].maximum_pulse);
    setup(true);c=ctx(ROBOT_SOURCE_ROS2);assert(Robot_ScanEnable(&c,true)==ROBOT_ACCEPTED);
    RobotOperation op;assert(Robot_GetOperation(c.source,c.request_id,&op)==ROBOT_OK && op.state==ROBOT_OP_RUNNING);
    scan.status.command_result=RS485_OK;scan.status.busy=false;Robot_Task(now_ms);
    assert(Robot_GetOperation(c.source,c.request_id,&op)==ROBOT_OK && op.state==ROBOT_OP_SUCCEEDED);
    c=ctx(ROBOT_SOURCE_ROS2);unsigned writes=scan_writes;
    assert(Robot_ScanEnable(&c,false)==ROBOT_ACCEPTED && scan_writes==writes);
    now_ms++;samples();scan.status.stop_result=RS485_OK;scan.status.busy=false;Robot_Task(now_ms);
    assert(scan_writes==writes+1 && scan.command.kind==SCAN_COMMAND_ENABLE && scan.command.value==0);
    assert(Robot_GetOperation(c.source,c.request_id,&op)==ROBOT_OK && op.state==ROBOT_OP_RUNNING);
    scan.status.command_result=RS485_OK;scan.status.busy=false;Robot_Task(now_ms);
    assert(Robot_GetOperation(c.source,c.request_id,&op)==ROBOT_OK && op.state==ROBOT_OP_SUCCEEDED);
    c=ctx(ROBOT_SOURCE_ROS2);assert(Robot_ServoSetAngle(&c,1,60)==ROBOT_OK);
    c=ctx(ROBOT_SOURCE_ROS2);assert(Robot_ServoSetAngle(&c,2,70)==ROBOT_OK);
    c=ctx(ROBOT_SOURCE_ROS2);assert(Robot_ServoStop(&c,1)==ROBOT_OK && servo_status.enabled_mask==2);
    assert(Robot_GetOperation(c.source,c.request_id,&op)==ROBOT_OK && op.state==ROBOT_OP_SUCCEEDED);
    assert(leases[VEHICLE_MODULE_SERVO].live && ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_SERVO)==CONTROL_AUTH_ROS2_ACCESSORY);
    now_ms+=501;RobotServoFeedback f;assert(Robot_GetServoFeedback(2,&f)==ROBOT_STALE_FEEDBACK && f.output_enabled && !f.command_valid);
}
static void test_read_only_chassis_handover(void)
{
    setup(false);
    assert(ControlAuthority_TryAcquireDomain(CONTROL_DOMAIN_CHASSIS,CONTROL_AUTH_REMOTE,now_ms));
    assert(Robot_CheckChassisHandover()==ROBOT_OK);
    assert(ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS)==CONTROL_AUTH_REMOTE);
    motor[1].para.vel=1.0f; assert(Robot_CheckChassisHandover()==ROBOT_BUSY);
    motor[1].para.vel=0; motor[3].ctrl.vel_set=0.1f;
    assert(Robot_CheckChassisHandover()==ROBOT_BUSY);
    motor[3].ctrl.vel_set=0; stopping=BIT(CHASSIS);
    assert(Robot_CheckChassisHandover()==ROBOT_BUSY); stopping=0;
    now_ms+=501; assert(Robot_CheckChassisHandover()==ROBOT_NOT_READY); samples();
    motor[1].para.state=9; assert(Robot_CheckChassisHandover()==ROBOT_SAFETY_LOCKED);
    motor[1].para.state=0;
    RobotSafety_ReportFault(ROBOT_FAULT_REMOTE_TIMEOUT,0,now_ms);
    assert(Robot_CheckChassisHandover()==ROBOT_SAFETY_LOCKED);
    assert(RobotSafety_IsAlarmActive()); /* 只读检查不能清故障。 */
    assert(ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS)==CONTROL_AUTH_REMOTE);
}
/* 普通停车只撤销输出，不能替代 CH11 的安全交还确认。
 * 使用真实 Robot 和仲裁实现，覆盖接管后的清零及随后到达的 ROS 停车帧。 */
static void test_stop_preserves_remote_ownership(void)
{
    setup(false);
    RobotCommandContext c=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_SetChassisTwist(&c,0.1f,0,true)==ROBOT_OK);
    assert(ControlAuthority_TryAcquireDomain(CONTROL_DOMAIN_CHASSIS,CONTROL_AUTH_REMOTE,now_ms));
    c=ctx(ROBOT_SOURCE_REMOTE);
    assert(Robot_Stop(&c,BIT(CHASSIS),false)==ROBOT_ACCEPTED);
    assert(motor[1].ctrl.vel_set==0 && motor[3].ctrl.vel_set==0);
    assert(ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS)==CONTROL_AUTH_REMOTE);
    now_ms++;samples();Robot_Task(now_ms);
    c=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_Stop(&c,BIT(CHASSIS),false)==ROBOT_ACCEPTED);
    assert(ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS)==CONTROL_AUTH_REMOTE);
    now_ms++;samples();Robot_Task(now_ms);
    c=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_SetChassisTwist(&c,0.1f,0,true)==ROBOT_NO_AUTHORITY);
    c=ctx(ROBOT_SOURCE_REMOTE);
    assert(Robot_SetChassisTwist(&c,0.1f,0,true)==ROBOT_OK);

    /* 探头的 ROS 零占空比也走 Robot_Stop，同样不能交还遥控域。 */
    const int16_t duty[2]={500,-500};
    assert(ControlAuthority_TryAcquireDomain(CONTROL_DOMAIN_PROBE,CONTROL_AUTH_REMOTE,now_ms));
    c=ctx(ROBOT_SOURCE_REMOTE);assert(Robot_SetProbeDuty(&c,duty)==ROBOT_OK);
    c=ctx(ROBOT_SOURCE_ROS2);assert(Robot_Stop(&c,BIT(PROBE),false)==ROBOT_OK);
    assert(probe_duty[0]==0 && probe_duty[1]==0);
    assert(ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_PROBE)==CONTROL_AUTH_REMOTE);
    c=ctx(ROBOT_SOURCE_ROS2);assert(Robot_SetProbeDuty(&c,duty)==ROBOT_NO_AUTHORITY);
    c=ctx(ROBOT_SOURCE_REMOTE);assert(Robot_SetProbeDuty(&c,duty)==ROBOT_OK);
    c=ctx(ROBOT_SOURCE_REMOTE);assert(Robot_Stop(&c,BIT(PROBE),false)==ROBOT_OK);
    assert(ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_PROBE)==CONTROL_AUTH_REMOTE);
}

/* 旧 ROS 意图失去权限、或遥控运动意图停止续期，都只能停车，不能暗中交还。 */
static void test_runtime_stop_preserves_remote_ownership(void)
{
    setup(false);
    RobotCommandContext c=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_SetChassisTwist(&c,0.1f,0,true)==ROBOT_OK);
    assert(ControlAuthority_TryAcquireDomain(CONTROL_DOMAIN_CHASSIS,CONTROL_AUTH_REMOTE,now_ms));
    now_ms++;samples();Robot_Task(now_ms);
    assert(motor[1].ctrl.vel_set==0 && motor[3].ctrl.vel_set==0);
    assert(ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS)==CONTROL_AUTH_REMOTE);

    setup(false);c=ctx(ROBOT_SOURCE_REMOTE);
    assert(Robot_SetChassisTwist(&c,0.1f,0,true)==ROBOT_OK);
    now_ms+=501;samples();
    ControlAuthority_TouchDomain(CONTROL_DOMAIN_CHASSIS,CONTROL_AUTH_REMOTE,now_ms);
    Robot_Task(now_ms);
    assert(motor[1].ctrl.vel_set==0 && motor[3].ctrl.vel_set==0);
    assert(ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS)==CONTROL_AUTH_REMOTE);
    now_ms++;samples();Robot_Task(now_ms);
    c=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_CanCommand(&c,VEHICLE_MODULE_CHASSIS)==ROBOT_NO_AUTHORITY);
    /* 只有独立交还路径明确释放后，ROS 才能重新取得控制权。 */
    ControlAuthority_ReleaseAllDomains(CONTROL_AUTH_REMOTE);
    assert(Robot_CanCommand(&c,VEHICLE_MODULE_CHASSIS)==ROBOT_OK);
}

/* 真实Robot+真实PD模块；只有IMU/电机硬件边界由本文件替代。 */
static void imu_sample(float angle,float rate)
{
    imu_online=true;
    imu_feedback.quaternion[0]=cosf(angle*0.5f);
    imu_feedback.quaternion[1]=imu_feedback.quaternion[2]=0;
    imu_feedback.quaternion[3]=sinf(angle*0.5f);
    imu_feedback.gyro_rad_s[2]=rate;
    const unsigned items[2]={IMU_CAN_DATA_QUATERNION,IMU_CAN_DATA_GYRO};
    for (unsigned i=0;i<2U;++i) {
        ImuCan_DataMeta *meta=&imu_feedback.meta[items[i]];
        meta->received=true;meta->received_ms=now_ms;++meta->update_count;
    }
}
static void test_imu_rotation_runtime(void)
{
    setup(false);RobotCommandContext c=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_RotateRelativeDeg(&c,90,0.2f)==ROBOT_STALE_FEEDBACK);
    assert(ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS)==CONTROL_AUTH_NONE);
    imu_sample(0,0);c=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_RotateRelativeDeg(&c,90,0.2f)==ROBOT_ACCEPTED);
    const uint32_t operation_id=c.request_id;
    assert(Robot_RotateRelativeDeg(&c,90,0.2f)==ROBOT_INVALID_ARGUMENT); /* 不重放。 */
    float angle=0,rate=0;
    RobotOperation operation;
    for (unsigned i=0;i<2000U;++i) {
        now_ms+=10U;angle+=rate*0.01f;imu_sample(angle,rate);samples();
        if (i%10U==0) { RobotCommandContext heartbeat=ctx(ROBOT_SOURCE_ROS2);
            assert(Robot_Heartbeat(&heartbeat,BIT(CHASSIS))==ROBOT_OK); }
        Robot_Task(now_ms);
        rate=rotation.omega_rad_s;
        assert(Robot_GetOperation(ROBOT_SOURCE_ROS2,operation_id,&operation)==ROBOT_OK);
        if (operation.state==ROBOT_OP_SUCCEEDED) break;
        assert(operation.state==ROBOT_OP_RUNNING);
        RobotCommandContext zero=ctx(ROBOT_SOURCE_ROS2);const float wheels[4]={0};
        const float before=motor[3].ctrl.vel_set;
        assert(Robot_SetWheelSpeedsLegacy(&zero,wheels,true)==ROBOT_OK);
        assert(motor[3].ctrl.vel_set==before); /* 零轮速既不覆盖旋转，也不取消动作记录。 */
        RobotCommandContext moving=ctx(ROBOT_SOURCE_ROS2);
        assert(Robot_SetChassisTwist(&moving,0.1f,0,true)==ROBOT_BUSY);
    }
    assert(operation.state==ROBOT_OP_SUCCEEDED && fabsf(angle-1.5707963f)<0.02f);
    assert(motor[1].ctrl.vel_set==0 && motor[3].ctrl.vel_set==0);
    /* 普通零轮速持续收到，但没有显式任务心跳，仍必须停止。 */
    setup(false);imu_sample(0,0);c=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_RotateRelativeDeg(&c,-90,0.2f)==ROBOT_ACCEPTED);
    const uint32_t timed_id=c.request_id;
    for (unsigned i=0;i<32U;++i) {
        now_ms+=10;imu_sample(0,0);samples();const float wheels[4]={0};
        RobotCommandContext zero=ctx(ROBOT_SOURCE_ROS2);
        assert(Robot_SetWheelSpeedsLegacy(&zero,wheels,true)==ROBOT_OK);
        Robot_Task(now_ms);
        assert(Robot_GetOperation(ROBOT_SOURCE_ROS2,timed_id,&operation)==ROBOT_OK);
        if (operation.state!=ROBOT_OP_RUNNING) break;
    }
    assert(Robot_GetOperation(ROBOT_SOURCE_ROS2,timed_id,&operation)==ROBOT_OK);
    assert(operation.state==ROBOT_OP_FAILED && motor[3].ctrl.vel_set==0);
    /* CAN重启/失联均不把新参考姿态拼接到旧动作；人工接管取消而非争抢轮速。 */
    setup(false);imu_sample(0,0);c=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_RotateRelativeDeg(&c,90,0.2f)==ROBOT_ACCEPTED);
    ++imu_generation;now_ms+=10;imu_sample(0,0);samples();Robot_Task(now_ms);
    assert(Robot_GetOperation(ROBOT_SOURCE_ROS2,c.request_id,&operation)==ROBOT_OK);
    assert(operation.state==ROBOT_OP_FAILED);
    setup(false);imu_sample(0,0);c=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_RotateRelativeDeg(&c,90,0.2f)==ROBOT_ACCEPTED);
    RobotCommandContext remote=ctx(ROBOT_SOURCE_REMOTE);
    assert(Robot_SetChassisTwist(&remote,0.1f,0,true)==ROBOT_OK);
    assert(Robot_GetOperation(ROBOT_SOURCE_ROS2,c.request_id,&operation)==ROBOT_OK);
    assert(operation.state==ROBOT_OP_CANCELLED && rotation.state==IMU_ROTATION_IDLE);
    setup(false);imu_sample(0,0);c=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_RotateRelativeDeg(&c,90,0.2f)==ROBOT_ACCEPTED);
    RobotCommandContext stop=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_Stop(&stop,BIT(CHASSIS),false)==ROBOT_ACCEPTED);
    assert(Robot_GetOperation(ROBOT_SOURCE_ROS2,c.request_id,&operation)==ROBOT_OK);
    assert(operation.state==ROBOT_OP_CANCELLED && rotation.state==IMU_ROTATION_IDLE);
}

static void test_boot_homing(void)
{
    setup(true); calibrate();
    assert(Robot_StartBootHoming()==ROBOT_UNSUPPORTED);
    setup(true); chassis_model=configuration.chassis.model=VEHICLE_CHASSIS_FOUR_WHEEL;
    assert(Robot_StartBootHoming()==ROBOT_NOT_READY);
    calibrate(); assert(Robot_StartBootHoming()==ROBOT_ACCEPTED);
    assert(Robot_StartBootHoming()==ROBOT_BUSY);
    aux[1].status.position_valid=false;
    Robot_Task(now_ms);
    assert(boot_phase==BOOT_WAIT && !aux_writes[0] && !aux_writes[1]);
    ++now_ms; samples(); Robot_Task(now_ms);
    assert(boot_phase==BOOT_AUX && aux_writes[0]==1 && aux_writes[1]==1 && !scan_writes);
    assert(aux[0].command.speed_raw==3000U && aux[1].command.speed_raw==3000U);
    RobotCommandContext c=ctx(ROBOT_SOURCE_ROS2);
    assert(Robot_ScanHome(&c)==ROBOT_BUSY);
    ack_aux(1); aux[1].status.home_valid=aux[1].status.homed=true;
    ++now_ms; samples(); Robot_Task(now_ms); assert(!scan_writes);
    ack_aux(0); aux[0].status.home_valid=aux[0].status.homed=true;
    ++now_ms; samples(); Robot_Task(now_ms);
    assert(boot_phase==BOOT_SCAN && scan_writes==1 && scan.command.kind==SCAN_COMMAND_HOME);
    scan.status.command_result=RS485_OK; scan.status.busy=false;
    scan.status.homed=scan.status.home_valid=true;
    ++now_ms; samples(); Robot_Task(now_ms);
    assert(boot_phase==BOOT_DONE && !active && !leases[VEHICLE_MODULE_SCAN].live);
    assert(Robot_StartBootHoming()==ROBOT_BUSY);
    for (unsigned failure=0;failure<4;++failure) {
        setup(true); chassis_model=configuration.chassis.model=VEHICLE_CHASSIS_FOUR_WHEEL;
        calibrate(); assert(Robot_StartBootHoming()==ROBOT_ACCEPTED);
        if (failure==0) now_ms+=10001U;
        Robot_Task(now_ms);
        if (failure==1) aux[0].status.command_result=RS485_TIMEOUT;
        if (failure==2) { c=ctx(ROBOT_SOURCE_ROS2); (void)Robot_Stop(&c,BIT(SCAN),false); }
        if (failure==3) { c=ctx(ROBOT_SOURCE_REMOTE); (void)Robot_Stop(&c,BIT(CHASSIS),true); }
        ++now_ms; samples(); Robot_Task(now_ms);
        assert(boot_phase==BOOT_ABORTED && !scan_writes);
        if (failure) assert(stop_calls[0] && stop_calls[1]);
        ++now_ms; samples(); Robot_Task(now_ms); assert(!scan_writes);
    }
}

int main(void)
{
    test_boot_homing();
    test_imu_rotation_runtime();
    test_core();test_fresh_intent_and_heartbeat();test_aux_independent_leases();test_no_fake_completion();test_emergency_and_faults();
    test_home_phase_and_sibling_feedback();test_advance_stop_and_accessory_completion();
    test_read_only_chassis_handover();
    test_stop_preserves_remote_ownership();test_runtime_stop_preserves_remote_ownership();
    puts("Robot runtime: init, feedback, authority, intent, stop, dual-axis, history and recovery PASS");return 0;
}
