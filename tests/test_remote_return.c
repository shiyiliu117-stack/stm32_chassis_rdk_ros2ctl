/** 实际 SBUS CH11 交还函数 + 实际控制权仲裁；只替换硬件/停稳检查边界。 */
#include "../User/communication/remote/sbus_remote.c"
#include <assert.h>
#include <stdio.h>

static uint32_t now_ms;
static unsigned chassis_stops, probe_stops;
static RobotResult handover_result;
static RobotResult clear_fault_result;
uint32_t HAL_GetTick(void) { return now_ms; }
void Motor_Stop(void) { ++chassis_stops; }
void ProbeLiftMotor_StopAll(void) { ++probe_stops; }
int16_t ProbeLiftMotor_GetSignedDuty(ProbeLiftMotor_TypeDef id) { (void)id; return 0; }
RobotResult Robot_CheckChassisHandover(void) { return handover_result; }
RobotResult Robot_ClearFault(const RobotCommandContext *context)
{
    (void)context;
    if (clear_fault_result == ROBOT_OK) RobotSafety_ClearFault();
    return clear_fault_result;
}

static void neutral(void)
{
    for (unsigned i=0; i<SBUS_CHANNEL_NUM; ++i) SBUS_thoroughfare[i]=1500U;
    SBUS_thoroughfare[10]=1000U;
}
static void frame(uint32_t dt, uint16_t ch11)
{
    now_ms+=dt; sbus_last_valid_tick=now_ms; SBUS_thoroughfare[10]=ch11;
    Remote_UpdateReturnConfirmation();
}
static void settle(uint16_t ch11)
{
    for (unsigned i=0; i<31; ++i) frame(20U,ch11);
}
static void setup(void)
{
    now_ms=100U; ControlAuthority_Init(now_ms); RobotSafety_Init(); neutral();
    sbus_remote_online=1U; sbus_rearm_required=0U; Remote_ResetReturnConfirmation();
    sbus_lost_remote_domains=0U; sbus_neutral_frame_count=0U; clear_fault_result=ROBOT_BUSY;
    remote_chassis_return_count=0U; chassis_stops=probe_stops=0U; handover_result=ROBOT_OK;
    assert(ControlAuthority_TryAcquireDomain(CONTROL_DOMAIN_CHASSIS,CONTROL_AUTH_REMOTE,now_ms));
}
static void held(void)
{
    assert(ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS)==CONTROL_AUTH_REMOTE);
    assert(remote_chassis_return_count==0U);
}
static void returned(void)
{
    assert(ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS)==CONTROL_AUTH_NONE);
    assert(remote_chassis_return_count==1U);
}
int main(void)
{
    setup(); settle(1000U); held(); /* 回中多久都不能自行交还。 */
    frame(20U,2000U); returned();
    settle(2000U); assert(remote_chassis_return_count==1U);

    setup(); settle(2000U); held(); /* 开机或接管前已保持高位，不能确认。 */
    frame(20U,1000U); frame(20U,2000U); returned();

    setup(); frame(20U,1000U); frame(20U,2000U); held(); /* 过早拨动立即失效。 */
    settle(2000U); held(); frame(20U,1000U); frame(20U,2000U); returned();

    setup(); settle(1000U); SBUS_thoroughfare[0]=2000U;
    assert(MC6RE_IsTakeoverRequested()); frame(20U,2000U); held();
    neutral(); settle(2000U); held(); frame(20U,1000U); frame(20U,2000U); returned();

    setup(); settle(1000U); handover_result=ROBOT_BUSY; frame(20U,2000U); held();
    handover_result=ROBOT_OK; settle(2000U); held();
    frame(20U,1000U); frame(20U,2000U); returned();

    setup(); settle(1000U); RobotSafety_ReportFault(ROBOT_FAULT_MOTOR_FAULT,1U,now_ms);
    frame(20U,2000U); held(); assert(RobotSafety_IsAlarmActive());
    RobotSafety_Init(); settle(2000U); held(); /* 测试清报警，不可复用失败确认。 */
    frame(20U,1000U); frame(20U,2000U); returned();

    setup(); settle(1000U); frame(201U,2000U); held(); /* 链路断流使低位证据失效。 */
    settle(2000U); held(); frame(20U,1000U); frame(20U,2000U); returned();

    setup(); sbus_rearm_required=1U; settle(1000U); frame(20U,2000U); held();
    sbus_rearm_required=0U; settle(2000U); held();
    frame(20U,1000U); frame(20U,2000U); returned();

    setup(); settle(1000U); sbus_remote_online=0U; frame(20U,2000U); held();
    assert((Remote_GetAuthorityFlags()&3U)==0U);
    sbus_remote_online=1U; settle(2000U); held();
    frame(20U,1000U); frame(20U,2000U); returned();

    setup(); settle(1000U); Remote_ResetReturnConfirmation(); settle(2000U); held();
    frame(20U,1000U); frame(20U,2000U); returned(); /* 坏帧撤销交还证据。 */

    setup(); ControlAuthority_ReleaseAllDomains(CONTROL_AUTH_REMOTE); settle(1000U);
    assert(ControlAuthority_TryAcquireDomain(CONTROL_DOMAIN_CHASSIS,CONTROL_AUTH_REMOTE,now_ms));
    settle(2000U); held(); /* 遥控拥有底盘前的低位不算本次确认。 */
    frame(20U,1000U); frame(20U,2000U); returned();

    setup(); now_ms=UINT32_MAX-300U; settle(1000U); frame(20U,2000U); returned();


    setup(); settle(1000U); Remote_HandleSignalLoss(0U,now_ms);
    assert(remote_chassis_return_count==0U && sbus_lost_remote_domains==1U);
    assert(ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS)==CONTROL_AUTH_NONE);
    neutral(); sbus_remote_online=1U;
    for (unsigned i=0;i<10;++i) { now_ms+=20U; sbus_last_valid_tick=now_ms; Remote_UpdateRearmState(); }
    assert(sbus_rearm_required && RobotSafety_IsAlarmActive());
    clear_fault_result=ROBOT_OK; Remote_UpdateRearmState();
    assert(!sbus_rearm_required && !RobotSafety_IsAlarmActive());
    held(); settle(2000U); held(); /* 链路恢复后保留遥控占用，旧低位无效。 */
    frame(20U,1000U); frame(20U,2000U); returned();

    setup(); ControlAuthority_ReleaseAllDomains(CONTROL_AUTH_REMOTE);
    assert(ControlAuthority_TryAcquireDomain(CONTROL_DOMAIN_CHASSIS,CONTROL_AUTH_ROS2_CHASSIS,now_ms));
    assert(ControlAuthority_TryAcquireDomain(CONTROL_DOMAIN_PROBE,CONTROL_AUTH_REMOTE,now_ms));
    handover_result=ROBOT_NOT_READY; settle(1000U); frame(20U,2000U);
    assert(ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS)==CONTROL_AUTH_ROS2_CHASSIS);
    assert(ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_PROBE)==CONTROL_AUTH_NONE);
    assert(remote_chassis_return_count==0U && chassis_stops==0U && probe_stops>0U);
    puts("SBUS CH11 edge / neutral hold / failed-edge consumption / loss / wrap / domain isolation PASS");
    return 0;
}
