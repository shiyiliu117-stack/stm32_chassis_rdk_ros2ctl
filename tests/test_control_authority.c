/** 无硬件仲裁回归：人工优先、独立租约、回绕、失败无副作用与急停重获。 */
#include "control/control_authority.h"
#include "control/robot_safety_manager.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    ControlAuthority_Init(0U);
    RobotSafety_Init();
    assert(!ControlAuthority_TryAcquireDomain((ControlAuthorityDomain)-1, CONTROL_AUTH_REMOTE, 0));
    assert(!ControlAuthority_TryAcquireDomain(CONTROL_DOMAIN_SCAN, (ControlAuthoritySource)99, 0));
    assert(ControlAuthority_GetDomainOwner((ControlAuthorityDomain)-1) == CONTROL_AUTH_NONE);
    assert(ControlAuthority_TryAcquireDomain(CONTROL_DOMAIN_SCAN, CONTROL_AUTH_ROS2_ACCESSORY, 0));
    assert(ControlAuthority_TryAcquireDomain(CONTROL_DOMAIN_CHASSIS, CONTROL_AUTH_ROS2_CHASSIS, 0));
    assert(ControlAuthority_Update(301) == CONTROL_AUTH_ROS2_CHASSIS);
    assert(ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_SCAN) == CONTROL_AUTH_ROS2_ACCESSORY);
    assert(ControlAuthority_Update(501) == CONTROL_AUTH_ROS2_ACCESSORY);
    assert(ControlAuthority_TryAcquireDomain(CONTROL_DOMAIN_SCAN, CONTROL_AUTH_REMOTE, 600));
    assert(!ControlAuthority_TryAcquireDomain(CONTROL_DOMAIN_SCAN, CONTROL_AUTH_ROS2_ACCESSORY, 600));
    assert(ControlAuthority_TryAcquireDomain(CONTROL_DOMAIN_CHASSIS, CONTROL_AUTH_ROS2_CHASSIS, 600));
    assert(!ControlAuthority_TryAcquireAllDomains(CONTROL_AUTH_ROS2_CHASSIS, 600));
    assert(ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_CHASSIS) == CONTROL_AUTH_ROS2_CHASSIS);
    assert(ControlAuthority_TryAcquireAllDomains(CONTROL_AUTH_REMOTE, 600));
    ControlAuthority_SetEmergency(true, 700);
    assert(!ControlAuthority_TryAcquireDomain(CONTROL_DOMAIN_SERVO, CONTROL_AUTH_REMOTE, 700));
    ControlAuthority_SetEmergency(false, 800);
    assert(ControlAuthority_GetDomainOwner(CONTROL_DOMAIN_SCAN) == CONTROL_AUTH_NONE);
    ControlAuthority_Init(UINT32_MAX - 100U);
    assert(ControlAuthority_TryAcquireDomain(CONTROL_DOMAIN_SERVO, CONTROL_AUTH_ROS2_ACCESSORY, UINT32_MAX - 100U));
    assert(ControlAuthority_Update(100U) == CONTROL_AUTH_NONE);
    assert(ControlAuthority_Update(500U) == CONTROL_AUTH_ROS2_ACCESSORY);
    puts("control_authority: all assertions passed");
    return 0;
}
