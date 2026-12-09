/** 纯IMU闭环测试：使用简化运动模型，不连接硬件、不发送电机命令。 */
#include "control/imu_rotation.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static ImuCan_Feedback sample(float angle, float rate, uint32_t now, uint32_t count, bool tilted)
{
    ImuCan_Feedback f={0};
    float c=cosf(angle*0.5f),s=sinf(angle*0.5f);
    /* 世界姿态先绕X旋转90度，再绕本体Z旋转；验证竖墙工况不依赖Euler yaw。 */
    f.quaternion[0]=tilted ? c*0.70710678f : c;
    f.quaternion[1]=tilted ? c*0.70710678f : 0.0f;
    f.quaternion[2]=tilted ? -s*0.70710678f : 0.0f;
    f.quaternion[3]=tilted ? s*0.70710678f : s;
    f.gyro_rad_s[2]=rate;
    f.meta[IMU_CAN_DATA_QUATERNION]=(ImuCan_DataMeta){true,now,count};
    f.meta[IMU_CAN_DATA_GYRO]=(ImuCan_DataMeta){true,now,count};
    return f;
}
static void simulate(float degrees,bool tilted,uint32_t start)
{
    ImuRotation r={0};ImuRotationConfig c;ImuRotation_DefaultConfig(&c);
    uint32_t now=start,count=1U;
    ImuCan_Feedback f=sample(0,0,now,count,tilted);
    assert(ImuRotation_Start(&r,&c,&f,now,degrees,0.2f));
    float angle=0,rate=0,old=0;
    for (unsigned i=0;i<20000U && r.state==IMU_ROTATION_RUNNING;++i) {
        now+=10U; angle+=rate*0.01f;
        f=sample(angle,rate,now,++count,tilted);
        if (i%17U==0U) for (unsigned j=0;j<4U;++j) f.quaternion[j]=-f.quaternion[j];
        assert(ImuRotation_Update(&r,&f,now));
        assert(fabsf(r.omega_rad_s)<=0.20001f);
        if (r.state==IMU_ROTATION_RUNNING) assert(fabsf(r.omega_rad_s-old)<=0.00301f);
        rate=r.omega_rad_s;old=rate;
    }
    assert(r.state==IMU_ROTATION_SETTLED);
    assert(fabsf(r.actual_rad-degrees*0.01745329252f)<=c.angle_tolerance_rad);
    assert(r.omega_rad_s==0);
    now+=10U;
    f=sample(angle+(degrees>0 ? -0.03f : 0.03f),0,now,++count,tilted);
    assert(ImuRotation_Update(&r,&f,now));
    assert(r.state==IMU_ROTATION_RUNNING); /* 等轮速停稳期间受扰动，必须重新纠偏。 */
}
int main(void)
{
    simulate(90,false,1000U);simulate(-90,false,1000U);
    simulate(180,true,UINT32_MAX-1000U);simulate(-180,true,0U);
    ImuRotation r={0};ImuRotationConfig c;ImuRotation_DefaultConfig(&c);
    ImuCan_Feedback f=sample(0,0,1000U,1U,false);
    assert(!ImuRotation_Start(&r,&c,&f,1000U,NAN,0.2f));
    assert(!ImuRotation_Start(&r,&c,&f,1000U,90,0.0f));
    assert(ImuRotation_Start(&r,&c,&f,1000U,90,0.2f));
    assert(ImuRotation_Update(&r,&f,1010U));
    assert(!ImuRotation_Update(&r,&f,1101U));assert(r.omega_rad_s==0);
    ImuRotation_Cancel(&r);f=sample(0,0,1000,1,false);
    assert(ImuRotation_Start(&r,&c,&f,1000,90,0.2f));
    f=sample(1.0f,0,1010,2,false);
    assert(!ImuRotation_Update(&r,&f,1010));
    ImuRotation_Cancel(&r);f=sample(0,0,1000,1,false);
    assert(ImuRotation_Start(&r,&c,&f,1000,90,0.2f));
    for (uint32_t now=1010,count=2;now<5000 && r.state==IMU_ROTATION_RUNNING;now+=10,++count) {
        f=sample(0,0,now,count,false);(void)ImuRotation_Update(&r,&f,now);
    }
    assert(r.state==IMU_ROTATION_FAULT && r.omega_rad_s==0);
    ImuRotation_Cancel(&r);f=sample(0,0,1000,1,false);
    assert(ImuRotation_Start(&r,&c,&f,1000,90,0.2f));
    float wrong_angle=0.0f;
    for (uint32_t now=1010,count=2;now<4000 && r.state==IMU_ROTATION_RUNNING;now+=10,++count) {
        const float rate=-r.omega_rad_s;wrong_angle+=rate*0.01f;
        f=sample(wrong_angle,rate,now,count,false);(void)ImuRotation_Update(&r,&f,now);
    }
    assert(r.state==IMU_ROTATION_FAULT && fabsf(wrong_angle)<0.11f && r.omega_rad_s==0);
    puts("IMU rotation: signed 90/180, tilted wall, q/-q, tick wrap, PD limits, stale/jump/stall PASS");
}
