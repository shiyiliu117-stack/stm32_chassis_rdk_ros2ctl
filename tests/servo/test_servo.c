#include "tim.h"
#include "drivers/servo/servo_control.h"
#include <math.h>
#include <stdio.h>
#include <limits.h>
TIM_TypeDef mock_tim1,mock_tim2,mock_tim3;
GPIO_TypeDef mock_gpioe,mock_gpioa;
RCC_TypeDef mock_rcc;
unsigned mock_clock,mock_primask,mock_hal_fail,mock_tick=1234,mock_hclk=240000000,mock_pclk=120000000;
unsigned mock_preload_bypass_mask, mock_preload_zeroed_mask;
static void status(ServoControlStatus *s) { assert(Servo_Control_GetStatus(s)==TIMER_ACCESSORY_OK); }
static void off(void) { assert(!(TIM1->CR1&TIM_CR1_CEN)); assert(!(TIM1->BDTR&TIM_BDTR_MOE)); assert(TIM1->CCER==0); assert(GPIOE->mode[13]==GPIO_MODE_OUTPUT_PP); assert(GPIOE->mode[9]==GPIO_MODE_OUTPUT_PP); assert(!GPIOE->level[9]&&!GPIOE->level[13]); }
static void timing_tests(void) {
    TimerAccessoryTiming t; uint32_t ticks=0;
    const uint32_t clocks[]={1000000,1234567,64000000,239999999,240000000,275000000,480000000,UINT32_MAX};
    assert(TimerAccessories_CalculateTiming(0,50,&t)==TIMER_ACCESSORY_CLOCK_ERROR);
    assert(TimerAccessories_CalculateTiming(1000000,0,&t)==TIMER_ACCESSORY_INVALID_ARGUMENT);
    assert(TimerAccessories_CalculateTiming(1000000,50,NULL)==TIMER_ACCESSORY_INVALID_ARGUMENT);
    assert(TimerAccessories_CalculateTiming(1,UINT32_MAX,&t)==TIMER_ACCESSORY_INVALID_ARGUMENT);
    assert(TimerAccessories_CalculateTiming(UINT32_MAX,1,&t)==TIMER_ACCESSORY_OK);
    for (unsigned i=0;i<sizeof(clocks)/sizeof(*clocks);++i) {
        assert(TimerAccessories_CalculateTiming(clocks[i],50,&t)==TIMER_ACCESSORY_OK);
        double tick_us=1e6*((double)t.prescaler+1)/clocks[i];
        double frame_us=tick_us*((double)t.period+1);
        assert(fabs(frame_us-20000.0)<=tick_us/2+1e-8);
        for (unsigned angle=0;angle<=180;++angle) {
            double pulse=500.0+angle*2000.0/180.0;
            assert(TimerAccessories_PulseTicks(&t,pulse,&ticks)==TIMER_ACCESSORY_OK);
            assert(ticks>0&&ticks<=t.period);
            assert(fabs(ticks*tick_us-pulse)<=tick_us/2+1e-8);
        }
        assert(TimerAccessories_PulseTicks(&t,NAN,&ticks)==TIMER_ACCESSORY_INVALID_ARGUMENT);
        assert(TimerAccessories_PulseTicks(&t,INFINITY,&ticks)==TIMER_ACCESSORY_INVALID_ARGUMENT);
        assert(TimerAccessories_PulseTicks(&t,1e300,&ticks)==TIMER_ACCESSORY_INVALID_ARGUMENT);
        assert(TimerAccessories_PulseTicks(&t,0,&ticks)==TIMER_ACCESSORY_INVALID_ARGUMENT);
        assert(TimerAccessories_PulseTicks(&t,20000,&ticks)==TIMER_ACCESSORY_INVALID_ARGUMENT);
    }
}
static void clock_tests(void) {
    for (unsigned pre=0;pre<2;++pre) for (unsigned enc=0;enc<8;++enc) {
        unsigned div=enc<4?1U:1U<<(enc-3);
        mock_hclk=240000000; mock_pclk=mock_hclk/div;
        RCC->D2CFGR=enc<<8; RCC->CFGR=pre?RCC_CFGR_TIMPRE:0;
        uint32_t expected=pre?(div<=4?mock_hclk:4*mock_pclk):(div==1?mock_pclk:2*mock_pclk);
        assert(TIM1_GetKernelClockHz()==expected);
    }
    RCC->D2CFGR=7U<<8; RCC->CFGR=RCC_CFGR_TIMPRE; mock_pclk=UINT32_MAX;
    assert(TIM1_GetKernelClockHz()==0);
    RCC->D2CFGR=4U<<8; RCC->CFGR=0; mock_hclk=240000000; mock_pclk=120000000;
}
static void channel_stop_tests(void) {
    ServoControlStatus s, prior;
    assert(Servo_Control_Init()==TIMER_ACCESSORY_OK);
    assert(Servo_Control_StopChannel(1)==TIMER_ACCESSORY_OK); off();
    for (uint8_t id=1;id<=2;++id) {
        unsigned index=id-1U, other=1U-index;
        uint32_t kept_channel=id==1?TIM_CCER_CC1E:TIM_CCER_CC3E;
        assert(Servo_Control_ApplyAngle(1,25)==TIMER_ACCESSORY_OK);
        assert(Servo_Control_ApplyAngle(2,155)==TIMER_ACCESSORY_OK);
        status(&prior);
        TIM1->CNT=4321; TIM1->EGR=0; TIM1->SR=7;
        uint32_t kept_ccr=id==1?TIM1->CCR1:TIM1->CCR3;
        uint32_t cr1=TIM1->CR1, bdtr=TIM1->BDTR;
        uint32_t ccmr1=TIM1->CCMR1, ccmr2=TIM1->CCMR2;
        TIM_TypeDef before=*TIM1;
        assert(Servo_Control_StopChannel(0)==TIMER_ACCESSORY_INVALID_ARGUMENT);
        assert(Servo_Control_StopChannel(3)==TIMER_ACCESSORY_INVALID_ARGUMENT);
        assert(Servo_Control_StopChannel(UINT8_MAX)==TIMER_ACCESSORY_INVALID_ARGUMENT);
        assert(memcmp(&before,TIM1,sizeof(before))==0);
        mock_tick++; mock_primask=1;
        assert(Servo_Control_StopChannel(id)==TIMER_ACCESSORY_OK && mock_primask==1);
        mock_primask=0; status(&s);
        assert(s.enabled && s.enabled_mask==(1U<<other) && s.applied_pulse_us[index]==0);
        assert(s.applied_pulse_us[other]==prior.applied_pulse_us[other]);
        assert(!memcmp(s.target_deg,prior.target_deg,sizeof(s.target_deg)));
        assert(!memcmp(s.command_tick_ms,prior.command_tick_ms,sizeof(s.command_tick_ms)));
        assert(TIM1->CCER==kept_channel && (id==1?TIM1->CCR3:TIM1->CCR1)==0);
        assert((id==1?TIM1->CCR1:TIM1->CCR3)==kept_ccr);
        assert(TIM1->CNT==4321 && TIM1->EGR==0 && TIM1->SR==7);
        assert(TIM1->CR1==cr1 && TIM1->BDTR==bdtr);
        assert(TIM1->CCMR1==ccmr1 && TIM1->CCMR2==ccmr2);
        assert(GPIOE->mode[id==1?13:9]==GPIO_MODE_OUTPUT_PP);
        assert(GPIOE->mode[id==1?9:13]==GPIO_MODE_AF_PP);
        assert(mock_preload_zeroed_mask&(1U<<index));
        before=*TIM1;
        assert(Servo_Control_StopChannel(id)==TIMER_ACCESSORY_OK);
        assert(memcmp(&before,TIM1,sizeof(before))==0); /* 重复停止完全幂等。 */
        /* 不推进更新事件，立即重新命令：只预装载新值，不重置另一通道帧。 */
        assert(Servo_Control_ApplyAngle(id,90)==TIMER_ACCESSORY_OK); status(&s);
        assert(s.enabled_mask==3 && fabs(s.applied_pulse_us[index]-1500)<1);
        assert(TIM1->CNT==4321 && TIM1->EGR==0 && (id==1?TIM1->CCR1:TIM1->CCR3)==kept_ccr);
        assert(Servo_Control_StopChannel((uint8_t)(other+1U))==TIMER_ACCESSORY_OK);
        assert(Servo_Control_StopChannel(id)==TIMER_ACCESSORY_OK); off();
    }
    assert(mock_preload_zeroed_mask==3U);
    assert(Servo_Control_ApplyAngle(1,90)==TIMER_ACCESSORY_OK);
    assert(Servo_Control_ApplyAngle(2,90)==TIMER_ACCESSORY_OK);
    mock_pclk=100000000;
    assert(Servo_Control_StopChannel(1)==TIMER_ACCESSORY_CLOCK_ERROR); off();
    mock_pclk=120000000;
    assert(Servo_Control_StopChannel(2)==TIMER_ACCESSORY_CLOCK_ERROR); off();
    status(&s); assert(s.fault==TIMER_ACCESSORY_CLOCK_ERROR);
    assert(Servo_Control_Stop()==TIMER_ACCESSORY_OK); /* 原整组停止兼容故障安全路径。 */
    assert(Servo_Control_DeInit()==TIMER_ACCESSORY_OK);
    assert(Servo_Control_Init()==TIMER_ACCESSORY_OK);
    assert(Servo_Control_SetEnabled(1)==TIMER_ACCESSORY_OK);
    TIM1->ARR++;
    assert(Servo_Control_StopChannel(2)==TIMER_ACCESSORY_HARDWARE_ERROR); off();
    assert(Servo_Control_DeInit()==TIMER_ACCESSORY_OK);
    assert(Servo_Control_Init()==TIMER_ACCESSORY_OK);
    assert(Servo_Control_SetEnabled(1)==TIMER_ACCESSORY_OK);
    mock_clock=0;
    assert(Servo_Control_StopChannel(1)==TIMER_ACCESSORY_HARDWARE_ERROR);
    assert(GPIOE->mode[9]==GPIO_MODE_OUTPUT_PP && GPIOE->mode[13]==GPIO_MODE_OUTPUT_PP);
    assert(!GPIOE->level[9] && !GPIOE->level[13]);
    status(&s); assert(!s.enabled && !s.enabled_mask && s.fault==TIMER_ACCESSORY_HARDWARE_ERROR);
    mock_clock=1;
    assert(Servo_Control_StopChannel(2)==TIMER_ACCESSORY_HARDWARE_ERROR); off();
    assert(Servo_Control_DeInit()==TIMER_ACCESSORY_OK);
}
int main(void) {
    ServoControlStatus s; TIM_TypeDef preserved2,preserved3;
    timing_tests(); clock_tests();
    memset(TIM2,0xa5,sizeof(*TIM2)); memset(TIM3,0x5a,sizeof(*TIM3)); preserved2=*TIM2; preserved3=*TIM3;
    assert(Servo_Control_ApplyAngle(1,90)==TIMER_ACCESSORY_NOT_INITIALIZED);
    assert(Servo_Control_Stop()==TIMER_ACCESSORY_NOT_INITIALIZED);
    assert(Servo_Control_StopChannel(1)==TIMER_ACCESSORY_NOT_INITIALIZED);
    assert(!mock_clock);
    for (mock_hal_fail=1;mock_hal_fail<=3;++mock_hal_fail) {
        assert(Servo_Control_Init()==TIMER_ACCESSORY_HARDWARE_ERROR); off(); assert(!mock_clock);
        assert(Servo_Control_DeInit()==TIMER_ACCESSORY_OK);
    }
    mock_hal_fail=0;
    mock_clock=1; TIM1->CCER=TIM_CCER_CC1E;
    assert(Servo_Control_Init()==TIMER_ACCESSORY_CONFLICT); assert(TIM1->CCER==TIM_CCER_CC1E);
    assert(Servo_Control_DeInit()==TIMER_ACCESSORY_OK); assert(TIM1->CCER==TIM_CCER_CC1E);
    mock_clock=0; memset(TIM1,0,sizeof(*TIM1));
    assert(Servo_Control_Init()==TIMER_ACCESSORY_OK); off(); status(&s);
    assert(s.initialized&&!s.enabled&&!s.enabled_mask&&s.target_deg[0]==170&&s.target_deg[1]==80);
    assert(s.command_tick_ms[0]==0&&s.applied_pulse_us[0]==0);
    assert(Servo_Control_SetAngle(1,35)==TIMER_ACCESSORY_OK); off(); status(&s); assert(s.target_deg[0]==35&&s.command_tick_ms[0]==0);
    assert(Servo_Control_ApplyAngle(1,90)==TIMER_ACCESSORY_OK); status(&s);
    assert(s.enabled&&s.enabled_mask==1&&s.target_deg[0]==90&&s.target_deg[1]==80);
    assert(TIM1->CCER==TIM_CCER_CC3E&&GPIOE->mode[13]==GPIO_MODE_AF_PP&&GPIOE->mode[9]==GPIO_MODE_OUTPUT_PP&&TIM1->CCR1==0);
    assert(fabs(s.applied_pulse_us[0]-1500)<1&&s.applied_pulse_us[1]==0&&s.command_tick_ms[0]==1234);
    uint32_t before=TIM1->CCR3; TIM1->CNT=777;
    assert(Servo_Control_ApplyAngle(0,90)==TIMER_ACCESSORY_INVALID_ARGUMENT);
    assert(Servo_Control_ApplyAngle(3,90)==TIMER_ACCESSORY_INVALID_ARGUMENT);
    assert(Servo_Control_ApplyAngle(1,NAN)==TIMER_ACCESSORY_INVALID_ARGUMENT);
    assert(Servo_Control_SetAngle(1,INFINITY)==TIMER_ACCESSORY_INVALID_ARGUMENT);
    assert(Servo_Control_SetAngle(1,-1)==TIMER_ACCESSORY_INVALID_ARGUMENT);
    assert(Servo_Control_SetAngle(1,181)==TIMER_ACCESSORY_INVALID_ARGUMENT);
    assert(Servo_Control_Adjust(1,INFINITY)==TIMER_ACCESSORY_INVALID_ARGUMENT);
    assert(Servo_Control_Adjust(1,100)==TIMER_ACCESSORY_INVALID_ARGUMENT);
    assert(Servo_Control_SetEnabled(2)==TIMER_ACCESSORY_INVALID_ARGUMENT);
    assert(TIM1->CCR3==before&&TIM1->CNT==777);
    mock_primask=1; assert(Servo_Control_SetAngle(1,0)==TIMER_ACCESSORY_OK); assert(mock_primask==1); mock_primask=0;
    assert(TIM1->CNT==777); status(&s); assert(fabs(s.applied_pulse_us[0]-500)<1);
    assert(Servo_Control_SetAngle(2,180)==TIMER_ACCESSORY_OK); assert(TIM1->CCER==TIM_CCER_CC3E);
    assert(Servo_Control_ApplyAngle(2,180)==TIMER_ACCESSORY_OK); status(&s);
    assert(s.enabled_mask==3&&fabs(s.applied_pulse_us[1]-2500)<1&&TIM1->CNT==777);
    assert((TIM1->CR1&TIM_CR1_UDIS)==0);
    assert(Servo_Control_Init()==TIMER_ACCESSORY_OK); status(&s); assert(s.enabled_mask==3&&s.target_deg[1]==180);
    assert(Servo_Control_Stop()==TIMER_ACCESSORY_OK); off(); status(&s); assert(!s.enabled&&s.applied_pulse_us[0]==0&&s.target_deg[1]==180);
    assert(Servo_Control_SetEnabled(1)==TIMER_ACCESSORY_OK); status(&s); assert(s.enabled_mask==3);
    mock_pclk=100000000; assert(Servo_Control_Task()==TIMER_ACCESSORY_CLOCK_ERROR); off(); status(&s); assert(s.fault==TIMER_ACCESSORY_CLOCK_ERROR);
    mock_pclk=120000000; assert(Servo_Control_ApplyAngle(1,20)==TIMER_ACCESSORY_CLOCK_ERROR); off();
    assert(Servo_Control_Stop()==TIMER_ACCESSORY_OK); assert(Servo_Control_DeInit()==TIMER_ACCESSORY_OK);
    assert(Servo_Control_Init()==TIMER_ACCESSORY_OK); assert(Servo_Control_ApplyAngle(2,70)==TIMER_ACCESSORY_OK);
    TIM1->ARR++; assert(Servo_Control_Task()==TIMER_ACCESSORY_HARDWARE_ERROR); off();
    assert(Servo_Control_DeInit()==TIMER_ACCESSORY_OK);
    assert(Servo_Control_GetStatus(&s)==TIMER_ACCESSORY_NOT_INITIALIZED);
    assert(Servo_Control_GetStatus(NULL)==TIMER_ACCESSORY_INVALID_ARGUMENT);
    channel_stop_tests();
    assert(!memcmp(TIM2,&preserved2,sizeof(*TIM2))&&!memcmp(TIM3,&preserved3,sizeof(*TIM3)));
    puts("PASS: RCC TIMPRE/APB2 matrix; 1448 pulse conversions; lifecycle, partial enable, per-channel stop/restart/preload sequence, numeric rejection, HAL failure cleanup, ownership, faults, TIM2/TIM3 unchanged.");
}
