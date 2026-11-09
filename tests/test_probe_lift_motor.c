/**
 * @file test_probe_lift_motor.c
 * @brief 编译真实探头驱动和真实引脚定义，检查重复命令、换向和停止行为。
 * @details HAL 仅记录调用序列；不接硬件，不能代替输出波形及实际升降验收。
 */
#include "drivers/probe/probe_lift_motor.h"
#include "tim.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>

GPIO_TypeDef test_probe_gpio_c, test_probe_gpio_e;
TIM_HandleTypeDef htim2 = {.period=999U};
typedef struct {
    char kind;
    void *device;
    uint32_t channel_or_pin, value;
} Event;
static Event events[64];
static unsigned event_count, start_count, fail_start_call;

/** 记录硬件边界调用；同命令测试要求记录数为零。 */
static void record(char kind, void *device, uint32_t channel_or_pin, uint32_t value)
{
    assert(event_count < sizeof(events)/sizeof(events[0]));
    events[event_count++] = (Event){kind,device,channel_or_pin,value};
}

/** 模拟 GPIO 输出锁存，并验证方向写入没有同时置高同一路两根方向脚。 */
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pins, GPIO_PinState state)
{
    assert(port==GPIOC || port==GPIOE);
    record('G',port,pins,(uint32_t)state);
    if (state==GPIO_PIN_SET) port->output|=pins;
    else port->output&=(uint16_t)~pins;
    if (state==GPIO_PIN_SET) {
        uint16_t both=port==GPIOC ? GPIO_PIN_10|GPIO_PIN_11 : GPIO_PIN_0|GPIO_PIN_1;
        assert((port->output&both)!=both);
    }
}

/** 模拟比较寄存器写入；不模拟 CCR 预装载生效时刻。 */
void TestProbe_SetCompare(TIM_HandleTypeDef *timer, uint32_t channel, uint32_t value)
{
    assert(timer==&htim2 && (channel==TIM_CHANNEL_1 || channel==TIM_CHANNEL_3));
    assert(value<=timer->period+1U);
    record('P',timer,channel,value);
    timer->compare[channel]=value;
}

/** 可注入首路或次路启动失败，检查初始化清零与回滚。 */
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
    record('S',timer,channel,0U);
    return ++start_count==fail_start_call ? HAL_ERROR : HAL_OK;
}

/** 记录第二路启动失败时对第一路 PWM 的回滚。 */
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *timer, uint32_t channel)
{
    record('X',timer,channel,0U);
    return HAL_OK;
}

/** 初始化后清空事件，不把初始化动作混进被测命令序列。 */
static void reset(void)
{
    event_count=start_count=fail_start_call=0U;
    assert(ProbeLiftMotor_Init());
    assert(ProbeLiftMotor_GetSignedDuty(probe_motor_1)==0);
    assert(ProbeLiftMotor_GetSignedDuty(probe_motor_2)==0);
    assert(GPIOC->output==0U && GPIOE->output==0U);
    event_count=0U;
}

/** 上电未初始化或编号非法时不得触碰其他通道。 */
static void test_invalid_and_uninitialized(void)
{
    assert(!ProbeLiftMotor_SetSignedDuty(probe_motor_1,500));
    assert(event_count==0U);
    reset();
    assert(!ProbeLiftMotor_Control((ProbeLiftMotor_TypeDef)-1,motor_up,500U));
    assert(!ProbeLiftMotor_SetSignedDuty(probe_motor_count,500));
    assert(ProbeLiftMotor_GetSignedDuty(probe_motor_count)==0);
    assert(event_count==0U);
}

/** 两台电机、正反两向的相同命令都不得产生 PWM/方向脚重写。 */
static void test_repeated_commands_do_not_interrupt_output(void)
{
    for (unsigned id=0U; id<probe_motor_count; ++id) {
        for (int sign=-1; sign<=1; sign+=2) {
            reset();
            assert(ProbeLiftMotor_SetSignedDuty((ProbeLiftMotor_TypeDef)id,(int16_t)(sign*500)));
            event_count=0U;
            for (unsigned i=0U; i<1000U; ++i) {
                assert(ProbeLiftMotor_SetSignedDuty((ProbeLiftMotor_TypeDef)id,(int16_t)(sign*500)));
                assert(event_count==0U);
            }
            assert(event_count==0U);
            assert(ProbeLiftMotor_GetSignedDuty((ProbeLiftMotor_TypeDef)id)==sign*500);
            assert(htim2.compare[id==0U ? TIM_CHANNEL_3 : TIM_CHANNEL_1]==500U);
        }
    }
}

/** 同向占空比变化只写一次本通道 CCR，不拉低方向脚，也不写零速。 */
static void test_same_direction_only_updates_pwm(void)
{
    for (unsigned id=0U; id<probe_motor_count; ++id) {
        for (int sign=-1; sign<=1; sign+=2) {
            reset();
            assert(ProbeLiftMotor_SetSignedDuty((ProbeLiftMotor_TypeDef)id,(int16_t)(sign*500)));
            uint16_t old_c=GPIOC->output, old_e=GPIOE->output;
            event_count=0U;
            assert(ProbeLiftMotor_SetSignedDuty((ProbeLiftMotor_TypeDef)id,(int16_t)(sign*650)));
            assert(event_count==1U && events[0].kind=='P' && events[0].value==650U);
            assert(events[0].channel_or_pin==(id==0U ? TIM_CHANNEL_3 : TIM_CHANNEL_1));
            assert(GPIOC->output==old_c && GPIOE->output==old_e);
        }
    }
}

/** 检查启动/换向的撤销输出顺序、引脚映射，以及另一台电机不受影响。 */
static void test_direction_change_and_independent_channels(void)
{
    reset();
    assert(ProbeLiftMotor_SetSignedDuty(probe_motor_1,500));
    assert(GPIOC->output==GPIO_PIN_11 && htim2.compare[TIM_CHANNEL_3]==500U);
    assert(ProbeLiftMotor_SetSignedDuty(probe_motor_2,-600));
    assert(GPIOE->output==GPIO_PIN_0 && htim2.compare[TIM_CHANNEL_1]==600U);
    event_count=0U;
    assert(ProbeLiftMotor_SetSignedDuty(probe_motor_1,-400));
    assert(event_count==5U);
    assert(events[0].kind=='P' && events[0].value==0U);
    assert(events[1].kind=='G' && events[1].channel_or_pin==GPIO_PIN_11 && events[1].value==GPIO_PIN_RESET);
    assert(events[2].kind=='G' && events[2].channel_or_pin==GPIO_PIN_10 && events[2].value==GPIO_PIN_RESET);
    assert(events[3].kind=='G' && events[3].channel_or_pin==GPIO_PIN_10 && events[3].value==GPIO_PIN_SET);
    assert(events[4].kind=='P' && events[4].value==400U);
    assert(GPIOC->output==GPIO_PIN_10);
    assert(GPIOE->output==GPIO_PIN_0 && htim2.compare[TIM_CHANNEL_1]==600U);
    event_count=0U;
    assert(ProbeLiftMotor_SetSignedDuty(probe_motor_2,700));
    assert(event_count==5U && events[3].channel_or_pin==GPIO_PIN_1);
    assert(GPIOE->output==GPIO_PIN_1 && GPIOC->output==GPIO_PIN_10);
    assert(htim2.compare[TIM_CHANNEL_1]==700U && htim2.compare[TIM_CHANNEL_3]==400U);
}

/** 停止必须强制清零，不能因缓存已是零而跳过真实撤销输出。 */
static void test_stops_always_force_output_off(void)
{
    reset();
    assert(ProbeLiftMotor_SetSignedDuty(probe_motor_1,500));
    assert(ProbeLiftMotor_SetSignedDuty(probe_motor_2,-500));
    event_count=0U;
    ProbeLiftMotor_Stop(probe_motor_1);
    assert(event_count==3U && GPIOC->output==0U && htim2.compare[TIM_CHANNEL_3]==0U);
    assert(GPIOE->output==GPIO_PIN_0 && htim2.compare[TIM_CHANNEL_1]==500U);
    /* 模拟外部异常改变寄存器，缓存为零时也必须执行停车。 */
    GPIOC->output=GPIO_PIN_11;
    htim2.compare[TIM_CHANNEL_3]=500U;
    event_count=0U;
    ProbeLiftMotor_Stop(probe_motor_1);
    assert(event_count==3U && GPIOC->output==0U && htim2.compare[TIM_CHANNEL_3]==0U);
    event_count=0U;
    ProbeLiftMotor_StopAll();
    assert(event_count==6U && GPIOC->output==0U && GPIOE->output==0U);
    assert(htim2.compare[TIM_CHANNEL_1]==0U && htim2.compare[TIM_CHANNEL_3]==0U);
}

/** 保持千分比限幅；非法方向撤销输出并返回失败。 */
static void test_limits_zero_and_invalid_direction(void)
{
    reset();
    assert(ProbeLiftMotor_Control(probe_motor_1,motor_up,UINT16_MAX));
    assert(htim2.compare[TIM_CHANNEL_3]==1000U && ProbeLiftMotor_GetSignedDuty(probe_motor_1)==1000);
    assert(ProbeLiftMotor_SetSignedDuty(probe_motor_1,INT16_MIN));
    assert(htim2.compare[TIM_CHANNEL_3]==1000U && ProbeLiftMotor_GetSignedDuty(probe_motor_1)==-1000);
    assert(ProbeLiftMotor_Control(probe_motor_1,motor_up,0U));
    assert(GPIOC->output==0U && ProbeLiftMotor_GetSignedDuty(probe_motor_1)==0);
    assert(ProbeLiftMotor_Control(probe_motor_1,motor_down,400U));
    assert(!ProbeLiftMotor_Control(probe_motor_1,(ProbeLiftMotor_Direction_TypeDef)99,400U));
    assert(GPIOC->output==0U && htim2.compare[TIM_CHANNEL_3]==0U);
    assert(ProbeLiftMotor_GetSignedDuty(probe_motor_1)==0);
}

/** 重新初始化失败时，返回的施加命令也不能保留故障前的旧值。 */
static void test_initialization_failure_is_safe(void)
{
    for (unsigned failed=1U; failed<=2U; ++failed) {
        reset();
        assert(ProbeLiftMotor_SetSignedDuty(probe_motor_1,500));
        event_count=start_count=0U;
        fail_start_call=failed;
        assert(!ProbeLiftMotor_Init());
        assert(GPIOC->output==0U && GPIOE->output==0U);
        assert(htim2.compare[TIM_CHANNEL_1]==0U && htim2.compare[TIM_CHANNEL_3]==0U);
        assert(ProbeLiftMotor_GetSignedDuty(probe_motor_1)==0);
        assert(!ProbeLiftMotor_SetSignedDuty(probe_motor_1,500));
        if (failed==2U) assert(events[event_count-1U].kind=='X');
    }
}

int main(void)
{
    test_invalid_and_uninitialized();
    test_repeated_commands_do_not_interrupt_output();
    test_same_direction_only_updates_pwm();
    test_direction_change_and_independent_channels();
    test_stops_always_force_output_off();
    test_limits_zero_and_invalid_direction();
    test_initialization_failure_is_safe();
    puts("Probe PWM: repeated commands, both directions, speed update, stop, isolation and failure cleanup PASS");
    return 0;
}
