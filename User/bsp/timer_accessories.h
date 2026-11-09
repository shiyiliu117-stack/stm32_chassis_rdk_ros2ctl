#ifndef TIMER_ACCESSORIES_H
#define TIMER_ACCESSORIES_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 附件接口统一返回值；非法参数不做静默限幅，也不当作硬件故障。 */
typedef enum {
    TIMER_ACCESSORY_OK = 0,
    TIMER_ACCESSORY_INVALID_ARGUMENT,
    TIMER_ACCESSORY_NOT_INITIALIZED,
    TIMER_ACCESSORY_DISABLED,
    TIMER_ACCESSORY_BUSY,
    TIMER_ACCESSORY_CONFLICT,
    TIMER_ACCESSORY_CLOCK_ERROR,
    TIMER_ACCESSORY_HARDWARE_ERROR
} TimerAccessoryResult;

typedef struct {
    uint32_t kernel_hz;
    uint32_t prescaler;       /* 写入 PSC 的值，实际除数为 prescaler + 1。 */
    uint32_t period;          /* 写入 ARR 的值，周期计数为 period + 1。 */
} TimerAccessoryTiming;

/* 纯计算接口，可用于宿主机验证；按真实内核频率选择 16 位 PSC/ARR。
 * 不假设计数频率恰为 1MHz。频率量化到最近可表示的周期。 */
TimerAccessoryResult TimerAccessories_CalculateTiming(uint32_t kernel_hz,
    uint32_t frequency_hz, TimerAccessoryTiming *timing);
TimerAccessoryResult TimerAccessories_PulseTicks(const TimerAccessoryTiming *timing,
    double pulse_us, uint32_t *ticks);

#ifdef __cplusplus
}
#endif
#endif
