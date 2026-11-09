#include "bsp/timer_accessories.h"

#include <math.h>
#include <stddef.h>

TimerAccessoryResult TimerAccessories_CalculateTiming(uint32_t kernel_hz,
    uint32_t frequency_hz, TimerAccessoryTiming *timing)
{
    uint64_t denominator;
    uint64_t divisor;
    uint64_t counts;
    if (timing == NULL || frequency_hz == 0U) {
        return TIMER_ACCESSORY_INVALID_ARGUMENT;
    }
    if (kernel_hz == 0U) {
        return TIMER_ACCESSORY_CLOCK_ERROR;
    }
    /* 先确保 ARR 可表示；64 位中间量防止高频参数乘法溢出。 */
    denominator = (uint64_t)frequency_hz * 65536U;
    divisor = ((uint64_t)kernel_hz + denominator - 1U) / denominator;
    if (divisor == 0U || divisor > 65536U) {
        return TIMER_ACCESSORY_INVALID_ARGUMENT;
    }
    denominator = divisor * frequency_hz;
    counts = ((uint64_t)kernel_hz + denominator / 2U) / denominator;
    if (counts < 2U || counts > 65536U) {
        return TIMER_ACCESSORY_INVALID_ARGUMENT;
    }
    timing->kernel_hz = kernel_hz;
    timing->prescaler = (uint32_t)divisor - 1U;
    timing->period = (uint32_t)counts - 1U;
    return TIMER_ACCESSORY_OK;
}

TimerAccessoryResult TimerAccessories_PulseTicks(const TimerAccessoryTiming *timing,
    double pulse_us, uint32_t *ticks)
{
    double counts;
    if (timing == NULL || ticks == NULL || !isfinite(pulse_us) || pulse_us <= 0.0 ||
        timing->kernel_hz == 0U || timing->prescaler > 65535U ||
        timing->period == 0U || timing->period > 65535U) {
        return TIMER_ACCESSORY_INVALID_ARGUMENT;
    }
    counts = pulse_us * (double)timing->kernel_hz /
        (1000000.0 * ((double)timing->prescaler + 1.0));
    /* 在转换整数前验证范围；拒绝 NaN/Inf、零脉宽及占满整个周期。 */
    if (!isfinite(counts) || counts < 0.5 || counts + 0.5 >= (double)timing->period + 1.0) {
        return TIMER_ACCESSORY_INVALID_ARGUMENT;
    }
    *ticks = (uint32_t)(counts + 0.5);
    return TIMER_ACCESSORY_OK;
}
