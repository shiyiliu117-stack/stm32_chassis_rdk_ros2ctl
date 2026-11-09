#include "drivers/servo/servo_control.h"

#include "tim.h"
#include <math.h>
#include <stddef.h>

/* 这里只拥有 TIM1；不调用 TIM2、探头电机或全局 HAL 定时器回调。
 * 临界区同时保护 CCR、目标缓存、使能掩码，避免停机与命令相互穿插。
 * 模块内不忙等定时器、不延时，也不在临界区内调用阻塞通信。 */
static ServoControlStatus servo;
static TimerAccessoryTiming timing;
static uint32_t pulse_ticks[2];

static uint32_t Servo_Lock(void)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    return saved;
}

static void Servo_Unlock(uint32_t saved)
{
    __set_PRIMASK(saved);
}

static TimerAccessoryResult Servo_Result(TimerAccessoryResult result)
{
    servo.last_result = result;
    return result;
}

static void Servo_PinMode(uint32_t pins, uint32_t mode)
{
    GPIO_InitTypeDef config = {0};
    __HAL_RCC_GPIOE_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOE, (uint16_t)pins, GPIO_PIN_RESET);
    config.Pin = pins;
    config.Mode = mode;
    config.Pull = GPIO_PULLDOWN;
    config.Speed = GPIO_SPEED_FREQ_LOW;
    config.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOE, &config);
}

static void Servo_StopLocked(void)
{
    /* 不依赖 HAL 句柄状态：故障路径也必须切断 PWM。立即停止可能截短
     * 当前脉冲，属于停止语义；软件不宣称舵机已停止或已到达目标角度。 */
    if (__HAL_RCC_TIM1_IS_CLK_ENABLED()) {
        TIM1->DIER = 0U;
        CLEAR_BIT(TIM1->CR1, TIM_CR1_CEN);
        CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
        TIM1->CCER = 0U;
        TIM1->SR = 0U;
    }
    Servo_PinMode(GPIO_PIN_13 | GPIO_PIN_9, GPIO_MODE_OUTPUT_PP);
    servo.enabled_mask = 0U;
    servo.enabled = 0U;
    servo.applied_pulse_us[0] = 0.0f;
    servo.applied_pulse_us[1] = 0.0f;
}

static TimerAccessoryResult Servo_FaultLocked(TimerAccessoryResult fault)
{
    Servo_StopLocked();
    servo.fault = fault;
    return fault;
}

static TimerAccessoryResult Servo_CheckLocked(void)
{
    uint32_t expected_ccer;
    if (servo.initialized == 0U) {
        return TIMER_ACCESSORY_NOT_INITIALIZED;
    }
    if (servo.fault != TIMER_ACCESSORY_OK) {
        return servo.fault;
    }
    if (TIM1_GetKernelClockHz() != timing.kernel_hz) {
        return Servo_FaultLocked(TIMER_ACCESSORY_CLOCK_ERROR);
    }
    expected_ccer = ((servo.enabled_mask & 1U) ? TIM_CCER_CC3E : 0U) |
                    ((servo.enabled_mask & 2U) ? TIM_CCER_CC1E : 0U);
    if (!__HAL_RCC_TIM1_IS_CLK_ENABLED() || htim1.Instance != TIM1 ||
        TIM1->PSC != timing.prescaler || TIM1->ARR != timing.period ||
        TIM1->DIER != 0U || TIM1->CCER != expected_ccer ||
        (TIM1->CR1 & (TIM_CR1_OPM | TIM_CR1_DIR | TIM_CR1_CMS | TIM_CR1_UDIS)) != 0U ||
        (servo.enabled && ((TIM1->CR1 & TIM_CR1_CEN) == 0U ||
                           (TIM1->BDTR & TIM_BDTR_MOE) == 0U))) {
        return Servo_FaultLocked(TIMER_ACCESSORY_HARDWARE_ERROR);
    }
    return TIMER_ACCESSORY_OK;
}

static float Servo_PulseUs(uint32_t ticks)
{
    return (float)((double)ticks * ((double)timing.prescaler + 1.0) *
                   1000000.0 / timing.kernel_hz);
}

static TimerAccessoryResult Servo_AngleTicks(float degrees, uint32_t *ticks)
{
    if (!isfinite(degrees) || degrees < 0.0f || degrees > 180.0f) {
        return TIMER_ACCESSORY_INVALID_ARGUMENT;
    }
    return TimerAccessories_PulseTicks(&timing,
        SERVO_CONTROL_MIN_PULSE_US + (double)degrees *
        (SERVO_CONTROL_MAX_PULSE_US - SERVO_CONTROL_MIN_PULSE_US) / 180.0, ticks);
}

static TimerAccessoryResult Servo_StartMaskLocked(uint8_t mask)
{
    uint32_t pins = 0U;
    uint32_t ccer = 0U;
    uint8_t added = mask & (uint8_t)~servo.enabled_mask;
    /* 初次起帧时先关输出再 UG，未启用通道的有效 CCR 保持零。
     * 运行中新增通道：UDIS 暂时阻止更新事件装载新 CCR，但不停止计数；
     * 先写预装载、切 AF、启用 CCER，再解除 UDIS。此时该通道的有效
     * CCR 仍为零，直到下次溢出才得到完整请求脉宽，不会先发默认角度，
     * 也不需要重启公共帧或截短另一只舵机正在输出的脉冲。 */
    if (servo.enabled_mask == 0U) {
        CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
        CLEAR_BIT(TIM1->CR1, TIM_CR1_CEN);
        TIM1->CCER = 0U;
        TIM1->CCR3 = (mask & 1U) ? pulse_ticks[0] : 0U;
        TIM1->CCR1 = (mask & 2U) ? pulse_ticks[1] : 0U;
        TIM1->CNT = 0U;
        TIM1->EGR = TIM_EGR_UG;
        TIM1->SR = 0U;
    } else {
        SET_BIT(TIM1->CR1, TIM_CR1_UDIS);
        if ((added & 1U) != 0U) {
            TIM1->CCR3 = pulse_ticks[0];
        }
        if ((added & 2U) != 0U) {
            TIM1->CCR1 = pulse_ticks[1];
        }
    }
    if ((mask & 1U) != 0U) {
        ccer |= TIM_CCER_CC3E;
    }
    if ((mask & 2U) != 0U) {
        ccer |= TIM_CCER_CC1E;
    }
    if ((added & 1U) != 0U) { pins |= GPIO_PIN_13; }
    if ((added & 2U) != 0U) { pins |= GPIO_PIN_9; }
    Servo_PinMode(pins, GPIO_MODE_AF_PP);
    TIM1->CCER = ccer;
    SET_BIT(TIM1->BDTR, TIM_BDTR_MOE);
    CLEAR_BIT(TIM1->CR1, TIM_CR1_UDIS);
    SET_BIT(TIM1->CR1, TIM_CR1_CEN);
    if (TIM1->CCER != ccer || (TIM1->BDTR & TIM_BDTR_MOE) == 0U ||
        (TIM1->CR1 & TIM_CR1_CEN) == 0U) {
        return Servo_FaultLocked(TIMER_ACCESSORY_HARDWARE_ERROR);
    }
    servo.enabled_mask = mask;
    servo.enabled = 1U;
    for (uint32_t i = 0U; i < 2U; ++i) {
        if ((added & (1U << i)) != 0U) {
            servo.applied_pulse_us[i] = Servo_PulseUs(pulse_ticks[i]);
            servo.command_tick_ms[i] = HAL_GetTick();
        }
    }
    return TIMER_ACCESSORY_OK;
}

static TimerAccessoryResult Servo_SetAngleLocked(uint8_t id, float angle, uint8_t enable)
{
    TimerAccessoryResult result;
    uint32_t ticks;
    uint32_t index;
    uint32_t previous_ticks;
    uint8_t bit;
    if (id < 1U || id > 2U || !isfinite(angle) || angle < 0.0f || angle > 180.0f) {
        return TIMER_ACCESSORY_INVALID_ARGUMENT;
    }
    result = Servo_CheckLocked();
    if (result != TIMER_ACCESSORY_OK) {
        return result;
    }
    result = Servo_AngleTicks(angle, &ticks);
    if (result != TIMER_ACCESSORY_OK) {
        return result;
    }
    index = id - 1U;
    bit = (uint8_t)(1U << index);
    previous_ticks = pulse_ticks[index];
    pulse_ticks[index] = ticks;
    if (enable && (servo.enabled_mask & bit) == 0U) {
        result = Servo_StartMaskLocked(servo.enabled_mask | bit);
        if (result != TIMER_ACCESSORY_OK) {
            pulse_ticks[index] = previous_ticks;
            return result;
        }
    } else if ((servo.enabled_mask & bit) != 0U) {
        if (id == 1U) {
            TIM1->CCR3 = ticks;
        } else {
            TIM1->CCR1 = ticks;
        }
        servo.applied_pulse_us[index] = Servo_PulseUs(ticks);
        servo.command_tick_ms[index] = HAL_GetTick();
    }
    /* 仅命令被接受后才更新目标；禁用时暂存不更新时间戳。 */
    servo.target_deg[index] = angle;
    return TIMER_ACCESSORY_OK;
}

TimerAccessoryResult Servo_Control_Init(void)
{
    uint32_t saved = Servo_Lock();
    TimerAccessoryResult result;
    HAL_StatusTypeDef hardware;
    if (servo.initialized) {
        result = Servo_CheckLocked();
    } else {
        result = TimerAccessories_CalculateTiming(TIM1_GetKernelClockHz(),
            SERVO_CONTROL_FREQUENCY_HZ, &timing);
        if (result == TIMER_ACCESSORY_OK) {
            result = Servo_AngleTicks(170.0f, &pulse_ticks[0]);
        }
        if (result == TIMER_ACCESSORY_OK) {
            result = Servo_AngleTicks(80.0f, &pulse_ticks[1]);
        }
        if (result == TIMER_ACCESSORY_OK) {
            hardware = TIM1_Servo_Init(timing.prescaler, timing.period);
            result = (hardware == HAL_OK) ? TIMER_ACCESSORY_OK :
                     (hardware == HAL_BUSY) ? TIMER_ACCESSORY_CONFLICT :
                     TIMER_ACCESSORY_HARDWARE_ERROR;
        }
        if (result == TIMER_ACCESSORY_OK) {
            servo = (ServoControlStatus){0};
            servo.initialized = 1U;
            servo.target_deg[0] = 170.0f;
            servo.target_deg[1] = 80.0f;
            servo.frame_hz = (float)((double)timing.kernel_hz /
                (((double)timing.prescaler + 1.0) * ((double)timing.period + 1.0)));
        } else if (result == TIMER_ACCESSORY_CLOCK_ERROR || result == TIMER_ACCESSORY_HARDWARE_ERROR) {
            servo.fault = result;
        }
    }
    result = Servo_Result(result);
    Servo_Unlock(saved);
    return result;
}

TimerAccessoryResult Servo_Control_SetAngle(uint8_t id, float angle)
{
    uint32_t saved = Servo_Lock();
    TimerAccessoryResult result = Servo_Result(Servo_SetAngleLocked(id, angle, 0U));
    Servo_Unlock(saved);
    return result;
}

TimerAccessoryResult Servo_Control_ApplyAngle(uint8_t id, float angle)
{
    uint32_t saved = Servo_Lock();
    TimerAccessoryResult result = Servo_Result(Servo_SetAngleLocked(id, angle, 1U));
    Servo_Unlock(saved);
    return result;
}

TimerAccessoryResult Servo_Control_Adjust(uint8_t id, float delta)
{
    uint32_t saved = Servo_Lock();
    TimerAccessoryResult result = TIMER_ACCESSORY_INVALID_ARGUMENT;
    if (id >= 1U && id <= 2U && isfinite(delta)) {
        result = Servo_SetAngleLocked(id, servo.target_deg[id - 1U] + delta, 0U);
    }
    result = Servo_Result(result);
    Servo_Unlock(saved);
    return result;
}

TimerAccessoryResult Servo_Control_SetEnabled(uint16_t enabled)
{
    uint32_t saved = Servo_Lock();
    TimerAccessoryResult result;
    if (enabled > 1U) {
        result = TIMER_ACCESSORY_INVALID_ARGUMENT;
    } else if (!servo.initialized) {
        result = TIMER_ACCESSORY_NOT_INITIALIZED;
    } else if (!enabled) {
        Servo_StopLocked(); /* 故障锁存不妨碍停止。 */
        result = TIMER_ACCESSORY_OK;
    } else {
        result = Servo_CheckLocked();
        if (result == TIMER_ACCESSORY_OK && servo.enabled_mask != 3U) {
            result = Servo_StartMaskLocked(3U);
        }
    }
    result = Servo_Result(result);
    Servo_Unlock(saved);
    return result;
}

TimerAccessoryResult Servo_Control_Stop(void)
{
    return Servo_Control_SetEnabled(0U);
}

TimerAccessoryResult Servo_Control_StopChannel(uint8_t id)
{
    uint32_t saved = Servo_Lock();
    TimerAccessoryResult result;
    if (id < 1U || id > 2U) {
        result = TIMER_ACCESSORY_INVALID_ARGUMENT;
    } else if (!servo.initialized) {
        result = TIMER_ACCESSORY_NOT_INITIALIZED;
    } else if ((result = Servo_CheckLocked()) != TIMER_ACCESSORY_OK) {
        /* 锁存故障也重新确保引脚安全，不让停止请求被故障门禁吞掉。
         * 两路共用 TIM1 时钟和时基，异常时不能承诺保留另一通道输出。 */
        Servo_StopLocked();
    } else {
        uint8_t bit = (uint8_t)(1U << (id - 1U));
        if ((servo.enabled_mask & bit) != 0U) {
            if (servo.enabled_mask == bit) {
                Servo_StopLocked();
            } else {
                uint32_t channel = id == 1U ? TIM_CCER_CC3E : TIM_CCER_CC1E;
                CLEAR_BIT(TIM1->CCER, channel);
                Servo_PinMode(id == 1U ? GPIO_PIN_13 : GPIO_PIN_9, GPIO_MODE_OUTPUT_PP);
                /* 只写预装载零值不够：立即重新启用时有效 CCR 仍可能是
                 * 上次角度，产生旧脉冲。关闭本通道输出后暂时取消其预装载，
                 * 将有效比较值直接清零，再恢复预装载。不得发 UG 或重置
                 * CNT/CEN/MOE，否则会截短另一只舵机当前的完整脉冲。
                 * 再次 ApplyAngle 依靠既有 UDIS 流程从下一完整帧启动。 */
                if (id == 1U) {
                    CLEAR_BIT(TIM1->CCMR2, TIM_CCMR2_OC3PE);
                    TIM1->CCR3 = 0U;
                    SET_BIT(TIM1->CCMR2, TIM_CCMR2_OC3PE);
                } else {
                    CLEAR_BIT(TIM1->CCMR1, TIM_CCMR1_OC1PE);
                    TIM1->CCR1 = 0U;
                    SET_BIT(TIM1->CCMR1, TIM_CCMR1_OC1PE);
                }
                servo.enabled_mask &= (uint8_t)~bit;
                servo.applied_pulse_us[id - 1U] = 0.0f;
                if ((id == 1U ? TIM1->CCR3 : TIM1->CCR1) != 0U) {
                    result = Servo_FaultLocked(TIMER_ACCESSORY_HARDWARE_ERROR);
                } else {
                    result = Servo_CheckLocked();
                }
            }
        }
    }
    result = Servo_Result(result);
    Servo_Unlock(saved);
    return result;
}

TimerAccessoryResult Servo_Control_DeInit(void)
{
    uint32_t saved = Servo_Lock();
    TimerAccessoryResult result = TIMER_ACCESSORY_OK;
    if (servo.initialized) {
        Servo_StopLocked();
        if (TIM1_Servo_DeInit() != HAL_OK) {
            result = Servo_FaultLocked(TIMER_ACCESSORY_HARDWARE_ERROR);
        }
    }
    if (result == TIMER_ACCESSORY_OK) {
        servo = (ServoControlStatus){0};
    }
    result = Servo_Result(result);
    Servo_Unlock(saved);
    return result;
}

TimerAccessoryResult Servo_Control_GetStatus(ServoControlStatus *status)
{
    uint32_t saved;
    TimerAccessoryResult result;
    if (status == NULL) {
        return TIMER_ACCESSORY_INVALID_ARGUMENT;
    }
    saved = Servo_Lock();
    *status = servo;
    result = servo.initialized ? TIMER_ACCESSORY_OK : TIMER_ACCESSORY_NOT_INITIALIZED;
    Servo_Unlock(saved);
    return result;
}

TimerAccessoryResult Servo_Control_Task(void)
{
    uint32_t saved = Servo_Lock();
    TimerAccessoryResult result = Servo_Result(Servo_CheckLocked());
    Servo_Unlock(saved);
    return result;
}
