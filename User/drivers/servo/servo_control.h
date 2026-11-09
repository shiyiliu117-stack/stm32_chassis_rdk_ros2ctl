#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include "bsp/timer_accessories.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SERVO_CONTROL_CHANNEL_COUNT 2U
#define SERVO_CONTROL_FREQUENCY_HZ 50U
#define SERVO_CONTROL_MIN_PULSE_US 500U
#define SERVO_CONTROL_MAX_PULSE_US 2500U

typedef struct {
    uint8_t initialized;
    uint8_t enabled;           /* 至少一个通道正在输出。 */
    uint8_t enabled_mask;      /* bit0=servo1 PE13/CH3；bit1=servo2 PE9/CH1。 */
    float target_deg[2];       /* 已接受的目标；禁用通道可暂存目标，不表示已输出。 */
    float applied_pulse_us[2]; /* 已下发 PWM 比较值对应脉宽；禁用时为 0。 */
    uint32_t command_tick_ms[2]; /* HAL_GetTick 接受输出命令的时刻，可回绕。 */
    float frame_hz;            /* 由实际时钟、PSC、ARR 算得的配置频率。 */
    TimerAccessoryResult last_result;
    TimerAccessoryResult fault; /* 锁存 CLOCK/HARDWARE 故障；DeInit+Init 后清除。 */
} ServoControlStatus;

/* 硬件固定映射：servo1=TIM1_CH3/PE13，servo2=TIM1_CH1/PE9。
 * TIM2/TB6612 不受影响。TIM1/PE13/PE9 必须由上层独占分配给本模块。
 * 当前不实现虚拟轴；不得同时调用旧虚拟轴或其他 TIM1 驱动。
 * Init 幂等，不启动 PWM；首次仅暂存 170°/80° 默认目标。
 * 普通命令和 Stop 均用短临界区保护，状态读取为一致快照。
 */
TimerAccessoryResult Servo_Control_Init(void);
TimerAccessoryResult Servo_Control_DeInit(void);

/* 仅接受 0/1。1 明确启用两路并应用各自已暂存的目标；0 立即停止两路。
 * 若只控制一只舵机，应使用 ApplyAngle，避免另一只默认目标被输出。 */
TimerAccessoryResult Servo_Control_SetEnabled(uint16_t enabled);
TimerAccessoryResult Servo_Control_Stop(void);

/* 立即停止指定 id=1/2：引脚拉低，保留目标和上次角度命令时间戳。
 * 已停止通道重复调用成功；另一通道的计数帧、比较值和输出保持不变。
 * 最后一路停止时关闭公共计数器。正常停止不清除故障；检测到共享硬件/
 * 时钟故障时，两路均安全拉低，并返回锁存故障（不保证另一通道继续）。
 * 仅撤销 PWM，不代表机械停止/角度到位。无效 id 不改变硬件。
 */
TimerAccessoryResult Servo_Control_StopChannel(uint8_t servo_id);

/* id=1/2，角度必须为有限数且在 [0,180]；错误参数不会改变输出。
 * SetAngle：已启用通道更新预装载 CCR，最迟下个 20ms 帧生效；
 *          未启用通道仅暂存目标，不产生动作。
 * ApplyAngle：先写请求目标再启用指定通道，绝不先输出默认角度。
 * 运行中增加通道也通过 CCR 预装载在下一帧开始输出，不截短另一通道。
 * 首次启动从完整新帧开始；两路停止后再次使能也重新起帧。
 */
TimerAccessoryResult Servo_Control_SetAngle(uint8_t servo_id, float angle_deg);
TimerAccessoryResult Servo_Control_ApplyAngle(uint8_t servo_id, float angle_deg);
TimerAccessoryResult Servo_Control_Adjust(uint8_t servo_id, float delta_deg);

/* 状态、时间戳都只是命令/输出配置，不是传感器采样、实测角度或机械到位。
 * applied_pulse_us 包括等待下一个更新事件的预装载值；无到位判定接口。
 * Task 可在主循环周期调用检测时钟/寄存器被外部修改；发现后停止并锁存故障。
 * 运行期间不得修改 RCC 时钟。检测不是硬件时钟变化的即时保护。
 */
TimerAccessoryResult Servo_Control_GetStatus(ServoControlStatus *status);
TimerAccessoryResult Servo_Control_Task(void);

#ifdef __cplusplus
}
#endif
#endif
