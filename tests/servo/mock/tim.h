#ifndef TEST_TIM_H
#define TEST_TIM_H
#include <stdint.h>
#include <string.h>
#include <assert.h>
typedef enum { HAL_OK=0, HAL_ERROR=1, HAL_BUSY=2 } HAL_StatusTypeDef;
typedef struct { uint32_t CR1,CR2,SMCR,DIER,SR,EGR,CCMR1,CCMR2,CCER,CNT,PSC,ARR,RCR,CCR1,CCR3,BDTR; } TIM_TypeDef;
typedef struct { uint32_t Prescaler,CounterMode,Period,ClockDivision,RepetitionCounter,AutoReloadPreload; } TIM_Base_InitTypeDef;
typedef struct { TIM_TypeDef *Instance; TIM_Base_InitTypeDef Init; uint32_t State; } TIM_HandleTypeDef;
typedef struct { uint32_t OCMode,Pulse,OCPolarity,OCNPolarity,OCFastMode,OCIdleState,OCNIdleState; } TIM_OC_InitTypeDef;
typedef struct { uint32_t OffStateRunMode,OffStateIDLEMode,LockLevel,DeadTime,BreakState,BreakPolarity,BreakFilter,Break2State,Break2Polarity,Break2Filter,AutomaticOutput; } TIM_BreakDeadTimeConfigTypeDef;
typedef struct { uint32_t ClockSource; } TIM_ClockConfigTypeDef;
typedef struct { uint32_t MasterOutputTrigger,MasterSlaveMode; } TIM_MasterConfigTypeDef;
typedef struct { uint32_t Pin,Mode,Pull,Speed,Alternate; } GPIO_InitTypeDef;
typedef struct { uint32_t mode[16],level[16]; } GPIO_TypeDef;
typedef struct { uint32_t D2CFGR,CFGR; } RCC_TypeDef;
extern TIM_TypeDef mock_tim1,mock_tim2,mock_tim3;
extern GPIO_TypeDef mock_gpioe,mock_gpioa;
extern RCC_TypeDef mock_rcc;
extern unsigned mock_clock,mock_primask,mock_hal_fail,mock_tick,mock_hclk,mock_pclk;
extern unsigned mock_preload_bypass_mask, mock_preload_zeroed_mask;
extern TIM_HandleTypeDef htim1,htim2,htim3;
#define TIM1 (&mock_tim1)
#define TIM2 (&mock_tim2)
#define TIM3 (&mock_tim3)
#define GPIOE (&mock_gpioe)
#define GPIOA (&mock_gpioa)
#define RCC (&mock_rcc)
#define HAL_TIM_STATE_RESET 0U
#define RCC_D2CFGR_D2PPRE2 (7U<<8)
#define RCC_D2CFGR_D2PPRE2_Pos 8U
#define RCC_CFGR_TIMPRE (1U<<15)
#define TIM_CR1_CEN 1U
#define TIM_CR1_UDIS (1U<<1)
#define TIM_CR1_OPM (1U<<3)
#define TIM_CR1_DIR (1U<<4)
#define TIM_CR1_CMS (3U<<5)
#define TIM_CR1_ARPE (1U<<7)
#define TIM_BDTR_MOE (1U<<15)
#define TIM_CCER_CC1E 1U
#define TIM_CCER_CC3E (1U<<8)
#define TIM_CCMR1_OC1PE (1U<<3)
#define TIM_CCMR2_OC3PE (1U<<3)
#define TIM_EGR_UG 1U
#define TIM_COUNTERMODE_UP 0U
#define TIM_CLOCKDIVISION_DIV1 0U
#define TIM_AUTORELOAD_PRELOAD_ENABLE TIM_CR1_ARPE
#define TIM_AUTORELOAD_PRELOAD_DISABLE 0U
#define TIM_CLOCKSOURCE_INTERNAL 0U
#define TIM_TRGO_RESET 0U
#define TIM_MASTERSLAVEMODE_DISABLE 0U
#define TIM_OCMODE_PWM1 (6U<<4)
#define TIM_OCPOLARITY_HIGH 0U
#define TIM_OCNPOLARITY_HIGH 0U
#define TIM_OCFAST_DISABLE 0U
#define TIM_OCIDLESTATE_RESET 0U
#define TIM_OCNIDLESTATE_RESET 0U
#define TIM_OSSR_ENABLE (1U<<11)
#define TIM_OSSI_ENABLE (1U<<10)
#define TIM_LOCKLEVEL_OFF 0U
#define TIM_BREAK_DISABLE 0U
#define TIM_BREAKPOLARITY_HIGH 0U
#define TIM_BREAK2_DISABLE 0U
#define TIM_BREAK2POLARITY_HIGH 0U
#define TIM_AUTOMATICOUTPUT_DISABLE 0U
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_3 8U
#define GPIO_PIN_0 1U
#define GPIO_PIN_2 4U
#define GPIO_PIN_9 (1U<<9)
#define GPIO_PIN_13 (1U<<13)
#define GPIO_PIN_RESET 0U
#define GPIO_MODE_OUTPUT_PP 1U
#define GPIO_MODE_AF_PP 2U
#define GPIO_PULLDOWN 2U
#define GPIO_NOPULL 0U
#define GPIO_SPEED_FREQ_LOW 0U
#define GPIO_AF1_TIM1 1U
#define GPIO_AF1_TIM2 1U
#define TIM3_IRQn 29U
/* 只追踪单通道停机的预装载旁路顺序，不模拟定时器时序/波形。
 * 清PE前输出必须已切断；恢复PE时有效比较值必须已直接写零。 */
static inline void mock_clear_bit(uint32_t *reg,uint32_t bits) {
    if ((reg==&TIM1->CCMR1 || reg==&TIM1->CCMR2) && (bits&(1U<<3))) {
        unsigned bit=reg==&TIM1->CCMR2?1U:2U;
        assert(mock_primask && !(TIM1->CCER&(bit==1U?TIM_CCER_CC3E:TIM_CCER_CC1E)));
        unsigned pin=bit==1U?13U:9U;
        assert(GPIOE->mode[pin]==GPIO_MODE_OUTPUT_PP && !GPIOE->level[pin]);
        mock_preload_bypass_mask|=bit;
    }
    *reg&=~bits;
}
static inline void mock_set_bit(uint32_t *reg,uint32_t bits) {
    if ((reg==&TIM1->CCMR1 || reg==&TIM1->CCMR2) && (bits&(1U<<3))) {
        unsigned bit=reg==&TIM1->CCMR2?1U:2U;
        assert(mock_preload_bypass_mask&bit);
        assert((bit==1U?TIM1->CCR3:TIM1->CCR1)==0U);
        mock_preload_zeroed_mask|=bit;
    }
    *reg|=bits;
}
#define CLEAR_BIT(r,b) mock_clear_bit(&(r),(b))
#define SET_BIT(r,b) mock_set_bit(&(r),(b))
#define __HAL_RCC_TIM1_IS_CLK_ENABLED() mock_clock
#define __HAL_RCC_TIM1_CLK_ENABLE() (mock_clock=1U)
#define __HAL_RCC_TIM1_CLK_DISABLE() (mock_clock=0U)
#define __HAL_RCC_TIM1_FORCE_RESET() memset(TIM1,0,sizeof(*TIM1))
#define __HAL_RCC_TIM1_RELEASE_RESET() ((void)0)
#define __HAL_RCC_TIM2_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM2_CLK_DISABLE() ((void)0)
#define __HAL_RCC_TIM3_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM3_CLK_DISABLE() ((void)0)
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOE_CLK_ENABLE() ((void)0)
static inline uint32_t __get_PRIMASK(void) { return mock_primask; }
static inline void __disable_irq(void) { mock_primask=1U; }
static inline void __set_PRIMASK(uint32_t v) { mock_primask=v; }
static inline uint32_t HAL_GetTick(void) { return mock_tick; }
static inline uint32_t HAL_RCC_GetHCLKFreq(void) { return mock_hclk; }
static inline uint32_t HAL_RCC_GetPCLK2Freq(void) { return mock_pclk; }
static inline HAL_StatusTypeDef HAL_TIM_PWM_Init(TIM_HandleTypeDef *h) {
    if (mock_hal_fail==1) return HAL_ERROR;
    h->State=1U; h->Instance->PSC=h->Init.Prescaler; h->Instance->ARR=h->Init.Period;
    h->Instance->CR1=h->Init.AutoReloadPreload; return HAL_OK;
}
static inline HAL_StatusTypeDef HAL_TIM_Base_Init(TIM_HandleTypeDef *h) { return HAL_TIM_PWM_Init(h); }
static inline HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *h,TIM_OC_InitTypeDef *c,uint32_t ch) {
    if (mock_hal_fail==2) return HAL_ERROR;
    if (ch==TIM_CHANNEL_1) { h->Instance->CCR1=c->Pulse; h->Instance->CCMR1=c->OCMode|(1U<<3); }
    else { h->Instance->CCR3=c->Pulse; h->Instance->CCMR2=c->OCMode|(1U<<3); }
    return HAL_OK;
}
static inline HAL_StatusTypeDef HAL_TIMEx_ConfigBreakDeadTime(TIM_HandleTypeDef *h,TIM_BreakDeadTimeConfigTypeDef *c) {
    if (mock_hal_fail==3) return HAL_ERROR;
    h->Instance->BDTR=c->OffStateRunMode|c->OffStateIDLEMode; return HAL_OK;
}
static inline HAL_StatusTypeDef HAL_TIM_ConfigClockSource(TIM_HandleTypeDef *h,TIM_ClockConfigTypeDef *c) { (void)h;(void)c; return HAL_OK; }
static inline HAL_StatusTypeDef HAL_TIMEx_MasterConfigSynchronization(TIM_HandleTypeDef *h,TIM_MasterConfigTypeDef *c) { (void)h;(void)c; return HAL_OK; }
static inline void HAL_GPIO_WritePin(GPIO_TypeDef *g,uint16_t pins,uint32_t level) { for (int i=0;i<16;++i) if (pins&(1U<<i)) g->level[i]=level; }
static inline void HAL_GPIO_Init(GPIO_TypeDef *g,GPIO_InitTypeDef *c) { for (int i=0;i<16;++i) if (c->Pin&(1U<<i)) g->mode[i]=c->Mode; }
static inline void HAL_NVIC_SetPriority(unsigned n,unsigned p,unsigned s) {(void)n;(void)p;(void)s;}
static inline void HAL_NVIC_EnableIRQ(unsigned n) {(void)n;}
static inline void HAL_NVIC_DisableIRQ(unsigned n) {(void)n;}
static inline void Error_Handler(void) { assert(0); }
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *h);
uint32_t TIM1_GetKernelClockHz(void);
HAL_StatusTypeDef TIM1_Servo_Init(uint32_t prescaler,uint32_t period);
HAL_StatusTypeDef TIM1_Servo_DeInit(void);
#endif
