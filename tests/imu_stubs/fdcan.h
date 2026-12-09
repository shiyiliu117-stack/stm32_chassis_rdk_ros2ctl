/* 仅供主机测试的HAL替身；实机编译使用Core/Inc/fdcan.h与原厂HAL。 */
#ifndef TEST_IMU_FDCAN_H
#define TEST_IMU_FDCAN_H
#include <stdbool.h>
#include <stdint.h>

typedef enum {HAL_OK, HAL_ERROR} HAL_StatusTypeDef;
typedef enum {HAL_FDCAN_STATE_RESET, HAL_FDCAN_STATE_READY,
              HAL_FDCAN_STATE_BUSY, HAL_FDCAN_STATE_ERROR} HAL_FDCAN_StateTypeDef;
typedef struct {uint32_t marker;} FDCAN_GlobalTypeDef;
typedef struct {uint32_t CCFG;} TestCcu;
typedef struct {uint32_t marker;} GPIO_TypeDef;
extern FDCAN_GlobalTypeDef test_fdcan1, test_fdcan3;
extern TestCcu test_ccu;
extern GPIO_TypeDef test_gpio_d;
#define FDCAN1 (&test_fdcan1)
#define FDCAN3 (&test_fdcan3)
#define FDCAN_CCU (&test_ccu)
#define GPIOD (&test_gpio_d)
#define FDCANCCU_CCFG_CDIV UINT32_C(0x000F0000)
#define SRAMCAN_BASE UINT32_C(0x4000AC00)
typedef struct {
    uint32_t FrameFormat, Mode, AutoRetransmission, TransmitPause, ProtocolException;
    uint32_t NominalPrescaler, NominalSyncJumpWidth, NominalTimeSeg1, NominalTimeSeg2;
    uint32_t DataPrescaler, DataSyncJumpWidth, DataTimeSeg1, DataTimeSeg2;
    uint32_t MessageRAMOffset, StdFiltersNbr, ExtFiltersNbr;
    uint32_t RxFifo0ElmtsNbr, RxFifo0ElmtSize, RxFifo1ElmtsNbr, RxFifo1ElmtSize;
    uint32_t RxBuffersNbr, RxBufferSize, TxEventsNbr, TxBuffersNbr;
    uint32_t TxFifoQueueElmtsNbr, TxFifoQueueMode, TxElmtSize;
} FDCAN_InitTypeDef;
typedef struct {uint32_t StandardFilterSA, EndAddress;} TestRam;
typedef struct {
    FDCAN_GlobalTypeDef *Instance;
    FDCAN_InitTypeDef Init;
    HAL_FDCAN_StateTypeDef State;
    TestRam msgRam;
    uint32_t ErrorCode;
} FDCAN_HandleTypeDef;
typedef struct {uint32_t IdType, FilterIndex, FilterType, FilterConfig, FilterID1, FilterID2;} FDCAN_FilterTypeDef;
typedef struct {uint32_t Pin, Mode, Pull, Speed, Alternate;} GPIO_InitTypeDef;
extern FDCAN_HandleTypeDef hfdcan1;
extern bool test_clock_enabled;
extern unsigned test_gpio_clock_enables;
#define __HAL_RCC_FDCAN_IS_CLK_ENABLED() (test_clock_enabled)
#define __HAL_RCC_GPIOD_CLK_ENABLE() ((void)++test_gpio_clock_enables)
#define ENABLE 1U
#define DISABLE 0U
#define FDCAN_FRAME_CLASSIC 0U
#define FDCAN_MODE_NORMAL 0U
#define FDCAN_DATA_BYTES_8 4U
#define FDCAN_TX_FIFO_OPERATION 0U
#define FDCAN_STANDARD_ID 0U
#define FDCAN_FILTER_MASK 2U
#define FDCAN_FILTER_TO_RXFIFO0 1U
#define FDCAN_REJECT 2U
#define FDCAN_REJECT_REMOTE 1U
#define FDCAN_RX_FIFO0 0U
#define FDCAN_RX_FIFO_BLOCKING 0U
#define FDCAN_INTERRUPT_LINE0 1U
#define FDCAN_IT_RX_FIFO0_NEW_MESSAGE (1U << 0)
#define FDCAN_IT_RX_FIFO0_FULL (1U << 2)
#define FDCAN_IT_RX_FIFO0_MESSAGE_LOST (1U << 3)
#define FDCAN_IT_ERROR_PASSIVE (1U << 23)
#define FDCAN_IT_ERROR_WARNING (1U << 24)
#define FDCAN_IT_BUS_OFF (1U << 25)
#define FDCAN_IT_ARB_PROTOCOL_ERROR (1U << 27)
#define FDCAN_IT_DATA_PROTOCOL_ERROR (1U << 28)
#define RCC_PERIPHCLK_FDCAN 1U
#define GPIO_PIN_12 (1U << 12)
#define GPIO_PIN_13 (1U << 13)
#define GPIO_MODE_AF_PP 2U
#define GPIO_NOPULL 0U
#define GPIO_SPEED_FREQ_VERY_HIGH 3U
#define GPIO_AF5_FDCAN3 5U
typedef enum {FDCAN3_IT0_IRQn=20, FDCAN3_IT1_IRQn=21} IRQn_Type;

uint32_t HAL_RCCEx_GetPeriphCLKFreq(uint64_t clock);
HAL_FDCAN_StateTypeDef HAL_FDCAN_GetState(const FDCAN_HandleTypeDef *handle);
HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *handle);
HAL_StatusTypeDef HAL_FDCAN_DeInit(FDCAN_HandleTypeDef *handle);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *handle);
HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *handle);
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *handle, const FDCAN_FilterTypeDef *filter);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *handle, uint32_t a, uint32_t b, uint32_t c, uint32_t d);
HAL_StatusTypeDef HAL_FDCAN_ConfigRxFifoOverwrite(FDCAN_HandleTypeDef *handle, uint32_t fifo, uint32_t mode);
HAL_StatusTypeDef HAL_FDCAN_ConfigInterruptLines(FDCAN_HandleTypeDef *handle, uint32_t mask, uint32_t line);
HAL_StatusTypeDef HAL_FDCAN_DeactivateNotification(FDCAN_HandleTypeDef *handle, uint32_t mask);
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *handle, uint32_t mask, uint32_t indexes);
void Test_ClearFdcanFlags(FDCAN_HandleTypeDef *handle, uint32_t flags);
#define __HAL_FDCAN_CLEAR_FLAG(handle, flags) Test_ClearFdcanFlags(handle, flags)
void HAL_GPIO_Init(GPIO_TypeDef *port, const GPIO_InitTypeDef *gpio);
void HAL_GPIO_DeInit(GPIO_TypeDef *port, uint32_t pins);
void HAL_NVIC_DisableIRQ(IRQn_Type irq);
void HAL_NVIC_EnableIRQ(IRQn_Type irq);
void HAL_NVIC_ClearPendingIRQ(IRQn_Type irq);
void HAL_NVIC_SetPriority(IRQn_Type irq, uint32_t priority, uint32_t subpriority);

typedef struct {
    uint32_t Identifier, IdType, RxFrameType, DataLength, FDFormat, BitRateSwitch;
} FDCAN_RxHeaderTypeDef;
#define FDCAN_EXTENDED_ID 1U
#define FDCAN_DATA_FRAME 0U
#define FDCAN_REMOTE_FRAME 1U
#define FDCAN_CLASSIC_CAN 0U
#define FDCAN_FD_CAN 1U
#define FDCAN_BRS_OFF 0U
#define FDCAN_BRS_ON 1U
#define FDCAN_DLC_BYTES_0 0U
#define FDCAN_DLC_BYTES_1 1U
#define FDCAN_DLC_BYTES_2 2U
#define FDCAN_DLC_BYTES_3 3U
#define FDCAN_DLC_BYTES_4 4U
#define FDCAN_DLC_BYTES_5 5U
#define FDCAN_DLC_BYTES_6 6U
#define FDCAN_DLC_BYTES_7 7U
#define FDCAN_DLC_BYTES_8 8U
#define FDCAN_DLC_BYTES_64 15U
#define FDCAN_IT_RAM_ACCESS_FAILURE (1U << 17)
uint32_t Test_GetPrimask(void);
void Test_DisableIrq(void);
void Test_RestorePrimask(uint32_t value);
#define __get_PRIMASK() Test_GetPrimask()
#define __disable_irq() Test_DisableIrq()
#define __set_PRIMASK(value) Test_RestorePrimask(value)
#define __DMB() ((void)0)
void HAL_NVIC_SetPendingIRQ(IRQn_Type irq);
uint32_t HAL_GetTick(void);
uint32_t HAL_FDCAN_GetError(const FDCAN_HandleTypeDef *handle);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *handle, uint32_t fifo);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *handle, uint32_t fifo,
                                        FDCAN_RxHeaderTypeDef *header, uint8_t *data);
void HAL_FDCAN_IRQHandler(FDCAN_HandleTypeDef *handle);
/* 启用通知/NVIC的替身断言调用顺序。仍不提供发送、RCC重配或共享时钟关断API，
 * BSP越界调用时构建必须失败，而不是用空函数掩盖副作用。 */
#endif
