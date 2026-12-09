/** @file test_bsp_imu_can.c
 * @brief 链接真实BSP的无硬件测试；每个场景独立进程，隔离模块静态生命周期。
 * 所有有副作用的替身均断言仅操作FDCAN3/PD12/PD13，不能写入CAN1或发送帧。
 */
#include "bsp/bsp_imu_can.h"
#include "app/imu_service.h"
#include <math.h>
#include "fdcan.h"
#include <assert.h>
#include <stdlib.h>
#include <string.h>

FDCAN_GlobalTypeDef test_fdcan1, test_fdcan3;
TestCcu test_ccu;
GPIO_TypeDef test_gpio_d;
FDCAN_HandleTypeDef hfdcan1;
bool test_clock_enabled = true;
unsigned test_gpio_clock_enables;
static uint32_t frequency = 80000000U;
static const char *failure = "";
static unsigned filter_failure_index;
static unsigned init_calls, start_calls, stop_calls, deinit_calls, gpio_calls, gpio_deinit_calls;
static unsigned disable_calls, filter_calls, enable_calls, activate_calls;
static bool notifications_active, irq0_enabled, inject_on_start, fault_on_enable;
static void inject_frame(unsigned value);
static FDCAN_HandleTypeDef *owned;
static FDCAN_FilterTypeDef filters[8];

static bool fails(const char *stage) { return strcmp(failure, stage) == 0; }
static void only_imu(const FDCAN_HandleTypeDef *h) { assert(h != &hfdcan1 && h->Instance == FDCAN3); }
uint32_t HAL_RCCEx_GetPeriphCLKFreq(uint64_t clock) { assert(clock == RCC_PERIPHCLK_FDCAN); return frequency; }
HAL_FDCAN_StateTypeDef HAL_FDCAN_GetState(const FDCAN_HandleTypeDef *h) { return h->State; }
HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *h)
{
    only_imu(h); owned=h; ++init_calls;
    if (fails("init")) { h->State=HAL_FDCAN_STATE_ERROR; return HAL_ERROR; }
    h->State=HAL_FDCAN_STATE_READY;
    h->msgRam.StandardFilterSA=SRAMCAN_BASE+h->Init.MessageRAMOffset*4U;
    h->msgRam.EndAddress=SRAMCAN_BASE+648U*4U;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_DeInit(FDCAN_HandleTypeDef *h)
{ only_imu(h); ++deinit_calls; h->State=HAL_FDCAN_STATE_RESET; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h)
{
    only_imu(h); ++start_calls; assert(h->State==HAL_FDCAN_STATE_READY);
    if (fails("start")) return HAL_ERROR;
    h->State=HAL_FDCAN_STATE_BUSY;
    if (inject_on_start) { inject_frame(3000U); inject_on_start=false; }
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *h)
{
    only_imu(h); ++stop_calls; assert(h->State==HAL_FDCAN_STATE_BUSY);
    if (fails("stop")) { h->State=HAL_FDCAN_STATE_ERROR; return HAL_ERROR; }
    h->State=HAL_FDCAN_STATE_READY; return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, const FDCAN_FilterTypeDef *f)
{
    only_imu(h); ++filter_calls; assert(f->FilterIndex<8U); filters[f->FilterIndex]=*f;
    return fails("filter") && f->FilterIndex==filter_failure_index ? HAL_ERROR : HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h,uint32_t a,uint32_t b,uint32_t c,uint32_t d)
{ only_imu(h); assert(a==FDCAN_REJECT && b==FDCAN_REJECT && c==FDCAN_REJECT_REMOTE && d==FDCAN_REJECT_REMOTE); return fails("global")?HAL_ERROR:HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigRxFifoOverwrite(FDCAN_HandleTypeDef *h,uint32_t fifo,uint32_t mode)
{ only_imu(h); assert(fifo==FDCAN_RX_FIFO0 && mode==FDCAN_RX_FIFO_BLOCKING); return fails("fifo")?HAL_ERROR:HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigInterruptLines(FDCAN_HandleTypeDef *h,uint32_t mask,uint32_t line)
{ only_imu(h); assert(mask!=0U && line==FDCAN_INTERRUPT_LINE0); return fails("route")?HAL_ERROR:HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_DeactivateNotification(FDCAN_HandleTypeDef *h,uint32_t mask)
{
    only_imu(h); assert(mask!=0U);
    if (fails("notification")) return HAL_ERROR;
    notifications_active=false; return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h,uint32_t mask,uint32_t indexes)
{
    only_imu(h); ++activate_calls;
    assert(h->State==HAL_FDCAN_STATE_BUSY && mask!=0U && indexes==0U && !irq0_enabled);
    if (fails("activate")) return HAL_ERROR;
    notifications_active=true; return HAL_OK;
}
void HAL_GPIO_Init(GPIO_TypeDef *port,const GPIO_InitTypeDef *g)
{
    assert(port==GPIOD && g->Pin==(GPIO_PIN_12|GPIO_PIN_13)); ++gpio_calls;
    assert(g->Mode==GPIO_MODE_AF_PP && g->Pull==GPIO_NOPULL && g->Alternate==GPIO_AF5_FDCAN3);
    assert(g->Speed==GPIO_SPEED_FREQ_VERY_HIGH);
}
void HAL_GPIO_DeInit(GPIO_TypeDef *port,uint32_t pins)
{ assert(port==GPIOD && pins==(GPIO_PIN_12|GPIO_PIN_13)); ++gpio_deinit_calls; }
static void only_imu_irq(IRQn_Type irq) { assert(irq==FDCAN3_IT0_IRQn || irq==FDCAN3_IT1_IRQn); }
void HAL_NVIC_DisableIRQ(IRQn_Type irq)
{ only_imu_irq(irq); ++disable_calls; if (irq==FDCAN3_IT0_IRQn) irq0_enabled=false; }
void HAL_NVIC_EnableIRQ(IRQn_Type irq)
{
    assert(irq==FDCAN3_IT0_IRQn && notifications_active && owned->State==HAL_FDCAN_STATE_BUSY);
    ++enable_calls; irq0_enabled=true;
    if (fault_on_enable) BspImuCan_OnErrorStatus(FDCAN_IT_BUS_OFF);
}
void HAL_NVIC_ClearPendingIRQ(IRQn_Type irq) { only_imu_irq(irq); }
void HAL_NVIC_SetPriority(IRQn_Type irq,uint32_t priority,uint32_t sub)
{ only_imu_irq(irq); assert(priority==3U && sub==0U); }

static void valid_can1(void)
{
    hfdcan1.Instance=FDCAN1;
    hfdcan1.State=HAL_FDCAN_STATE_BUSY;
    hfdcan1.msgRam.StandardFilterSA=SRAMCAN_BASE;
    hfdcan1.msgRam.EndAddress=SRAMCAN_BASE+200U*4U;
}

static void check_config(void)
{
    assert(owned && owned->State==HAL_FDCAN_STATE_READY);
    assert(start_calls==0U);
    FDCAN_InitTypeDef *c=&owned->Init;
    assert(c->FrameFormat==FDCAN_FRAME_CLASSIC && c->Mode==FDCAN_MODE_NORMAL);
    assert(80000000U/(c->NominalPrescaler*(1U+c->NominalTimeSeg1+c->NominalTimeSeg2))==1000000U);
    assert(c->NominalSyncJumpWidth<=c->NominalTimeSeg2);
    assert(c->MessageRAMOffset==512U && c->StdFiltersNbr==8U && c->ExtFiltersNbr==0U);
    assert(c->RxFifo0ElmtsNbr==32U && c->RxFifo0ElmtSize==4U && c->RxFifo1ElmtsNbr==0U);
    assert(c->RxBuffersNbr==0U && c->TxBuffersNbr==0U && c->TxFifoQueueElmtsNbr==0U && c->TxEventsNbr==0U);
    const uint32_t ids[]={0x305U,0x306U,0x290U,0x289U,0x304U,0x288U,0x307U,0x256U};
    for (unsigned i=0;i<8U;++i) {
        assert(filters[i].FilterID1==ids[i] && filters[i].FilterID2==0x7FFU);
        assert(filters[i].IdType==FDCAN_STANDARD_ID && filters[i].FilterType==FDCAN_FILTER_MASK);
        assert(filters[i].FilterConfig==FDCAN_FILTER_TO_RXFIFO0);
    }
}

static void preconditions(void)
{
    assert(BspImuCan_Stop()); assert(!BspImuCan_Start());
    hfdcan1.Instance=NULL; assert(!BspImuCan_Init()); valid_can1();
    hfdcan1.State=HAL_FDCAN_STATE_RESET; assert(!BspImuCan_Init()); valid_can1();
    test_clock_enabled=false; assert(!BspImuCan_Init()); test_clock_enabled=true;
    frequency=79000000U; assert(!BspImuCan_Init()); frequency=80000000U;
    test_ccu.CCFG=FDCANCCU_CCFG_CDIV; assert(!BspImuCan_Init()); test_ccu.CCFG=0U;
    hfdcan1.msgRam.StandardFilterSA=SRAMCAN_BASE-4U; assert(!BspImuCan_Init()); valid_can1();
    hfdcan1.msgRam.EndAddress=SRAMCAN_BASE; assert(!BspImuCan_Init()); valid_can1();
    hfdcan1.msgRam.EndAddress=SRAMCAN_BASE+10244U; assert(!BspImuCan_Init()); valid_can1();
    hfdcan1.msgRam.EndAddress=SRAMCAN_BASE+201U; assert(!BspImuCan_Init()); valid_can1();
    hfdcan1.msgRam.EndAddress=SRAMCAN_BASE+513U*4U; assert(!BspImuCan_Init()); valid_can1();
    assert(init_calls==0U && gpio_calls==0U && disable_calls==0U && test_gpio_clock_enables==0U);
    /* CAN1结束恰好等于本路起点，不算重叠。 */
    hfdcan1.msgRam.EndAddress=SRAMCAN_BASE+512U*4U;
    assert(BspImuCan_Init()); check_config();
    assert(BspImuCan_Stop());
}

static void lifecycle(void)
{
    assert(BspImuCan_Init()); check_config();
    assert(BspImuCan_Init()); assert(init_calls==1U && gpio_calls==1U);
    assert(BspImuCan_Start()); assert(BspImuCan_Start()); assert(start_calls==1U);
    unsigned before_disable=disable_calls;
    assert(!BspImuCan_Init()); assert(init_calls==1U && disable_calls==before_disable);
    assert(BspImuCan_Stop()); assert(stop_calls==1U && owned->State==HAL_FDCAN_STATE_READY);
    assert(BspImuCan_Stop()); assert(stop_calls==1U);
}

static void failed_configuration(const char *stage)
{
    failure=stage;
    assert(!BspImuCan_Init());
    assert(deinit_calls==1U && gpio_deinit_calls==1U);
    assert(!BspImuCan_Start()); assert(BspImuCan_Stop()); assert(start_calls==0U);
    failure="";
    assert(BspImuCan_Init()); check_config();
    assert(BspImuCan_Stop());
}

static void start_stop_failures(void)
{
    assert(BspImuCan_Init());
    failure="start"; assert(!BspImuCan_Start());
    assert(!irq0_enabled && !notifications_active && !BspImuCan_Start());
    failure=""; assert(BspImuCan_Stop()); assert(BspImuCan_Init()); assert(BspImuCan_Start());
    unsigned stops=stop_calls;
    failure="notification"; assert(!BspImuCan_Stop());
    assert(stop_calls==stops+1U && owned->State==HAL_FDCAN_STATE_READY && !irq0_enabled);
    failure=""; assert(BspImuCan_Stop()); assert(BspImuCan_Start());
    failure="stop"; assert(!BspImuCan_Stop()); assert(owned->State==HAL_FDCAN_STATE_ERROR);
    assert(!BspImuCan_Start());
    unsigned deinits=deinit_calls;
    failure=""; assert(BspImuCan_Init()); assert(deinit_calls==deinits+1U);
    assert(BspImuCan_Start()); assert(BspImuCan_Stop());
}

static void changed_resources(void)
{
    assert(BspImuCan_Init());
    hfdcan1.msgRam.EndAddress=SRAMCAN_BASE+513U*4U; assert(!BspImuCan_Start()); valid_can1();
    frequency=40000000U; assert(!BspImuCan_Start()); frequency=80000000U;
    test_clock_enabled=false; assert(!BspImuCan_Start()); assert(!BspImuCan_Stop()); test_clock_enabled=true;
    assert(start_calls==0U);
    assert(BspImuCan_Start()); assert(BspImuCan_Stop());
}

static void rx_order_and_timestamp(void);
static void rx_budget_overflow_and_wrap(void);
static void rx_invalid_frames_and_lengths(void);
static void rx_read_failure_and_recovery(void);
static void rx_error_status_and_hal_errors(void);
static void rx_critical_sections_and_stop_preservation(void);
static void rx_service_pipeline(void);
static void startup_without_imu(void);
static void startup_residuals_and_generation(void);
static void startup_failure_cases(const char *scenario);

int main(int argc,char **argv)
{
    assert(argc==2); valid_can1();
    FDCAN_HandleTypeDef before=hfdcan1;
    if (strcmp(argv[1],"preconditions")==0) preconditions();
    else if (strcmp(argv[1],"lifecycle")==0) lifecycle();
    else if (strcmp(argv[1],"failures")==0) start_stop_failures();
    else if (strcmp(argv[1],"changed")==0) changed_resources();
    else if (strcmp(argv[1],"rx_order")==0) rx_order_and_timestamp();
    else if (strcmp(argv[1],"rx_budget")==0) rx_budget_overflow_and_wrap();
    else if (strcmp(argv[1],"rx_invalid")==0) rx_invalid_frames_and_lengths();
    else if (strcmp(argv[1],"rx_read")==0) rx_read_failure_and_recovery();
    else if (strcmp(argv[1],"rx_errors")==0) rx_error_status_and_hal_errors();
    else if (strcmp(argv[1],"rx_critical")==0) rx_critical_sections_and_stop_preservation();
    else if (strcmp(argv[1],"rx_service")==0) rx_service_pipeline();
    else if (strcmp(argv[1],"startup_empty")==0) startup_without_imu();
    else if (strcmp(argv[1],"startup_residuals")==0) startup_residuals_and_generation();
    else if (strncmp(argv[1],"startup_",8U)==0) startup_failure_cases(argv[1]);
    else {
        const char *stage=argv[1];
        if (strncmp(stage,"filter",6U)==0) {
            filter_failure_index=(unsigned)strtoul(stage+6U,NULL,10);
            assert(filter_failure_index<8U); stage="filter";
        }
        failed_configuration(stage);
    }
    /* preconditions故意修改了fixture的CAN1范围，其他场景必须逐字节不变。 */
    if (strcmp(argv[1],"preconditions")!=0) assert(memcmp(&before,&hfdcan1,sizeof(before))==0);
    assert(test_clock_enabled && test_ccu.CCFG==0U);
    return 0;
}

/* 以下HAL替身只模拟CAN3硬件收帧，不调用解析器或任何电机接口。 */
typedef struct { FDCAN_RxHeaderTypeDef header; uint8_t data[64]; } MockRx;
static MockRx hardware_rx[128];
static uint32_t hardware_head, hardware_tail, pending_rx_events, test_tick;
static uint32_t primask, pending_irq_calls, irq_calls, rx_read_calls, rx_failure_at;
static uint32_t pending_error_status, pending_hal_error;

void Test_ClearFdcanFlags(FDCAN_HandleTypeDef *h,uint32_t flags)
{
    only_imu(h); assert(h->State==HAL_FDCAN_STATE_READY && !irq0_enabled);
    assert((flags & (UINT32_C(3)<<30))==0U); /* 不能清共享CCU时钟校准事件。 */
    pending_rx_events &= ~flags; pending_error_status &= ~flags; pending_hal_error=0U;
}
uint32_t Test_GetPrimask(void) { return primask; }
void Test_DisableIrq(void) { primask=1U; }
void Test_RestorePrimask(uint32_t value) { primask=value; }
void HAL_NVIC_SetPendingIRQ(IRQn_Type irq)
{ assert(irq==FDCAN3_IT0_IRQn); ++pending_irq_calls; }
uint32_t HAL_GetTick(void) { return test_tick++; }
uint32_t HAL_FDCAN_GetError(const FDCAN_HandleTypeDef *h) { only_imu(h); return h->ErrorCode; }
uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *h,uint32_t fifo)
{ only_imu(h); assert(fifo==FDCAN_RX_FIFO0); return hardware_head-hardware_tail; }
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h,uint32_t fifo,
                                       FDCAN_RxHeaderTypeDef *header,uint8_t *data)
{
    only_imu(h); assert(fifo==FDCAN_RX_FIFO0 && h->State==HAL_FDCAN_STATE_BUSY); ++rx_read_calls;
    if (fails("rx") && rx_read_calls==rx_failure_at) { h->ErrorCode=0x1234U; return HAL_ERROR; }
    assert(hardware_head!=hardware_tail);
    MockRx *item=&hardware_rx[hardware_tail++ & 127U];
    *header=item->header;
    /* 故意按DLC模拟HAL最大64B复制，ASan可发现应用只给8B缓冲的错误。 */
    uint32_t length=header->DataLength<=8U?header->DataLength:64U;
    memcpy(data,item->data,length);
    return HAL_OK;
}
void HAL_FDCAN_IRQHandler(FDCAN_HandleTypeDef *h)
{
    only_imu(h); ++irq_calls;
    /* 生产工程唯一HAL回调的分发另有源码接线测试；这里模拟其CAN3分支。 */
    if (pending_rx_events!=0U) {
        uint32_t events=pending_rx_events; pending_rx_events=0U;
        BspImuCan_OnRxFifo0(events);
    }
    if (pending_error_status!=0U) {
        uint32_t events=pending_error_status; pending_error_status=0U;
        BspImuCan_OnErrorStatus(events);
    }
    if (pending_hal_error!=0U) {
        h->ErrorCode=pending_hal_error; pending_hal_error=0U;
        BspImuCan_OnError(h->ErrorCode);
    }
}

static void inject_frame(unsigned value)
{
    assert(hardware_head-hardware_tail<128U);
    MockRx *item=&hardware_rx[hardware_head++ & 127U];
    memset(item,0,sizeof(*item));
    item->header.Identifier=0x290U;
    item->header.IdType=FDCAN_STANDARD_ID;
    item->header.RxFrameType=FDCAN_DATA_FRAME;
    item->header.DataLength=FDCAN_DLC_BYTES_6;
    item->header.FDFormat=FDCAN_CLASSIC_CAN;
    item->header.BitRateSwitch=FDCAN_BRS_OFF;
    item->data[0]=(uint8_t)value; item->data[1]=(uint8_t)(value>>8);
}

static BspImuCan_RxDiagnostics stats(void)
{
    BspImuCan_RxDiagnostics d;
    assert(BspImuCan_GetRxDiagnostics(&d)); return d;
}
static void rx_ready(void) { assert(BspImuCan_Init()); assert(BspImuCan_Start()); }

static void rx_order_and_timestamp(void)
{
    BspImuCan_RxItem out;
    memset(&out,0xA5,sizeof(out)); BspImuCan_RxItem unchanged=out;
    assert(!BspImuCan_PopFrame(NULL)); assert(!BspImuCan_GetRxDiagnostics(NULL));
    assert(!BspImuCan_PopFrame(&out)); assert(memcmp(&out,&unchanged,sizeof(out))==0);
    BspImuCan_IrqHandler(); assert(irq_calls==0U); /* 未初始化时无HAL寄存器访问。 */
    rx_ready();
    for (unsigned i=0;i<4U;++i) inject_frame(i);
    test_tick=UINT32_MAX-1U;
    pending_rx_events=FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL | FDCAN_IT_RX_FIFO0_MESSAGE_LOST;
    BspImuCan_IrqHandler();
    BspImuCan_RxDiagnostics d=stats();
    assert(d.irq_count==1U && d.received_frames==4U && d.queued_frames==4U && d.queue_depth==4U);
    assert(d.fifo_full_events==1U && d.fifo_lost_events==1U && !d.faulted);
    for (unsigned i=0;i<4U;++i) {
        assert(BspImuCan_PopFrame(&out));
        assert(out.frame.id==0x290U && out.frame.length==6U && out.frame.data[0]==i);
        assert(out.frame.data[6]==0U && out.frame.data[7]==0U);
        assert(!out.frame.is_extended && !out.frame.is_remote && !out.frame.is_fd);
        assert(out.received_ms==(uint32_t)(UINT32_MAX-1U+i));
    }
    assert(!BspImuCan_PopFrame(&out)); assert(stats().queue_depth==0U);
    d.queued_frames=999U; assert(stats().queued_frames==4U);
}

static void rx_budget_overflow_and_wrap(void)
{
    rx_ready();
    for (unsigned i=0;i<70U;++i) inject_frame(i);
    pending_rx_events=FDCAN_IT_RX_FIFO0_NEW_MESSAGE;
    BspImuCan_IrqHandler();
    assert(rx_read_calls==32U && pending_irq_calls==1U && stats().queue_depth==32U);
    /* 模拟软件置pending后的下一次中断，无硬件新事件：仍必须补取FIFO。 */
    BspImuCan_IrqHandler();
    assert(rx_read_calls==64U && pending_irq_calls==2U && stats().queue_depth==64U);
    BspImuCan_IrqHandler();
    assert(rx_read_calls==70U && pending_irq_calls==2U);
    BspImuCan_RxDiagnostics d=stats();
    assert(d.received_frames==70U && d.queued_frames==64U && d.queue_overflow_count==6U && d.queue_depth==64U);
    BspImuCan_RxItem out;
    for (unsigned i=0;i<64U;++i) { assert(BspImuCan_PopFrame(&out)); assert(out.frame.data[0]==i); }
    assert(!BspImuCan_PopFrame(&out));
    /* 反复跨过物理数组末尾，验证不覆盖未读项和环形槽位顺序。 */
    for (unsigned i=0;i<1000U;++i) {
        inject_frame(i); BspImuCan_IrqHandler(); assert(BspImuCan_PopFrame(&out));
        assert(out.frame.data[0]==(uint8_t)i && out.frame.data[1]==(uint8_t)(i>>8));
    }
    assert(stats().queue_depth==0U);
}

static void rx_invalid_frames_and_lengths(void)
{
    rx_ready();
    for (unsigned mode=0;mode<7U;++mode) {
        inject_frame(mode); MockRx *item=&hardware_rx[(hardware_head-1U)&127U];
        if (mode==0U) item->header.IdType=FDCAN_EXTENDED_ID;
        if (mode==1U) item->header.RxFrameType=FDCAN_REMOTE_FRAME;
        if (mode==2U) item->header.FDFormat=FDCAN_FD_CAN;
        if (mode==3U) item->header.DataLength=FDCAN_DLC_BYTES_64;
        if (mode==4U) item->header.Identifier=0x800U;
        if (mode==5U) item->header.BitRateSwitch=FDCAN_BRS_ON;
        if (mode==6U) item->header.DataLength=UINT32_MAX;
    }
    for (unsigned length=0;length<=8U;++length) {
        inject_frame(length);
        hardware_rx[(hardware_head-1U)&127U].header.DataLength=length;
    }
    BspImuCan_IrqHandler();
    BspImuCan_RxDiagnostics d=stats();
    assert(d.received_frames==16U && d.invalid_frames==7U && d.queued_frames==9U);
    BspImuCan_RxItem out;
    for (unsigned length=0;length<=8U;++length) {
        assert(BspImuCan_PopFrame(&out)); assert(out.frame.length==length);
        for (unsigned i=length;i<8U;++i) assert(out.frame.data[i]==0U);
    }
}

static void rx_read_failure_and_recovery(void)
{
    rx_ready(); inject_frame(1U); inject_frame(2U);
    failure="rx"; rx_failure_at=2U;
    BspImuCan_IrqHandler();
    BspImuCan_RxDiagnostics d=stats();
    assert(d.read_error_count==1U && d.last_hal_error==0x1234U && d.faulted && d.queue_depth==1U);
    assert(stop_calls==0U && deinit_calls==0U); /* ISR中没有等待型HAL Stop/DeInit。 */
    unsigned reads=rx_read_calls; BspImuCan_IrqHandler(); assert(rx_read_calls==reads);
    assert(!BspImuCan_Start());
    BspImuCan_RxItem out; assert(BspImuCan_PopFrame(&out)); assert(out.frame.data[0]==1U);
    failure=""; assert(BspImuCan_Stop()); assert(!BspImuCan_Start());
    hardware_head=hardware_tail=0U;
    assert(BspImuCan_Init()); assert(!stats().faulted && stats().read_error_count==0U && stats().queue_depth==0U);
    assert(BspImuCan_Start()); inject_frame(3U); BspImuCan_IrqHandler();
    assert(BspImuCan_PopFrame(&out) && out.frame.data[0]==3U);
}

static void rx_error_status_and_hal_errors(void)
{
    rx_ready(); pending_error_status=FDCAN_IT_ERROR_WARNING;
    BspImuCan_IrqHandler(); assert(!stats().faulted && stats().error_status_events==1U);
    pending_error_status=FDCAN_IT_BUS_OFF; BspImuCan_IrqHandler();
    assert(stats().faulted && stats().last_error_status==FDCAN_IT_BUS_OFF);
    assert(stop_calls==0U && deinit_calls==0U); assert(!BspImuCan_Start());
    assert(BspImuCan_Stop()); assert(BspImuCan_Init()); assert(BspImuCan_Start());
    failure="notification"; pending_hal_error=0xBEEFU;
    BspImuCan_IrqHandler();
    assert(stats().faulted && stats().hal_error_events==1U && stats().last_hal_error==0xBEEFU);
    assert(stats().notification_disable_failures==1U);
}

static void rx_critical_sections_and_stop_preservation(void)
{
    rx_ready(); primask=1U;
    inject_frame(42U); BspImuCan_IrqHandler(); assert(primask==1U);
    assert(stats().queue_depth==1U && primask==1U);
    assert(BspImuCan_Stop());
    BspImuCan_RxItem out; assert(BspImuCan_PopFrame(&out)); assert(primask==1U);
    assert(out.frame.data[0]==42U && out.received_ms==0U);
    unsigned calls=irq_calls; BspImuCan_IrqHandler(); assert(irq_calls==calls);
    primask=0U; assert(!BspImuCan_PopFrame(&out)); assert(primask==0U);
    assert(stats().received_frames==1U); /* Stop不把旧队列/时间伪装成新数据。 */
}

/** 真正链接BSP队列+服务+解析器，HAL替身只提供原始硬件帧。 */
static void rx_service_pipeline(void)
{
    ImuService_Init();
    assert(ImuService_ProcessRx()==0U && init_calls==0U && start_calls==0U);
    rx_ready();
    for (unsigned i=0U;i<20U;++i) inject_frame(1000U+i);
    test_tick=100U; pending_rx_events=FDCAN_IT_RX_FIFO0_NEW_MESSAGE;
    BspImuCan_IrqHandler();
    ImuCan_Feedback before, after;
    assert(ImuService_GetFeedback(&before) && !before.meta[IMU_CAN_DATA_GYRO].received);
    assert(stats().queue_depth==20U); /* ISR只入队，不提前解析。 */
    assert(ImuService_ProcessRx()==16U && stats().queue_depth==4U);
    assert(ImuService_GetFeedback(&after));
    assert(after.meta[IMU_CAN_DATA_GYRO].received_ms==115U);
    assert(fabsf(after.gyro_rad_s[0]-1.015f)<0.00001f);
    assert(ImuService_ProcessRx()==4U && stats().queue_depth==0U);
    assert(ImuService_GetFeedback(&before));
    assert(before.meta[IMU_CAN_DATA_GYRO].received_ms==119U);
    assert(test_tick==120U); /* 出队和解析不能重新调用HAL_GetTick刷新旧帧。 */
    assert(ImuService_IsFresh(IMU_CAN_MASK_GYRO,619U,500U));
    assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO,620U,500U));
    inject_frame(2000U); test_tick=500U; BspImuCan_IrqHandler();
    pending_error_status=FDCAN_IT_BUS_OFF; BspImuCan_IrqHandler();
    assert(ImuService_ProcessRx()==1U);
    assert(ImuService_GetFeedback(&after) && memcmp(&before,&after,sizeof(before))==0);
    ImuService_Diagnostics d; assert(ImuService_GetDiagnostics(&d));
    assert(d.consumed_frames==21U && d.fault_discarded_frames==1U);
    assert(d.parser.frame_count==20U && d.rx_fault_latched && d.transport.faulted);
    assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO,500U,500U));
    assert(stop_calls==0U && deinit_calls==0U); /* 服务不擅自恢复硬件。 */
}

/** 没接IMU：能启动接收，不等样本、不伪造在线、不自动重试。 */
static void startup_without_imu(void)
{
    ImuService_Init();
    assert(ImuService_Start());
    assert(irq0_enabled && notifications_active && enable_calls==1U);
    for (unsigned i=0U;i<1000U;++i) {
        assert(ImuService_ProcessRx()==0U);
        assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO,i,100U));
    }
    ImuCan_Feedback f; assert(ImuService_GetFeedback(&f));
    for (unsigned i=0U;i<IMU_CAN_DATA_COUNT;++i) assert(!f.meta[i].received);
    ImuService_Diagnostics d; assert(ImuService_GetDiagnostics(&d));
    assert(d.transport.initialized && d.transport.running && !d.transport.faulted);
    assert(d.parser.frame_count==0U && d.transport.received_frames==0U && !d.rx_fault_latched);
    assert(test_tick==0U && start_calls==1U); /* 不调用tick自旋等待设备在线。 */
    assert(ImuService_Start() && start_calls==1U && enable_calls==1U);
}

static void startup_residuals_and_generation(void)
{
    ImuService_Init(); rx_ready();
    inject_frame(1000U); test_tick=10U; BspImuCan_IrqHandler();
    assert(ImuService_ProcessRx()==1U);
    ImuCan_Feedback f; assert(ImuService_GetFeedback(&f) && f.meta[IMU_CAN_DATA_GYRO].received);
    inject_frame(1100U); BspImuCan_IrqHandler(); /* 软件队列旧帧。 */
    assert(stats().queue_depth==1U);
    uint32_t old_generation=stats().generation;
    assert(BspImuCan_Stop() && !irq0_enabled && !notifications_active);
    assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO,11U,100U));
    assert(ImuService_ProcessRx()==0U && stats().queue_depth==1U);
    inject_frame(2000U); /* 停收前遗留在硬件FIFO中的旧帧。 */
    hardware_rx[(hardware_head-1U)&127U].header.DataLength=FDCAN_DLC_BYTES_64;
    pending_rx_events=FDCAN_IT_RX_FIFO0_NEW_MESSAGE;
    pending_error_status=FDCAN_IT_BUS_OFF; /* 启动前的旧错误标志。 */
    inject_on_start=true; /* HAL_Start之后紧接着到一帧新数据3000。 */
    assert(BspImuCan_Start());
    BspImuCan_RxDiagnostics d=stats();
    assert(d.generation==old_generation+1U && d.startup_software_discarded_frames==1U);
    assert(d.startup_hardware_discarded_frames==1U && d.queue_depth==0U);
    assert(hardware_head-hardware_tail==1U && pending_error_status==0U);
    assert(test_tick==12U); /* 丢旧帧不能调用HAL_GetTick洗成新数据。 */
    assert(ImuService_GetFeedback(&f) && !f.meta[IMU_CAN_DATA_GYRO].received);
    assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO,12U,100U));
    test_tick=100U; BspImuCan_IrqHandler();
    assert(ImuService_ProcessRx()==1U && ImuService_GetFeedback(&f));
    assert(f.meta[IMU_CAN_DATA_GYRO].received_ms==100U && fabsf(f.gyro_rad_s[0]-3.0f)<0.00001f);
    assert(ImuService_IsFresh(IMU_CAN_MASK_GYRO,100U,0U));
}

static void startup_failure_cases(const char *scenario)
{
    ImuService_Init();
    if (strcmp(scenario,"startup_activate")==0) {
        failure="activate";
        assert(!ImuService_Start());
        assert(stats().start_failure_count==1U && stop_calls==1U && enable_calls==0U);
    } else if (strcmp(scenario,"startup_read")==0) {
        assert(BspImuCan_Init()); inject_frame(42U);
        failure="rx"; rx_failure_at=1U;
        assert(!BspImuCan_Start());
        assert(stats().read_error_count==1U && stats().start_failure_count==1U && stop_calls==1U);
    } else if (strcmp(scenario,"startup_oversize")==0) {
        assert(BspImuCan_Init());
        for (unsigned i=0U;i<33U;++i) inject_frame(i);
        assert(!BspImuCan_Start());
        assert(start_calls==0U && stats().start_failure_count==1U);
    } else {
        assert(strcmp(scenario,"startup_irq_fault")==0);
        fault_on_enable=true;
        assert(!ImuService_Start()); /* EnableIRQ立即被bus-off中断抢占。 */
        assert(enable_calls==1U && stats().last_error_status==FDCAN_IT_BUS_OFF);
    }
    assert(stats().faulted && !stats().running && !irq0_enabled);
    assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO,0U,100U));
    unsigned starts=start_calls;
    assert(ImuService_ProcessRx()==0U && start_calls==starts); /* 没有自动重启。 */
    if (strcmp(scenario,"startup_activate")==0) {
        failure="";
        assert(ImuService_Start()); /* 只有显式调用才重新Stop/Init/Start。 */
        assert(!stats().faulted && stats().running && irq0_enabled);
        assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO,0U,100U));
    }
}
