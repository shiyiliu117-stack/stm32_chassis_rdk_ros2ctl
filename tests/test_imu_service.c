/** @file test_imu_service.c
 * @brief 链接真实服务和解析器，仅替换队列边界，验证调度、时间与故障交错。
 */
#include "app/imu_service.h"
#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

static BspImuCan_RxItem queue[128];
static unsigned head, tail, pop_calls, diagnostic_calls;
static bool transport_fault, diagnostic_failure, endless_producer, fault_during_pop;
static unsigned fault_on_diagnostic_call;
static bool running=true, bsp_initialized=true, fail_init, fail_start, fail_stop;
static uint32_t generation=1U;
static unsigned start_calls, init_calls, stop_calls;
bool BspImuCan_Stop(void)
{ ++stop_calls; if (fail_stop) return false; running=false; return true; }
bool BspImuCan_Init(void)
{ ++init_calls; if (fail_init) return false; bsp_initialized=true; transport_fault=false; return true; }
bool BspImuCan_Start(void)
{ ++start_calls; if (fail_start) return false; tail=head; ++generation; running=true; return true; }

bool BspImuCan_PopFrame(BspImuCan_RxItem *item)
{
    assert(item != NULL);
    ++pop_calls;
    if (tail == head && !endless_producer) return false;
    if (tail != head) *item = queue[tail++];
    else {
        *item = (BspImuCan_RxItem){0};
        item->frame.id = IMU_CAN_ID_GYRO;
        item->frame.length = 6U;
        item->received_ms = 42U;
    }
    if (fault_during_pop) transport_fault = true;
    return true;
}

bool BspImuCan_GetRxDiagnostics(BspImuCan_RxDiagnostics *out)
{
    assert(out != NULL);
    ++diagnostic_calls;
    if (fault_on_diagnostic_call == diagnostic_calls) transport_fault = true;
    if (diagnostic_failure) return false;
    *out = (BspImuCan_RxDiagnostics){0};
    out->faulted = transport_fault;
    out->running = running;
    out->initialized = bsp_initialized;
    out->generation = generation;
    out->queue_depth = head - tail;
    out->queued_frames = head;
    return true;
}

static void reset_fixture(void)
{
    head = tail = pop_calls = diagnostic_calls = fault_on_diagnostic_call = 0U;
    transport_fault = diagnostic_failure = endless_producer = fault_during_pop = false;
    running = bsp_initialized = true;
    fail_init = fail_start = fail_stop = false;
    generation = 1U; start_calls = init_calls = stop_calls = 0U;
    ImuService_Init();
}

static void add(uint32_t id, uint8_t length, uint32_t stamp, uint16_t first)
{
    assert(head < 128U);
    BspImuCan_RxItem *item = &queue[head++];
    *item = (BspImuCan_RxItem){0};
    item->frame.id = id;
    item->frame.length = length;
    item->frame.data[0] = (uint8_t)first;
    item->frame.data[1] = (uint8_t)(first >> 8);
    item->received_ms = stamp;
}

static ImuCan_Feedback feedback(void)
{
    ImuCan_Feedback out;
    assert(ImuService_GetFeedback(&out));
    return out;
}

static ImuService_Diagnostics diagnostics(void)
{
    ImuService_Diagnostics out;
    assert(ImuService_GetDiagnostics(&out));
    return out;
}

static void before_init(void)
{
    ImuCan_Feedback out = {0}, before = out;
    add(IMU_CAN_ID_GYRO, 6U, 0U, 100U);
    assert(ImuService_ProcessRx() == 0U && pop_calls == 0U);
    assert(!ImuService_Start() && start_calls == 0U);
    assert(!ImuService_GetFeedback(&out) && memcmp(&out, &before, sizeof(out)) == 0);
    assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO, 0U, 0U));
    ImuService_Diagnostics d = diagnostics();
    assert(!d.initialized && d.transport.queue_depth == 1U);
    assert(!ImuService_GetDiagnostics(NULL) && !ImuService_GetFeedback(NULL));
    /* 软件Init不能私自取走/清空BSP队列。 */
    ImuService_Init();
    assert(head - tail == 1U && ImuService_ProcessRx() == 1U);
    assert(ImuService_IsFresh(IMU_CAN_MASK_GYRO, 0U, 0U));
}

static void valid_messages_and_independent_freshness(void)
{
    reset_fixture();
    assert(ImuService_ProcessRx() == 0U);
    assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO, 0U, 500U));
    const uint32_t ids[] = {0x305U, 0x306U, 0x290U, 0x289U, 0x304U, 0x288U, 0x307U, 0x256U};
    const uint8_t lengths[] = {8U, 6U, 6U, 6U, 4U, 8U, 6U, 8U};
    for (unsigned i = 0U; i < 8U; ++i) add(ids[i], lengths[i], 100U + i, i == 0U ? 32767U : 100U);
    assert(ImuService_ProcessRx() == 8U);
    ImuCan_Feedback f = feedback();
    for (unsigned i = 0U; i < 8U; ++i) {
        assert(f.meta[i].received && f.meta[i].received_ms == 100U + i);
        assert(f.meta[i].update_count == 1U);
    }
    assert(fabsf(f.quaternion[0] - 1.0f) < 0.00001f);
    assert(fabsf(f.euler_rad[0] - 0.01f) < 0.00001f);
    assert(fabsf(f.gyro_rad_s[0] - 0.1f) < 0.00001f);
    assert(fabsf(f.acceleration_m_s2[0] - 1.0f) < 0.00001f);
    ImuService_Diagnostics d = diagnostics();
    assert(d.consumed_frames == 8U && d.parser.updated_count == 8U && d.transport.queue_depth == 0U);
    assert(ImuService_IsFresh(IMU_CAN_MASK_ALL, 107U, 7U));
    assert(!ImuService_IsFresh(IMU_CAN_MASK_ALL, 108U, 7U));
    add(IMU_CAN_ID_GYRO, 6U, 200U, 200U);
    assert(ImuService_ProcessRx() == 1U);
    assert(ImuService_IsFresh(IMU_CAN_MASK_GYRO, 200U, 0U));
    assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO | IMU_CAN_MASK_QUATERNION, 200U, 50U));
    assert(!ImuService_IsFresh(0U, 200U, 50U));
    assert(!ImuService_IsFresh(UINT32_C(0x80000000), 200U, 50U));
    assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO, 200U, UINT32_C(0x80000000)));
    /* 复制结果由调用者修改，不应反向污染服务私有缓存。 */
    f.gyro_rad_s[0] = 999.0f;
    assert(feedback().gyro_rad_s[0] < 1.0f);
}

static void bad_frames_and_timestamp_preservation(void)
{
    reset_fixture();
    add(IMU_CAN_ID_GYRO, 6U, 10U, 1000U);
    add(IMU_CAN_ID_QUATERNION, 8U, 11U, 32767U);
    assert(ImuService_ProcessRx() == 2U);
    ImuCan_Feedback before = feedback();
    add(IMU_CAN_ID_GYRO, 5U, 300U, 2000U); /* 错误长度 */
    add(IMU_CAN_ID_QUATERNION, 8U, 301U, 0U); /* 全零四元数 */
    add(0x555U, 6U, 302U, 100U); /* 合法但不支持的ID */
    add(IMU_CAN_ID_GYRO, 6U, 303U, 100U);
    queue[head - 1U].frame.is_extended = true;
    assert(ImuService_ProcessRx() == 4U);
    ImuCan_Feedback after = feedback();
    assert(memcmp(&after, &before, sizeof(after)) == 0);
    ImuService_Diagnostics d = diagnostics();
    assert(d.consumed_frames == 6U && d.parser.frame_count == 6U);
    assert(d.parser.updated_count == 2U && d.parser.bad_frame_count == 3U && d.parser.ignored_count == 1U);
    assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO, 1000U, 500U));
    assert(ImuService_ProcessRx() == 0U && feedback().meta[IMU_CAN_DATA_GYRO].received_ms == 10U);
}

static void budget_and_endless_producer(void)
{
    reset_fixture();
    for (unsigned i = 0U; i < IMU_SERVICE_RX_BUDGET + 3U; ++i)
        add(IMU_CAN_ID_GYRO, 6U, i, (uint16_t)i);
    assert(ImuService_ProcessRx() == IMU_SERVICE_RX_BUDGET);
    assert(pop_calls == IMU_SERVICE_RX_BUDGET && head - tail == 3U);
    assert(feedback().meta[IMU_CAN_DATA_GYRO].received_ms == IMU_SERVICE_RX_BUDGET - 1U);
    assert(ImuService_ProcessRx() == 3U && head == tail);
    endless_producer = true;
    unsigned before = pop_calls;
    assert(ImuService_ProcessRx() == IMU_SERVICE_RX_BUDGET);
    assert(pop_calls - before == IMU_SERVICE_RX_BUDGET);
    /* 已故障时持续有数据，也不能进入无限排队/排空循环。 */
    transport_fault = true;
    before = pop_calls;
    assert(ImuService_ProcessRx() == IMU_SERVICE_RX_BUDGET);
    assert(pop_calls - before == IMU_SERVICE_RX_BUDGET);
    assert(diagnostics().fault_discarded_frames == IMU_SERVICE_RX_BUDGET);
}

static void tick_wrap_and_history(void)
{
    reset_fixture();
    add(IMU_CAN_ID_GYRO, 6U, UINT32_MAX - 5U, 100U);
    assert(ImuService_ProcessRx() == 1U);
    assert(ImuService_IsFresh(IMU_CAN_MASK_GYRO, 4U, 10U));
    assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO, 5U, 10U));
    assert(feedback().meta[IMU_CAN_DATA_GYRO].received_ms == UINT32_MAX - 5U);
    add(IMU_CAN_ID_GYRO, 6U, 0U, 200U);
    assert(ImuService_ProcessRx() == 1U);
    assert(ImuService_IsFresh(IMU_CAN_MASK_GYRO, 0U, 0U));
    assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO, 501U, 500U));
}

static void faults_before_during_and_after_pop(void)
{
    for (unsigned mode = 0U; mode < 3U; ++mode) {
        reset_fixture();
        add(IMU_CAN_ID_GYRO, 6U, 100U, 100U);
        assert(ImuService_ProcessRx() == 1U);
        ImuCan_Feedback before = feedback();
        diagnostic_calls = 0U;
        add(IMU_CAN_ID_GYRO, 6U, 101U, 200U);
        if (mode == 0U) transport_fault = true;
        if (mode == 1U) fault_during_pop = true;
        if (mode == 2U) fault_on_diagnostic_call = 4U; /* 临时解析完成后故障 */
        assert(ImuService_ProcessRx() == 1U);
        ImuCan_Feedback after = feedback();
        assert(memcmp(&before, &after, sizeof(before)) == 0);
        assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO, 101U, 500U));
        ImuService_Diagnostics d = diagnostics();
        assert(d.rx_fault_latched && d.fault_discarded_frames == 1U);
        assert(d.consumed_frames == 2U && d.parser.frame_count == 1U);
        /* BSP被单独恢复，不得自动重新信任故障前的数据。 */
        transport_fault = fault_during_pop = false;
        fault_on_diagnostic_call = 0U;
        add(IMU_CAN_ID_GYRO, 6U, 102U, 300U);
        assert(ImuService_ProcessRx() == 1U);
        assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO, 102U, 500U));
        assert(diagnostics().fault_discarded_frames == 2U);
        ImuService_Init(); /* 测试中队列已排空且停收，显式软件恢复。 */
        assert(!feedback().meta[IMU_CAN_DATA_GYRO].received);
        assert(diagnostics().consumed_frames == 0U && !diagnostics().rx_fault_latched);
        add(IMU_CAN_ID_GYRO, 6U, 103U, 400U);
        assert(ImuService_ProcessRx() == 1U);
        assert(ImuService_IsFresh(IMU_CAN_MASK_GYRO, 103U, 0U));
    }
    reset_fixture();
    transport_fault = true;
    assert(ImuService_ProcessRx() == 0U); /* 空队列也观察故障。 */
    assert(diagnostics().rx_fault_latched);
}

static void diagnostic_failure_and_read_only_queries(void)
{
    reset_fixture();
    add(IMU_CAN_ID_GYRO, 6U, 50U, 100U);
    assert(ImuService_ProcessRx() == 1U);
    ImuCan_Feedback before = feedback();
    ImuService_Diagnostics output = {0}, unchanged = output;
    diagnostic_failure = true;
    assert(!ImuService_GetDiagnostics(&output));
    assert(memcmp(&output, &unchanged, sizeof(output)) == 0);
    add(IMU_CAN_ID_GYRO, 6U, 51U, 200U);
    assert(ImuService_ProcessRx() == 1U);
    assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO, 51U, 500U));
    diagnostic_failure = false;
    ImuCan_Feedback after = feedback();
    assert(memcmp(&before, &after, sizeof(before)) == 0);
    assert(diagnostics().rx_fault_latched && diagnostics().fault_discarded_frames == 1U);
    assert(diagnostics().parser.frame_count == 1U);
}

static void explicit_start_and_stop_gates(void)
{
    reset_fixture(); running=false;
    assert(ImuService_Start() && running && stop_calls==1U && init_calls==1U && start_calls==1U);
    assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO,0U,100U));
    assert(ImuService_ProcessRx()==0U);
    assert(ImuService_Start() && start_calls==1U);
    add(IMU_CAN_ID_GYRO,6U,10U,100U); assert(ImuService_ProcessRx()==1U);
    assert(ImuService_IsFresh(IMU_CAN_MASK_GYRO,10U,100U));
    assert(BspImuCan_Stop());
    assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO,10U,100U));
    for (unsigned mode=0U;mode<3U;++mode) {
        reset_fixture(); running=false;
        fail_stop=mode==0U; fail_init=mode==1U; fail_start=mode==2U;
        assert(!ImuService_Start());
        assert(diagnostics().rx_fault_latched && !running);
        unsigned starts=start_calls;
        assert(ImuService_ProcessRx()==0U && start_calls==starts);
        fail_stop=fail_init=fail_start=false;
        assert(ImuService_Start() && !diagnostics().rx_fault_latched);
    }
}

static void generation_invalidates_old_cache(void)
{
    reset_fixture();
    add(IMU_CAN_ID_GYRO,6U,100U,100U); assert(ImuService_ProcessRx()==1U);
    assert(ImuService_IsFresh(IMU_CAN_MASK_GYRO,100U,100U));
    ++generation; /* 底层显式Stop/Start发生，尚无新报文；不能复用上一轮姿态。 */
    assert(!feedback().meta[IMU_CAN_DATA_GYRO].received);
    assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO,100U,100U));
    assert(diagnostics().parser.frame_count==1U); /* 撤销旧反馈不抹掉历史计数。 */
    add(IMU_CAN_ID_GYRO,6U,101U,200U); assert(ImuService_ProcessRx()==1U);
    assert(ImuService_IsFresh(IMU_CAN_MASK_GYRO,101U,0U));
    generation=UINT32_MAX;
    assert(!feedback().meta[IMU_CAN_DATA_GYRO].received);
    add(IMU_CAN_ID_GYRO,6U,102U,300U); assert(ImuService_ProcessRx()==1U);
    generation=0U; /* Start代号回绕也必须使旧反馈失效。 */
    assert(!ImuService_IsFresh(IMU_CAN_MASK_GYRO,102U,100U));
}

int main(void)
{
    before_init();
    valid_messages_and_independent_freshness();
    bad_frames_and_timestamp_preservation();
    budget_and_endless_producer();
    tick_wrap_and_history();
    faults_before_during_and_after_pop();
    diagnostic_failure_and_read_only_queries();
    explicit_start_and_stop_gates();
    generation_invalidates_old_cache();
    puts("IMU service: queue/decode/cache, budget, timestamps, faults PASS (no hardware)");
    return 0;
}
