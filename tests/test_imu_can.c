/**
 * @file test_imu_can.c
 * @brief 真实IMU解析器的无硬件回归：不使用HAL、不收发CAN、不使能底盘。
 * 固定字节向量验证小端/符号/比例；遍历长度与随机输入验证失败不破坏旧反馈。
 * 这些是协议单测，不能代替设备固件版本、实际帧内容和安装轴向的台架验收。
 */
#include "drivers/imu/imu_can.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const uint32_t ids[] = {0x305U, 0x306U, 0x290U, 0x289U, 0x304U, 0x288U, 0x307U, 0x256U};
static const uint8_t lengths[] = {8U, 6U, 6U, 6U, 4U, 8U, 6U, 8U};
_Static_assert(IMU_CAN_DATA_COUNT == 8, "Test vectors must cover every data item");

static void close_to(float actual, float expected)
{
    assert(fabsf(actual - expected) <= 0.00005f);
}

/** @brief 每类构造一个有效报文；字段期望值在测试里独立给出。 */
static ImuCan_Frame valid_frame(unsigned item)
{
    ImuCan_Frame frame = {0};
    assert(item < IMU_CAN_DATA_COUNT);
    frame.id = ids[item];
    frame.length = lengths[item];
    if (item == IMU_CAN_DATA_QUATERNION) {
        /* Q0..Q3=(16384,-16384,16384,-16384)，约为(0.5,-0.5,0.5,-0.5)。 */
        const uint8_t bytes[8] = {0x00, 0x40, 0x00, 0xC0, 0x00, 0x40, 0x00, 0xC0};
        memcpy(frame.data, bytes, sizeof(bytes));
    } else {
        /* 前三项为1234、-2345、-32768；末两字节为32767。 */
        const uint8_t bytes[8] = {0xD2, 0x04, 0xD7, 0xF6, 0x00, 0x80, 0xFF, 0x7F};
        memcpy(frame.data, bytes, sizeof(bytes));
    }
    return frame;
}

/** @brief 显式清零对象，包括填充字节，便于比较失败前后完整反馈。 */
static void clear_imu(ImuCan *imu)
{
    memset(imu, 0, sizeof(*imu));
}

static void assert_feedback_unchanged(const ImuCan *imu, const ImuCan_Feedback *before)
{
    assert(memcmp(&imu->feedback, before, sizeof(*before)) == 0);
}

static void test_decode_all_messages_and_independent_meta(void)
{
    ImuCan imu;
    clear_imu(&imu);
    for (unsigned item = 0; item < IMU_CAN_DATA_COUNT; ++item) {
        ImuCan_Frame frame = valid_frame(item);
        assert(ImuCan_DecodeFrame(&imu, &frame, 100U + item) == IMU_CAN_RESULT_UPDATED);
        for (unsigned j = 0; j < IMU_CAN_DATA_COUNT; ++j) {
            const ImuCan_DataMeta *meta = &imu.feedback.meta[j];
            assert(meta->received == (j <= item));
            assert(meta->update_count == (j <= item ? 1U : 0U));
            assert(meta->received_ms == (j <= item ? 100U + j : 0U));
        }
    }
    close_to(imu.feedback.quaternion[0], 16384.0f / 32767.0f);
    close_to(imu.feedback.quaternion[1], -16384.0f / 32767.0f);
    close_to(imu.feedback.quaternion[2], 16384.0f / 32767.0f);
    close_to(imu.feedback.quaternion[3], -16384.0f / 32767.0f);
    close_to(imu.feedback.euler_rad[0], 0.1234f);
    close_to(imu.feedback.euler_rad[1], -0.2345f);
    close_to(imu.feedback.euler_rad[2], -3.2768f);
    close_to(imu.feedback.gyro_rad_s[0], 1.234f);
    close_to(imu.feedback.gyro_rad_s[1], -2.345f);
    close_to(imu.feedback.gyro_rad_s[2], -32.768f);
    close_to(imu.feedback.acceleration_m_s2[0], 12.34f);
    close_to(imu.feedback.acceleration_m_s2[1], -23.45f);
    close_to(imu.feedback.acceleration_m_s2[2], -327.68f);
    close_to(imu.feedback.orientation_accuracy_rad[0], 0.1234f);
    close_to(imu.feedback.orientation_accuracy_rad[1], -0.2345f);
    close_to(imu.feedback.orientation_accuracy_rad[2], -3.2768f);
    /* 时间保存全部原始位，不错误转为浮点或依据Factor缩小。 */
    assert(imu.feedback.attitude_timestamp_raw == UINT32_C(0xF6D704D2));
    assert(imu.feedback.imu_timestamp_raw == UINT32_C(0xF6D704D2));
    assert(imu.feedback.imu_status_raw == UINT16_C(0x8000));
    close_to(imu.feedback.temperature_c, 327.67f);
    assert(imu.feedback.status01_timestamp_raw == UINT32_C(0xF6D704D2));
    assert(imu.feedback.general_status_raw == UINT16_C(0x8000));
    assert(imu.feedback.clock_status_raw == UINT16_C(0x7FFF));
    assert(imu.diagnostics.frame_count == 8U);
    assert(imu.diagnostics.updated_count == 8U);
    assert(imu.diagnostics.bad_frame_count == 0U);
    assert(ImuCan_IsFresh(&imu, IMU_CAN_MASK_ALL, 107U, 7U));

    /* 再更新角速度只改变该类元数据，不能让旧姿态看起来也在持续更新。 */
    ImuCan_Frame gyro = valid_frame(IMU_CAN_DATA_GYRO);
    assert(ImuCan_DecodeFrame(&imu, &gyro, 200U) == IMU_CAN_RESULT_UPDATED);
    assert(imu.feedback.meta[IMU_CAN_DATA_GYRO].update_count == 2U);
    assert(!ImuCan_IsFresh(&imu, IMU_CAN_MASK_QUATERNION | IMU_CAN_MASK_GYRO, 200U, 50U));
    assert(ImuCan_IsFresh(&imu, IMU_CAN_MASK_GYRO, 200U, 0U));
}

static void test_signed_extremes_temperature_and_payload_tail(void)
{
    ImuCan imu;
    clear_imu(&imu);
    ImuCan_Frame frame = valid_frame(IMU_CAN_DATA_IMU_INFO);
    const uint8_t bytes[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x2E, 0xFB};
    memcpy(frame.data, bytes, sizeof(bytes));
    assert(ImuCan_DecodeFrame(&imu, &frame, 1U) == IMU_CAN_RESULT_UPDATED);
    assert(imu.feedback.imu_timestamp_raw == UINT32_MAX);
    assert(imu.feedback.imu_status_raw == UINT16_MAX);
    close_to(imu.feedback.temperature_c, -12.34f);
    frame.data[6] = 0U;
    frame.data[7] = 0x80U;
    assert(ImuCan_DecodeFrame(&imu, &frame, 2U) == IMU_CAN_RESULT_UPDATED);
    close_to(imu.feedback.temperature_c, -327.68f);

    frame = valid_frame(IMU_CAN_DATA_GYRO);
    frame.data[0] = 0xFFU;
    frame.data[1] = 0x7FU;
    frame.data[2] = 0xFFU;
    frame.data[3] = 0xFFU;
    assert(ImuCan_DecodeFrame(&imu, &frame, 3U) == IMU_CAN_RESULT_UPDATED);
    close_to(imu.feedback.gyro_rad_s[0], 32.767f);
    close_to(imu.feedback.gyro_rad_s[1], -0.001f);
    ImuCan_Feedback before = imu.feedback;
    /* length=6，data[6..7]未使用：改变它们不能改变已解码的角速度。 */
    frame.data[6] ^= 0xFFU;
    frame.data[7] ^= 0xFFU;
    assert(ImuCan_DecodeFrame(&imu, &frame, 3U) == IMU_CAN_RESULT_UPDATED);
    assert(memcmp(before.gyro_rad_s, imu.feedback.gyro_rad_s, sizeof(before.gyro_rad_s)) == 0);
}

static void test_quaternion_validation_and_sign_preservation(void)
{
    ImuCan imu;
    clear_imu(&imu);
    ImuCan_Frame frame = valid_frame(IMU_CAN_DATA_QUATERNION);
    assert(ImuCan_DecodeFrame(&imu, &frame, 10U) == IMU_CAN_RESULT_UPDATED);
    ImuCan_Feedback before = imu.feedback;
    memset(frame.data, 0, sizeof(frame.data));
    assert(ImuCan_DecodeFrame(&imu, &frame, 20U) == IMU_CAN_RESULT_BAD_FRAME);
    assert_feedback_unchanged(&imu, &before);
    for (unsigned i = 0; i < 4U; ++i) {
        frame.data[2U * i] = 0xFFU;
        frame.data[2U * i + 1U] = 0x7FU;
    }
    assert(ImuCan_DecodeFrame(&imu, &frame, 21U) == IMU_CAN_RESULT_BAD_FRAME);
    assert_feedback_unchanged(&imu, &before);
    /* 模长过小，但非零，同样不能被归一化“修复”后放行。 */
    memset(frame.data, 0, sizeof(frame.data));
    frame.data[0] = 0x00U;
    frame.data[1] = 0x7DU; /* 32000/32767 */
    assert(ImuCan_DecodeFrame(&imu, &frame, 22U) == IMU_CAN_RESULT_BAD_FRAME);
    assert_feedback_unchanged(&imu, &before);
    /* -32767对应-1，必须保留负号，不擅自强制q0为正。 */
    frame.data[0] = 0x01U;
    frame.data[1] = 0x80U;
    assert(ImuCan_DecodeFrame(&imu, &frame, 23U) == IMU_CAN_RESULT_UPDATED);
    close_to(imu.feedback.quaternion[0], -1.0f);
    /* int16最小值换算略超-1，仍在量化容差内，不能发生符号溢出。 */
    frame.data[0] = 0x00U;
    assert(ImuCan_DecodeFrame(&imu, &frame, 24U) == IMU_CAN_RESULT_UPDATED);
    close_to(imu.feedback.quaternion[0], -32768.0f / 32767.0f);
}

static void test_all_lengths_and_bad_frame_types(void)
{
    for (unsigned item = 0; item < IMU_CAN_DATA_COUNT; ++item) {
        ImuCan imu;
        clear_imu(&imu);
        ImuCan_Frame frame = valid_frame(item);
        assert(ImuCan_DecodeFrame(&imu, &frame, 1U) == IMU_CAN_RESULT_UPDATED);
        for (unsigned length = 0; length <= UINT8_MAX; ++length) {
            ImuCan_Feedback before = imu.feedback;
            frame.length = (uint8_t)length;
            ImuCan_Result result = ImuCan_DecodeFrame(&imu, &frame, 2U);
            if (length == lengths[item]) {
                assert(result == IMU_CAN_RESULT_UPDATED);
            } else {
                assert(result == IMU_CAN_RESULT_BAD_FRAME);
                assert_feedback_unchanged(&imu, &before);
            }
        }
        assert(imu.diagnostics.frame_count == 257U);
        assert(imu.diagnostics.updated_count == 2U);
        assert(imu.diagnostics.bad_frame_count == 255U);
    }
    ImuCan imu;
    clear_imu(&imu);
    for (unsigned flags = 1; flags < 8U; ++flags) {
        ImuCan_Frame frame = valid_frame(IMU_CAN_DATA_GYRO);
        frame.is_extended = (flags & 1U) != 0U;
        frame.is_remote = (flags & 2U) != 0U;
        frame.is_fd = (flags & 4U) != 0U;
        assert(ImuCan_DecodeFrame(&imu, &frame, 10U) == IMU_CAN_RESULT_BAD_FRAME);
    }
    const uint32_t invalid_ids[] = {0x800U, 0x10000305U, UINT32_MAX};
    for (unsigned i = 0; i < sizeof(invalid_ids) / sizeof(invalid_ids[0]); ++i) {
        ImuCan_Frame frame = valid_frame(IMU_CAN_DATA_GYRO);
        frame.id = invalid_ids[i];
        assert(ImuCan_DecodeFrame(&imu, &frame, 10U) == IMU_CAN_RESULT_BAD_FRAME);
    }
    assert(!imu.feedback.meta[IMU_CAN_DATA_GYRO].received);
}

static void test_unknown_ids_and_diagnostics(void)
{
    ImuCan imu;
    clear_imu(&imu);
    ImuCan_Frame frame = valid_frame(IMU_CAN_DATA_GYRO);
    assert(ImuCan_DecodeFrame(&imu, &frame, 10U) == IMU_CAN_RESULT_UPDATED);
    ImuCan_Feedback before = imu.feedback;
    const uint32_t unknown_ids[] = {0U, 0xA0U, 0x291U, 0x7FFU};
    for (unsigned i = 0; i < sizeof(unknown_ids) / sizeof(unknown_ids[0]); ++i) {
        frame.id = unknown_ids[i];
        for (unsigned length = 0; length <= 8U; ++length) {
            frame.length = (uint8_t)length;
            assert(ImuCan_DecodeFrame(&imu, &frame, 20U) == IMU_CAN_RESULT_IGNORED);
            assert_feedback_unchanged(&imu, &before);
        }
    }
    frame.is_remote = true; /* 未知ID的非法类型仍应判错，不能算正常忽略。 */
    assert(ImuCan_DecodeFrame(&imu, &frame, 21U) == IMU_CAN_RESULT_BAD_FRAME);
    assert(ImuCan_DecodeFrame(&imu, NULL, 22U) == IMU_CAN_RESULT_BAD_ARGUMENT);
    ImuCan_Diagnostics diagnostic;
    assert(ImuCan_GetDiagnostics(&imu, &diagnostic));
    assert(diagnostic.frame_count == 38U);
    assert(diagnostic.updated_count == 1U);
    assert(diagnostic.ignored_count == 36U);
    assert(diagnostic.bad_frame_count == 1U);
    assert(diagnostic.bad_argument_count == 1U);
    assert(diagnostic.frame_count == diagnostic.updated_count + diagnostic.ignored_count + diagnostic.bad_frame_count);
    diagnostic.frame_count = 0U;
    assert(imu.diagnostics.frame_count == 38U); /* 返回的是副本，非内部指针。 */
}

static void test_freshness_boundaries_and_tick_wrap(void)
{
    ImuCan imu;
    clear_imu(&imu);
    ImuCan_Frame frame = valid_frame(IMU_CAN_DATA_GYRO);
    assert(!ImuCan_IsFresh(&imu, IMU_CAN_MASK_GYRO, 0U, 0U));
    assert(ImuCan_DecodeFrame(&imu, &frame, 0U) == IMU_CAN_RESULT_UPDATED);
    assert(ImuCan_IsFresh(&imu, IMU_CAN_MASK_GYRO, 0U, 0U));
    assert(ImuCan_IsFresh(&imu, IMU_CAN_MASK_GYRO, 50U, 50U));
    assert(!ImuCan_IsFresh(&imu, IMU_CAN_MASK_GYRO, 51U, 50U));
    assert(!ImuCan_IsFresh(&imu, IMU_CAN_MASK_GYRO | IMU_CAN_MASK_QUATERNION, 0U, 50U));
    assert(!ImuCan_IsFresh(&imu, 0U, 0U, 50U));
    assert(!ImuCan_IsFresh(&imu, UINT32_C(1) << 31, 0U, 50U));
    assert(!ImuCan_IsFresh(&imu, IMU_CAN_MASK_GYRO, 0U, UINT32_C(0x80000000)));
    assert(!ImuCan_IsFresh(&imu, IMU_CAN_MASK_GYRO, 0U, UINT32_MAX));
    assert(ImuCan_IsFresh(&imu, IMU_CAN_MASK_GYRO, UINT32_C(0x7FFFFFFF), UINT32_C(0x7FFFFFFF)));
    assert(ImuCan_DecodeFrame(&imu, &frame, UINT32_MAX - 5U) == IMU_CAN_RESULT_UPDATED);
    assert(ImuCan_IsFresh(&imu, IMU_CAN_MASK_GYRO, 4U, 10U));
    assert(!ImuCan_IsFresh(&imu, IMU_CAN_MASK_GYRO, 5U, 10U));
    /* now早于接收时间时不应因为无符号减法而误判为新鲜。 */
    assert(ImuCan_DecodeFrame(&imu, &frame, 100U) == IMU_CAN_RESULT_UPDATED);
    assert(!ImuCan_IsFresh(&imu, IMU_CAN_MASK_GYRO, 99U, 100U));
}

static void test_nulls_snapshots_multiple_instances_and_counter_wrap(void)
{
    ImuCan a, b;
    clear_imu(&a);
    clear_imu(&b);
    ImuCan_Frame frame = valid_frame(IMU_CAN_DATA_GYRO);
    assert(ImuCan_DecodeFrame(NULL, &frame, 0U) == IMU_CAN_RESULT_BAD_ARGUMENT);
    assert(ImuCan_DecodeFrame(NULL, NULL, 0U) == IMU_CAN_RESULT_BAD_ARGUMENT);
    ImuCan_Feedback feedback;
    assert(ImuCan_GetFeedback(&a, &feedback));
    assert(!feedback.meta[IMU_CAN_DATA_GYRO].received);
    feedback.temperature_c = 123.0f;
    assert(!ImuCan_GetFeedback(NULL, &feedback));
    assert(feedback.temperature_c == 123.0f);
    assert(!ImuCan_GetFeedback(&a, NULL));
    assert(!ImuCan_IsFresh(NULL, IMU_CAN_MASK_GYRO, 0U, 1U));
    ImuCan_Diagnostics diagnostic = {0};
    diagnostic.frame_count = 123U;
    assert(!ImuCan_GetDiagnostics(NULL, &diagnostic));
    assert(diagnostic.frame_count == 123U);
    assert(!ImuCan_GetDiagnostics(&a, NULL));
    a.diagnostics.frame_count = UINT32_MAX;
    a.diagnostics.updated_count = UINT32_MAX;
    a.feedback.meta[IMU_CAN_DATA_GYRO].update_count = UINT32_MAX;
    assert(ImuCan_DecodeFrame(&a, &frame, 20U) == IMU_CAN_RESULT_UPDATED);
    assert(a.diagnostics.frame_count == 0U && a.diagnostics.updated_count == 0U);
    assert(a.feedback.meta[IMU_CAN_DATA_GYRO].update_count == 0U);
    assert(ImuCan_IsFresh(&a, IMU_CAN_MASK_GYRO, 20U, 0U));
    assert(!b.feedback.meta[IMU_CAN_DATA_GYRO].received);
    assert(ImuCan_GetFeedback(&a, &feedback));
    feedback.gyro_rad_s[0] = 456.0f;
    close_to(a.feedback.gyro_rad_s[0], 1.234f);
    a.diagnostics.bad_argument_count = UINT32_MAX;
    assert(ImuCan_DecodeFrame(&a, NULL, 0U) == IMU_CAN_RESULT_BAD_ARGUMENT);
    assert(a.diagnostics.bad_argument_count == 0U);
    a.diagnostics.ignored_count = UINT32_MAX;
    frame.id = 0U;
    assert(ImuCan_DecodeFrame(&a, &frame, 0U) == IMU_CAN_RESULT_IGNORED);
    assert(a.diagnostics.ignored_count == 0U);
    a.diagnostics.bad_frame_count = UINT32_MAX;
    frame.length = 9U;
    assert(ImuCan_DecodeFrame(&a, &frame, 0U) == IMU_CAN_RESULT_BAD_FRAME);
    assert(a.diagnostics.bad_frame_count == 0U);
}

/** @brief 固定种子的随机回归，兼顾正确ID/长度与各种异常，不依赖系统随机源。 */
static uint32_t next_random(uint32_t *state)
{
    *state = *state * UINT32_C(1664525) + UINT32_C(1013904223);
    return *state;
}

static void test_random_frames_never_partially_update(void)
{
    ImuCan imu;
    clear_imu(&imu);
    uint32_t random_state = UINT32_C(0xDE7A40);
    for (unsigned n = 0; n < 20000U; ++n) {
        unsigned item = (unsigned)(next_random(&random_state) >> 24) % IMU_CAN_DATA_COUNT;
        ImuCan_Frame frame = valid_frame(item);
        for (unsigned byte = 0; byte < 8U; ++byte) {
            frame.data[byte] = (uint8_t)(next_random(&random_state) >> 24);
        }
        uint32_t mode = next_random(&random_state) >> 24;
        if ((mode & 3U) == 1U) frame.length = (uint8_t)(next_random(&random_state) >> 24);
        if ((mode & 3U) == 2U) frame.is_fd = true;
        if ((mode & 3U) == 3U) frame.id = next_random(&random_state);
        ImuCan_Feedback before = imu.feedback;
        ImuCan_Result result = ImuCan_DecodeFrame(&imu, &frame, n);
        if (result != IMU_CAN_RESULT_UPDATED) {
            assert(result == IMU_CAN_RESULT_IGNORED || result == IMU_CAN_RESULT_BAD_FRAME);
            assert_feedback_unchanged(&imu, &before);
        } else {
            assert(imu.feedback.meta[item].received);
            assert(imu.feedback.meta[item].received_ms == n);
            assert(imu.feedback.meta[item].update_count == before.meta[item].update_count + 1U);
            for (unsigned j = 0; j < IMU_CAN_DATA_COUNT; ++j) {
                if (j != item) {
                    assert(imu.feedback.meta[j].received == before.meta[j].received);
                    assert(imu.feedback.meta[j].received_ms == before.meta[j].received_ms);
                    assert(imu.feedback.meta[j].update_count == before.meta[j].update_count);
                }
            }
        }
    }
    assert(imu.diagnostics.frame_count == 20000U);
    assert(imu.diagnostics.frame_count == imu.diagnostics.updated_count +
           imu.diagnostics.ignored_count + imu.diagnostics.bad_frame_count);
}

/** @brief 软件初始化支持普通栈对象、重复清理以及空指针拒绝。 */
static void test_software_initialization(void)
{
    ImuCan imu;
    memset(&imu, 0xA5, sizeof(imu)); /* 模拟未初始化的栈存储；初始化前不读其中字段。 */
    assert(!ImuCan_Init(NULL));
    assert(ImuCan_Init(&imu));
    for (unsigned i=0;i<IMU_CAN_DATA_COUNT;++i) {
        assert(!imu.feedback.meta[i].received);
        assert(imu.feedback.meta[i].received_ms==0U && imu.feedback.meta[i].update_count==0U);
    }
    for (unsigned i=0;i<4U;++i) assert(imu.feedback.quaternion[i]==0.0f);
    for (unsigned i=0;i<3U;++i) {
        assert(imu.feedback.euler_rad[i]==0.0f && imu.feedback.gyro_rad_s[i]==0.0f);
        assert(imu.feedback.acceleration_m_s2[i]==0.0f && imu.feedback.orientation_accuracy_rad[i]==0.0f);
    }
    assert(imu.feedback.temperature_c==0.0f && imu.feedback.attitude_timestamp_raw==0U);
    assert(imu.feedback.imu_timestamp_raw==0U && imu.feedback.imu_status_raw==0U);
    assert(imu.feedback.status01_timestamp_raw==0U && imu.feedback.general_status_raw==0U && imu.feedback.clock_status_raw==0U);
    assert(imu.diagnostics.frame_count==0U && imu.diagnostics.updated_count==0U);
    assert(imu.diagnostics.bad_frame_count==0U && imu.diagnostics.ignored_count==0U && imu.diagnostics.bad_argument_count==0U);
    ImuCan_Frame frame=valid_frame(IMU_CAN_DATA_GYRO);
    assert(ImuCan_DecodeFrame(&imu,&frame,100U)==IMU_CAN_RESULT_UPDATED);
    assert(ImuCan_Init(&imu));
    assert(!ImuCan_IsFresh(&imu,IMU_CAN_MASK_GYRO,100U,100U));
    assert(imu.diagnostics.frame_count==0U && imu.diagnostics.updated_count==0U);
}

int main(void)
{
    test_software_initialization();
    test_decode_all_messages_and_independent_meta();
    test_signed_extremes_temperature_and_payload_tail();
    test_quaternion_validation_and_sign_preservation();
    test_all_lengths_and_bad_frame_types();
    test_unknown_ids_and_diagnostics();
    test_freshness_boundaries_and_tick_wrap();
    test_nulls_snapshots_multiple_instances_and_counter_wrap();
    test_random_frames_never_partially_update();
    puts("IMU CAN: 8 messages, 2048 lengths, units/sign/endian, invalid-frame preservation, "
         "freshness/tick wrap, snapshots/counters and 20000 random frames PASS (no hardware)");
    return 0;
}
