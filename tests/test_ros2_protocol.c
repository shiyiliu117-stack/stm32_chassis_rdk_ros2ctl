/* Host regression: cc -std=c11 -Wall -Wextra -Werror -IUser
 * tests/test_ros2_protocol.c User/communication/ros2/ros2_protocol.c -o /tmp/test_ros2_protocol
 */
#include "communication/ros2/ros2_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static Ros2ProtocolFrame request(uint8_t command, uint8_t sequence, uint8_t axis)
{
    Ros2ProtocolFrame f = {0};
    f.command = command;
    f.sequence = sequence;
    f.payload_len = Ros2Protocol_GetFrameLength(command) - 6U;
    f.payload[0] = axis;
    return f;
}

static void test_stream(void)
{
    /* Independent Humble + extension contract, including virtual commands that
     * decode normally but are explicitly UNSUPPORTED by the bridge. */
    static const uint8_t lengths[][2] = {
        {0x30,15},{0x33,23},{0x38,10},{0x3a,8},
        {0x40,14},{0x41,10},{0x42,7},{0x43,7},{0x44,10},{0x45,6},
        {0x47,6},{0x48,17},{0x49,7},{0x4a,6},
        {0x50,15},{0x51,8},{0x52,8},{0x54,7},{0x56,11},
        {0x57,6},{0x58,7},{0x59,11},{0x5a,6},{0x5c,10},{0x5e,10},
        {0x60,6},{0x61,6},{0x62,7},{0x63,7},{0x65,15},{0x66,7},{0x6a,14},{0x6b,6},{0x6c,9},
    };
    static const uint8_t rejected[] = {0,0x46,0x4b,0x4c,0x4d,0x4e,0x4f,0x53,
        0x55,0x5b,0x5d,0x5f,0x64,0x67,0x7f,0xff};
    Ros2ProtocolDecoder decoder;
    Ros2ProtocolFrame output;
    Ros2Protocol_DecoderInit(&decoder);
    assert(Ros2Protocol_Crc16((const uint8_t *)"123456789",9) == 0x4b37U);
    for (unsigned i = 0; i < sizeof(rejected); ++i)
        assert(Ros2Protocol_GetFrameLength(rejected[i]) == 0U);
    /* 已移除的扩展编号不再解码为运动命令，也不能参与停止队列或操作关联。 */
    for (unsigned command = 0x68; command <= 0x74; ++command) {
        if (command==0x6a || command==0x6b || command==0x6c) continue; /* 定角、停止和辅助轴调速；68/69仍仅上传。 */
        assert(Ros2Protocol_GetFrameLength((uint8_t)command) == 0U);
        assert(!Ros2Protocol_ShouldTagRequest((uint8_t)command,0,1,0,1));
    }
    for (unsigned i = 0; i < sizeof(lengths)/sizeof(lengths[0]); ++i) {
        uint8_t frame[64] = {0xb5,0x5b,lengths[i][0],0xff};
        uint8_t length = lengths[i][1];
        assert(Ros2Protocol_GetFrameLength(frame[2]) == length);
        for (unsigned j = 4; j < length - 2U; ++j) frame[j] = (uint8_t)(0xb5U + j);
        Ros2Protocol_WriteU16(&frame[length - 2U], Ros2Protocol_Crc16(frame,length-2U));
        /* Noise plus overlapping B5 headers and then back-to-back packets. */
        assert(!Ros2Protocol_DecoderFeed(&decoder,0x77,&output));
        assert(!Ros2Protocol_DecoderFeed(&decoder,0xb5,&output));
        for (unsigned j = 0; j < length; ++j)
            assert(Ros2Protocol_DecoderFeed(&decoder,frame[j],&output) == (j == length-1U));
        assert(output.command == frame[2] && output.sequence == 0xff);
        assert(output.payload_len == length-6U);
        assert(output.received_time_us == 0U && output.received_tick_ms == 0U);
        assert(memcmp(output.payload,&frame[4],length-6U) == 0);
        frame[length-1U] ^= 1U;
        for (unsigned j = 0; j < length; ++j)
            assert(!Ros2Protocol_DecoderFeed(&decoder,frame[j],&output));
        assert(decoder.state == 0U);
    }
    assert(!Ros2Protocol_DecoderFeed(NULL,0,NULL));
    /* 定角停止必须清除同域待执行旋转，不能只清轮速却留下延迟的转动请求。 */
    Ros2ProtocolQueue queue={0};Ros2ProtocolFrame dropped[ROS2_PROTOCOL_RX_DEPTH];uint8_t count;
    Ros2ProtocolFrame turn=request(ROS2_CMD_CHASSIS_ROTATE,1U,0U);
    Ros2ProtocolFrame stop=request(ROS2_CMD_CHASSIS_ROTATE_STOP,2U,0U);
    assert(Ros2Protocol_ShouldTagRequest(turn.command,0,1,0,1));
    assert(Ros2Protocol_QueuePush(&queue,&turn,dropped,&count));
    assert(Ros2Protocol_QueuePush(&queue,&stop,dropped,&count) && count==1U);
    assert(queue.count==1U && queue.frames[0].command==ROS2_CMD_CHASSIS_ROTATE_STOP);
    /* Fixed endian/offset contract for signed velocity and scan profile. */
    uint8_t payload[11] = {0};
    Ros2Protocol_WriteI32(&payload[1],-100000);
    assert(payload[1] == 0x60 && payload[2] == 0x79 && payload[3] == 0xfe && payload[4] == 0xff);
    assert(Ros2Protocol_ReadI32(&payload[1]) == -100000);
    Ros2Protocol_WriteU64(payload,UINT64_C(0x0123456789abcdef));
    assert(Ros2Protocol_ReadU64(payload) == UINT64_C(0x0123456789abcdef));
}

static void test_queue(void)
{
    Ros2ProtocolQueue q = {0};
    Ros2ProtocolFrame dropped[ROS2_PROTOCOL_RX_DEPTH], f, out;
    uint8_t count;
    /* Back-to-back commands are retained; overflow is explicit rejection. */
    for (unsigned i = 0; i < ROS2_PROTOCOL_RX_DEPTH; ++i) {
        f = request(0x50,(uint8_t)i,1);
        assert(Ros2Protocol_QueuePush(&q,&f,dropped,&count));
        assert(count == 0);
    }
    assert(!Ros2Protocol_QueuePush(&q,&f,dropped,&count));
    /* Axis2 stop jumps the full queue without destroying axis1 intent. */
    f = request(0x51,21,2);
    assert(Ros2Protocol_QueuePush(&q,&f,dropped,&count));
    assert(count == 1 && dropped[0].sequence == 0);
    assert(Ros2Protocol_QueuePop(&q,&out) && out.sequence == 21);
    /* Axis1 stop cancels all older moves for that axis. */
    f = request(0x51,22,1);
    assert(Ros2Protocol_QueuePush(&q,&f,dropped,&count));
    assert(count == ROS2_PROTOCOL_RX_DEPTH-1);
    assert(q.count == 1 && Ros2Protocol_QueuePop(&q,&out) && out.sequence == 22);
    assert(!Ros2Protocol_QueuePop(&q,&out));
    /* A stop storm stays bounded and never downgrades an emergency. */
    f = request(0x42,23,1);
    assert(Ros2Protocol_QueuePush(&q,&f,dropped,&count));
    f.payload[0] = 0;
    for (unsigned i=0; i<1000; ++i) {
        assert(Ros2Protocol_QueuePush(&q,&f,dropped,&count));
        assert(q.count == 1);
    }
    assert(Ros2Protocol_QueuePop(&q,&out) && out.payload[0] == 1);
    /* Stop cancels enable/move already received, but later new motion remains. */
    f = request(0x43,24,1);
    assert(Ros2Protocol_QueuePush(&q,&f,dropped,&count));
    f = request(0x42,25,0);
    assert(Ros2Protocol_QueuePush(&q,&f,dropped,&count) && count == 1);
    f = request(0x41,26,0);
    assert(Ros2Protocol_QueuePush(&q,&f,dropped,&count));
    assert(Ros2Protocol_QueuePop(&q,&out) && out.sequence == 25);
    assert(Ros2Protocol_QueuePop(&q,&out) && out.sequence == 26);
    /* Invalid stop arguments and unsupported pulse do not flush motion. */
    f = request(0x42,27,2); assert(!Ros2Protocol_IsPriorityStop(&f));
    f = request(0x51,28,3); assert(!Ros2Protocol_IsPriorityStop(&f));
    f = request(0x4a,29,0); assert(!Ros2Protocol_IsPriorityStop(&f));
    f = request(0x30,30,0); f.payload[8]=2; assert(Ros2Protocol_IsPriorityStop(&f));
    f = request(0x33,31,0); f.payload[16]=2; assert(Ros2Protocol_IsPriorityStop(&f));
    f = request(0x38,32,0); assert(Ros2Protocol_IsPriorityStop(&f));
    f = request(0x56,33,1); assert(Ros2Protocol_IsPriorityStop(&f));
    Ros2Protocol_WriteI32(&f.payload[1],1); assert(!Ros2Protocol_IsPriorityStop(&f));
    f = request(0x59,34,1);
    assert(Ros2Protocol_QueuePush(&q,&f,dropped,&count));
    f = request(0x59,35,2);
    assert(Ros2Protocol_QueuePush(&q,&f,dropped,&count));
    f = request(0x62,36,1);
    assert(Ros2Protocol_QueuePush(&q,&f,dropped,&count) && count == 1);
    assert(dropped[0].sequence == 34);
    assert(Ros2Protocol_QueuePop(&q,&out) && out.sequence == 36);
    assert(Ros2Protocol_QueuePop(&q,&out) && out.sequence == 35);
}

/* 保留位必须拒绝，并且不得借助无效STOP取消正常排队动作。 */
static void test_flags_and_negotiation(void)
{
    Ros2ProtocolFrame f;
    for (unsigned flags = 0; flags <= 255U; ++flags) {
        f = request(0x30,0,0); f.payload[8] = (uint8_t)flags;
        assert(Ros2Protocol_CommandFieldsValid(&f) == (flags < 4U));
        assert(Ros2Protocol_IsPriorityStop(&f) == (flags == 2U || flags == 3U));
        f = request(0x33,0,0); f.payload[16] = (uint8_t)flags;
        assert(Ros2Protocol_CommandFieldsValid(&f) == (flags < 4U));
        assert(Ros2Protocol_IsPriorityStop(&f) == (flags == 2U || flags == 3U));
        f = request(0x42,0,(uint8_t)flags);
        assert(Ros2Protocol_CommandFieldsValid(&f) == (flags <= 1U));
        f = request(0x43,0,(uint8_t)flags);
        assert(Ros2Protocol_CommandFieldsValid(&f) == (flags <= 1U));
        f = request(0x51,0,1); f.payload[1] = (uint8_t)flags;
        assert(Ros2Protocol_CommandFieldsValid(&f) == (flags <= 1U));
        f = request(0x52,0,2); f.payload[1] = (uint8_t)flags;
        assert(Ros2Protocol_CommandFieldsValid(&f) == (flags <= 1U));
    }
    f = request(0x30,0,0); --f.payload_len;
    assert(!Ros2Protocol_CommandFieldsValid(&f));
    assert(!Ros2Protocol_IsPriorityStop(&f));
    assert(!Ros2Protocol_CommandFieldsValid(NULL));
    f = request(0x62,0,0); assert(!Ros2Protocol_CommandFieldsValid(&f));
    f.payload[0] = 1; assert(Ros2Protocol_CommandFieldsValid(&f));
    f.payload[0] = 2; assert(Ros2Protocol_CommandFieldsValid(&f));
    f.payload[0] = 3; assert(!Ros2Protocol_CommandFieldsValid(&f));
    f = request(0x5e,0,0);
    Ros2Protocol_WriteU32(f.payload,0x3ffU);
    assert(Ros2Protocol_CommandFieldsValid(&f));
    Ros2Protocol_WriteU32(f.payload,0x400U);
    assert(!Ros2Protocol_CommandFieldsValid(&f));
    assert(!Ros2Protocol_ShouldTagRequest(0x41,0,0,0,0));
    assert(Ros2Protocol_ShouldTagRequest(0x41,0,1,100,5099));
    assert(!Ros2Protocol_ShouldTagRequest(0x41,0,1,100,5100));
    assert(Ros2Protocol_ShouldTagRequest(0x57,0,1,UINT32_MAX-100U,100U));
    assert(!Ros2Protocol_ShouldTagRequest(0x41,2,1,0,1));
    const uint8_t untagged[] = {0x30,0x33,0x38,0x3a,0x45,0x48,0x49,0x4a,
                                0x52,0x54,0x5a,0x5c,0x5e,0x60,0x61,0x63,0x66};
    for (unsigned i=0; i<sizeof(untagged); ++i)
        assert(!Ros2Protocol_ShouldTagRequest(untagged[i],0,1,0,1));
}

/* 周期遥测只能占12项；四项预留容量可容纳两个ACK/关联帧组合。 */
static void test_tx_reservation(void)
{
    uint8_t frame[12] = {0xb5,0x5b,0x31};
    uint8_t count = 0;
    while (Ros2Protocol_TxCanEnqueue(count,16,Ros2Protocol_IsPriorityTx(frame,12)))
        ++count;
    assert(count == 12);
    for (unsigned pair=0; pair<2; ++pair) {
        frame[2] = 0x7f;
        assert(Ros2Protocol_IsPriorityTx(frame,10));
        assert(Ros2Protocol_TxCanEnqueue(count++,16,1));
        frame[2] = 0x5f;
        assert(Ros2Protocol_IsPriorityTx(frame,12));
        assert(Ros2Protocol_TxCanEnqueue(count++,16,1));
    }
    assert(count == 16 && !Ros2Protocol_TxCanEnqueue(count,16,1));
    frame[2]=0x5b; assert(Ros2Protocol_IsPriorityTx(frame,12));
    frame[2]=0x5d; assert(Ros2Protocol_IsPriorityTx(frame,12));
    frame[2]=0x3b; assert(Ros2Protocol_IsPriorityTx(frame,12));
    frame[2]=0x64; assert(Ros2Protocol_IsPriorityTx(frame,12));
    frame[2]=0x67; assert(Ros2Protocol_IsPriorityTx(frame,12));
    frame[0]=0xa5; frame[1]=0x5a; frame[2]=0x81;
    assert(Ros2Protocol_IsPriorityTx(frame,8));
    assert(!Ros2Protocol_IsPriorityTx(NULL,8));
    assert(!Ros2Protocol_IsPriorityTx(frame,3));
    assert(!Ros2Protocol_TxCanEnqueue(0,3,1));
}

/* 相对移动保持有符号增量与独立轴作用域；查询不参与停止取消或请求关联。 */
static void test_relative_and_detail_queue(void)
{
    Ros2ProtocolQueue q = {0};
    Ros2ProtocolFrame f, out, dropped[ROS2_PROTOCOL_RX_DEPTH];
    uint8_t count;
    for (unsigned id = 0; id < 256U; ++id) {
        f = request(0x65,0,(uint8_t)id);
        assert(Ros2Protocol_CommandFieldsValid(&f) == (id == 1U || id == 2U));
        assert(!Ros2Protocol_IsPriorityStop(&f));
        f = request(0x66,0,(uint8_t)id);
        assert(Ros2Protocol_CommandFieldsValid(&f) == (id <= 2U));
        assert(!Ros2Protocol_IsPriorityStop(&f));
    }
    f = request(0x65,1,1); --f.payload_len;
    assert(!Ros2Protocol_CommandFieldsValid(&f));
    f = request(0x66,1,1); ++f.payload_len;
    assert(!Ros2Protocol_CommandFieldsValid(&f));
    assert(Ros2Protocol_ShouldTagRequest(0x65,0,1,100,5099));
    assert(!Ros2Protocol_ShouldTagRequest(0x65,0,1,100,5100));
    assert(!Ros2Protocol_ShouldTagRequest(0x65,0,0,100,100));
    for (uint8_t ack = 1; ack <= 6; ++ack)
        assert(!Ros2Protocol_ShouldTagRequest(0x65,ack,1,100,100));
    for (unsigned id = 1; id <= 2; ++id) {
        const int32_t deltas[] = {-123456, INT32_MIN, INT32_MAX, 0};
        for (unsigned n = 0; n < sizeof(deltas)/sizeof(deltas[0]); ++n) {
            uint8_t wire[15] = {0xb5,0x5b,0x65,0xc7,(uint8_t)id};
            Ros2ProtocolDecoder decoder;
            Ros2Protocol_WriteI32(&wire[5],deltas[n]);
            Ros2Protocol_WriteU32(&wire[9],100000);
            Ros2Protocol_WriteU16(&wire[13],Ros2Protocol_Crc16(wire,13));
            Ros2Protocol_DecoderInit(&decoder);
            for (unsigned b = 0; b < sizeof(wire); ++b)
                assert(Ros2Protocol_DecoderFeed(&decoder,wire[b],&out) == (b == 14U));
            assert(out.sequence == 0xc7 && out.payload[0] == id);
            assert(Ros2Protocol_ReadI32(&out.payload[1]) == deltas[n]);
            assert(Ros2Protocol_ReadU32(&out.payload[5]) == 100000U);
        }
    }
    /* 每轴停止/零速都取消本轴绝对和相对动作，保留另一轴与只读查询。 */
    for (uint8_t axis = 1; axis <= 2; ++axis) {
        for (uint8_t stop_kind = 0; stop_kind < 2; ++stop_kind) {
            f = request(0x65,1,axis);
            assert(Ros2Protocol_QueuePush(&q,&f,dropped,&count));
            f = request(0x50,2,axis);
            assert(Ros2Protocol_QueuePush(&q,&f,dropped,&count));
            f = request(0x65,3,(uint8_t)(3-axis));
            assert(Ros2Protocol_QueuePush(&q,&f,dropped,&count));
            f = request(0x66,4,axis);
            assert(Ros2Protocol_QueuePush(&q,&f,dropped,&count));
            f = request(stop_kind ? 0x56 : 0x51,5,axis);
            assert(Ros2Protocol_QueuePush(&q,&f,dropped,&count) && count == 2);
            assert(dropped[0].sequence == 1 && dropped[1].sequence == 2);
            /* 停止之后显式发来的新动作不得误删。 */
            f = request(0x65,6,axis);
            assert(Ros2Protocol_QueuePush(&q,&f,dropped,&count));
            const uint8_t order[] = {5,3,4,6};
            for (unsigned i = 0; i < sizeof(order); ++i)
                assert(Ros2Protocol_QueuePop(&q,&out) && out.sequence == order[i]);
            assert(!Ros2Protocol_QueuePop(&q,&out));
        }
    }
    for (uint8_t i = 0; i < ROS2_PROTOCOL_RX_DEPTH; ++i) {
        f = request(0x65,i,1);
        assert(Ros2Protocol_QueuePush(&q,&f,dropped,&count));
    }
    assert(!Ros2Protocol_QueuePush(&q,&f,dropped,&count));
    f = request(0x51,99,1);
    assert(Ros2Protocol_QueuePush(&q,&f,dropped,&count) && count == ROS2_PROTOCOL_RX_DEPTH);
    assert(Ros2Protocol_QueuePop(&q,&out) && out.sequence == 99 && q.count == 0);
}

/* 验证实际67负载编码：各有效位独立、状态依赖、时间边界/回绕、保留字和错误码。 */
static void test_axis_detail_payload(void)
{
    uint8_t frame[22];
    for (unsigned flags = 0; flags < 256U; ++flags) {
        uint8_t expected = (uint8_t)flags;
        if (!(flags & 2U)) expected &= (uint8_t)~4U;
        if (!(flags & 8U)) expected &= (uint8_t)~16U;
        if (!(flags & 32U)) expected &= (uint8_t)~64U;
        for (uint8_t id = 0; id <= 2; ++id) {
            memset(frame,0xa5,sizeof(frame));
            frame[0]=0xb5; frame[1]=0x5b; frame[2]=0x67; frame[3]=0xc7;
            Ros2Protocol_WriteAxisDetailPayload(&frame[4],id,(uint8_t)flags,
                INT32_MIN,0x12345678,100,600);
            assert(frame[4] == id && frame[5] == expected);
            assert(Ros2Protocol_ReadI32(&frame[6]) == INT32_MIN);
            assert(Ros2Protocol_ReadU32(&frame[10]) == ((flags & 128U) ? 0x12345678U : 0U));
            assert(Ros2Protocol_ReadU32(&frame[14]) == 100);
            assert(frame[18] == 0 && frame[19] == 0);
            assert(frame[3] == 0xc7 && frame[20] == 0xa5 && frame[21] == 0xa5);
            Ros2Protocol_WriteU16(&frame[20],Ros2Protocol_Crc16(frame,20));
            assert(Ros2Protocol_ReadU16(&frame[20]) == Ros2Protocol_Crc16(frame,20));
            Ros2Protocol_WriteAxisDetailPayload(&frame[4],id,(uint8_t)flags,
                -1,0x12345678,100,601);
            assert(frame[5] == 0 && Ros2Protocol_ReadU32(&frame[10]) == 0);
            assert(Ros2Protocol_ReadI32(&frame[6]) == -1);
            assert(Ros2Protocol_ReadU32(&frame[14]) == 100);
        }
    }
    Ros2Protocol_WriteAxisDetailPayload(&frame[4],0,0xff,0,7,UINT32_MAX-100U,399);
    assert(frame[5] == 0xff && Ros2Protocol_ReadU32(&frame[10]) == 7);
    Ros2Protocol_WriteAxisDetailPayload(&frame[4],0,0xff,0,7,UINT32_MAX-100U,400);
    assert(frame[5] == 0 && Ros2Protocol_ReadU32(&frame[10]) == 0);
    Ros2Protocol_WriteAxisDetailPayload(&frame[4],0,0xff,0,7,100,99);
    assert(frame[5] == 0); /* 将来时间戳不作为新鲜样本。 */
}

/* 命令寿命与微秒校时解耦；真实过期、停止优先和49.7天回绕均保留。 */
static void test_command_timebase(void)
{
    const uint8_t commands[] = {0x30, 0x33, 0x38, 0x41, 0x50, 0x5a};
    const uint64_t dwt_times[] = {0U, UINT64_C(1001000), UINT64_C(9000000000000), UINT64_MAX};
    Ros2ProtocolFrame frame, out, dropped[ROS2_PROTOCOL_RX_DEPTH];
    Ros2ProtocolQueue queue = {0};
    uint8_t count;
    for (unsigned i = 0U; i < sizeof(commands); ++i) {
        frame = request(commands[i], (uint8_t)i, 1U);
        /* 保证0x38非零；否则是合法探头停止，应跳过过期检查。 */
        frame.payload[0] = 1U;
        frame.received_tick_ms = 1001U;
        for (unsigned j = 0U; j < sizeof(dwt_times)/sizeof(dwt_times[0]); ++j) {
            frame.received_time_us = dwt_times[j];
            assert(!Ros2Protocol_CommandExpired(&frame, 1001U));
            assert(!Ros2Protocol_CommandExpired(&frame, 1501U));
            assert(Ros2Protocol_CommandExpired(&frame, 1502U));
            assert(Ros2Protocol_CommandExpired(&frame, 1000U));
            assert(Ros2Protocol_QueuePush(&queue, &frame, dropped, &count));
            assert(count == 0U && Ros2Protocol_QueuePop(&queue, &out));
            assert(out.received_tick_ms == frame.received_tick_ms);
            assert(out.received_time_us == frame.received_time_us);
            /* 任务入口为1000，但帧在1001才入队；出队后重新取1001，不下溢。 */
            assert(!Ros2Protocol_CommandExpired(&out, 1001U));
        }
        frame.received_tick_ms = UINT32_MAX - 100U;
        assert(!Ros2Protocol_CommandExpired(&frame, 399U));
        assert(Ros2Protocol_CommandExpired(&frame, 400U));
    }
    assert(Ros2Protocol_CommandExpired(NULL, 0U));
    frame = request(0x30, 1U, 0U);
    frame.payload[8] = 2U; /* 底盘停止，即使超时也允许进入停止路径。 */
    frame.received_tick_ms = 0U;
    assert(!Ros2Protocol_CommandExpired(&frame, 10000U));
    frame = request(0x33, 2U, 0U);
    frame.payload[16] = 2U;
    assert(!Ros2Protocol_CommandExpired(&frame, 10000U));
    frame = request(0x38, 3U, 0U);
    assert(!Ros2Protocol_CommandExpired(&frame, 10000U));
    frame = request(0x51, 4U, 1U);
    assert(!Ros2Protocol_CommandExpired(&frame, 10000U));
}

int main(void)
{
    test_stream();
    test_queue();
    test_flags_and_negotiation();
    test_tx_reservation();
    test_relative_and_detail_queue();
    test_axis_detail_payload();
    test_command_timebase();
    puts("ROS2 protocol lengths/CRC/stream/priority queue: PASS");
    return 0;
}
