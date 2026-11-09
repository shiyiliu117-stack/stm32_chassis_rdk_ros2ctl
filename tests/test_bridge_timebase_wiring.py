#!/usr/bin/env python3
"""桥接接线回归：防止协议单测通过，但生产收包/分发路径仍使用旧时基。

这里只检查真实桥接源文件的接线，不模拟 UART 或声称完成实车验证。
500 ms 边界、计数回绕和停止优先的运行时行为由 test_ros2_protocol.c 覆盖。
"""
from pathlib import Path
import re
import unittest


SOURCE = (Path(__file__).resolve().parents[1] / "User" / "communication" / "ros2" / "ros2control_bridge.c").read_text(
    encoding="utf-8"
)
# 去除注释，避免仅有注释中提到正确 API 就让检查误通过。
SOURCE = re.sub(r"/\*.*?\*/|//[^\n]*", "", SOURCE, flags=re.S)


def function(name):
    """返回真实函数的形参及完整函数体；不依赖固定行号。"""
    match = re.search(r"\b" + re.escape(name) + r"\s*\(([^()]*)\)\s*\{", SOURCE)
    if match is None:
        raise AssertionError(f"找不到函数定义：{name}")
    start = match.end()
    depth = 1
    for index in range(start, len(SOURCE)):
        if SOURCE[index] == "{":
            depth += 1
        elif SOURCE[index] == "}":
            depth -= 1
            if depth == 0:
                return match.group(1).strip(), SOURCE[start:index]
    raise AssertionError(f"函数体不完整：{name}")


class BridgeTimebaseWiring(unittest.TestCase):
    def test_completed_rx_stamps_hal_tick_before_enqueue(self):
        """完整帧才记录本机毫秒时间，且该元数据必须随队列一起传递。"""
        _, body = function("Ros2Control_OnRxByte")
        stamp = re.search(r"frame\.received_tick_ms\s*=\s*HAL_GetTick\(\)\s*;", body)
        self.assertIsNotNone(stamp, "接收路径必须填入 HAL 毫秒时间")
        self.assertLess(body.index("Ros2Protocol_DecoderFeed("), stamp.start())
        self.assertLess(stamp.end(), body.index("Ros2Protocol_QueuePush("))
        self.assertRegex(body, r"frame\.received_time_us\s*=\s*Ros2Control_TimeUs\(\)")

    def test_dispatch_samples_now_after_queue_pop(self):
        """禁止复用任务入口的旧 now，防止新帧晚于旧 now 造成无符号下溢。"""
        args, body = function("Ros2Control_ProcessFrame")
        self.assertEqual(args, "void")
        pop = body.index("Ros2Protocol_QueuePop(")
        current = re.search(r"\bnow\s*=\s*HAL_GetTick\(\)\s*;", body)
        self.assertIsNotNone(current)
        self.assertLess(pop, current.start())
        self.assertLess(current.end(), body.index("Ros2Protocol_CommandExpired("))
        _, task = function("Ros2Control_Task")
        self.assertRegex(task, r"\bRos2Control_ProcessFrame\(\)\s*;")

    def test_expiry_and_robot_context_share_received_tick(self):
        """协议判断与 Robot 租约必须使用同一接收时刻，不能转用 DWT 时间。"""
        _, body = function("Ros2Control_ProcessFrame")
        self.assertRegex(body, r"context\.received_tick_ms\s*=\s*frame\.received_tick_ms\s*;")
        self.assertRegex(body, r"if\s*\(Ros2Protocol_CommandExpired\(&frame,\s*now\)\)")
        self.assertNotIn("frame.received_time_us", body)
        self.assertRegex(body, r"ROS2_ACK_REJECTED,\s*7U")

    def test_time_sync_keeps_microsecond_path(self):
        """校时继续保留高精度微秒链路，不受普通运动命令的毫秒门禁影响。"""
        _, body = function("Ros2Control_ProcessFrame")
        self.assertIn("Ros2Protocol_CommandExpired(", body)
        self.assertLess(body.index("Ros2Control_QueueTimeSyncReply("),
                        body.index("Ros2Protocol_CommandExpired("))
        _, reply = function("Ros2Control_QueueTimeSyncReply")
        self.assertIn("request->received_time_us", reply)


if __name__ == "__main__":
    unittest.main()
