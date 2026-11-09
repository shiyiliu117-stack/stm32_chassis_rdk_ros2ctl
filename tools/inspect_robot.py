#!/usr/bin/env python3
"""只读协议检查工具：默认只打印查询帧，指定 --port 才访问硬件。

先停止占用串口的 ROS driver；不要用第二个串口进程抢占实车控制链路。
不发送运动、使能、回零、清故障或心跳；不能用本工具替代控制节点。
实机读取需 pyserial；编解码和 --self-test 无第三方依赖。
"""
import argparse
import json
import struct
import time

LENGTHS = {0x31: 30, 0x32: 46, 0x34: 32, 0x35: 32, 0x36: 20,
           0x37: 20, 0x39: 12, 0x3B: 24, 0x46: 19, 0x55: 17,
           0x5B: 26, 0x5D: 20, 0x5F: 12, 0x64: 16, 0x67: 22,
           0x7F: 10}
MODULES = ("power", "host", "remote", "chassis", "probe", "rs485",
           "scan_motor", "lift_motor", "pulse_unsupported", "servo")


def crc16(data):
    value = 0xFFFF
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0xA001 if value & 1 else 0)
    return value


def frame(command, sequence=1, payload=b""):
    data = bytes((0xB5, 0x5B, command, sequence)) + payload
    return data + struct.pack("<H", crc16(data))


def take_frames(buffer):
    """处理分包/粘包和 CRC 错误；仅从完整且校验通过的帧提取信息。"""
    result = []
    while len(buffer) >= 4:
        if buffer[:2] != b"\xb5\x5b":
            del buffer[0]
            continue
        length = LENGTHS.get(buffer[2])
        if length is None:
            del buffer[0]
            continue
        if len(buffer) < length:
            break
        candidate = bytes(buffer[:length])
        if crc16(candidate[:-2]) != struct.unpack_from("<H", candidate, length - 2)[0]:
            del buffer[0]
            continue
        del buffer[:length]
        result.append(candidate)
    return result


def decode(data):
    command = data[2]
    result = {"command": f"0x{command:02X}", "sequence": data[3]}
    if command == 0x5B:
        version, chassis, flags, configured, compiled, ready, faulted = struct.unpack_from("<BBHIIII", data, 4)
        result.update(version=version, chassis=chassis, active=bool(flags & 1),
                      emergency=bool(flags & 2))
        for label, mask in (("configured", configured), ("compiled", compiled),
                            ("ready", ready), ("faulted", faulted)):
            result[label] = [name for bit, name in enumerate(MODULES) if mask & (1 << bit)]
    elif command == 0x46:
        position, rpm, status, flags, tick = struct.unpack_from("<ihHBI", data, 4)
        result.update(position_pulse=position, rpm=rpm, raw_status=status,
                      validity_flags=flags, sample_tick_ms=tick)
    elif command == 0x55:
        axis, position, valid, reserved, tick = struct.unpack_from("<BiBBI", data, 4)
        result.update(axis=axis, position_pulse=position, position_valid=bool(valid),
                      sample_tick_ms=tick, reserved=reserved)
    elif command == 0x7F:
        original, status, detail = struct.unpack_from("<BBH", data, 4)
        result.update(original_command=f"0x{original:02X}", ack=status, detail=detail)
    elif command == 0x64:
        servo, flags, angle, tick = struct.unpack_from("<BBfI", data, 4)
        result.update(servo=servo, command_valid=bool(flags & 1),
                      output_enabled=bool(flags & 2), applied_angle_deg=angle,
                      applied_tick_ms=tick)
    elif command == 0x67:
        axis, flags, position, error, tick, reserved = struct.unpack_from("<BBiIIH", data, 4)
        result.update(axis=axis, position_pulse=position, error_code=error,
                      sample_tick_ms=tick, reserved=reserved)
        names = ("position_valid", "motion_valid", "moving", "home_valid",
                 "homed", "limit_valid", "limit_active", "error_valid")
        result.update({name: bool(flags & (1 << bit)) for bit, name in enumerate(names)})
    else:
        return None
    return result


def self_test():
    assert crc16(b"123456789") == 0x4B37
    data = frame(0x5B, payload=struct.pack("<BBHIIII", 1, 1, 0, 31, 767, 31, 0))
    buffer = bytearray(b"noise" + data[:9])
    assert not take_frames(buffer)
    buffer.extend(data[9:] + data)
    assert len(take_frames(buffer)) == 2
    assert decode(data)["chassis"] == 1
    corrupt = bytearray(data)
    corrupt[-1] ^= 1
    assert take_frames(corrupt) == []
    servo = frame(0x64, payload=struct.pack("<BBfI", 2, 3, 90.0, 100))
    assert decode(servo)["applied_angle_deg"] == 90.0
    detail = frame(0x67, payload=struct.pack("<BBiIIH", 0, 0x3B, 123, 0, 100, 0))
    assert len(detail) == LENGTHS[0x67]
    assert decode(detail)["homed"] and not decode(detail)["moving"]
    print("inspect_robot codec: PASS")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="显式指定后才打开串口；默认只生成查询帧")
    parser.add_argument("--query", choices=("capabilities", "scan", "lift1", "lift2",
        "servo1", "servo2", "scan-detail", "lift1-detail", "lift2-detail"), default="capabilities")
    parser.add_argument("--seconds", type=float, default=2.0)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return
    if not 0 < args.seconds <= 60:
        parser.error("seconds 必须在 (0,60] 内")
    commands = {"capabilities": (0x5A, b""), "scan": (0x45, b""),
                "lift1": (0x54, b"\x01"), "lift2": (0x54, b"\x02"),
                "servo1": (0x63, b"\x01"), "servo2": (0x63, b"\x02"),
                "scan-detail": (0x66, b"\x00"), "lift1-detail": (0x66, b"\x01"),
                "lift2-detail": (0x66, b"\x02")}
    command, payload = commands[args.query]
    request = frame(command, payload=payload)
    if not args.port:
        print("只生成查询帧，未连接硬件：", request.hex(" "))
        return
    try:
        import serial
    except ImportError:
        parser.error("实机查询需要 pyserial；先在自己的 Python 环境安装")
    print("仅查询；请确保 ROS driver 已停止。查询不会续期运动租约。")
    with serial.Serial(args.port, 921600, timeout=0.1, exclusive=True) as port:
        port.write(request)
        deadline = time.monotonic() + args.seconds
        buffer = bytearray()
        while time.monotonic() < deadline:
            buffer.extend(port.read(256))
            for received in take_frames(buffer):
                decoded = decode(received)
                if decoded:
                    print(json.dumps(decoded, ensure_ascii=False))


if __name__ == "__main__":
    main()
