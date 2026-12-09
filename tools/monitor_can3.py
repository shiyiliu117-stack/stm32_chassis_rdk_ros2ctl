"""只读监听 USART1，打印 CRC 正确的 CAN3 原始帧和 IMU 接收状态。"""
import argparse
import struct
import time

import serial


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return crc


def packets(buffer):
    """增量解析混合遥测流，保留跨读取边界的半帧。"""
    while len(buffer) >= 3:
        pos = buffer.find(b'\xb5\x5b')
        if pos < 0:
            del buffer[:-1]
            return
        del buffer[:pos]
        if len(buffer) < 3:
            return
        length = {0x6F: 28, 0x69: 46}.get(buffer[2])
        if length is None:
            del buffer[:1]
            continue
        if len(buffer) < length:
            return
        frame = bytes(buffer[:length])
        if crc16(frame[:-2]) != int.from_bytes(frame[-2:], 'little'):
            del buffer[:1]
            continue
        del buffer[:length]
        yield frame


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port', nargs='?', default='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0')
    parser.add_argument('--seconds', type=float, default=10)
    args = parser.parse_args()
    buffer = bytearray()
    raw_count = status_count = 0
    with serial.Serial(args.port, 921600, timeout=0.1, exclusive=True) as port:
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            buffer.extend(port.read(2048))
            for frame in packets(buffer):
                if frame[2] == 0x69:
                    status_count += 1
                    mask, received, overflow, lost = struct.unpack_from('<4I', frame, 16)
                    if status_count % 10 == 1:
                        print(f'status flags={frame[5]:#04x} mask={mask:#x} rx={received} overflow={overflow} fifo_lost={lost}')
                    continue
                raw_count += 1
                tick, arb_id, count = struct.unpack_from('<III', frame, 6)
                kind = 'EXT' if frame[4] else 'STD'
                dlc = frame[5]
                print(f'{tick}ms #{count} {kind} {arb_id:#x} DLC={dlc} {frame[18:18+dlc].hex(" ")}')
    print(f'CRC有效：原始帧 {raw_count}，状态帧 {status_count}')


if __name__ == '__main__':
    main()
