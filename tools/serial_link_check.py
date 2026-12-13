#!/usr/bin/env python3
"""视觉-电控串口联通检查：接收并解析电控上行遥测帧，可选发送下行探测帧。

上行（电控->视觉）16 字节：0x78 | color | pitch f32 | yaw f32 | hp u16 | progress | hurt | 0x00 | 0x88
下行（视觉->电控）16 字节：0xFF | func | 13 字节载荷 | 0x0D
只依赖 Python 标准库（termios），不需要 pyserial。
"""

import argparse
import glob
import os
import struct
import sys
import termios
import time

FRAME_LEN = 16
UP_SOF, UP_EOF = 0x78, 0x88
DOWN_SOF, DOWN_EOF = 0xFF, 0x0D
COLOR_NAME = {0: '未开始', 1: '红', 2: '蓝'}
SELFTEST_BYTES = bytes.fromhex('78 00 00 00 80 3F 00 00 00 C0 2C 01 00 00 00 88')
BAUD = {9600: termios.B9600, 115200: termios.B115200, 230400: termios.B230400,
        460800: termios.B460800, 921600: termios.B921600}


def open_port(path, baud):
    """以 8N1、无流控、原始模式打开串口，返回文件描述符。"""
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attr = termios.tcgetattr(fd)
    attr[0] = 0                                                # iflag：关闭软件流控和字符转换
    attr[1] = 0                                                # oflag：原始输出
    attr[2] = termios.CS8 | termios.CREAD | termios.CLOCAL     # cflag：8N1，无硬件流控
    attr[3] = 0                                                # lflag：非规范模式，无回显
    attr[4] = attr[5] = BAUD[baud]
    attr[6][termios.VMIN] = 0
    attr[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attr)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def decode_uplink(frame):
    """把一帧上行字节解码为字典；帧头帧尾不对时返回 None。"""
    if len(frame) != FRAME_LEN or frame[0] != UP_SOF or frame[15] != UP_EOF:
        return None
    color, pitch, yaw, hp, progress, hurt, reserved = struct.unpack_from('<BffHBBB', frame, 1)
    return {'color': color, 'pitch_deg': pitch, 'yaw_deg': yaw, 'hp': hp,
            'progress': progress, 'hurt': hurt, 'reserved': reserved}


def build_downlink(func):
    """生成下行探测帧：载荷全 0，只用于让电控侧 Telemetry_Downlink 记录到帧。"""
    return bytes([DOWN_SOF, func]) + bytes(13) + bytes([DOWN_EOF])


def extract_frames(buf):
    """从字节缓冲中按帧头帧尾重新同步并取出完整帧，返回 (帧列表, 丢弃字节数, 剩余缓冲)。"""
    frames, dropped, i = [], 0, 0
    while len(buf) - i >= FRAME_LEN:
        if buf[i] == UP_SOF and buf[i + FRAME_LEN - 1] == UP_EOF:
            frames.append(bytes(buf[i:i + FRAME_LEN]))
            i += FRAME_LEN
        else:
            i += 1
            dropped += 1
    return frames, dropped, buf[i:]


def fmt(frame):
    return ' '.join(f'{b:02X}' for b in frame)


def check_port(path, args):
    """在指定串口上收发 args.duration 秒，返回收到的有效上行帧数。"""
    print(f'\n=== {path} @ {args.baud} 8N1 ===')
    try:
        fd = open_port(path, args.baud)
    except OSError as e:
        print(f'打开失败：{e}')
        return 0
    buf, raw_head = bytearray(), bytearray()
    total_bytes = good = dropped = sent = 0
    first_t = last_t = None
    last_info = None
    probe = build_downlink(args.func)
    next_send = time.monotonic()
    end = time.monotonic() + args.duration
    try:
        while time.monotonic() < end:
            now = time.monotonic()
            if args.send and now >= next_send:
                os.write(fd, probe)
                sent += 1
                next_send = now + 1.0 / args.send_hz
            try:
                chunk = os.read(fd, 4096)
            except BlockingIOError:
                chunk = b''
            if not chunk:
                time.sleep(0.002)
                continue
            total_bytes += len(chunk)
            if len(raw_head) < 64:
                raw_head += chunk[:64 - len(raw_head)]
            buf += chunk
            frames, d, buf = extract_frames(buf)
            dropped += d
            for f in frames:
                info = decode_uplink(f)
                good += 1
                last_t = time.monotonic()
                first_t = first_t or last_t
                last_info = info
                if good <= args.show:
                    print(f'[{good}] {fmt(f)}')
                    print(f'     颜色={COLOR_NAME.get(info["color"], hex(info["color"]))} '
                          f'pitch={info["pitch_deg"]:+.3f}° yaw={info["yaw_deg"]:+.3f}° '
                          f'hp={info["hp"]} 阶段={info["progress"]} 受伤={info["hurt"]}')
    finally:
        os.close(fd)

    print(f'收到 {total_bytes} 字节，有效上行帧 {good} 个，丢弃字节 {dropped} 个', end='')
    print(f'，已发送下行探测帧 {sent} 个（功能码 0x{args.func:02X}）' if args.send else '')
    if good >= 2 and last_t > first_t:
        print(f'上行帧率约 {(good - 1) / (last_t - first_t):.1f} Hz')
    if last_info:
        print(f'最后一帧：pitch={last_info["pitch_deg"]:+.3f}° yaw={last_info["yaw_deg"]:+.3f}° '
              f'hp={last_info["hp"]}')
    if total_bytes and not good:
        print(f'有数据但没有合法帧，前 {len(raw_head)} 字节：{fmt(raw_head)}')
        print('可能原因：波特率不对、这个口不是电控视觉链路、或帧格式不一致')
    if not total_bytes:
        print('没有收到任何字节')
    return good


def selftest():
    """离线检查解码器：md 协议第三节的固定样本应解出 pitch=+1、yaw=-2、hp=300。"""
    info = decode_uplink(SELFTEST_BYTES)
    ok = (info and info['pitch_deg'] == 1.0 and info['yaw_deg'] == -2.0 and info['hp'] == 300)
    print(f'解码器自测：{fmt(SELFTEST_BYTES)} -> {info}')
    print('自测通过' if ok else '自测失败')
    return 0 if ok else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('-p', '--port', action='append',
                        help='串口路径，可重复；默认依次尝试 /dev/ttyACM* 和 /dev/ttyUSB*')
    parser.add_argument('-b', '--baud', type=int, default=115200, choices=sorted(BAUD))
    parser.add_argument('-t', '--duration', type=float, default=5.0, help='每个口监听秒数')
    parser.add_argument('--show', type=int, default=5, help='打印前几帧明细')
    parser.add_argument('--send', action='store_true',
                        help='同时发送下行探测帧（电控需在调试器里看 Telemetry_Downlink 确认）')
    parser.add_argument('--func', type=lambda s: int(s, 0), default=0x00,
                        help='下行探测帧功能码，默认 0x00（电控只记录不动作）')
    parser.add_argument('--send-hz', type=float, default=10.0)
    parser.add_argument('--selftest', action='store_true', help='只做离线解码自测')
    args = parser.parse_args()

    if args.selftest:
        return selftest()
    if args.send and args.func == 0xED:
        parser.error('0xED 是底盘导航指令，会让底盘响应，探测时不要用')

    ports = args.port or sorted(glob.glob('/dev/ttyACM*')) + sorted(glob.glob('/dev/ttyUSB*'))
    if not ports:
        print('没有找到 /dev/ttyACM* 或 /dev/ttyUSB*')
        return 1
    results = {p: check_port(p, args) for p in ports}
    print('\n=== 结论 ===')
    for p, n in results.items():
        print(f'{p}: {"能收到电控上行帧" if n else "未收到合法上行帧"}')
    return 0 if any(results.values()) else 1


if __name__ == '__main__':
    sys.exit(main())
