#!/usr/bin/env python3
"""视觉-电控串口联通检查：接收并解析电控上行遥测帧，可选发送下行探测帧。

上行（电控->视觉）16 字节：0x78 | color | pitch f32 | yaw f32 | hp u16 | progress | hurt | 保留/回执 | 0x88
下行（视觉->电控）16 字节：0xFF | func | 13 字节载荷 | 0x0D
不需要 pyserial；--rx-test 另需系统命令 fuser 检查串口占用。
"""

import argparse
import fcntl
import glob
import os
import secrets
import struct
import subprocess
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


def open_port(path, baud, *, exclusive=False):
    """以 8N1、无流控、原始模式打开串口，返回文件描述符。"""
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    if exclusive:
        try:
            fcntl.ioctl(fd, termios.TIOCEXCL)
        except OSError:
            os.close(fd)
            raise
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


def build_aim(pitch_deg, yaw_deg, distance_m=1.0, fire=0):
    """生成 0xEC 自瞄指令帧：[2] fire，[3..6] pitch，[7..10] yaw，[11..14] distance，小端 float。"""
    return (bytes([DOWN_SOF, 0xEC, fire]) + struct.pack('<fff', pitch_deg, yaw_deg, distance_m)
            + bytes([DOWN_EOF]))


def wrap_deg(a):
    """把角度回绕到 [-180, 180)。"""
    return (a + 180.0) % 360.0 - 180.0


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


def rx_test(path, baud):
    """专用诊断帧逐次验证测试位 0→1→0；只有三个不同序号均收到匹配回执才通过。"""
    path = os.path.realpath(path)
    busy = subprocess.run(['fuser', path], capture_output=True, text=True)
    if busy.returncode != 1 or busy.stderr.strip():
        print(f'串口已被占用或无法确认空闲，取消测试：{busy.stdout} {busy.stderr}')
        return 1

    fd = open_port(path, baud, exclusive=True)
    try:
        buf = bytearray()
        first_seq = 1 + secrets.randbelow(125)
        for seq, bit in enumerate((0, 1, 0), first_seq):
            # 专用功能码，只向局部对象解码，不发送自瞄或底盘指令。
            frame = struct.pack('<BBB4sB7xB', DOWN_SOF, 0xD2, bit, b'TEST', seq, DOWN_EOF)
            expected = (seq << 1) | bit
            deadline = time.monotonic() + 1.0
            next_send = 0.0
            while time.monotonic() < deadline:
                now = time.monotonic()
                if now >= next_send:
                    if os.write(fd, frame) != FRAME_LEN:
                        raise OSError('诊断帧写入不完整')
                    next_send = now + 0.1
                try:
                    buf += os.read(fd, 4096)
                except BlockingIOError:
                    pass
                frames, _, buf = extract_frames(buf)
                if any(decode_uplink(f)['reserved'] == expected for f in frames):
                    print(f'收到电控回执：序号={seq} 测试位={bit}')
                    break
                time.sleep(0.002)
            else:
                print(f'未收到匹配回执：序号={seq} 测试位={bit}，请确认电控已更新诊断固件')
                return 1
    finally:
        os.close(fd)
    print('接收测试通过：0 → 1 → 0（仅验证诊断帧往返与载荷解析，不执行控制）')
    return 0


def check_port(path, args):
    """在指定串口上收发 args.duration 秒，返回收到的有效上行帧数。"""
    print(f'\n=== {path} @ {args.baud} 8N1 ===')
    try:
        fd = open_port(path, args.baud)
    except OSError as e:
        print(f'打开失败：{e}')
        return 0
    # 可选独立发送口：排查电控 RX 接在另一个 USB 转 TTL 上的情况
    tx_fd = open_port(args.tx_port, args.baud) if args.tx_port else fd
    buf, raw_head = bytearray(), bytearray()
    total_bytes = good = dropped = sent = 0
    first_t = last_t = None
    last_info = None
    probe = build_downlink(args.func)
    # 自瞄下行测试：以第一帧有效上行姿态为基准，持续下发固定的目标角
    aim_base = aim_frame = None
    yaw_trace = []
    reserved_seen = []
    pitch_trace = []
    next_send = time.monotonic()
    end = time.monotonic() + args.duration
    try:
        while time.monotonic() < end:
            now = time.monotonic()
            if aim_frame is not None and now >= next_send:
                os.write(tx_fd, aim_frame)
                sent += 1
                next_send = now + 1.0 / args.send_hz
            elif args.send and now >= next_send:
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
                # 坏帧（无校验）会出现离谱角度，基准只取物理范围内的值
                sane = abs(info['pitch_deg']) <= 90 and abs(info['yaw_deg']) <= 180
                if args.aim_test is not None and sane:
                    if aim_base is None:
                        aim_base = (info['pitch_deg'], info['yaw_deg'])
                        target_yaw = wrap_deg(aim_base[1] + args.aim_test)
                        target_pitch = aim_base[0] + args.aim_pitch
                        aim_frame = build_aim(target_pitch, target_yaw)
                        print(f'自瞄测试基准 pitch={aim_base[0]:+.2f}° yaw={aim_base[1]:+.2f}°，'
                              f'下发目标 pitch={target_pitch:+.2f}° yaw={target_yaw:+.2f}°'
                              '（distance=1.0, fire=0）')
                        print(f'下行帧：{fmt(aim_frame)}')
                    yaw_trace.append((time.monotonic(), info['yaw_deg']))
                    pitch_trace.append(info['pitch_deg'])
                    reserved_seen.append(info['reserved'])
                if good <= args.show:
                    print(f'[{good}] {fmt(f)}')
                    print(f'     颜色={COLOR_NAME.get(info["color"], hex(info["color"]))} '
                          f'pitch={info["pitch_deg"]:+.3f}° yaw={info["yaw_deg"]:+.3f}° '
                          f'hp={info["hp"]} 阶段={info["progress"]} 受伤={info["hurt"]}')
    finally:
        os.close(fd)
        if tx_fd != fd:
            os.close(tx_fd)

    print(f'收到 {total_bytes} 字节，有效上行帧 {good} 个，丢弃字节 {dropped} 个', end='')
    if args.aim_test is not None:
        print(f'，已从 {args.tx_port or path} 发送 0xEC 自瞄帧 {sent} 个')
    else:
        print(f'，已发送下行探测帧 {sent} 个（功能码 0x{args.func:02X}）' if args.send else '')
    if good >= 2 and last_t > first_t:
        print(f'上行帧率约 {(good - 1) / (last_t - first_t):.1f} Hz')
    if last_info:
        print(f'最后一帧：pitch={last_info["pitch_deg"]:+.3f}° yaw={last_info["yaw_deg"]:+.3f}° '
              f'hp={last_info["hp"]}')
    if args.aim_test is not None and aim_base and yaw_trace:
        t0 = yaw_trace[0][0]
        for k in range(1, int(args.duration) + 1):
            pts = [y for t, y in yaw_trace if k - 1 <= t - t0 < k]
            if pts:
                print(f'  第 {k} 秒 云台 yaw 中位数 {sorted(pts)[len(pts) // 2]:+.2f}°')
        if reserved_seen:
            first_r, last_r = reserved_seen[0], reserved_seen[-1]
            print(f'上行保留字节[14]：开始 {first_r}，结束 {last_r}，出现过的值 {sorted(set(reserved_seen))[:10]}'
                  '（电控若回填 0xEC 接收计数，结束值应持续增长）')
        if args.aim_pitch:
            tail = sorted(pitch_trace[-50:])
            dp = tail[len(tail) // 2] - aim_base[0]
            print(f'云台 pitch 相对基准变化 {dp:+.2f}°（期望约 {args.aim_pitch:+.2f}°，正=抬头）')
            if abs(dp) > abs(args.aim_pitch) * 0.5:
                print('pitch 方向' + ('一致' if dp * args.aim_pitch > 0 else '相反：电控 pitch 目标符号与上行符号不一致'))
        moved = wrap_deg(sorted(y for _, y in yaw_trace[-50:])[len(yaw_trace[-50:]) // 2] - aim_base[1])
        print(f'云台 yaw 相对基准变化 {moved:+.2f}°（期望约 {args.aim_test:+.2f}°）')
        if args.aim_test:
          print('结论：' + ('电控已响应 0xEC 自瞄指令' if abs(moved) > abs(args.aim_test) * 0.5
                          else '云台没有跟随，问题在电控侧（接线 / 自瞄档位 / 控制未使用 Telemetry_AutoAim）'))
    if total_bytes and not good:
        print(f'有数据但没有合法帧，前 {len(raw_head)} 字节：{fmt(raw_head)}')
        print('可能原因：波特率不对、这个口不是电控视觉链路、或帧格式不一致')
    if not total_bytes:
        print('没有收到任何字节')
    return good


def loopback(path, args):
    """TXD 短接 RXD 时发 100 帧 0xEC 测试帧，统计能否原样收回。"""
    frame = build_aim(0.0, 0.0, -1.0)   # distance=-1：即使误接电控也会被忽略
    fd = open_port(path, args.baud)
    got = bytearray()
    try:
        for _ in range(100):
            os.write(fd, frame)
            time.sleep(0.01)
            try:
                got += os.read(fd, 4096)
            except BlockingIOError:
                pass
        time.sleep(0.05)
        try:
            got += os.read(fd, 4096)
        except BlockingIOError:
            pass
    finally:
        os.close(fd)
    n = bytes(got).count(frame)
    print(f'回环自检 {path}：发送 100 帧，原样收回 {n} 帧，共收到 {len(got)} 字节')
    print('TX 正常' if n >= 95 else 'TX 异常：没收回，检查模块 TXD 或是否真的短接了 TXD-RXD')
    return 0 if n >= 95 else 1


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
    parser.add_argument('--aim-test', type=float, metavar='YAW_OFFSET_DEG',
                        help='自瞄下行测试：持续下发 yaw=当前+偏移 的 0xEC 帧（fire=0），云台会转动')
    parser.add_argument('--aim-pitch', type=float, default=0.0, metavar='PITCH_OFFSET_DEG',
                        help='配合 --aim-test：pitch 目标 = 当前 + 偏移（正 = 抬头），限 ±10°')
    parser.add_argument('--tx-port', help='下行帧改从这个串口发出（默认与接收口相同）')
    parser.add_argument('--loopback', action='store_true',
                        help='回环自检：先把 USB 转 TTL 的 TXD 和 RXD 短接（断开电控）')
    parser.add_argument('--selftest', action='store_true', help='只做离线解码自测')
    parser.add_argument('--rx-test', action='store_true',
                        help='独占指定串口，使用 0xD2 诊断帧验证电控回执，不发送控制指令')
    args = parser.parse_args()

    if args.rx_test:
        if not args.port or len(args.port) != 1:
            parser.error('--rx-test 需要用 -p 明确指定一个空闲串口')
        if (args.send or args.aim_test is not None or args.aim_pitch or args.loopback
                or args.selftest or args.tx_port or args.func):
            parser.error('--rx-test 不能与其他测试模式或自定义功能码混用')
        try:
            return rx_test(args.port[0], args.baud)
        except OSError as exc:
            print(f'接收测试失败：{exc}')
            return 1
    if args.selftest:
        return selftest()
    if args.loopback:
        if not args.port or len(args.port) != 1:
            parser.error('--loopback 需要用 -p 明确指定一个串口')
        return loopback(args.port[0], args)
    if args.send and args.func == 0xED:
        parser.error('0xED 是底盘导航指令，会让底盘响应，探测时不要用')
    if args.send and args.func == 0xEC:
        parser.error('0xEC 全零载荷会把云台拉到 pitch=0/yaw=0，请改用 --aim-test')
    if args.aim_test is not None:
        if abs(args.aim_test) > 15:
            parser.error('--aim-test 偏移限制在 ±15° 以内')
        if abs(args.aim_pitch) > 10:
            parser.error('--aim-pitch 偏移限制在 ±10° 以内')
        if args.send_hz < 50:
            args.send_hz = 100.0   # 电控 100ms 内无新帧会退出自瞄
        if not args.port or len(args.port) != 1:
            parser.error('--aim-test 需要用 -p 明确指定一个串口')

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
