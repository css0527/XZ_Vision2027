"""离线验收：用模拟 HAL 和虚拟串口测试真实电控解析代码，不连接任何物理设备。"""

import ctypes
import errno
import os
from pathlib import Path
import pty
import select
import subprocess
import sys
import tempfile
import time
import unittest

from serial_link_check import build_aim, decode_uplink

ROOT = Path(__file__).resolve().parents[1]
HAL_STUB = r'''
#include <stdint.h>
#include <string.h>
#include "Telemetry.h"
typedef struct { void* hdmarx; int gState; } UART_HandleTypeDef;
UART_HandleTypeDef huart7;
#define HAL_UART_STATE_READY 0
#define HAL_UARTEx_ReceiveToIdle_DMA(...) ((void)0)
#define __HAL_DMA_DISABLE_IT(...) ((void)0)
#define SCB_CleanInvalidateDCache_by_Addr(...) ((void)0)
#define SCB_InvalidateDCache_by_Addr(...) ((void)0)
#define SCB_CleanDCache_by_Addr(...) ((void)0)
#define Gimbal_Pitch2_Get_Imu_Rad() 0.0f
#define INS_Get_Yaw_Angle() 0.0f
struct {
    struct { uint16_t current_HP; } robot_status;
    struct { uint8_t game_progress; } game_status;
    struct { uint8_t HP_deduction_reason; } hurt_data;
} Referee_System_Info;
uint32_t tick;
#define HAL_GetTick() tick
uint8_t uplink[16];
#define HAL_UART_Transmit_DMA(uart, data, len) (memcpy(uplink, data, len), 0)

/* 验证诊断接收没有改动任何控制字段，包括 updated 和原始下行缓存。 */
int controls_unchanged(void)
{
    static const Telemetry_AutoAim_Typedef aim = {0};
    static const Telemetry_ChassisNav_Typedef nav = {0};
    static const Telemetry_Downlink_Typedef raw = {0};
    return memcmp(&Telemetry_AutoAim, &aim, sizeof(aim)) == 0
        && memcmp(&Telemetry_ChassisNav, &nav, sizeof(nav)) == 0
        && memcmp(&Telemetry_Downlink, &raw, sizeof(raw)) == 0;
}
'''


class SerialRxTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        folder = Path(tmp.name)
        (folder / 'main.h').write_text(HAL_STUB)
        for name in ('Gimbal', 'Gimbal_Yaw', 'Referee_System', 'INS_Task'):
            (folder / f'{name}.h').touch()
        so = folder / 'telemetry.so'
        subprocess.run(['gcc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-shared', '-fPIC',
                        '-I', tmp.name, '-I', str(ROOT / 'chuankou'),
                        str(ROOT / 'chuankou/Telemetry.c'), '-o', str(so)], check=True)
        cls.mcu = ctypes.CDLL(str(so))
        cls.mcu.Telemetry_OnRx.argtypes = [ctypes.c_char_p, ctypes.c_uint16]
        for name in ('Telemetry_Init', 'Telemetry_OnRx', 'Telemetry_Update'):
            getattr(cls.mcu, name).restype = None

    def setUp(self):
        self.tick = ctypes.c_uint32.in_dll(self.mcu, 'tick')
        self.tick.value = 0
        self.mcu.Telemetry_Init()

    def receive(self, data):
        self.mcu.Telemetry_OnRx(data, len(data))
        self.mcu.Telemetry_Update()
        return bytes((ctypes.c_uint8 * 16).in_dll(self.mcu, 'uplink'))

    def test_parser_in_memory(self):
        # 正式帧仅交给本进程中的 C 解析器，不写入任何设备。
        fire = ctypes.c_uint8.in_dll(self.mcu, 'Telemetry_AutoAim')
        for bit in (0, 1, 0, 1):
            frame = build_aim(0, 0, fire=bit)
            self.receive(frame[:5])
            self.receive(frame[5:])
            self.assertEqual(fire.value, bit)
        self.receive(build_aim(0, 0, distance_m=-1))
        self.assertEqual(fire.value, 0)

    def test_non_finite_rejected(self):
        # 先进入“有效目标 + 建议开火”状态
        fire = ctypes.c_uint8.in_dll(self.mcu, 'Telemetry_AutoAim')
        self.receive(build_aim(0, 0, distance_m=1.0, fire=1))
        self.assertEqual(fire.value, 1)
        # NaN/Inf 距离必须按无目标处理：清除开火建议且不当作有效目标
        for bad in (float('nan'), float('inf'), float('-inf')):
            self.receive(build_aim(0, 0, distance_m=1.0, fire=1))
            self.assertEqual(fire.value, 1)
            self.receive(build_aim(0, 0, distance_m=bad, fire=1))
            self.assertEqual(fire.value, 0, bad)

    def run_probe(self, respond=True):
        master, slave = pty.openpty()
        self.addCleanup(os.close, master)
        path = os.ttyname(slave)
        os.close(slave)
        cmd = [sys.executable, '-B', str(ROOT / 'tools/serial_link_check.py'),
               '--rx-test', '-p', path]
        seen = []
        with subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as proc:
            deadline = time.monotonic() + 4
            buf = bytearray()
            while proc.poll() is None and time.monotonic() < deadline:
                if not select.select([master], [], [], 0.02)[0]:
                    continue
                try:
                    buf += os.read(master, 4096)
                except OSError as exc:
                    if exc.errno != errno.EIO:
                        raise
                    time.sleep(0.005)  # 等待子进程打开从端
                    continue
                while len(buf) >= 16:
                    frame, buf = bytes(buf[:16]), buf[16:]
                    self.assertEqual(frame[:2], b'\xff\xd2')
                    seen.append(frame[2])
                    reply = bytearray(self.receive(frame))
                    self.assertTrue(self.mcu.controls_unchanged())
                    if not respond:
                        reply[14] ^= 1  # 保留有效帧头尾，但返回错误的测试位
                    os.write(master, reply)
            if proc.poll() is None:
                proc.kill()
                self.fail('诊断脚本未在预期时间内结束')
            output = proc.stdout.read().decode()
            self.assertEqual(proc.returncode, 0 if respond else 1, output)
            self.assertTrue(seen, output)
        return seen

    def test_diagnostic_only(self):
        seen = self.run_probe()
        # 允许串口调度延迟导致的同位重试。
        self.assertEqual([seen[0]] + [b for a, b in zip(seen, seen[1:]) if b != a], [0, 1, 0])
        self.tick.value = 100
        self.assertEqual(decode_uplink(self.receive(b''))['reserved'], 0)

    def test_wrong_ack(self):
        self.assertEqual(set(self.run_probe(respond=False)), {0})

    def test_busy_port(self):
        master, slave = pty.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        result = subprocess.run([sys.executable, '-B', str(ROOT / 'tools/serial_link_check.py'),
                                 '--rx-test', '-p', os.ttyname(slave)], timeout=3, capture_output=True)
        self.assertEqual(result.returncode, 1)
        self.assertIn('占用', result.stdout.decode())
        self.assertFalse(select.select([master], [], [], 0)[0])


if __name__ == '__main__':
    unittest.main()
