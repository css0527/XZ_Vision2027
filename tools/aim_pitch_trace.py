#!/usr/bin/env python3
"""自瞄 pitch 方向静态检查：在 launch 运行时，对比云台当前 pitch 与视觉下发的目标 pitch。

用法：电控不进自瞄档（云台不跟随），把装甲板举到相机画面中心上方，然后运行
    python3 tools/aim_pitch_trace.py -t 5
目标在画面上方时，下发 pitch 应大于当前 pitch（抬头为正）。
"""

import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rm_interfaces.msg import Armors, GimbalCmd, SerialReceiveData


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('-t', '--duration', type=float, default=5.0)
    args = parser.parse_args()

    rclpy.init()
    node = Node('aim_pitch_trace')
    state = {'pitch': None, 'cam_y': None, 'cam_z': None}
    rows = []

    def on_serial(msg):
        state['pitch'] = msg.pitch

    def on_armors(msg):
        if msg.armors:
            # 相机光学系下 y 向下为正，取第一块装甲板
            state['cam_y'] = msg.armors[0].pose.position.y
            state['cam_z'] = msg.armors[0].pose.position.z

    def on_cmd(msg):
        if msg.distance >= 0 and state['pitch'] is not None:
            rows.append((state['pitch'], msg.pitch, msg.exp_pitch, msg.distance,
                         state['cam_y'], state['cam_z']))

    node.create_subscription(SerialReceiveData, '/serial/receive', on_serial,
                             qos_profile_sensor_data)
    node.create_subscription(Armors, '/armor_detector/armors', on_armors, qos_profile_sensor_data)
    node.create_subscription(GimbalCmd, '/armor_solver/cmd_gimbal', on_cmd,
                             qos_profile_sensor_data)
    end = time.time() + args.duration
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)

    if not rows:
        print('没有收到有效指令（distance>=0），确认 launch 在跑且画面里识别到了装甲板')
        return 1
    print(' 当前pitch  下发pitch  期望pitch  距离m   相机系y(下正)  相机系z')
    for r in rows[::max(1, len(rows) // 15)]:
        cy = f'{r[4]:+.3f}' if r[4] is not None else '  -  '
        cz = f'{r[5]:.3f}' if r[5] is not None else ' - '
        print(f'{r[0]:+8.2f}  {r[1]:+8.2f}  {r[2]:+8.2f}  {r[3]:5.2f}   {cy:>10}   {cz:>6}')
    diff = sorted(r[1] - r[0] for r in rows)[len(rows) // 2]
    # 理想情况（相机在 pitch 轴上且与枪管平行）：下发 - 当前 ≈ 装甲板相对光轴的仰角
    pairs = [(r[1] - r[0], math.degrees(math.atan2(-r[4], r[5]))) for r in rows
             if r[4] is not None and r[5]]
    if pairs:
        elev = sorted(e for _, e in pairs)[len(pairs) // 2]
        bias = sorted(d - e for d, e in pairs)[len(pairs) // 2]
        print(f'装甲板相对光轴仰角：{elev:+.2f}°（正 = 在光轴上方）')
        print(f'系统偏差 = (下发 - 当前) - 仰角 ≈ {bias:+.2f}°')
        print('  偏差来自 gimbal2camera 的 xyz/rpy、弹道补偿和 angle_offset；'
              '|偏差| 大于 2° 说明相机外参与实际安装不符')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
