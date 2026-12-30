#!/usr/bin/env python3
"""开火建议诊断：统计 /armor_solver/cmd_gimbal 的 fire_advice 与云台对准误差。

用法（在 XZ_Vision2027 的 pixi 环境中，launch 运行时对着装甲板测试）：
    python tools/fire_advice_trace.py -t 5

fire_advice=1 需要同时满足：
  1) 云台当前姿态与瞄准点误差在开火窗口内（可用 yaw_diff/pitch_diff 估算）；
  2) 加 controller_delay 后预测的瞄准点与当前瞄准点误差也在窗口内（消息里没有，无法直接统计）；
  3) top2 等板模式下，弹丸命中时刻要有装甲板经过瞄准点。
若“fire=0 但云台误差在窗口内”的帧很多，说明卡在第 2/3 项；否则是云台还没对准或抖动。
"""

import argparse
import math
import time

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rm_interfaces.msg import GimbalCmd, Target
except ImportError as exc:
    raise SystemExit(
        f'导入 ROS 环境失败：{exc}\n'
        '请在 XZ_Vision2027 工作空间的 pixi 环境中运行（不要 source /opt/ros/humble）：\n'
        '  export PATH="$HOME/.pixi/bin:$PATH"\n'
        '  eval "$(pixi shell-hook --shell bash)"\n'
        '  source install/setup.bash\n'
        '  python tools/fire_advice_trace.py -t 5'
    ) from exc

SHOOTING_RANGE_W = 0.135  # m，与 armor_solver_params.yaml 保持一致
SHOOTING_RANGE_H = 0.135
PITCH_INCLINED = math.radians(15.0)
MAX_OUT_ERROR = {0: 1.0, 1: 0.7, 2: 1.8}  # 与 armor_solver_params.yaml 的 topN.max_out_error 保持一致


def chord(distance, angle_rad):
    """距离 distance 处夹角 angle_rad 对应的弦长（与 get_termination_dis 一致）。"""
    return abs(2.0 * distance * math.sin(angle_rad / 2.0))


def median(values):
    s = sorted(values)
    return s[len(s) // 2] if s else float('nan')


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('-t', '--duration', type=float, default=5.0, help='统计时长，单位秒')
    parser.add_argument('--width', type=float, default=SHOOTING_RANGE_W,
                        help='开火宽度窗口 shooting_range_width，单位米')
    parser.add_argument('--height', type=float, default=SHOOTING_RANGE_H,
                        help='开火高度窗口 shooting_range_height，单位米')
    args = parser.parse_args()

    rclpy.init()
    node = Node('fire_advice_trace')
    state = {'top_level': 0, 'v_yaw': 0.0, 'speed': 0.0}
    fire_frames = []   # (monotonic, GimbalCmd, top_level)
    idle_frames = []   # (GimbalCmd, top_level)
    gimbal_ok_idle = {}
    total = 0
    top_counts = {}
    v_yaws = []
    speeds = []

    def on_target(msg):
        if msg.tracking:
            state['top_level'] = int(msg.top_level)
            state['v_yaw'] = abs(msg.v_yaw)
            state['speed'] = math.hypot(msg.velocity.x, msg.velocity.y)

    def on_cmd(msg):
        nonlocal total
        if msg.distance < 0:
            return  # 无目标帧不计入
        total += 1
        level = state['top_level']
        top_counts[level] = top_counts.get(level, 0) + 1
        v_yaws.append(state['v_yaw'])
        speeds.append(state['speed'])
        if msg.fire_advice:
            fire_frames.append((time.monotonic(), msg, level))
            return
        idle_frames.append((msg, level))
        error_rate = MAX_OUT_ERROR.get(level, 0.7)
        yaw_err = abs(math.radians(msg.yaw_diff))
        pitch_err = abs(math.radians(msg.pitch_diff))
        # cos(yaw_inclined) 未知，按上限 1 估算；pitch 倾斜按 15° 估算
        if (chord(msg.distance, yaw_err) <= args.width / 2.0 * error_rate
                and chord(msg.distance, pitch_err)
                <= args.height / 2.0 * math.cos(PITCH_INCLINED) * error_rate):
            gimbal_ok_idle[level] = gimbal_ok_idle.get(level, 0) + 1

    node.create_subscription(GimbalCmd, '/armor_solver/cmd_gimbal', on_cmd,
                             qos_profile_sensor_data)
    node.create_subscription(Target, '/armor_solver/target', on_target,
                             qos_profile_sensor_data)

    end = time.monotonic() + args.duration
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)

    if total == 0:
        print('没有收到有效指令（distance>=0），确认 launch 在跑且画面里识别到了装甲板')
        return 1

    runs = []
    start = prev = None
    for t, _, _ in fire_frames:
        if prev is None or t - prev > 0.02:   # 间隔超过 20 ms 视为新的一段
            if start is not None:
                runs.append(prev - start)
            start = t
        prev = t
    if start is not None:
        runs.append(prev - start)

    def fmt_counts(counts):
        return '，'.join(f'top{k}: {v}' for k, v in sorted(counts.items()))

    fire_ms = sum(runs) * 1000.0
    print(f'统计 {args.duration:.1f}s，有效目标帧 {total} 帧（{total / args.duration:.1f} Hz）')
    print(f'top_level 帧数：{fmt_counts(top_counts)}')
    print(f'fire_advice=1：{len(fire_frames)} 帧'
          f'（{100.0 * len(fire_frames) / total:.1f}%），{len(runs)} 段，'
          f'累计 {fire_ms:.0f} ms，最长 {max(runs, default=0.0) * 1000.0:.0f} ms')
    print(f'fire=0 但云台误差在开火窗口内：{sum(gimbal_ok_idle.values())} 帧'
          f'（{fmt_counts(gimbal_ok_idle) or "无"}）'
          '，卡在 0.12s 延迟预测/等板门控')
    print(f'fire=0 且云台误差超窗口：{len(idle_frames) - sum(gimbal_ok_idle.values())} 帧'
          '（云台没对准或抖动）')
    if idle_frames:
        yaw_diffs = [m.yaw_diff for m, _ in idle_frames]
        pitch_diffs = [m.pitch_diff for m, _ in idle_frames]
        abs_yaw = [abs(d) for d in yaw_diffs]
        print('未开火帧 yaw_diff：带符号中位数 {:+.2f}°，|yaw_diff| 中位数 {:.2f}°'
              '（p25 {:.2f}°，p75 {:.2f}°）'.format(
                  median(yaw_diffs), median(abs_yaw),
                  sorted(abs_yaw)[len(abs_yaw) // 4],
                  sorted(abs_yaw)[len(abs_yaw) * 3 // 4]))
        print('未开火帧 pitch_diff：带符号中位数 {:+.2f}°，|pitch_diff| 中位数 {:.2f}°'.format(
            median(pitch_diffs), median([abs(d) for d in pitch_diffs])))
    if fire_frames:
        print('开火帧距离中位数 {:.2f} m，top_level：{}'.format(
            median([m.distance for _, m, _ in fire_frames]),
            fmt_counts({k: sum(1 for _, _, lv in fire_frames if lv == k)
                        for k in {lv for _, _, lv in fire_frames}})))
    if v_yaws:
        print('目标 |v_yaw| 中位数 {:.1f}°/s，平移速度中位数 {:.2f} m/s'.format(
            math.degrees(median(v_yaws)), median(speeds)))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
