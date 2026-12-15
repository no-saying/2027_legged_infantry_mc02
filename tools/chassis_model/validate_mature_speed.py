#!/usr/bin/env python3
"""MATURE 速度阶跃手感测试: 不同腿长下的起步/刹车时间与走直性.

直接用真实 C FSM (FirmwareFsm) 和六自由度接触模型, 从站立姿态进入 MATURE,
给速度阶跃 (默认 ±0.2 m/s, 保持 3 s 后回零), 统计:
  t90      达到目标速度 90% 的时间
  over     超调
  tstop    指令回零后速度降到 0.02 m/s 的时间
  steady   稳态速度
  wheelmax 轮矩峰值 (软件限幅 3 N·m)
  pitchmax 俯仰峰值
  yaw/drift 航向与横向漂移 (走直性)

传感器是理想边界, 不模拟速度 KF/CAN/执行器延迟; 用于比较参数与腿长的相对趋势。
"""
import argparse
import json

import numpy as np

from fsm_host import FirmwareFsm
from recovery_scene import RecoveryScene


class CommandFsm(FirmwareFsm):
    def step(self):
        return super().step(speed=self.command)


def run_case(length, target, hold_s=3.0, tail_s=2.0):
    scene = RecoveryScene(pitch=0., roll=0., lengths=(length, length))
    fsm = CommandFsm('mature', fall_seq=True)
    fsm.command = 0.
    fsm.height(length, initialize=True)
    for _ in range(800):
        scene.step(fsm)
    y0 = scene.data.qpos[1]
    x0 = scene.data.qpos[0]
    rows = []
    ticks = int((hold_s + tail_s) * 1000)
    for k in range(ticks):
        fsm.command = target if k < hold_s * 1000 else 0.0
        values, result = scene.step(fsm)
        st = values[0]
        rows.append((st['s_d'], st['th_b'], st['phi'],
                     scene.data.qpos[1] - y0, scene.data.qpos[0] - x0,
                     result.output[0], result.output[1]))
    a = np.array(rows)
    t = np.arange(len(a)) * .001
    speed = a[:, 0]
    hit = np.where(np.abs(speed) >= .9 * abs(target))[0]
    t90 = float(t[hit[0]]) if len(hit) else None
    overshoot = float((np.max(speed * np.sign(target)) - abs(target)) / abs(target))
    stop = np.where((t > hold_s) & (np.abs(speed) < .02))[0]
    tstop = float(t[stop[0]] - hold_s) if len(stop) else None
    return dict(length_m=length, target_mps=target, t90_s=t90,
                overshoot=overshoot, tstop_s=tstop,
                steady_mps=float(np.mean(speed[int(hold_s * 1000) - 500:int(hold_s * 1000)])),
                wheel_peak_nm=float(np.max(np.abs(a[:, 5:7]))),
                pitch_peak_deg=float(np.degrees(np.max(np.abs(a[:, 1])))),
                yaw_end_deg=float(np.degrees(a[-1, 2])),
                lateral_drift_m=float(a[-1, 4]),
                forward_travel_m=float(a[-1, 3]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--lengths', type=float, nargs='+',
                        default=[.12, .15, .18, .21, .24])
    parser.add_argument('--speeds', type=float, nargs='+', default=[.2, -.2])
    parser.add_argument('--hold', type=float, default=3.0)
    parser.add_argument('--tail', type=float, default=2.0)
    parser.add_argument('--output', default=None)
    args = parser.parse_args()
    results = []
    for length in args.lengths:
        for target in args.speeds:
            r = run_case(length, target, args.hold, args.tail)
            results.append(r)
            print(f"L={length:.3f} cmd={target:+.2f}  t90={r['t90_s']}  "
                  f"over={r['overshoot']*100:+.1f}%  tstop={r['tstop_s']}  "
                  f"steady={r['steady_mps']:+.3f}  wheel={r['wheel_peak_nm']:.2f}  "
                  f"pitch={r['pitch_peak_deg']:.2f}°  yaw={r['yaw_end_deg']:+.2f}°  "
                  f"lateral={r['lateral_drift_m']:+.3f}m")
    if args.output:
        with open(args.output, 'w') as f:
            json.dump(dict(scope=__doc__, results=results), f, indent=2)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
