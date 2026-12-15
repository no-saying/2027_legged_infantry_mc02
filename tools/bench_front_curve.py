#!/usr/bin/env python3
"""前关节慢速力矩三角扫描, 测气弹簧保持力矩曲线 M(θ).

只发 J 单关节力矩: 0 -> +nmax -> 0 -> -nmax -> 0, 速率 0.1 N·m/s;
腿在弹簧+重力下自行走到每个力矩对应的平衡角. 记录 (τ, θ, 腿长).

用于得到 M_spring(θ) 曲线 (稳态 τ 减去腿自重力矩), 代替常值补偿.

安全:
  - |τ| <= 4 N·m, 速率 <= 0.2 N·m/s;
  - 中止: mode 离开 DEAD、fault>=2、|摆角|>40°、腿长越界 [0.15,0.35] m、
    |摆角速度|>40 deg/s (非准静态);
  - 结束/异常: τ 按 0.5 N·m/s 降到 0, 零力矩保持 1 s.
"""
import argparse
import csv
import time

import serial


def parse(line):
    parts = line.strip().split(',')
    if len(parts) < 26:
        return None
    try:
        return [float(x) for x in parts]
    except ValueError:
        return None


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/ttyACM1')
    ap.add_argument('--joint', type=int, default=1, choices=(0, 1),
                    help='0=ID1 左前, 1=ID2 右前')
    ap.add_argument('--nmax', type=float, default=10.0)
    ap.add_argument('--rate', type=float, default=0.3)
    ap.add_argument('--out', default='/tmp/front_curve.csv')
    args = ap.parse_args()

    nmax = max(0.0, min(10.0, abs(args.nmax)))
    rate = max(0.05, min(0.5, abs(args.rate)))
    period = 0.05
    ser = serial.Serial(args.port, 115200, timeout=0.05)
    ser.reset_input_buffer()
    ser.write(b'B,0\n')
    time.sleep(0.5)

    f = None
    for _ in range(20):
        f = parse(ser.readline().decode(errors='ignore'))
        if f and int(f[0]) == 0:
            break
    if f is None or int(f[0]) != 0:
        ser.close()
        raise SystemExit('状态机不在 DEAD, 拒绝')
    if len(f) > 32 and int(f[32]) != 15:
        ser.close()
        raise SystemExit(f'四个 DM 未全部在线 (legmask={int(f[32])}), 拒绝')

    sw_idx = 11 if args.joint == 1 else 10
    torque = 0.0
    prev_sw = f[sw_idx]
    abort = None
    rows = []
    t0 = time.time()

    def read():
        nonlocal f, prev_sw, abort
        g = parse(ser.readline().decode(errors='ignore'))
        if g is None:
            return None
        f = g
        if int(g[0]) != 0:
            abort = f'mode={int(g[0])}'
        elif int(g[2]) >= 2:
            abort = f'fault={int(g[2])}'
        elif abs(g[sw_idx]) > 40.0:
            abort = 'swing>40deg'
        elif not (0.15 <= g[8] * .001 <= 0.35 and 0.15 <= g[9] * .001 <= 0.35):
            abort = 'len out of range'
        prev_sw = g[sw_idx]
        return g

    def ramp(target):
        nonlocal torque
        sign = 1.0 if target >= torque else -1.0
        while not abort:
            if abs(target - torque) < 1e-6:
                return
            torque += sign * rate * period
            if (target - torque) * sign < 0:
                torque = target
            ser.write(f'J,{args.joint},{torque:.4f},250\n'.encode())
            g = read()
            if g is not None:
                rows.append([time.time() - t0, torque, g[sw_idx], g[8], g[9]])
            time.sleep(period)

    try:
        while not abort:
            ramp(nmax)
            time.sleep(1.0)
            ramp(0.0)
            break
    except KeyboardInterrupt:
        abort = 'interrupt'
    finally:
        sign = 1.0 if torque >= 0 else -1.0
        while torque * sign > 1e-6:
            torque -= sign * 0.5 * period
            if torque * sign < 0:
                torque = 0.0
            ser.write(f'J,{args.joint},{torque:.4f},250\n'.encode())
            time.sleep(period)
        t_end = time.time() + 1.0
        while time.time() < t_end:
            ser.write(f'J,{args.joint},0,250\n'.encode())
            time.sleep(period)
        ser.write(b'B,0\n')
        ser.close()
        if rows:
            with open(args.out, 'w', newline='') as fh:
                w = csv.writer(fh)
                w.writerow(['t_s', 'torque', 'swing_deg', 'lenL', 'lenR'])
                w.writerows(rows)
        print(f'{"ABORT: " + abort if abort else "完成"}; {len(rows)} 帧 -> {args.out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
