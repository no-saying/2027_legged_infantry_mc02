#!/usr/bin/env python3
"""采集离地 KNN 训练数据 (12 维特征), 只读遥测 + 发 B,0.

用法 (整车架空时):
  python3 tools/capture_liftoff.py --label airborne --seconds 15 --out /tmp/knn_air.csv
整车放在地面/台架上、腿受力时:
  python3 tools/capture_liftoff.py --label ground --seconds 15 --out /tmp/knn_ground.csv

特征与 application/chassis/sense_algorithm/liftoff_knn/liftoff_knn.h 一致:
  theta_b, theta_b_dot, s_dot, F_L, F_R, u0..3, l_avg, support_L, support_R
遥测按固件 VOFA CSV 原始帧解析: pitch=4, pitch_dot=5, s_dot=7,
lenL/R=8/9, support_L/R=15/16, u0..3=22..25, F_L/F_R=53/54.
状态机必须 DEAD; 否则拒绝采集.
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


def features(f):
    if len(f) < 55:
        return None
    pitch = f[4] * 0.017453292519943295
    pitch_dot = f[5] * 0.017453292519943295
    s_dot = f[7]
    len_avg = 0.5 * (f[8] + f[9]) * 0.001
    return [pitch, pitch_dot, s_dot, f[53], f[54],
            f[22], f[23], f[24], f[25], len_avg, f[15], f[16]]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/ttyACM1')
    ap.add_argument('--label', choices=('airborne', 'ground'), required=True)
    ap.add_argument('--seconds', type=float, default=15.0)
    ap.add_argument('--out', required=True)
    args = ap.parse_args()

    ser = serial.Serial(args.port, 115200, timeout=0.2)
    ser.reset_input_buffer()
    ser.write(b'B,0\n')
    time.sleep(0.3)
    rows = []
    t0 = time.time()
    modes = set()
    while time.time() - t0 < args.seconds:
        raw = ser.readline().decode(errors='ignore')
        f = parse(raw)
        if f is None:
            continue
        modes.add(int(f[0]))
        if int(f[0]) != 0:      # 状态机必须 DEAD
            continue
        v = features(f)
        if v is not None:
            rows.append(v)
    ser.write(b'B,0\n')
    ser.close()
    if not rows:
        raise SystemExit(f'没有采到有效帧; 采到的 mode={sorted(modes)}')
    with open(args.out, 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['theta', 'theta_dot', 's_dot', 'F_L', 'F_R',
                    'u0', 'u1', 'u2', 'u3', 'l_avg',
                    'support_L', 'support_R'])
        w.writerows(rows)
    print(f'采集 {len(rows)} 帧, label={args.label}, mode={sorted(modes)} -> {args.out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
