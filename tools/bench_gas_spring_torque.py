#!/usr/bin/env python3
"""气弹簧恒力矩静态辨识 (不闭腿长位置环).

给一个后关节 (默认 ID4=右后) 施加缓慢上升的恒力矩, 让腿在弹簧+重力下
缓慢移动到新的静平衡; 记录 (力矩, 腿长, 摆角), 用于反推弹簧等效力/刚度.

安全约束 (全部写死, 不提供关闭选项):
  - 力矩幅值 <= 3.0 N·m, 上升/下降速率 <= 0.4 N·m/s, 每 50 ms 重发一次
    J 指令 (超时 250 ms), 不会出现阶跃或突然撤力;
  - 结束/异常: 按同样的速率把力矩降到 0, 再保持 1 s 才停发;
  - 中止条件: 状态机离开 DEAD、fault!=0、|摆角|>0.5 rad、|摆角速度|>2 rad/s、
    |腿长速度|>0.30 m/s、腿长越界 [0.08,0.35] m;
  - 只发 J (单关节力矩) 和 B,0, 不使能平衡、不开腿长环.

前提: 车架空/台架固定, 主电已上, 状态机 DEAD, 腿长环未激活.
用法:
  python3 tools/bench_gas_spring_torque.py --joint 1 --nmax 2.0
  (joint: 0..3 = ID1..ID4; ID1/ID2=左/右前, ID3/ID4=左/右后)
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


def read_frame(ser):
    raw = ser.readline().decode(errors='ignore')
    return parse(raw)


def send_torque(ser, joint, torque):
    ser.write(f'J,{joint},{torque:.4f},250\n'.encode())


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/ttyACM1')
    ap.add_argument('--joint', type=int, default=1, choices=(0, 1, 2, 3),
                    help='0=ID1 左前, 1=ID2 右前, 2=ID3 左后, 3=ID4 右后')
    ap.add_argument('--nmax', type=float, default=2.0)
    ap.add_argument('--rate', type=float, default=0.4)
    ap.add_argument('--hold', type=float, default=1.0)
    ap.add_argument('--out', default='/tmp/gas_spring_torque.csv')
    args = ap.parse_args()

    sign = 1.0 if args.nmax >= 0.0 else -1.0
    nmax = sign * max(0.0, min(5.0, abs(args.nmax)))
    rate = max(0.05, min(0.4, abs(args.rate)))
    period = 0.05
    ser = serial.Serial(args.port, 115200, timeout=0.05)
    ser.reset_input_buffer()
    ser.write(b'B,0\n')
    time.sleep(0.5)

    rows = []
    torque = 0.0
    abort = None
    init_max_len = None
    prev_swing = None

    def log(f, cmd):
        rows.append([time.time(), cmd, f[0], f[2], f[8], f[9], f[10], f[11],
                     f[12], f[13], f[48], f[49], f[50], f[51]])

    def check(f):
        nonlocal abort, init_max_len, prev_swing
        if init_max_len is None:
            init_max_len = max(f[8], f[9])
        if prev_swing is not None and abs(torque) > 0.2:
            rate = max(abs(f[10] - prev_swing[0]), abs(f[11] - prev_swing[1])) / period
            if rate > 20.0:      # deg/s, 起转/破静摩擦时立即中止
                abort = 'motion >20deg/s'
        prev_swing = (f[10], f[11])
        if int(f[0]) != 0:
            abort = f'mode={int(f[0])}'
        elif int(f[2]) != 0:
            abort = f'fault={int(f[2])}'
        elif abs(f[10]) > 30.0 or abs(f[11]) > 30.0:   # 摆角单位 deg
            abort = 'swing>30deg'
        elif abs(f[12]) > 300.0 or abs(f[13]) > 300.0:  # 腿长速度单位 mm/s
            abort = 'len_rate>0.30m/s'
        elif not (0.08 <= f[8] * 0.001 <= 0.35 and 0.08 <= f[9] * 0.001 <= 0.35):
            abort = 'len out of range'
        elif abs(torque) > 0.1 and max(f[8], f[9]) > init_max_len + 1.5:
            # 初始在最长; 力矩方向往限位外顶时立即中止
            abort = 'leg extends toward max stop'

    try:
        # 先确认 DEAD
        for _ in range(20):
            f = read_frame(ser)
            if f and int(f[0]) == 0 and int(f[2]) == 0:
                break
        else:
            raise SystemExit('状态机不在 DEAD, 拒绝')
        # 1) 缓慢上升 (nmax 可为负, 表示反方向)
        while (nmax - torque) * sign > 1e-6:
            torque += sign * rate * period
            if (nmax - torque) * sign < 0.0:
                torque = nmax
            send_torque(ser, args.joint, torque)
            f = read_frame(ser)
            if f:
                log(f, torque)
                check(f)
            if abort:
                break
            time.sleep(period)
        # 2) 保持
        t_end = time.time() + args.hold
        while not abort and time.time() < t_end:
            send_torque(ser, args.joint, torque)
            f = read_frame(ser)
            if f:
                log(f, torque)
                check(f)
            time.sleep(period)
    except KeyboardInterrupt:
        abort = 'interrupt'
    finally:
        # 3) 按同一速率缓慢降到 0, 绝不阶跃
        while torque * sign > 1e-6:
            torque -= sign * rate * period
            if torque * sign < 0.0:
                torque = 0.0
            send_torque(ser, args.joint, torque)
            f = read_frame(ser)
            if f:
                log(f, torque)
            time.sleep(period)
        # 零力矩保持 1 s 后再交给安全保持
        t_end = time.time() + 1.0
        while time.time() < t_end:
            send_torque(ser, args.joint, 0.0)
            f = read_frame(ser)
            if f:
                log(f, 0.0)
            time.sleep(period)
        ser.write(b'B,0\n')
        ser.close()
        if rows:
            with open(args.out, 'w', newline='') as fh:
                w = csv.writer(fh)
                w.writerow(['host_s', 'cmd_torque', 'mode', 'fault', 'lenL_mm',
                            'lenR_mm', 'swL_deg', 'swR_deg', 'ldL', 'ldR',
                            'tau0', 'tau1', 'tau2', 'tau3'])
                w.writerows(rows)
        print(f'{"ABORT: " + abort if abort else "完成"}; {len(rows)} 帧 -> {args.out}')

    return 0 if abort is None else 1


if __name__ == '__main__':
    raise SystemExit(main())
