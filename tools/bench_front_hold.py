#!/usr/bin/env python3
"""前关节单关节闭环: 缓慢把腿摆到指定角度并保持, 记录稳态力矩.

只发 J (单关节力矩) 和 B,0; 后关节/腿长环不参与, 不使能平衡.
上位机 20 Hz 读遥测 (摆角) 做 PD, 力矩经 J 下发, 同时受固件的
超时缓降 (1 s) 保护.

用途: 气弹簧在前关节上的保持力矩 M(θ) 曲线 (含腿自重和摩擦).
稳态值 - 腿自重力矩 = 弹簧力矩.

安全约束:
  - |torque| <= 6 N·m, 力矩变化率 <= 2 N·m/s;
  - 参考角度速率 <= 5 deg/s;
  - 中止: mode 离开 DEAD、fault!=0、|摆角|>45°、腿长越界 [0.08,0.35] m;
  - 结束/异常: 力矩按 1 N·m/s 降到 0, 再零力矩保持 1 s.
"""
import argparse
import csv
import time

import serial

SIGN = {0: -1.0, 1: +1.0}   # ID1 左前: 负力矩使摆角负向; ID2 右前: 正力矩使摆角负向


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
    ap.add_argument('--angles', type=float, nargs='+',
                    default=[-25, -20, -15, -10, -5, 0, 5])
    ap.add_argument('--kp', type=float, default=2.0)    # N·m/deg
    ap.add_argument('--kd', type=float, default=0.05)   # N·m/(deg/s)
    ap.add_argument('--max', type=float, default=6.0)
    ap.add_argument('--torque_rate', type=float, default=2.0)
    ap.add_argument('--angle_rate', type=float, default=5.0)
    ap.add_argument('--hold', type=float, default=1.5)
    ap.add_argument('--out', default='/tmp/front_hold.csv')
    args = ap.parse_args()

    period = 0.05
    sign = SIGN[args.joint]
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

    # 只选该侧摆角 (右=ID2 -> swR=f[11], 左=ID1 -> swL=f[10])
    sw_idx = 11 if args.joint == 1 else 10
    len_idx = (9, 8)  # 先看两腿长度范围
    ref = f[sw_idx]
    torque = 0.0
    prev_sw = f[sw_idx]
    abort = None
    rows = []
    t0 = time.time()

    def read():
        nonlocal f
        raw = ser.readline().decode(errors='ignore')
        g = parse(raw)
        if g is not None:
            f = g
        return f

    def check(g):
        nonlocal abort
        if int(g[0]) != 0:
            abort = f'mode={int(g[0])}'
        elif int(g[2]) >= 2:   # WARN(1) 是摆角姿态警告, 台架可忽略
            abort = f'fault={int(g[2])}'
        elif abs(g[sw_idx]) > 45.0:
            abort = 'swing>45deg'
        elif not (0.08 <= g[8] * .001 <= 0.35 and 0.08 <= g[9] * .001 <= 0.35):
            abort = 'len out of range'

    def step(ref_target):
        nonlocal ref, torque, prev_sw
        deadline = time.time() + 4.0   # PD 稳态有误差, 到时即保持, 不强求到位
        while not abort:
            g = read()
            if g is None:
                time.sleep(period)
                continue
            check(g)
            if abort:
                break
            sw = g[sw_idx]
            sw_rate = (sw - prev_sw) / period
            prev_sw = sw
            # 参考角限速
            dr = ref_target - ref
            max_dr = args.angle_rate * period
            ref += max(-max_dr, min(max_dr, dr))
            # PD: 符号按该侧实测方向
            tq = sign * (args.kp * (sw - ref) + args.kd * sw_rate)
            tq = max(-args.max, min(args.max, tq))
            dt_max = args.torque_rate * period
            torque += max(-dt_max, min(dt_max, tq - torque))
            ser.write(f'J,{args.joint},{torque:.4f},250\n'.encode())
            rows.append([time.time() - t0, ref, sw, torque, g[8], g[9]])
            if (time.time() > deadline or
                    (abs(sw - ref_target) < 0.5 and abs(ref - ref_target) < 0.2)):
                return True
            time.sleep(period)
        return False

    try:
        for target in args.angles:
            if not step(target):
                break
            t_end = time.time() + args.hold
            while not abort and time.time() < t_end:
                g = read()
                if g is None:
                    time.sleep(period)
                    continue
                check(g)
                sw = g[sw_idx]
                sw_rate = (sw - prev_sw) / period
                prev_sw = sw
                tq = sign * (args.kp * (sw - ref) + args.kd * sw_rate)
                tq = max(-args.max, min(args.max, tq))
                dt_max = args.torque_rate * period
                torque += max(-dt_max, min(dt_max, tq - torque))
                ser.write(f'J,{args.joint},{torque:.4f},250\n'.encode())
                rows.append([time.time() - t0, ref, sw, torque, g[8], g[9]])
                time.sleep(period)
            print(f'  angle {target:+.1f}: sw={f[sw_idx]:+.2f} torque={torque:+.2f} '
                  f'len={f[8]:.1f}/{f[9]:.1f}')
            if abort:
                break
    except KeyboardInterrupt:
        abort = 'interrupt'
    finally:
        while abs(torque) > 1e-6:
            torque -= max(-1.0 * period, min(1.0 * period, torque))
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
                w.writerow(['t_s', 'ref_deg', 'swing_deg', 'torque', 'lenL', 'lenR'])
                w.writerows(rows)
        print(f'{"ABORT: " + abort if abort else "完成"}; {len(rows)} 帧 -> {args.out}')

    return 0 if abort is None else 1


if __name__ == '__main__':
    raise SystemExit(main())
