#!/usr/bin/env python3
"""前关节加载 + 固件内 ID4 电机角 PD 保持.

固件: P,3,<kp>,<kd>,<ms>,<latch> 锁存并保持 ID4 电机角 (1 kHz 计算,
DM 500 Hz 下发). 超时 1 s 斜坡卸力.
上位机: 只发 J,1,<tau>,250 给前关节 ID2 缓慢斜坡 0 -> nmax -> 0, 以及
每 0.5 s 续期 P (不重锁). 不再做上位机 PD.

遥测: tau 通道 (原始帧 48..51) 是四个 DM 的实际电机角 (rad, %.3f).
"""
import argparse
import csv
import time

import serial


def parse(line):
    parts = line.strip().split(',')
    if len(parts) < 54:
        return None
    try:
        return [float(x) for x in parts]
    except ValueError:
        return None


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default=None)
    ap.add_argument('--joint', type=int, default=1, choices=(0, 1),
                    help='前关节 0=ID1 左, 1=ID2 右')
    ap.add_argument('--rear', type=int, default=3, choices=(2, 3),
                    help='后关节 2=ID3 左, 3=ID4 右')
    ap.add_argument('--nmax', type=float, default=30.0)
    ap.add_argument('--rate', type=float, default=0.3)
    ap.add_argument('--kp', type=float, default=30.0)
    ap.add_argument('--kd', type=float, default=1.5)
    ap.add_argument('--target', type=float, default=None,
                    help='后关节目标电机角 rad; 不填则锁存当前角')
    ap.add_argument('--out', default='/tmp/front_ramp_hold.csv')
    args = ap.parse_args()

    nmax = max(0.0, min(30.0, abs(args.nmax)))
    rate = max(0.05, min(0.5, abs(args.rate)))
    period = 0.05
    rear_idx = 65 + args.rear   # 帧尾追加的电机角通道
    import glob
    port = args.port
    if port is None:
        for t in sorted(glob.glob('/dev/ttyACM*')):
            try:
                if open(f'/sys/class/tty/{t.split("/")[-1]}/device/../idVendor').read().strip() == '0483':
                    port = t
                    break
            except OSError:
                pass
    if port is None:
        raise SystemExit('no STM32 CDC')
    ser = serial.Serial(port, 115200, timeout=0.05)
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
        raise SystemExit('状态机不在 DEAD')
    if len(f) < 55 or int(f[32]) != 15:
        ser.close()
        raise SystemExit(f'DM 未全部在线 legmask={int(f[32])}')

    def read():
        nonlocal f
        g = parse(ser.readline().decode(errors='ignore'))
        if g is not None:
            f = g
        return f

    abort = None
    torque = 0.0
    rows = []
    t0 = time.time()
    qref = f[rear_idx] if args.target is None else args.target
    last_keep = 0.0

    def keep(now, latch):
        if args.target is None:
            ser.write(f'P,{args.rear},{args.kp:.1f},{args.kd:.2f},2000,{latch}\n'.encode())
        else:
            ser.write(f'P,{args.rear},{args.kp:.1f},{args.kd:.2f},2000,0,{args.target:.4f}\n'.encode())

    keep(time.time(), 1)      # 首次锁存
    time.sleep(0.3)

    def send_front(tq):
        ser.write(f'J,{args.joint},{tq:.4f},250\n'.encode())

    try:
        while not abort:
            g = read()
            now = time.time()
            if now - last_keep > 0.5:
                keep(now, 0)
                last_keep = now
            if g is None:
                time.sleep(period); continue
            if int(g[0]) != 0:
                abort = f'mode={int(g[0])}'
            elif int(g[2]) >= 2:
                abort = f'fault={int(g[2])}'
            elif int(g[32]) != 15:
                abort = 'legmask lost'
            elif abs(g[11]) > 45.0:
                abort = 'swing>45deg'
            elif not (0.12 <= g[8] * .001 <= 0.35 and 0.12 <= g[9] * .001 <= 0.35):
                abort = 'len out of range'
            elif abs(g[rear_idx] - qref) > 0.6:
                abort = 'rear angle lost'
            if abort:
                break
            torque = min(nmax, torque + rate * period)
            send_front(torque)
            rows.append([now - t0, torque, g[rear_idx], g[9], g[11]])
            if torque >= nmax - 1e-6:
                break
            time.sleep(period)
        # 保持 nmax 1 s
        t_end = time.time() + 1.0
        while time.time() < t_end and not abort:
            g = read(); now = time.time()
            if now - last_keep > 0.5:
                keep(now, 0); last_keep = now
            if g is not None:
                rows.append([now - t0, torque, g[rear_idx], g[9], g[11]])
                if abs(g[11]) > 45.0 or int(g[32]) != 15:
                    abort = 'hold abort'
            send_front(torque)
            time.sleep(period)
    except KeyboardInterrupt:
        abort = 'interrupt'
    finally:
        while torque > 1e-6:
            torque = max(0.0, torque - 0.5 * period)
            send_front(torque)
            g = read()
            if g is not None:
                rows.append([time.time() - t0, torque, g[rear_idx], g[9], g[11]])
            time.sleep(period)
        t_end = time.time() + 1.0
        while time.time() < t_end:
            send_front(0.0); time.sleep(period)
        ser.write(b'B,0\n'); ser.close()
        if rows:
            with open(args.out, 'w', newline='') as fh:
                w = csv.writer(fh)
                w.writerow(['t_s', 'front_tq', 'rear_motor_angle', 'lenR', 'swR'])
                w.writerows(rows)
        print(f'{"ABORT: " + abort if abort else "完成"}; {len(rows)} 帧 -> {args.out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
