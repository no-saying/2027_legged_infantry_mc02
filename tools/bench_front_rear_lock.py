#!/usr/bin/env python3
"""前关节加载 + 后关节角度锁死 (四关节力矩 K 指令).

右前 ID2 按 0.3 N·m/s 从 0 升到 --nmax 保持 1 s 再降回 0;
右后 ID4 用上位机 PD 锁在起始角度 (角度由 l/θ 反解);
其余 ID1/ID3 = 0. 不闭腿长环、不使能平衡.

安全: |前力矩|<=10, 后 PD 力矩<=10, 变化率<=2 N·m/s;
中止: mode!=DEAD、fault>=2、legmask!=15、腿长越界 [0.12,0.35]、
|摆角|>45°、后关节角误差>0.5 rad; 结束按 0.5 N·m/s 降到 0.
"""
import argparse
import csv
import time

import serial

import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent / 'chassis_model'))
from output_host import load_output, Quad  # noqa: E402
import ctypes as ct  # noqa: E402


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
    ap.add_argument('--nmax', type=float, default=10.0)
    ap.add_argument('--rate', type=float, default=0.3)
    ap.add_argument('--kp', type=float, default=30.0)
    ap.add_argument('--kd', type=float, default=1.5)
    ap.add_argument('--out', default='/tmp/front_rear_lock.csv')
    args = ap.parse_args()

    lib = load_output()
    lib.LegKinematics_Inverse.argtypes = [ct.c_int, ct.c_float, ct.c_float,
                                          ct.POINTER(ct.c_float), ct.POINTER(ct.c_float)]
    lib.JointCalibration_ActiveToMotor.argtypes = [Quad, Quad]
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
    if len(f) < 55 or int(f[32]) != 15:
        ser.close()
        raise SystemExit(f'DM 未全部在线 (legmask={int(f[32])}), 拒绝')

    def rear_motor_angle(g):
        return g[68]       # ID4 真实电机角 (帧尾 65..68)

    torque = 0.0
    rear_tq = 0.0
    abort = None
    rows = []
    t0 = time.time()

    def read():
        nonlocal f
        g = parse(ser.readline().decode(errors='ignore'))
        if g is not None:
            f = g
        return f

    def check(g):
        nonlocal abort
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
        elif abs(rear_motor_angle(g) - qref) > 0.05:
            abort = 'rear MOTOR angle lost'

    def send(ft, rt):
        ser.write(f'K,0,{ft:.4f},0,{rt:.4f},250\n'.encode())

    # 等腿停稳再锁, 否则参考点在漂移, PD 一开始就报丢锁
    stable = False
    for _ in range(25):
        g1 = read()
        time.sleep(0.2)
        g2 = read()
        if g1 is not None and g2 is not None:
            if abs(rear_motor_angle(g2) - rear_motor_angle(g1)) < 0.01:
                stable = True
                break
    if not stable:
        ser.close()
        raise SystemExit('腿没停稳 (后电机角 0.2 s 内变化 >0.01 rad), 拒绝')
    qref = rear_motor_angle(f)
    qprev = qref
    # 标定脉冲会破坏静摩擦触发粘滑, 不再使用; 符号按实测 +1
    sign = 1.0
    print(f'rear PD sign = {sign:+.0f} (fixed, qref={qref:+.3f} rad)')

    try:
        while not abort:
            if torque < nmax - 1e-6:
                torque = min(nmax, torque + rate * period)
            else:
                break
            g = read()
            if g is None:
                time.sleep(period); continue
            check(g)
            if abort: break
            q = rear_motor_angle(g)
            qd = (q - qprev) / period
            qprev = q
            rt = sign * (args.kp * (qref - q) - args.kd * qd)
            rt = max(-10.0, min(10.0, rt))
            rear_tq += max(-2.0 * period, min(2.0 * period, rt - rear_tq))
            send(torque, rear_tq)
            rows.append([time.time() - t0, torque, rear_tq, qref, q, g[9], g[11]])
            time.sleep(period)
        # 保持 1 s
        t_end = time.time() + 1.0
        while not abort and time.time() < t_end:
            g = read()
            if g is None:
                time.sleep(period); continue
            check(g)
            q = rear_motor_angle(g)
            qd = (q - qprev) / period
            qprev = q
            rt = sign * (args.kp * (qref - q) - args.kd * qd)
            rt = max(-10.0, min(10.0, rt))
            rear_tq += max(-2.0 * period, min(2.0 * period, rt - rear_tq))
            send(torque, rear_tq)
            rows.append([time.time() - t0, torque, rear_tq, qref, q, g[9], g[11]])
            time.sleep(period)
    except KeyboardInterrupt:
        abort = 'interrupt'
    finally:
        # 前/后力矩按 0.5 N·m/s 降到 0
        while torque > 1e-6 or abs(rear_tq) > 1e-6:
            torque = max(0.0, torque - 0.5 * period)
            rear_tq -= max(-0.5 * period, min(0.5 * period, rear_tq))
            send(torque, rear_tq)
            g = read()
            if g is not None:
                rows.append([time.time() - t0, torque, rear_tq, qref,
                             rear_motor_angle(g), g[9], g[11]])
            time.sleep(period)
        t_end = time.time() + 1.0
        while time.time() < t_end:
            send(0.0, 0.0); time.sleep(period)
        ser.write(b'B,0\n'); ser.close()
        if rows:
            with open(args.out, 'w', newline='') as fh:
                w = csv.writer(fh)
                w.writerow(['t_s', 'front_tq', 'rear_tq', 'qref', 'qrear', 'lenR', 'swR'])
                w.writerows(rows)
        print(f'{"ABORT: " + abort if abort else "完成"}; {len(rows)} 帧 -> {args.out}')

    return 0


if __name__ == '__main__':
    raise SystemExit(main())
