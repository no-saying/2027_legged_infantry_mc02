#!/usr/bin/env python3
"""云台 USB 调试/辨识工具 (GIMBAL_DEBUG_ENABLE=1 固件).

固件 USB VCP 文本协议:
  yaw,pitch[,fire]\n                 角度目标(deg), 20 Hz 左右连续发, 可绕过遥控离线
  GT,<yaw_nm>,<pitch_nm>[,<ms>]\n    直接力矩 (OPEN_LOOP), ms 后自动归零 (max 5000)
  GS\n                               立即停止直接力矩并清除 USB 角度目标
  GID,ms,yaw_total_deg,pitch_deg,roll_deg,gx,gy,gz,
      yaw_pos,yaw_vel,yaw_tref,yaw_tout,pitch_pos,pitch_vel,pitch_tref,pitch_tout,
      yaw_speed_ref,yaw_online,pitch_online,dbg_active
  GIM/VIS 行同时输出, 本工具只解析 GID.

示例:
  python3 tools/gimbal_ident_usb.py monitor
  python3 tools/gimbal_ident_usb.py torque --yaw 0.5 --pitch 0 --ms 500 --out /tmp/yaw_step.csv
  python3 tools/gimbal_ident_usb.py step --axis yaw --torque 0.5 --hold 0.5 --rest 0.8 --reps 3 --out /tmp/yaw_steps.csv
  python3 tools/gimbal_ident_usb.py angle --yaw 0 --pitch 0 --seconds 5
"""
import argparse
import csv
import glob
import math
import sys
import time
from pathlib import Path

try:
    import serial
except ImportError:
    sys.exit("需要 pyserial: pip install pyserial")

GID_FIELDS = [
    'ms', 'yaw_total_deg', 'pitch_deg', 'roll_deg',
    'gx_rads', 'gy_rads', 'gz_rads',
    'yaw_pos_rad', 'yaw_vel_rads', 'yaw_torque_ref_nm', 'yaw_torque_out_nm',
    'pitch_pos_rad', 'pitch_vel_rads', 'pitch_torque_ref_nm', 'pitch_torque_out_nm',
    'yaw_speed_ref', 'yaw_online', 'pitch_online', 'dbg_active',
]


def open_port(name):
    if name:
        return serial.Serial(name, 115200, timeout=0.02)
    for path in sorted(glob.glob('/dev/ttyACM*')):
        vendor = Path('/sys/class/tty') / Path(path).name / 'device/../idVendor'
        try:
            if vendor.read_text().strip() != '0483':
                continue
        except OSError:
            pass
        return serial.Serial(path, 115200, timeout=0.02)
    raise SystemExit('没有找到 STM32 USB CDC (/dev/ttyACM*), 用 --port 指定')


def parse_gid(line):
    parts = line.strip().split(',')
    if len(parts) < 1 + len(GID_FIELDS) or parts[0] != 'GID':
        return None
    try:
        vals = [float(x) for x in parts[1:1 + len(GID_FIELDS)]]
    except ValueError:
        return None
    row = dict(zip(GID_FIELDS, vals))
    # 固件 GID 用 HostToMilli 定点输出, 这里还原为 deg/rad/rad/s/Nm
    for k in GID_FIELDS:
        if k not in ('ms', 'yaw_online', 'pitch_online', 'dbg_active'):
            row[k] = row[k] * 0.001
    row['dbg_active'] = int(row['dbg_active'])
    row['yaw_online'] = int(row['yaw_online'])
    row['pitch_online'] = int(row['pitch_online'])
    return row


def write_row(writer, row, phase, step):
    if writer is None:
        return
    writer.writerow({'phase': phase, 'step': step, **row})


def send(ser, text):
    ser.write((text.rstrip('\n') + '\n').encode())


def collect(ser, seconds, writer=None, phase='', step=0, echo=False):
    end = time.time() + seconds
    last = None
    while time.time() < end:
        raw = ser.readline().decode(errors='ignore')
        row = parse_gid(raw)
        if row is None:
            continue
        last = row
        write_row(writer, row, phase, step)
        if echo:
            print('ms=%d yaw=%.2f pitch=%.2f roll=%.2f gy=%.3f yawOut=%.3f pitchOut=%.3f act=%d' % (
                row['ms'], row['yaw_total_deg'], row['pitch_deg'], row['roll_deg'],
                row['gy_rads'], row['yaw_torque_out_nm'], row['pitch_torque_out_nm'],
                row['dbg_active']))
    return last


def open_csv(path):
    if not path:
        return None, None
    f = open(path, 'w', newline='')
    fields = ['phase', 'step'] + GID_FIELDS
    w = csv.DictWriter(f, fieldnames=fields)
    w.writeheader()
    return f, w


def run_play(ser, writer, axis, torque_func, seconds, label='wave'):
    """200 Hz 发送 GT 力矩波形, 100 Hz 记录 GID; 遇到软限位自动中止."""
    ser.timeout = 0.0
    # 预热: 0 力矩 OPEN_LOOP 使能 + 模式握手
    send(ser, 'GT,0,0,300')
    t_warm = time.monotonic()
    buf = b''
    while time.monotonic() - t_warm < 0.30:
        data = ser.read(4096)
        if data:
            buf += data
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                row = parse_gid(line.decode(errors='ignore'))
                if row:
                    write_row(writer, row, 'warmup', 0)
        else:
            time.sleep(0.001)
    t0 = time.monotonic()
    next_tx = t0
    last_gid_ms = None
    tripped = False
    while time.monotonic() - t0 < seconds:
        now = time.monotonic()
        if now >= next_tx:
            tau = torque_func(now - t0)
            y = tau if axis == 'yaw' else 0.0
            pch = tau if axis == 'pitch' else 0.0
            send(ser, 'GT,%.5f,%.5f,200' % (y, pch))
            next_tx = now + 0.005
        data = ser.read(4096)
        if data:
            buf += data
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                row = parse_gid(line.decode(errors='ignore'))
                if row is None:
                    continue
                if last_gid_ms is not None and row['ms'] == last_gid_ms:
                    continue
                last_gid_ms = row['ms']
                write_row(writer, row, label, 0)
                if (now - t0) > 0.10 and row['dbg_active'] == 0:
                    tripped = True
                    break
        else:
            time.sleep(0.001)
        if tripped:
            break
    send(ser, 'GS')
    if tripped:
        print('!! soft limit tripped, torque stopped', file=sys.stderr)

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--port', default=None)
    sub = ap.add_subparsers(dest='cmd', required=True)

    p = sub.add_parser('monitor')
    p.add_argument('--seconds', type=float, default=5.0)
    p.add_argument('--out', default=None)

    p = sub.add_parser('torque')
    p.add_argument('--yaw', type=float, default=0.0)
    p.add_argument('--pitch', type=float, default=0.0)
    p.add_argument('--ms', type=int, default=500)
    p.add_argument('--extra', type=float, default=0.3)
    p.add_argument('--out', default=None)

    p = sub.add_parser('step')
    p.add_argument('--axis', choices=['yaw', 'pitch'], default='yaw')
    p.add_argument('--torque', type=float, default=0.5)
    p.add_argument('--hold', type=float, default=0.5)
    p.add_argument('--rest', type=float, default=0.8)
    p.add_argument('--reps', type=int, default=1)
    p.add_argument('--alternate', action='store_true', help='正负力矩交替')
    p.add_argument('--out', default=None)

    p = sub.add_parser('angle')
    p.add_argument('--yaw', type=float, default=0.0)
    p.add_argument('--pitch', type=float, default=0.0)
    p.add_argument('--seconds', type=float, default=5.0)
    p.add_argument('--hz', type=float, default=50.0)
    p.add_argument('--out', default=None)

    p = sub.add_parser('wave')
    p.add_argument('--axis', choices=['yaw', 'pitch'], default='yaw')
    p.add_argument('--bias', type=float, default=0.0)
    p.add_argument('--amp', type=float, default=0.5)
    p.add_argument('--freq', type=float, default=0.5)
    p.add_argument('--shape', choices=['sine', 'square', 'triangle'], default='sine')
    p.add_argument('--seconds', type=float, default=4.0)
    p.add_argument('--out', default=None)

    p = sub.add_parser('ramp')
    p.add_argument('--axis', choices=['yaw', 'pitch'], default='yaw')
    p.add_argument('--start', type=float, default=0.0)
    p.add_argument('--end', type=float, default=0.5)
    p.add_argument('--seconds', type=float, default=3.0)
    p.add_argument('--out', default=None)

    sub.add_parser('stop')
    args = ap.parse_args()

    ser = open_port(args.port)
    csvf, writer = open_csv(getattr(args, 'out', None))
    try:
        if args.cmd == 'stop':
            send(ser, 'GS')
            print('sent GS')
        elif args.cmd == 'wave':
            def wave_tau(t):
                ph = 2.0 * math.pi * args.freq * t
                if args.shape == 'square':
                    return args.bias + args.amp * (1.0 if math.sin(ph) >= 0.0 else -1.0)
                if args.shape == 'triangle':
                    return args.bias + args.amp * (2.0 / math.pi) * math.asin(math.sin(ph))
                return args.bias + args.amp * math.sin(ph)
            run_play(ser, writer, args.axis, wave_tau, args.seconds, 'wave')
        elif args.cmd == 'ramp':
            run_play(ser, writer, args.axis,
                     lambda t: args.start + (args.end - args.start) * min(t / max(args.seconds, 1e-3), 1.0),
                     args.seconds, 'ramp')
        elif args.cmd == 'monitor':
            collect(ser, args.seconds, writer, 'monitor', echo=True)
        elif args.cmd == 'torque':
            send(ser, 'GT,%.4f,%.4f,%d' % (args.yaw, args.pitch, args.ms))
            collect(ser, args.ms / 1000.0 + args.extra, writer, 'torque', echo=True)
            send(ser, 'GS')
        elif args.cmd == 'step':
            rest_ms = max(50, int(args.rest * 1000))
            hold_ms = max(50, int(args.hold * 1000))
            # 先用 0 力矩保持 OPEN_LOOP 使能, 让 DM 电机完成模式握手和反馈预热
            send(ser, 'GT,0,0,%d' % (rest_ms + 300))
            collect(ser, 0.3, writer, 'warmup', 0)
            send(ser, 'GT,0,0,%d' % rest_ms)
            collect(ser, args.rest, writer, 'rest', 0)
            for k in range(args.reps):
                tq = args.torque
                if args.alternate and (k % 2 == 1):
                    tq = -tq
                y = tq if args.axis == 'yaw' else 0.0
                pch = tq if args.axis == 'pitch' else 0.0
                send(ser, 'GT,%.4f,%.4f,%d' % (y, pch, hold_ms))
                collect(ser, args.hold, writer, 'step', k)
                send(ser, 'GT,0,0,%d' % rest_ms)
                collect(ser, args.rest, writer, 'rest', k)
            send(ser, 'GS')
        elif args.cmd == 'angle':
            t0 = time.time()
            period = 1.0 / max(args.hz, 1.0)
            # 清掉残留直接力矩, 然后以固定频率发角度目标
            send(ser, 'GS')
            nxt = time.time()
            while time.time() - t0 < args.seconds:
                send(ser, '%.3f,%.3f,0' % (args.yaw, args.pitch))
                collect(ser, min(period, args.seconds - (time.time() - t0)), writer, 'angle')
                nxt += period
                dt = nxt - time.time()
                if dt > 0:
                    time.sleep(dt)
            send(ser, 'GS')
    except KeyboardInterrupt:
        pass
    finally:
        try:
            send(ser, 'GS')
        except Exception:
            pass
        ser.close()
        if csvf:
            csvf.close()
            print('saved:', getattr(args, 'out', None))


if __name__ == '__main__':
    main()
