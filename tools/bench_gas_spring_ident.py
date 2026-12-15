#!/usr/bin/env python3
"""台架气弹簧辨识: 用 H 指令扫腿长, 从稳态电机力矩反推气弹簧的等效广义力.

前提: 机器人架在台子上, 腿悬空(轮子不承重), 平衡未使能 (不要发 B,1)。
脚本只发 H,<左mm>,<右mm>,0 (持续保持)。

注意: 装了气弹簧后**绝不能瞬间撤掉腿长力**——弹簧会在很短时间把腿弹开,
冲击很大。脚本结束时会把腿长参考缓慢回到最大腿长(弹簧压缩最小), 并保持
H 持续使能, 不主动撤力; 要断电请确认腿已在最大长度附近再关 DM 电源。
异常中止时同样先回最大腿长并保持, 不直接清力矩。

每个腿长保持 settle 秒后, 取 window 秒遥测中位数, 由
  电机力矩 tau(48..51) -> 主动关节力矩 -> J^-T -> (F_l, M_theta)
再与已验证的腿自重重力前馈 (LegGravityFeedforward, load=0) 相减:
  F_spring = F_self - F_meas
  M_spring = M_self - M_meas
即气弹簧沿虚拟腿方向的等效外撑力 / 摆矩 (正 = 帮助外撑/θ 增大)。
关节摩擦用上扫+下扫平均抵消。

传感器为固件遥测, 20 ms 一帧; 不含关节角, 反解用拟合运动学 (l, swing)。
"""
import argparse
import csv
import glob
import json
import statistics
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("需要 pyserial: pip install pyserial")

import ctypes as ct
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / 'chassis_model'))
from output_host import load_output, Quad  # noqa: E402


class GasFF(ct.Structure):
    _fields_ = [('force_l', ct.c_float), ('moment_theta', ct.c_float),
                ('load_force', ct.c_float), ('self_force', ct.c_float),
                ('load_moment', ct.c_float), ('self_moment', ct.c_float),
                ('lb', ct.c_float), ('phi_b', ct.c_float)]


def open_port(name):
    if name:
        return serial.Serial(name, 115200, timeout=0.1)
    for path in sorted(glob.glob('/dev/ttyACM*')):
        vendor = Path('/sys/class/tty') / Path(path).name / 'device/../idVendor'
        try:
            if vendor.read_text().strip() != '0483':
                continue
        except OSError:
            pass
        return serial.Serial(path, 115200, timeout=0.1)
    raise SystemExit('没有找到 STM32 USB CDC (/dev/ttyACM*), 用 --port 指定')


def parse(line):
    parts = line.strip().split(',')
    if len(parts) < 54:
        return None
    try:
        return [float(x) for x in parts]
    except ValueError:
        return None


def collect(ser, seconds):
    frames = []
    end = time.time() + seconds
    while time.time() < end:
        raw = ser.readline().decode(errors='ignore')
        f = parse(raw)
        if f is not None:
            frames.append(f)
    return frames


def all_dead(frames, count=5):
    """状态机必须保持 DEAD(0): 架空时它会把“离地”当成倒地并进 RECOVERY."""
    return len(frames) >= count and all(int(f[0]) == 0 for f in frames[-count:])


def wait_dead(ser, timeout=2.0):
    ser.write(b'B,0\n')
    end = time.time() + timeout
    while time.time() < end:
        if all_dead(collect(ser, 0.2)):
            return True
    return False


def median_fields(frames, indexes):
    return [statistics.median(f[i] for f in frames) for i in indexes]


def analyze(frames, lib, load_n):
    # 遥测 0-based: 4=pitch, 9/10=lenL/R mm, 11/12=swL/R deg, 49..52=tau
    idx = [4, 9, 10, 11, 12, 49, 50, 51, 52]
    pitch, lL, lR, swL, swR, t0, t1, t2, t3 = median_fields(frames, idx)
    act = Quad()
    lib.JointCalibration_MotorToActiveForce(Quad(t0, t1, t2, t3), act)
    tau = list(act)
    out = dict(pitch_deg=pitch, lenL_mm=lL, lenR_mm=lR,
               swL_deg=swL, swR_deg=swR, tau=list(tau))
    for side, sl, lk, sk, name in ((1, [0, 1], 'lenR_mm', 'swR_deg', 'R'),
                                   (0, [2, 3], 'lenL_mm', 'swL_deg', 'L')):
        length = out[lk] * .001
        swing = out[sk] * .017453292519943295
        front, rear = ct.c_float(), ct.c_float()
        lib.LegKinematics_Inverse(side, length, swing, ct.byref(front), ct.byref(rear))
        F, M = ct.c_float(), ct.c_float()
        lib.LegKinematics_JointToVirtual(side, front.value, rear.value,
                                         float(tau[sl[0]]), float(tau[sl[1]]),
                                         ct.byref(F), ct.byref(M))
        gff = GasFF()
        # 世界系腿角 = 摆角 + imu.pitch (body_pitch = -pitch)
        lib.LegGravityFeedforward(length, swing + out['pitch_deg'] * .017453292519943295,
                                  load_n, ct.byref(gff))
        out[f'F_meas_{name}'] = F.value
        out[f'M_meas_{name}'] = M.value
        out[f'F_self_{name}'] = gff.self_force
        out[f'M_self_{name}'] = gff.self_moment
        out[f'F_spring_{name}'] = gff.self_force - F.value
        out[f'M_spring_{name}'] = gff.self_moment - M.value
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default=None)
    ap.add_argument('--lengths', type=float, nargs='+',
                    default=[330, 320, 310, 300, 290, 280, 270, 260, 250, 240, 230,
                             220, 210, 200, 190, 180, 170, 160, 150, 140])
    ap.add_argument('--settle', type=float, default=1.5)
    ap.add_argument('--window', type=float, default=0.8)
    ap.add_argument('--swing-length', type=float, default=260.0,
                    help='摆角扫描时的腿长 mm (T 指令只支持 200~340); <0 跳过')
    ap.add_argument('--swing-deg', type=float, nargs='+', default=[-20, -10, 0, 10, 20],
                    help='摆角扫描 (deg), 用于气弹簧的 M_theta(l,theta)')
    ap.add_argument('--output', default='/tmp/gas_spring_ident.json')
    ap.add_argument('--csv', default='/tmp/gas_spring_ident.csv')
    args = ap.parse_args()

    lib = load_output()
    lib.LegKinematics_Inverse.argtypes = [ct.c_int, ct.c_float, ct.c_float,
                                          ct.POINTER(ct.c_float), ct.POINTER(ct.c_float)]
    lib.LegKinematics_JointToVirtual.argtypes = [ct.c_int, ct.c_float, ct.c_float,
                                                 ct.c_float, ct.c_float,
                                                 ct.POINTER(ct.c_float), ct.POINTER(ct.c_float)]
    lib.JointCalibration_MotorToActiveForce.argtypes = [Quad, Quad]
    lib.LegGravityFeedforward.argtypes = [ct.c_float, ct.c_float, ct.c_float,
                                          ct.POINTER(GasFF)]

    ser = open_port(args.port)
    ser.reset_input_buffer()
    # 硬门槛: 先 B,0 并确认状态机在 DEAD。架空时 FSM 没有离地判据,
    # 一旦 arm 会把“悬空”当倒地进 RECOVERY, 直接抢走腿的输出.
    if not wait_dead(ser):
        ser.close()
        raise SystemExit('状态机不在 DEAD (可能已 arm/恢复中), 拒绝辨识; '
                         '先确认 B,0 且未使能, 再重跑')
    print('已连接, 状态机 DEAD; 只发 H 腿长指令, 不使能平衡')
    results = []
    records = []
    try:
        for sign, sequence in (('up', args.lengths),
                               ('down', list(reversed(args.lengths)))):
            for mm in sequence:
                ser.write(f'H,{mm:.0f},{mm:.0f},0\n'.encode())
                time.sleep(0.2)
                ser.reset_input_buffer()
                time.sleep(args.settle)
                frames = collect(ser, args.window)
                if len(frames) < 5:
                    print(f'  H={mm:.0f} 没有遥测帧, 跳过')
                    continue
                if not all_dead(frames):
                    ser.write(b'B,0\n')
                    raise SystemExit(f'H={mm} 时状态机离开 DEAD '
                                     f'(mode={int(frames[-1][0])}), 中止辨识')
                a = analyze(frames, lib, 0.0)
                a.update(direction=sign, command_mm=mm, command_swing_deg=0.0,
                         frames=len(frames))
                results.append(a)
                rec = dict(t=time.time(), **a)
                records.append(rec)
                print(f"  {sign:4s} H={mm:3.0f}  len={a['lenL_mm']:6.1f}/{a['lenR_mm']:6.1f} "
                      f"sw={a['swL_deg']:+5.1f}/{a['swR_deg']:+5.1f} "
                      f"F_meas={a['F_meas_L']:+7.1f}/{a['F_meas_R']:+7.1f} "
                      f"F_self={a['F_self_L']:+7.1f} F_spring={a['F_spring_L']:+7.1f}/{a['F_spring_R']:+7.1f} "
                      f"M_spring={a['M_spring_L']:+6.2f}/{a['M_spring_R']:+6.2f}")
        if args.swing_length > 0:
            mm = args.swing_length
            ser.write(f'H,{mm:.0f},{mm:.0f},0\n'.encode())
            time.sleep(0.2)
            ser.reset_input_buffer()
            time.sleep(args.settle)
            for deg in args.swing_deg:
                ser.write(f'T,{deg:.0f},{deg:.0f},0\n'.encode())
                time.sleep(0.2)
                ser.reset_input_buffer()
                time.sleep(args.settle)
                frames = collect(ser, args.window)
                if len(frames) < 5:
                    print(f'  T={deg:.0f} 没有遥测帧, 跳过')
                    continue
                if not all_dead(frames):
                    ser.write(b'B,0\n')
                    raise SystemExit(f'T={deg} 时状态机离开 DEAD '
                                     f'(mode={int(frames[-1][0])}), 中止辨识')
                a = analyze(frames, lib, 0.0)
                a.update(direction='swing', command_mm=mm,
                         command_swing_deg=deg, frames=len(frames))
                results.append(a)
                records.append(dict(t=time.time(), **a))
                print(f"  swing T={deg:+4.0f}  len={a['lenL_mm']:6.1f}/{a['lenR_mm']:6.1f} "
                      f"sw={a['swL_deg']:+5.1f}/{a['swR_deg']:+5.1f} "
                      f"F_spring={a['F_spring_L']:+7.1f}/{a['F_spring_R']:+7.1f} "
                      f"M_spring={a['M_spring_L']:+6.2f}/{a['M_spring_R']:+6.2f}")
    except KeyboardInterrupt:
        print('\n中断')
    finally:
        # 气弹簧: 不能瞬间撤力。先把参考缓慢回到最大腿长(弹簧压缩最小),
        # 等腿伸到位, 保持 H 持续使能, 只发 B,0 (不影响 H 调试保持)。
        ser.write(b'H,330,330,0\n')
        time.sleep(0.2)
        time.sleep(3.0)
        ser.write(b'B,0\n')
        ser.close()

    if records:
        with open(args.csv, 'w', newline='') as fh:
            writer = csv.DictWriter(fh, fieldnames=list(records[0].keys()))
            writer.writeheader()
            writer.writerows(records)
        Path(args.output).write_text(json.dumps(
            dict(scope=__doc__, load_n=0.0, results=results), indent=2))
        print(f'\n已保存 {args.output} / {args.csv}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
