#!/usr/bin/env python3
"""台架气弹簧电机空间小步辨识。

固定一侧后电机角度，前电机以小步位置目标双向扫描。每个点记录原始电机
角、固件保持环下发力矩和状态量，并提示手工测量气弹簧两端中心距。
不使用拟合腿长推算弹簧行程，也不向电机施加开环力矩斜坡。

先确保机架可靠固定、急停可触及、另一侧不会被机构带动。脚本默认只预览，
确认后需显式指定 --run。扫描幅度和保持力矩均有软件上限。
"""
import argparse
import csv
import math
import statistics
import threading
import time

import serial


def parse_frame(line):
    try:
        values = [float(x) for x in line.strip().split(',')]
    except ValueError:
        return None
    # 69..72 是本次追加的四路 DM 力矩反馈。
    return values if len(values) >= 73 else None


class Telemetry:
    def __init__(self, port, raw_path):
        self.ser = serial.Serial(port, 115200, timeout=0.1)
        self.raw_file = open(raw_path, 'x', newline='')
        self.raw_writer = csv.writer(self.raw_file)
        self.raw_writer.writerow(['host_monotonic_s'] + [f'ch_{i}' for i in range(73)])
        self.lock = threading.Lock()
        self.latest = None
        self.latest_time = 0.0
        self.frames = []
        self.stop_event = threading.Event()
        self.reader = threading.Thread(target=self._read_loop, daemon=True)
        self.reader.start()

    def _read_loop(self):
        while not self.stop_event.is_set():
            frame = parse_frame(self.ser.readline().decode(errors='ignore'))
            if frame is not None:
                self.raw_writer.writerow([time.monotonic()] + frame[:73])
                self.raw_file.flush()
                with self.lock:
                    self.latest = frame
                    self.latest_time = time.monotonic()
                    self.frames.append(frame)
                    if len(self.frames) > 1000:
                        del self.frames[:500]

    def get(self):
        with self.lock:
            return None if self.latest is None else list(self.latest)

    def snapshot(self):
        with self.lock:
            return [list(x) for x in self.frames]

    def is_fresh(self):
        with self.lock:
            return time.monotonic() - self.latest_time <= 0.3

    def send(self, command):
        self.ser.write(command.encode('ascii'))

    def close(self):
        self.stop_event.set()
        self.reader.join(timeout=0.5)
        self.ser.close()
        self.raw_file.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/ttyACM0')
    ap.add_argument('--front', type=int, choices=(0, 1), default=1,
                    help='前关节 0=ID1 左, 1=ID2 右')
    ap.add_argument('--rear', type=int, choices=(2, 3), default=3,
                    help='同侧后关节 2=ID3 左, 3=ID4 右')
    ap.add_argument('--span-deg', type=float, default=3.0,
                    help='相对起始前电机角的扫描半幅度，默认仅 ±3 度')
    ap.add_argument('--step-deg', type=float, default=1.0,
                    help='目标角间隔，最大 2 度')
    ap.add_argument('--rate-deg-s', type=float, default=1.0,
                    help='位置目标变化速率，最大 2 度/秒')
    ap.add_argument('--kp', type=float, default=8.0,
                    help='P 保持增益 Nm/rad，最大 200')
    ap.add_argument('--kd', type=float, default=0.5,
                    help='D 保持增益 Nm/(rad/s)，最大 2')
    ap.add_argument('--max-torque', type=float, default=30.0,
                    help='遥测下发及反馈力矩中止阈值，最大 30 Nm')
    ap.add_argument('--settle', type=float, default=0.8)
    ap.add_argument('--out', default='/tmp/gas_spring_motor_sweep.csv')
    ap.add_argument('--skip-length', action='store_true',
                    help='无法测量中心距时自动记录为空，连续采集电机角和力矩')
    ap.add_argument('--auto-release', action='store_true',
                    help='扫描结束后自动渐降保持增益并清零')
    ap.add_argument('--run', action='store_true', help='真正执行扫描，缺省仅显示计划')
    args = ap.parse_args()

    if args.front == 0 and args.rear != 2 or args.front == 1 and args.rear != 3:
        ap.error('--front 与 --rear 必须是同一侧的前后电机')
    if not (0.0 < args.span_deg <= 5.0):
        ap.error('--span-deg 必须在 (0, 5] 度内')
    if not (0.1 <= args.step_deg <= 2.0):
        ap.error('--step-deg 必须在 [0.1, 2] 度内')
    if not (0.1 <= args.rate_deg_s <= 2.0):
        ap.error('--rate-deg-s 必须在 [0.1, 2] 度/秒内')
    if not (0.0 < args.kp <= 200.0 and 0.0 <= args.kd <= 2.0):
        ap.error('保持增益超出安全范围')
    if not (0.5 <= args.max_torque <= 30.0):
        ap.error('--max-torque 必须在 [0.5, 30] Nm 内')
    if not math.isfinite(args.settle) or args.settle < 0.0:
        ap.error('--settle 必须是非负有限数')

    offsets = []
    count = int(round(2.0 * args.span_deg / args.step_deg))
    for i in range(count + 1):
        offsets.append(-args.span_deg + i * (2.0 * args.span_deg / count))
    # 正向、反向各一遍，用方向差观察粘滑和滞回。
    sweep = offsets + offsets[-2::-1]
    print(f'同侧电机 ID{args.front + 1}/ID{args.rear + 1}')
    print('扫描相对前电机起始角的目标 (deg): ' + ', '.join(f'{x:+.2f}' for x in sweep))
    print(f'增益 Kp/Kd={args.kp:.1f}/{args.kd:.2f}, 力矩阈值={args.max_torque:.1f} Nm')
    print('请确认机架固定、弹簧无侧向干涉，且急停可触及。')
    if not args.run:
        print('当前为预览。确认台架条件后，加 --run 执行。')
        return 0
    if input('输入 RUN 开始小角度扫描: ').strip() != 'RUN':
        print('未启动。')
        return 0

    raw_path = args.out.removesuffix('.csv') + '_raw.csv'
    io = Telemetry(args.port, raw_path)
    print(f'连续原始遥测写入 {raw_path}', flush=True)
    front_idx = 65 + args.front
    rear_idx = 65 + args.rear
    tau_front_idx = 48 + args.front
    tau_rear_idx = 48 + args.rear
    actual_tau_front_idx = 69 + args.front
    actual_tau_rear_idx = 69 + args.rear
    stop_keep = threading.Event()
    keep_error = []
    abort = []
    rows = []
    t0 = time.monotonic()
    targets = [None, None]

    def send_holds():
        while not stop_keep.is_set():
            try:
                if not io.is_fresh():
                    abort.append('telemetry older than 0.3 s')
                    stop_keep.set()
                    break
                current = io.get()
                if current is not None and targets[0] is not None:
                    _check_frame(current, args, front_idx, rear_idx,
                                 tau_front_idx, tau_rear_idx,
                                 actual_tau_front_idx, actual_tau_rear_idx,
                                 qr0, qf0, abort)
                    if abort:
                        stop_keep.set()
                        break
                if targets[0] is not None:
                    for motor, target in ((args.front, targets[0]), (args.rear, targets[1])):
                        io.send(f'P,{motor},{args.kp:.2f},{args.kd:.2f},1500,0,{target:.5f}\n')
            except Exception as exc:  # USB disconnect must stop the procedure
                keep_error.append(str(exc))
                abort.append('USB command write failed')
                stop_keep.set()
            stop_keep.wait(0.25)

    keep_thread = threading.Thread(target=send_holds, daemon=True)
    try:
        io.send('B,0\n')
        deadline = time.monotonic() + 3.0
        frame = None
        while time.monotonic() < deadline:
            frame = io.get()
            if frame is not None and int(frame[0]) == 0 and int(frame[32]) == 15:
                break
            time.sleep(0.05)
        if frame is None or int(frame[0]) != 0 or int(frame[32]) != 15:
            raise RuntimeError('需要 DEAD 状态且四个 DM 在线 (legmask=15)')
        qf0, qr0 = frame[front_idx], frame[rear_idx]
        targets[:] = [qf0, qr0]
        keep_thread.start()
        print(f'起始电机角 front={qf0:+.4f}, rear={qr0:+.4f} rad。先锁住当前姿态。')
        time.sleep(0.5)

        last_target = qf0
        for point, offset_deg in enumerate(sweep):
            target = qf0 + math.radians(offset_deg)
            # 以限速的小增量更新位置目标，避免 P 通道参考阶跃。
            while abs(target - last_target) > 1e-5:
                if abort:
                    raise RuntimeError(abort[0])
                frame = io.get()
                if frame is None:
                    time.sleep(0.02)
                    continue
                _check_frame(frame, args, front_idx, rear_idx,
                             tau_front_idx, tau_rear_idx,
                             actual_tau_front_idx, actual_tau_rear_idx,
                             qr0, qf0, abort)
                if abort:
                    raise RuntimeError(abort[0])
                max_delta = math.radians(args.rate_deg_s) * 0.05
                delta = max(-max_delta, min(max_delta, target - last_target))
                last_target += delta
                targets[0] = last_target
                time.sleep(0.05)
            targets[0] = target
            time.sleep(args.settle)
            if abort:
                raise RuntimeError(abort[0])
            samples = []
            end = time.monotonic() + 0.25
            while time.monotonic() < end:
                frame = io.get()
                if frame is not None:
                    _check_frame(frame, args, front_idx, rear_idx,
                                 tau_front_idx, tau_rear_idx,
                                 actual_tau_front_idx, actual_tau_rear_idx,
                                 qr0, qf0, abort)
                    samples.append(frame)
                if abort:
                    raise RuntimeError(abort[0])
                time.sleep(0.02)
            if len(samples) < 3:
                raise RuntimeError('遥测帧不足')
            med = lambda idx: statistics.median(x[idx] for x in samples)
            print(f'点 {point + 1}/{len(sweep)} 目标偏移={offset_deg:+.2f}° '
                  f'实际前角={med(front_idx):+.4f} rear={med(rear_idx):+.4f} rad '
                  f'τcmd={med(tau_front_idx):+.2f}/{med(tau_rear_idx):+.2f} '
                  f'τfb={med(actual_tau_front_idx):+.2f}/{med(actual_tau_rear_idx):+.2f} Nm')
            measured_len = '' if args.skip_length else input(
                '  手工测量气弹簧两端中心距 mm (未知可留空): ').strip()
            try:
                spring_len = float(measured_len) if measured_len else float('nan')
            except ValueError:
                spring_len = float('nan')
                print('  输入无效，记录为空。')
            for x in samples:
                rows.append({
                    't_s': time.monotonic() - t0,
                    'point': point,
                    'direction': 'up' if point < len(offsets) else 'down',
                    'target_offset_deg': offset_deg,
                    'spring_length_mm_manual': spring_len,
                    'mode': x[0], 'fault': x[2], 'legmask': x[32],
                    # 大摆角下模型腿长会失真，保留作旁证，不作为弹簧行程。
                    'leg_length_left_model_mm': x[8],
                    'leg_length_right_model_mm': x[9],
                    'swing_left_deg': x[10], 'swing_right_deg': x[11],
                    'front_motor_angle_rad': x[front_idx],
                    'rear_motor_angle_rad': x[rear_idx],
                    'front_motor_tau_cmd_Nm': x[tau_front_idx],
                    'rear_motor_tau_cmd_Nm': x[tau_rear_idx],
                    'front_motor_tau_feedback_Nm': x[actual_tau_front_idx],
                    'rear_motor_tau_feedback_Nm': x[actual_tau_rear_idx],
                })
            with open(args.out, 'w', newline='') as fh:
                writer = csv.DictWriter(fh, fieldnames=list(rows[0]))
                writer.writeheader()
                writer.writerows(rows)

        if args.auto_release:
            print('扫描完成，自动渐降保持增益并清零。')
        else:
            print('扫描完成。保持当前位置，等待你确认夹具已固定/弹簧储能已受控。')
            input('确认可以解除位置保持后按回车 (Ctrl-C 也将执行渐降增益卸力): ')
    except KeyboardInterrupt:
        abort.append('keyboard interrupt')
    except Exception as exc:
        abort.append(str(exc))
    finally:
        stop_keep.set()
        if keep_thread.is_alive():
            keep_thread.join(timeout=0.5)
        # 逐步撤除保持增益，最后显式覆盖为零，确保旧保持参考被清除。
        if targets[0] is not None:
            try:
                for step in range(20, -1, -1):
                    scale = step / 20.0
                    for motor, target in ((args.front, targets[0]), (args.rear, targets[1])):
                        io.send(f'P,{motor},{args.kp * scale:.2f},{args.kd * scale:.2f},1500,0,{target:.5f}\n')
                    time.sleep(0.05)
            except Exception as exc:
                keep_error.append(str(exc))
        io.close()
        if rows:
            with open(args.out, 'w', newline='') as fh:
                writer = csv.DictWriter(fh, fieldnames=list(rows[0]))
                writer.writeheader()
                writer.writerows(rows)
        print(f'{"中止: " + abort[0] if abort else "完成"}; '
              f'{len(rows)} 帧写入 {args.out}')
        if keep_error:
            print('保持命令异常: ' + keep_error[0])
    return 1 if abort else 0


def _check_frame(frame, args, front_idx, rear_idx,
                 tau_front_idx, tau_rear_idx, actual_tau_front_idx,
                 actual_tau_rear_idx, rear_ref, front_ref, abort):
    if int(frame[0]) != 0:
        abort.append(f'FSM mode={int(frame[0])}')
    elif int(frame[26]) or int(frame[28]):
        abort.append('estop or hard stop active')
    elif int(frame[2]) >= 2:
        abort.append(f'fault={int(frame[2])}')
    elif int(frame[32]) != 15:
        abort.append('DM legmask changed')
    elif abs(frame[10]) > 45.0 or abs(frame[11]) > 45.0:
        abort.append('estimated swing exceeds 45 deg')
    elif abs(frame[tau_front_idx]) > args.max_torque or abs(frame[tau_rear_idx]) > args.max_torque:
        abort.append('motor torque command exceeded configured threshold')
    elif (abs(frame[actual_tau_front_idx]) > args.max_torque or
          abs(frame[actual_tau_rear_idx]) > args.max_torque):
        abort.append('motor torque feedback exceeded configured threshold')
    elif abs(frame[rear_idx] - rear_ref) > 0.05:
        abort.append('rear motor angle drift exceeded 0.05 rad')
    elif abs(frame[front_idx] - front_ref) > math.radians(args.span_deg + 1.0):
        abort.append('front motor angle left scan envelope')


if __name__ == '__main__':
    raise SystemExit(main())
