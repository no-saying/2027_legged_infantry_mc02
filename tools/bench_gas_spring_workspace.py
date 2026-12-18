#!/usr/bin/env python3
"""Sweep one suspended leg in length and swing with slow closed-loop return.

Uses firmware C kinematics and the extended P hold command. A timed-out command
returns slowly to the initial extended motor angles and retains position hold.
After a completed scan the process keeps the extended pose until motor power is
removed. The raw stream and each settled measurement are saved immediately.
"""

import argparse
import csv
import ctypes as ct
import json
import math
from pathlib import Path
import statistics
import sys
import time

from bench_gas_spring_motor_sweep import Telemetry

sys.path.insert(0, str(Path(__file__).resolve().parent / 'chassis_model'))
from output_host import load_output, Quad


class LegVirtual(ct.Structure):
    _fields_ = [('length', ct.c_float), ('swing', ct.c_float),
                ('jacobian', (ct.c_float * 2) * 2)]


class Kinematics:
    def __init__(self, side):
        self.side = 1 if side == 'right' else 0
        self.offset = 0 if self.side else 2
        self.motors = (1, 3) if self.side else (0, 2)
        self.lib = load_output()
        self.lib.LegKinematics_Inverse.argtypes = [
            ct.c_int, ct.c_float, ct.c_float,
            ct.POINTER(ct.c_float), ct.POINTER(ct.c_float)]
        self.lib.LegKinematics_Forward.argtypes = [
            ct.c_int, ct.c_float, ct.c_float, ct.POINTER(LegVirtual)]

    def active(self, encoder):
        active = Quad()
        self.lib.JointCalibration_MotorToActive(Quad(*encoder), active)
        return active

    def pose(self, encoder):
        active = self.active(encoder)
        pose = LegVirtual()
        self.lib.LegKinematics_Forward(
            self.side, active[self.offset], active[self.offset + 1], ct.byref(pose))
        return pose

    def inverse(self, length, swing, encoder):
        front, rear = ct.c_float(), ct.c_float()
        self.lib.LegKinematics_Inverse(
            self.side, length, swing, ct.byref(front), ct.byref(rear))
        active = self.active(encoder)
        active[self.offset] = front.value
        active[self.offset + 1] = rear.value
        target = Quad()
        self.lib.JointCalibration_ActiveToMotor(active, target)
        result = list(encoder)
        for motor in self.motors:
            value = encoder[motor] + math.remainder(target[motor] - encoder[motor], 2 * math.pi)
            limit = math.pi if motor < 2 else 12.5
            if abs(value) >= limit - 0.02:
                raise RuntimeError(f'ID{motor + 1} target approaches protocol angle boundary')
            result[motor] = value
        pose = self.pose(result)
        if abs(pose.length - length) > 0.0005 or abs(pose.swing - swing) > 0.001:
            raise RuntimeError('inverse/forward kinematics mismatch')
        return result


class WorkspaceSweep:
    def __init__(self, args):
        self.args = args
        self.kin = Kinematics(args.side)
        self.base = Path(args.out)
        self.status_path = self.base.with_suffix('.json')
        self.rows = []
        self.io = None
        self.start = None
        self.park = None
        self.desired = None
        self.reference = None
        self.bias = [0.0] * 4
        self.phase = 'preparing'
        self.last_progress = 0.0
        self.move_dir = 0   # -1=compress, +1=extend, 0=hold/swing

    def status(self, state, **extra):
        output = dict(state=state, side=self.args.side, points=len(self.rows),
                      lengths_mm=self.args.lengths_mm, swings_deg=self.args.swings_deg,
                      compression_rate_mm_s=self.args.compress_mm_s,
                      release_rate_mm_s=self.args.release_mm_s,
                      kp=self.args.kp, kd=self.args.kd, kd_front=self.args.kd_front,
                      torque_limit_Nm=self.args.torque_limit,
                      initial_motor_angles=self.start, **extra)
        temp = self.status_path.with_suffix('.json.tmp')
        temp.write_text(json.dumps(output, indent=2, ensure_ascii=False))
        temp.replace(self.status_path)

    def frame(self):
        frame = self.io.get()
        if frame is None or not self.io.is_fresh():
            raise RuntimeError('telemetry older than 0.3 s')
        if not all(math.isfinite(x) for x in frame[:73]):
            raise RuntimeError('non-finite telemetry')
        if int(frame[0]) != 0 or int(frame[2]) >= 2 or int(frame[26]) or int(frame[28]):
            raise RuntimeError(f'FSM/fault/stop changed: {frame[0]}, {frame[2]}, {frame[26]}, {frame[28]}')
        if int(frame[32]) != 15:
            raise RuntimeError(f'DM mask={int(frame[32])}')
        if self.start is not None:
            for motor in set(range(4)) - set(self.kin.motors):
                if abs(frame[65 + motor] - self.start[motor]) > 0.04:
                    raise RuntimeError('the opposite leg moved')
            pose = self.kin.pose(frame[65:69])
            if not 0.09 <= pose.length <= 0.346 or abs(pose.swing) > math.radians(32):
                raise RuntimeError(f'actual pose outside workspace: {pose.length}, {math.degrees(pose.swing)}')
            for motor in self.kin.motors:
                if abs(frame[48 + motor]) > self.args.torque_limit + 0.5:
                    raise RuntimeError('torque command exceeded limit')
                if abs(frame[69 + motor]) > self.args.torque_limit + 1.0:
                    raise RuntimeError('torque feedback exceeded limit')
        return frame

    def tick(self, integrate=True):
        frame = self.frame()
        actual = frame[65:69]
        # 粘滑保护 (仅压缩阶段/压缩后的保持): 如果腿已经滑到指令行程的
        # 前方(实测腿长比 desired 更短, 即过压缩), 冻结 bias 积分。否则
        # 主机积分会按这个"纠正过压"的误差缓慢卸掉保持力矩, 直到静摩擦
        # 突然失效, 气弹簧把腿瞬间弹出去 (实测 0° 177 mm / -20° 217.5 mm
        # 两次失控)。此时保持当前力矩不变, collect() 把静止姿态按实际长度
        # 记录。反向(实测比 desired 更长, 欠压缩)时不冻结, 让积分建力矩
        # 正常推进到目标 (否则会像 -20°/320 mm 那样停在 325 mm 超时)。
        if integrate and self.move_dir < 0:
            actual_pose = self.kin.pose(actual)
            desired_pose = self.kin.pose(self.desired)
            if actual_pose.length < desired_pose.length - 0.0003:
                integrate = False
        for motor in self.kin.motors:
            if integrate:
                increment = 60.0 * (self.desired[motor] - actual[motor]) * 0.05
                increment = max(-0.05, min(0.05, increment))
                self.bias[motor] = max(-self.args.torque_limit, min(
                    self.args.torque_limit, self.bias[motor] + increment))
            target = self.desired[motor] + self.bias[motor] / self.args.kp
            # 有效稳态力矩 = kp * max_error; 这里要让它能顶到 torque_limit。
            # 原先 0.15 的硬上限把稳态力矩压死在 kp*0.15(kp=150 -> 22.5 N·m),
            # 且 bias 被同一个目标角钳位架空。40 N·m 时用 kp=150、上限 0.267 rad
            # (150*0.267≈40 N·m), 保持 kp=150 的环路稳定裕度(实测 kp=200/kd=8
            # 在初始移动时出现 40 Hz 自激, 见 20261214 遥测)。0.267 rad 低于
            # 固件 P-保持滑移判定 0.4 rad(chassis/chassis.c), 留约 0.13 rad 余量。
            max_error = min(0.267, self.args.torque_limit / self.args.kp)
            target = max(actual[motor] - max_error, min(actual[motor] + max_error, target))
            max_step = math.radians(2) * 0.05
            target = max(self.reference[motor] - max_step, min(self.reference[motor] + max_step, target))
            self.reference[motor] = target
            # 前关节(ID2 右 / ID1 左)的 Kd 可单独降低: 实测该环节在
            # kp=150/kd=8 时于 -11°/330 mm 姿态自激 ~40 Hz 极限环
            # (tc ±40 N·m, 角度 ±0.05 rad); 微分项延迟可能提供负阻尼,
            # 降低 Kd 降低该高频环路增益, 而力矩上限 kp*max_error 不受影响.
            kd = self.args.kd if motor == self.kin.motors[1] else self.args.kd_front
            command = (f'P,{motor},{self.args.kp:.3f},{kd:.3f},1000,0,'
                       f'{target:.6f},{self.args.torque_limit:.3f},'
                       f'{self.park[motor]:.6f},0.003\n')
            self.io.send(command)
        now = time.monotonic()
        if now - self.last_progress > 10:
            pose = self.kin.pose(actual)
            tau = [round(frame[69 + motor], 2) for motor in self.kin.motors]
            print(f'{self.phase} actual={pose.length * 1000:.1f}mm '
                  f'{math.degrees(pose.swing):+.2f}deg tau_fb={tau}', flush=True)
            self.last_progress = now
        time.sleep(0.05)
        return frame

    def move(self, length, swing, release=False):
        pose = self.kin.pose(self.desired)
        path_length, path_swing = pose.length, pose.swing
        if length < path_length - 1e-6:
            self.move_dir = -1
        elif length > path_length + 1e-6:
            self.move_dir = 1
        else:
            self.move_dir = 0
        rate = self.args.release_mm_s if release or length >= path_length else self.args.compress_mm_s
        duration = max(abs(length - path_length) * 1000 / rate,
                       abs(swing - path_swing) / math.radians(self.args.swing_deg_s))
        deadline = time.monotonic() + 4 * duration + 90
        while True:
            frame = self.frame()
            actual = frame[65:69]
            following_error = max(abs(self.desired[i] - actual[i]) for i in self.kin.motors)
            if following_error < 0.02:
                dl = max(-rate * 0.00005, min(rate * 0.00005, length - path_length))
                da = max(-math.radians(self.args.swing_deg_s) * 0.05, min(
                    math.radians(self.args.swing_deg_s) * 0.05, swing - path_swing))
                candidate = self.kin.inverse(path_length + dl, path_swing + da, self.desired)
                change = max(abs(candidate[i] - self.desired[i]) for i in self.kin.motors)
                scale = min(1.0, math.radians(1) * 0.05 / max(change, 1e-12))
                path_length += dl * scale
                path_swing += da * scale
                self.desired = self.kin.inverse(path_length, path_swing, self.desired)
            self.tick()
            if abs(path_length - length) < 1e-7 and abs(path_swing - swing) < 1e-6:
                # 保留 move_dir 供 collect() 判断当前处于压缩还是伸展阶段;
                # 下一段 move() 开始时会被覆盖.
                return
            if time.monotonic() > deadline:
                raise RuntimeError('trajectory stalled, controlled return required')

    def collect(self, length, swing, direction):
        deadline = time.monotonic() + 30
        stable = []
        previous = None
        while time.monotonic() < deadline:
            # 保持阶段也保留积分(否则"欠压缩"卡住时无法建力矩推进),
            # tick() 里的粘滑保护只在"过压缩时会卸力的方向"冻结积分.
            frame = self.tick()
            pose = self.kin.pose(frame[65:69])
            # 粘滑滑移/过压缩后腿可能偏离目标 2~3 mm 就静止卡住; 静止即有效
            # 静态测量点, 放宽长度容差到 4 mm(CSV 记录实际腿长). 摆动仍 0.5°.
            on_target = abs(pose.length - length) <= 0.004 and abs(pose.swing - swing) <= math.radians(0.5)
            stationary = previous is None or max(abs(frame[65 + i] - previous[65 + i])
                                                for i in self.kin.motors) <= 0.0015
            if on_target and stationary:
                stable.append(frame)
            else:
                stable.clear()
            previous = frame
            if len(stable) >= 40:
                break
        if len(stable) < 40:
            raise RuntimeError('pose failed to settle within 4 mm and 0.5 deg')
        median = lambda i: statistics.median(x[i] for x in stable[-20:])
        encoder = [median(i) for i in range(65, 69)]
        pose = self.kin.pose(encoder)
        # 把 desired 重新锚到实际静止姿态, 同时调整 bias 使发给固件的目标角
        # (desired + bias/kp) 保持不变, 不产生力矩跳变. 这样下一段 move() 从
        # 实际姿态起步, 不再带着"过压缩误差"去积分卸力, 消除粘滑弹出的积累条件。
        for motor in self.kin.motors:
            delta = self.args.kp * (self.desired[motor] - encoder[motor])
            self.desired[motor] = encoder[motor]
            self.bias[motor] = max(-self.args.torque_limit, min(
                self.args.torque_limit, self.bias[motor] + delta))
        row = dict(point=len(self.rows), side=self.args.side, direction=direction,
                   target_length_mm=length * 1000, target_swing_deg=math.degrees(swing),
                   actual_length_mm=pose.length * 1000, actual_swing_deg=math.degrees(pose.swing),
                   pitch_deg=median(4), samples=20)
        for motor in range(4):
            row[f'ID{motor + 1}_angle_rad'] = encoder[motor]
            row[f'ID{motor + 1}_tau_cmd_Nm'] = median(48 + motor)
            row[f'ID{motor + 1}_tau_feedback_Nm'] = median(69 + motor)
        self.rows.append(row)
        with self.base.with_suffix('.csv').open('w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=list(row))
            writer.writeheader()
            writer.writerows(self.rows)
        self.status('scanning', latest=row)
        deviation = row['actual_length_mm'] - length * 1000
        note = f' (off-target {deviation:+.1f}mm)' if abs(deviation) > 1.5 else ''
        print(f'POINT {row["point"] + 1} {direction} '
              f'{row["actual_length_mm"]:.1f}mm {row["actual_swing_deg"]:+.2f}deg{note}', flush=True)

    def return_extended(self):
        self.phase = 'slow_return'
        self.status('slow_return')
        # 不要清零 bias: 清零会让目标角(hold_ref)突变, 压缩区的保持力矩瞬间
        # 卸掉, 触发粘滑弹腿. 让 move() 按 1 mm/s 伸展路径正常积分卸载.
        # 先在当前摆角下把腿长伸回 338 mm (和正常伸腿扫描同款), 再在伸展位
        # 摆回 0°; 避免同时改腿长+摆角经过 -15°/320 mm 附近, 那里曾因摆角
        # 粘滑突跳激起 ID2 环路振荡.
        pose = self.kin.pose(self.desired)
        self.move(0.338, pose.swing, release=True)
        self.move(0.338, 0.0, release=True)
        self.collect(0.338, 0.0, 'return_extended')

    def run(self):
        raw_path = str(self.base.with_name(self.base.name + '_raw').with_suffix('.csv'))
        self.io = Telemetry(self.args.port, raw_path)
        self.io.send('B,0\n')
        self.io.stop_event.wait(0.5)
        try:
            frame = self.frame()
            self.start = frame[65:69]
            pose = self.kin.pose(self.start)
            # 断电后悬停姿态受气弹簧/自重平衡可落到约 323.9 mm(+3.6°)，略低于
            # 原 325 mm 门槛。启动后 tick() 先按当前角保持，再由 move() 以
            # release 速率(1 mm/s)缓慢伸展回 338 mm 伸展位，park 逆解已验证
            # 不越界；因此下限放到 320 mm，仍拒绝明显压缩区启动。
            if pose.length < 0.320:
                raise RuntimeError('initial pose must be extended at least 320 mm for timeout return')
            self.desired = list(self.start)
            self.reference = list(self.start)
            self.park = self.kin.inverse(0.338, 0.0, self.start)
            self.status('starting')
            self.phase = 'initial_hold'
            for _ in range(20):
                self.tick()
            self.phase = 'move_to_extended_home'
            self.move(0.338, 0.0, release=True)
            self.collect(0.338, 0.0, 'initial_extended')
            for deg in self.args.swings_deg:
                for direction, sequence in (
                    ('compress', self.args.lengths_mm),
                    ('extend', list(reversed(self.args.lengths_mm))[1:])):
                    for mm in sequence:
                        self.phase = f'{direction} target={mm:.0f}mm {deg:+.0f}deg'
                        self.move(mm / 1000, math.radians(deg))
                        self.collect(mm / 1000, math.radians(deg), direction)
            self.return_extended()
            self.phase = 'holding_extended'
            self.status('complete_holding_extended')
            print('SCAN COMPLETE, extended pose held. Remove motor power to finish.', flush=True)
            while True:
                self.tick()
        except (Exception, KeyboardInterrupt) as exc:
            print(f'SCAN STOP {exc}', flush=True)
            self.status('interrupted', reason=str(exc))
            if self.desired is not None:
                try:
                    self.return_extended()
                    self.phase = 'interrupted_holding_extended'
                    self.status('interrupted_holding_extended', reason=str(exc))
                    while True:
                        self.tick()
                except (Exception, KeyboardInterrupt) as release_exc:
                    self.status('firmware_slow_return', reason=str(exc), return_reason=str(release_exc))
                    print('Firmware retains the commanded slow-return target and position hold.', flush=True)
        finally:
            self.io.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--side', choices=('left', 'right'), required=True)
    parser.add_argument('--port', default='/dev/ttyACM0')
    parser.add_argument('--lengths-mm', type=float, nargs='+', default=list(range(340, 99, -20)))
    parser.add_argument('--swings-deg', type=float, nargs='+', default=[0, -10, -20, 10, 20])
    parser.add_argument('--compress-mm-s', type=float, default=4.0)
    parser.add_argument('--release-mm-s', type=float, default=2.0)
    parser.add_argument('--swing-deg-s', type=float, default=1.0)
    parser.add_argument('--kp', type=float, default=150)
    parser.add_argument('--kd', type=float, default=8)
    parser.add_argument('--kd-front', type=float, default=None,
                        help='前关节(ID2 右 / ID1 左)的 Kd, 缺省同 --kd')
    parser.add_argument('--torque-limit', type=float, default=30)
    parser.add_argument('--out', required=True, help='output path stem')
    parser.add_argument('--run', action='store_true')
    args = parser.parse_args()
    if any(not 100 <= x <= 340 for x in args.lengths_mm):
        parser.error('lengths must be in [100, 340] mm')
    if args.lengths_mm != sorted(set(args.lengths_mm), reverse=True):
        parser.error('lengths must be strictly descending')
    if any(not -20 <= x <= 20 for x in args.swings_deg):
        parser.error('swing must be in [-20, 20] degrees')
    if not (0 < args.release_mm_s <= 2 and 0 < args.compress_mm_s <= 4 and 0 < args.swing_deg_s <= 1):
        parser.error('trajectory rate outside limits')
    if args.kd_front is None:
        args.kd_front = args.kd
    if not (0 < args.kp <= 200 and 0 <= args.kd <= 8 and 0 <= args.kd_front <= 8
            and 0 < args.torque_limit <= 40):
        parser.error('controller setting outside limits')
    print(json.dumps(vars(args), indent=2), flush=True)
    if args.run:
        WorkspaceSweep(args).run()


if __name__ == '__main__':
    main()
