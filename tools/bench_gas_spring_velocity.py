#!/usr/bin/env python3
"""Right/left leg constant-velocity sweeps for gas spring rate-dependent force.

Runs in the same suspended-leg P-hold mode as bench_gas_spring_workspace.py, but
moves between two fixed leg lengths at several constant velocities (both
directions) with fixed swing.  Each traversal is written as time-stamped samples
(command path length, measured length/swing, motor angles and torques), so the
rate-dependent part can be separated from the quasi-static curve afterwards.

Keep the length window in the low-torque region (default 300-330 mm at swing 0)
until the 30 N*m region is verified safe.
"""

import argparse
import csv
import ctypes as ct
import json
import math
from pathlib import Path
import sys
import time

from bench_gas_spring_motor_sweep import Telemetry
from bench_gas_spring_workspace import Kinematics, Quad


class VelocitySweep:
    def __init__(self, args):
        self.args = args
        self.kin = Kinematics(args.side)
        self.base = Path(args.out)
        self.status_path = self.base.with_suffix('.json')
        self.csv_path = self.base.with_suffix('.csv')
        self.io = None
        self.start = None
        self.park = None
        self.desired = None
        self.reference = None
        self.bias = [0.0] * 4
        self.move_dir = 0
        self.phase = 'preparing'
        self.last_progress = 0.0
        self.rows = []
        self.segments = []
        self.kin.lib.LegKinematics_VirtualToJoint.argtypes = [
            ct.c_int, ct.c_float, ct.c_float, ct.c_float, ct.c_float,
            ct.POINTER(ct.c_float), ct.POINTER(ct.c_float)]
        self.kin.lib.JointCalibration_ActiveToMotorForce.argtypes = [Quad, Quad]
        self.ff_L = []
        self.ff_F = []
        self.ff_H = []
        if getattr(args, 'ff_table', None):
            pts = []
            with open(args.ff_table) as f:
                for r in csv.DictReader(f):
                    pts.append((float(r['L_mm']), float(r['F_static_N']),
                                float(r['F_halfwidth_N'])))
            pts.sort()
            self.ff_L = [p[0] for p in pts]
            self.ff_F = [p[1] for p in pts]
            self.ff_H = [p[2] for p in pts]

    @staticmethod
    def _interp(xs, ys, x):
        if x <= xs[0]:
            return ys[0]
        if x >= xs[-1]:
            return ys[-1]
        for i in range(len(xs) - 1):
            if x <= xs[i + 1]:
                t = (x - xs[i]) / (xs[i + 1] - xs[i])
                return ys[i] + t * (ys[i + 1] - ys[i])
        return ys[-1]

    def feedforward_torques(self, length_m, moving_dir):
        """Static + Coulomb-hysteresis feedforward motor torques (N·m)."""
        if not self.ff_L:
            return [0.0] * 4
        Lmm = length_m * 1000.0
        Fs = self._interp(self.ff_L, self.ff_F, Lmm)
        H = self._interp(self.ff_L, self.ff_H, Lmm)
        sign_v = 1.0 if moving_dir > 0 else (-1.0 if moving_dir < 0 else 0.0)
        F_need = Fs - H * sign_v
        lib = self.kin.lib
        act = Quad()
        lib.JointCalibration_MotorToActive(Quad(*self.desired), act)
        off = self.kin.offset
        tf = ct.c_float()
        tr = ct.c_float()
        lib.LegKinematics_VirtualToJoint(
            self.kin.side, act[off], act[off + 1], F_need, 0.0,
            ct.byref(tf), ct.byref(tr))
        ta = Quad(0.0, 0.0, 0.0, 0.0)
        ta[off] = tf.value
        ta[off + 1] = tr.value
        tau = Quad()
        lib.JointCalibration_ActiveToMotorForce(ta, tau)
        out = [0.0] * 4
        for motor in self.kin.motors:
            out[motor] = -tau[motor]
        return out

    def status(self, state, **extra):
        output = dict(state=state, side=self.args.side,
                      swing_deg=self.args.swing_deg,
                      length_lo_mm=self.args.length_lo_mm,
                      length_hi_mm=self.args.length_hi_mm,
                      speeds_mm_s=self.args.speeds_mm_s,
                      cycles=self.args.cycles,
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
        # Same overshoot unloading guard as workspace scan: while compressing,
        # if the leg is already shorter than commanded, freeze bias integration.
        desired_pose = self.kin.pose(self.desired)
        if integrate and self.move_dir < 0:
            actual_pose = self.kin.pose(actual)
            if actual_pose.length < desired_pose.length - 0.0003:
                integrate = False
        tau_ff = self.feedforward_torques(desired_pose.length, self.move_dir)
        for motor in self.kin.motors:
            if integrate:
                increment = 60.0 * (self.desired[motor] - actual[motor]) * 0.05
                increment = max(-0.05, min(0.05, increment))
                self.bias[motor] = max(-self.args.torque_limit, min(
                    self.args.torque_limit, self.bias[motor] + increment))
            target = self.desired[motor] + (self.bias[motor] + tau_ff[motor]) / self.args.kp
            max_error = min(0.267, self.args.torque_limit / self.args.kp)
            target = max(actual[motor] - max_error, min(actual[motor] + max_error, target))
            # Faster slew allowance for velocity sweeps: 0.02 rad per 50 ms
            # (0.4 rad/s), covers 40-60 mm/s leg speed without stair-step clip.
            max_step = 0.02
            target = max(self.reference[motor] - max_step, min(self.reference[motor] + max_step, target))
            self.reference[motor] = target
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

    def move_slow(self, length, swing, rate_mm_s=1.0, swing_deg_s=0.5):
        """Slow positioning move (time-based path, same P-hold control)."""
        pose = self.kin.pose(self.desired)
        start_len, start_swing = pose.length, pose.swing
        self.move_dir = -1 if length < start_len - 1e-6 else (1 if length > start_len + 1e-6 else 0)
        duration = max(abs(length - start_len) * 1000.0 / rate_mm_s,
                       abs(swing - start_swing) / math.radians(swing_deg_s))
        deadline = time.monotonic() + 4 * duration + 90
        t0 = time.monotonic()
        self.phase = f'move {length * 1000:.0f}mm {math.degrees(swing):+.1f}deg'
        while True:
            el = time.monotonic() - t0
            frac = min(1.0, el / max(duration, 1e-6))
            L = start_len + (length - start_len) * frac
            S = start_swing + (swing - start_swing) * frac
            self.desired = self.kin.inverse(L, S, self.desired)
            self.tick()
            if frac >= 1.0:
                return
            if time.monotonic() > deadline:
                raise RuntimeError('positioning move stalled')

    def run_segment(self, seg_idx, speed_mm_s, direction, start_len, end_len,
                    swing, settle_s=0.5):
        """Constant-speed traverse; logs every control tick."""
        label = f'seg{seg_idx:02d}_v{speed_mm_s:.0f}_{direction}'
        self.phase = f'{label} {start_len * 1000:.0f}->{end_len * 1000:.0f}mm'
        self.move_dir = -1 if end_len < start_len else 1
        self.status('running', segment=label, speed_mm_s=speed_mm_s,
                    direction=direction)
        t0 = time.monotonic()
        duration = abs(end_len - start_len) * 1000.0 / speed_mm_s
        while True:
            el = time.monotonic() - t0
            frac = min(1.0, el / max(duration, 1e-6))
            L = start_len + (end_len - start_len) * frac
            self.desired = self.kin.inverse(L, swing, self.desired)
            frame = self.tick()
            follow_err = max(abs(self.desired[i] - frame[65 + i]) for i in self.kin.motors)
            if follow_err > 0.06:
                raise RuntimeError(f'following error too large: {follow_err:.3f} rad')
            pose = self.kin.pose(frame[65:69])
            row = dict(time=round(el, 4), segment=label, speed_mm_s=speed_mm_s,
                       direction=direction, path_length_mm=L * 1000.0,
                       actual_length_mm=pose.length * 1000.0,
                       actual_swing_deg=math.degrees(pose.swing),
                       pitch_deg=frame[4])
            for motor in range(4):
                row[f'ID{motor + 1}_angle_rad'] = frame[65 + motor]
                row[f'ID{motor + 1}_tau_cmd_Nm'] = frame[48 + motor]
                row[f'ID{motor + 1}_tau_feedback_Nm'] = frame[69 + motor]
            self.rows.append(row)
            if len(self.rows) % 20 == 0:
                with self.csv_path.open('w', newline='') as f:
                    writer = csv.DictWriter(f, fieldnames=list(row))
                    writer.writeheader()
                    writer.writerows(self.rows)
            if frac >= 1.0:
                break
        with self.csv_path.open('w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=list(self.rows[0]))
            writer.writeheader()
            writer.writerows(self.rows)
        # brief settle at the endpoint with stationary path
        te = time.monotonic()
        self.move_dir = 0
        while time.monotonic() - te < settle_s:
            self.tick()
        self.segments.append(dict(segment=label, speed_mm_s=speed_mm_s,
                                  direction=direction,
                                  start_mm=start_len * 1000.0,
                                  end_mm=end_len * 1000.0,
                                  duration_s=round(duration, 2)))
        print(f'SEGMENT {label} done: {start_len * 1000:.0f}->{end_len * 1000:.0f} mm '
              f'@ {speed_mm_s:.0f} mm/s, {len(self.rows)} samples', flush=True)

    def return_extended(self):
        self.phase = 'slow_return'
        self.status('slow_return')
        pose = self.kin.pose(self.desired)
        self.move_slow(0.338, pose.swing, rate_mm_s=1.0, swing_deg_s=0.5)
        self.move_slow(0.338, 0.0, rate_mm_s=1.0, swing_deg_s=0.5)

    def run(self):
        raw_path = str(self.base.with_name(self.base.name + '_raw').with_suffix('.csv'))
        self.io = Telemetry(self.args.port, raw_path)
        self.io.send('B,0\n')
        self.io.stop_event.wait(0.5)
        try:
            frame = self.frame()
            self.start = frame[65:69]
            pose = self.kin.pose(self.start)
            # 速度扫描起点只要求在工作区/低速安全区边缘以上，之后会用 1 mm/s
            # 慢速移到 --length-hi-mm 起点；不再要求 ≥320 mm (悬停姿态可低至
            # ~318 mm)。
            if pose.length < 0.300:
                raise RuntimeError('initial pose must be extended at least 300 mm')
            self.desired = list(self.start)
            self.reference = list(self.start)
            self.park = self.kin.inverse(0.338, 0.0, self.start)
            self.status('starting')
            lo = self.args.length_lo_mm / 1000.0
            hi = self.args.length_hi_mm / 1000.0
            swing = math.radians(self.args.swing_deg)
            self.move_slow(hi, swing, rate_mm_s=1.0, swing_deg_s=0.5)
            seg = 0
            for speed in self.args.speeds_mm_s:
                for cycle in range(self.args.cycles):
                    self.run_segment(seg, speed, 'compress', hi, lo, swing); seg += 1
                    self.run_segment(seg, speed, 'extend', lo, hi, swing); seg += 1
            self.return_extended()
            self.phase = 'holding_extended'
            self.status('complete_holding_extended', segments=self.segments)
            print('VELOCITY SWEEP COMPLETE, extended pose held. Remove motor power to finish.',
                  flush=True)
            while True:
                self.tick()
        except (Exception, KeyboardInterrupt) as exc:
            print(f'SWEEP STOP {exc}', flush=True)
            self.status('interrupted', reason=str(exc))
            if self.desired is not None:
                try:
                    self.return_extended()
                    self.phase = 'interrupted_holding_extended'
                    self.status('interrupted_holding_extended', reason=str(exc))
                    while True:
                        self.tick()
                except (Exception, KeyboardInterrupt) as release_exc:
                    self.status('firmware_slow_return', reason=str(exc),
                                return_reason=str(release_exc))
                    print('Firmware retains the commanded slow-return target and position hold.',
                          flush=True)
        finally:
            self.io.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--side', choices=('left', 'right'), required=True)
    parser.add_argument('--port', default='/dev/ttyACM0')
    parser.add_argument('--swing-deg', type=float, default=0.0)
    parser.add_argument('--length-lo-mm', type=float, default=300.0)
    parser.add_argument('--length-hi-mm', type=float, default=330.0)
    parser.add_argument('--speeds-mm-s', type=float, nargs='+',
                        default=[2, 5, 10, 20, 40])
    parser.add_argument('--cycles', type=int, default=2)
    parser.add_argument('--kp', type=float, default=150)
    parser.add_argument('--kd', type=float, default=8)
    parser.add_argument('--kd-front', type=float, default=None)
    parser.add_argument('--torque-limit', type=float, default=35)
    parser.add_argument('--ff-table', default=None,
                        help='static model CSV (L_mm,F_static_N,F_halfwidth_N) '
                             'for static+friction feedforward torque')
    parser.add_argument('--out', required=True, help='output path stem')
    parser.add_argument('--run', action='store_true')
    args = parser.parse_args()
    if args.kd_front is None:
        args.kd_front = args.kd
    if not (200 <= args.length_lo_mm < args.length_hi_mm <= 340):
        parser.error('lengths must satisfy 200 <= lo < hi <= 340 mm')
    if any(not (1 <= v <= 60) for v in args.speeds_mm_s):
        parser.error('speeds must be in [1, 60] mm/s')
    if not (1 <= args.cycles <= 5):
        parser.error('cycles must be in [1, 5]')
    if abs(args.swing_deg) > 20:
        parser.error('swing must be in [-20, 20] deg')
    if not (0 < args.kp <= 200 and 0 <= args.kd <= 8 and 0 <= args.kd_front <= 8
            and 0 < args.torque_limit <= 40):
        parser.error('controller setting outside limits')
    print(json.dumps(vars(args), indent=2), flush=True)
    if args.run:
        VelocitySweep(args).run()


if __name__ == '__main__':
    main()
