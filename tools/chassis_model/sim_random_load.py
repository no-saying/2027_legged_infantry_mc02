#!/usr/bin/env python3
"""随机载重/质心偏置 + 运动 + 传感器噪声 的闭环验证.

每个 episode:
  - 随机载重 mass_load ~ U(0, 2] kg
  - 随机水平质心偏置 |r| ~ U(2, 5] cm, 方向 U(0, 2π)
  - 运动过程中负载缓慢晃动 (正弦 + 随机相位), 模拟活动载重
  - 随机运动指令序列 (静止/前后/转向)
  - 传感器加高斯噪声 (IMU/编码器/腿长/摆角/速度/支撑力/轮速) + 少量异常值

使用真实固件 C 状态机 + 在线 CoM 观测器 (通过 RecoveryScene 的 payload 与
HostFsmFeedCom 接口), MuJoCo CAD 六自由度物理.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
import mujoco

sys.path.insert(0, str(Path(__file__).resolve().parent))
from recovery_scene import RecoveryScene  # noqa: E402
from fsm_host import FirmwareFsm, MODES  # noqa: E402


def add_noise(scene, rng, sig, outlier_rate=0.01, outlier_scale=6.0):
    """Wrap scene.sensors with sensor Gaussian noise + sparse outliers."""
    orig = scene.sensors

    def one(scale):
        v = rng.normal(0.0, scale)
        if rng.random() < outlier_rate:
            v *= outlier_scale
        return v

    def noisy(rotary=False):
        st, q, qd, roll, gyro, acc, wheel, ground, support = orig(rotary=rotary)
        st = dict(st)
        q = np.asarray(q, dtype=float).copy()
        qd = np.asarray(qd, dtype=float).copy()
        # IMU attitude / rate / accel
        st['th_b'] += one(sig['pitch'])
        st['pr'] += one(sig['pitch_rate'])
        roll = float(roll + one(sig['roll']))
        gyro = [float(g + one(sig['gyro'])) for g in gyro]
        acc = [float(a + one(sig['accel'])) for a in acc]
        # chassis velocity / wheel
        st['s_d'] += one(sig['speed'])
        wheel = [float(w + one(sig['wheel'])) for w in wheel]
        # encoders -> virtual leg states (st values are what host FSM observes)
        st['lL'] += one(sig['leg_len'])
        st['lR'] += one(sig['leg_len'])
        st['thL'] += one(sig['swing'])
        st['thR'] += one(sig['swing'])
        st['lLd'] += one(sig['leg_len_rate'])
        st['lRd'] += one(sig['leg_len_rate'])
        st['thLd'] += one(sig['swing_rate'])
        st['thRd'] += one(sig['swing_rate'])
        # joint coordinates used by recovery/rotary path
        q += rng.normal(0.0, sig['joint_pos'], size=4)
        qd += rng.normal(0.0, sig['joint_rate'], size=4)
        support = [float(s + one(sig['support'])) for s in support]
        support = [max(0.0, s) for s in support]
        return st, q, qd, roll, gyro, acc, wheel, ground, support

    scene.sensors = noisy


def make_motion_schedule(rng, duration):
    """Piecewise-constant random speed/turn commands."""
    segs = []
    t = 0.0
    # initial stand to let balance settle
    settle = float(rng.uniform(0.8, 1.2))
    segs.append((0.0, settle, 0.0, 0.0))
    t = settle
    while t < duration:
        dt = float(rng.uniform(1.0, 2.0))
        kind = rng.integers(0, 3)
        if kind == 0:
            v = float(rng.uniform(-0.35, 0.35))
            w = 0.0
        elif kind == 1:
            v = 0.0
            w = float(rng.uniform(-0.5, 0.5))
        else:
            v = float(rng.uniform(-0.3, 0.3))
            w = float(rng.uniform(-0.4, 0.4))
        segs.append((t, min(duration, t + dt), v, w))
        t += dt
    return segs


def command_at(segs, t):
    for t0, t1, v, w in segs:
        if t0 <= t < t1:
            return v, w
    return 0.0, 0.0


def run_episode(seed, duration=5.0, noise_scale=1.0, verbose=False):
    rng = np.random.default_rng(seed)
    mass_load = float(rng.uniform(0.0, 2.0))
    offset_r = float(rng.uniform(0.02, 0.05))
    angle = float(rng.uniform(0.0, 2.0 * np.pi))
    # 机体坐标系 CAD: x 右, y 前, z 上; 水平偏置放 x/y, 高度固定
    off_x = offset_r * np.sin(angle)
    off_y = offset_r * np.cos(angle)
    off_z = 0.04
    wobble_amp = float(rng.uniform(0.004, 0.012))
    wobble_f = float(rng.uniform(0.25, 0.9))
    wobble_phase = float(rng.uniform(0.0, 2.0 * np.pi))
    wobble_dir = float(rng.uniform(0.0, 2.0 * np.pi))

    scene = RecoveryScene(pitch=np.radians(0.5), lengths=(0.19, 0.19),
                          swings=(0.0, 0.0), contact_debounce=True,
                          payload_mass=mass_load,
                          payload_offset=(off_x, off_y, off_z))
    if mass_load > 0.0:
        scene.model.body_pos[scene.payload_id] = [off_x, off_y, off_z]
    fsm = FirmwareFsm('mature', fall_seq=True)
    fsm.use_fault_detect()

    sig = dict(
        pitch=np.radians(0.25) * noise_scale,
        pitch_rate=0.015 * noise_scale,
        roll=np.radians(0.15) * noise_scale,
        gyro=0.004 * noise_scale,
        accel=0.04 * noise_scale,
        speed=0.012 * noise_scale,
        wheel=0.02 * noise_scale,
        leg_len=0.0006 * noise_scale,
        swing=np.radians(0.10) * noise_scale,
        leg_len_rate=0.012 * noise_scale,
        swing_rate=0.03 * noise_scale,
        joint_pos=0.0015 * noise_scale,
        joint_rate=0.03 * noise_scale,
        support=1.2 * noise_scale,
    )
    add_noise(scene, rng, sig)
    segs = make_motion_schedule(rng, duration)

    max_pitch = 0.0
    max_roll = 0.0
    max_diff = 0.0
    max_speed = 0.0
    pitch_sq = 0.0
    modes = set()
    hard_stop = False
    final = None
    n_ticks = int(duration * 1000)
    for k in range(n_ticks):
        t = k * 0.001
        # 活动负载缓慢晃动
        if mass_load > 0.0:
            wob = wobble_amp * np.sin(2.0 * np.pi * wobble_f * t + wobble_phase)
            wx = off_x + wob * np.sin(wobble_dir)
            wy = off_y + wob * np.cos(wobble_dir)
            scene.model.body_pos[scene.payload_id] = [wx, wy, off_z]
            mujoco.mj_forward(scene.model, scene.data)
        speed, yaw_rate = command_at(segs, t)
        values, result = scene.step(fsm, speed=speed, yaw_rate=yaw_rate)
        st = values[0]
        pitch = float(st['th_b'])
        roll = float(values[3])
        diff = float(st['thL'] - st['thR'])
        max_pitch = max(max_pitch, abs(pitch))
        max_roll = max(max_roll, abs(roll))
        max_diff = max(max_diff, abs(diff))
        max_speed = max(max_speed, abs(float(st['s_d'])))
        pitch_sq += pitch * pitch
        if result is not None:
            final = result
            modes.add(int(result.mode))
            hard_stop = hard_stop or bool(result.hard_stop)
        if verbose and k % 500 == 0:
            print(f"  seed={seed} t={t:.1f}s mode={result.mode if result else None} "
                  f"thb={np.degrees(pitch):.2f}deg diff={np.degrees(diff):.2f}deg "
                  f"com={result.com_mass:.2f}kg x={result.com_x:.4f} "
                  f"conf={result.com_confidence:.2f}")

    return dict(
        seed=seed,
        mass_load=mass_load,
        offset_m=offset_r,
        offset_angle_deg=float(np.degrees(angle)),
        offset_xy=(off_x, off_y),
        wobble_mm=wobble_amp * 1000.0,
        wobble_hz=wobble_f,
        survived=(final is not None and final.mode == MODES['mature'] and not hard_stop),
        final_mode=int(final.mode) if final else None,
        hard_stop=hard_stop,
        max_pitch_deg=float(np.degrees(max_pitch)),
        rms_pitch_deg=float(np.degrees(np.sqrt(pitch_sq / n_ticks))),
        max_roll_deg=float(np.degrees(max_roll)),
        max_leg_diff_deg=float(np.degrees(max_diff)),
        max_speed_mps=max_speed,
        com_mass_est=float(final.com_mass) if final else 0.0,
        com_mass_err_kg=float(final.com_mass - (19.1 + mass_load)) if final else 0.0,
        com_x_est=float(final.com_x) if final else 0.0,
        com_y_est=float(final.com_y) if final else 0.0,
        com_pitch_trim_deg=float(np.degrees(final.com_pitch_trim)) if final else 0.0,
        com_conf=float(final.com_confidence) if final else 0.0,
        com_valid=int(final.com_valid) if final else 0,
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--episodes', type=int, default=8)
    ap.add_argument('--duration', type=float, default=5.0)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--noise', type=float, default=1.0)
    ap.add_argument('--verbose', action='store_true')
    ap.add_argument('--json', type=str, default='')
    args = ap.parse_args()

    results = []
    for i in range(args.episodes):
        seed = args.seed + i
        r = run_episode(seed, args.duration, args.noise, args.verbose)
        results.append(r)
        print(f"[{i+1}/{args.episodes}] seed={seed} load={r['mass_load']:.2f}kg "
              f"off={r['offset_m']*100:.1f}cm@{r['offset_angle_deg']:.0f}deg "
              f"survive={r['survived']} mode={r['final_mode']} "
              f"pitch_max={r['max_pitch_deg']:.2f}deg diff_max={r['max_leg_diff_deg']:.2f}deg "
              f"com={r['com_mass_est']:.2f}kg err={r['com_mass_err_kg']:+.2f} "
              f"x={r['com_x_est']:.4f} conf={r['com_conf']:.2f}")
    n_ok = sum(1 for r in results if r['survived'])
    print(f"\nSummary: {n_ok}/{len(results)} survived, "
          f"mean |mass_err|={np.mean([abs(r['com_mass_err_kg']) for r in results]):.3f} kg, "
          f"max pitch={max(r['max_pitch_deg'] for r in results):.2f} deg, "
          f"max diff={max(r['max_leg_diff_deg'] for r in results):.2f} deg")
    if args.json:
        Path(args.json).write_text(json.dumps(results, indent=2))
        print('Wrote', args.json)


if __name__ == '__main__':
    main()
