#!/usr/bin/env python3
"""Collect labelled liftoff-KNN features from the six-DOF CAD fixture.

The 12 features and 50 Hz sampling cadence match chassis.c:
  theta_b, theta_b_dot, s_dot, F_L, F_R, u_wheel_L, u_wheel_R,
  u_leg_L, u_leg_R, l_avg, support_L, support_R.

Domain randomisation per episode:
  - independent left/right leg lengths over 0.110..0.330 m and initial swing;
  - initial pitch/roll/yaw, forward/lateral/vertical velocity and rates;
  - floor/wheel sliding friction, joint damping/frictionloss and body masses;
  - small observation noise on the training features.

Ground samples come from Mature standing/driving on flat ground at random
speeds/yaw rates; airborne samples come from free falls/tosses and random
platform drive-offs where neither wheel nor a chassis/link body touches the
floor. Airborne data is split between Flight-active and Mature-freefall
(KNN-only trigger) control so both distributions are represented.
Output CSV files can be fed to tools/train_liftoff_knn.py.
"""
import argparse
import contextlib
import csv
import io
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fsm_host import FirmwareFsm
from recovery_scene import RecoveryScene

HEADER = ['theta', 'theta_dot', 's_dot', 'F_L', 'F_R',
          'u0', 'u1', 'u2', 'u3', 'l_avg', 'support_L', 'support_R']
CONTACT_BODIES = ('base_link', 'shin_L', 'shin_R', 'thigh_L', 'thigh_R')
LEN_MIN = 0.110
LEN_MAX = 0.330


def _quiet_scene(**kwargs):
    with contextlib.redirect_stdout(io.StringIO()):
        return RecoveryScene(**kwargs)


def _feature(st, result, support):
    return [float(st['th_b']), float(st['pr']), float(st['s_d']),
            float(result.force[0]), float(result.force[1]),
            float(result.output[0]), float(result.output[1]),
            float(result.output[2]), float(result.output[3]),
            0.5 * float(st['lL'] + st['lR']),
            float(support[0]), float(support[1])]


def _noisy_feature(st, result, support, rng):
    f = np.asarray(_feature(st, result, support), dtype=float)
    sigma = np.array([0.003, 0.03, 0.02, 1.0, 1.0,
                      0.05, 0.05, 0.15, 0.15, 0.0005, 1.5, 1.5])
    return (f + rng.normal(0.0, sigma)).tolist()


def _touches_floor(scene):
    """True if a chassis/leg (not wheel) collider touches the floor."""
    m, d = scene.model, scene.data
    for c in d.contact:
        g1, g2 = c.geom1, c.geom2
        b1, b2 = m.body(m.geom_bodyid[g1]).name, m.body(m.geom_bodyid[g2]).name
        on_floor = (m.geom_bodyid[g1] == 0 or m.geom_bodyid[g2] == 0)
        if on_floor and (b1 in CONTACT_BODIES or b2 in CONTACT_BODIES):
            return True
    return False


LEN_BANDS = [(0.110, 0.150), (0.150, 0.200), (0.200, 0.250),
             (0.250, 0.290), (0.290, 0.330)]


def _random_lengths(rng, band=None):
    if band is None:
        base = rng.uniform(LEN_MIN, LEN_MAX)
    else:
        base = rng.uniform(*LEN_BANDS[band % len(LEN_BANDS)])
    delta = rng.uniform(-0.025, 0.025)
    left = float(np.clip(base + 0.5 * delta, LEN_MIN, LEN_MAX))
    right = float(np.clip(base - 0.5 * delta, LEN_MIN, LEN_MAX))
    return left, right


def _randomize_physics(scene, rng):
    """Randomise friction, joint damping/friction and link masses."""
    m, d = scene.model, scene.data
    friction = float(rng.uniform(0.70, 1.15))
    for g in range(m.ngeom):
        if m.geom_contype[g]:
            m.geom_friction[g, 0] = friction
    for j in range(1, m.njnt):
        dof = m.jnt_dofadr[j]
        m.dof_frictionloss[dof] *= float(rng.uniform(0.85, 1.15))
        m.dof_damping[dof] *= float(rng.uniform(0.85, 1.15))
    qpos = d.qpos.copy()
    qvel = d.qvel.copy()
    for b in range(1, m.nbody):
        scale = float(rng.uniform(0.95, 1.05))
        m.body_mass[b] *= scale
        m.body_inertia[b] *= scale
    mujoco.mj_setConst(m, d)
    # mj_setConst resets MjData state to model defaults; restore the posed robot.
    d.qpos[:] = qpos
    d.qvel[:] = qvel
    mujoco.mj_forward(m, d)


def _init_free_velocity(scene, yaw, vf, vl, vz, rates):
    # CAD forward is +Y; body-forward vector after Rz(yaw) is [-sin, cos, 0].
    c, s = np.cos(yaw), np.sin(yaw)
    scene.data.qvel[:3] = [vf * (-s) + vl * c, vf * c + vl * s, vz]
    scene.data.qvel[3:6] = rates


def collect_ground(episodes, rng):
    rows = []
    for ep in range(episodes):
        scene = None
        fsm = None
        avg_len = 0.2
        for attempt in range(6):
            lL, lR = _random_lengths(rng, band=ep + attempt)
            avg_len = 0.5 * (lL + lR)
            scale = (1.0 if attempt < 3 else 0.5)
            # Long legs have less tilt margin; keep initial pose perturbation
            # feasible while still randomising speed/friction/mass/damping.
            scale *= float(np.clip((0.32 - avg_len) / 0.10, 0.4, 1.0))
            pitch = float(rng.uniform(-0.045, 0.045) * scale)
            roll = float(rng.uniform(-0.035, 0.035) * scale)
            yaw = float(rng.uniform(-np.pi, np.pi))
            swings = (float(rng.uniform(-0.035, 0.035) * scale),
                      float(rng.uniform(-0.035, 0.035) * scale))
            cand = _quiet_scene(pitch=pitch, roll=roll, yaw=yaw,
                                lengths=(lL, lR), swings=swings,
                                contact_debounce=True)
            _randomize_physics(cand, rng)
            cand_fsm = FirmwareFsm('mature', fall_seq=True, liftoff_knn=False)
            grounded = 0
            peak_tilt = 0.0
            for _w in range(500):
                values, result = cand.step(cand_fsm, speed=0., yaw_rate=0.)
                if result.mode == 2 and values[7][0] and values[7][1]:
                    grounded += 1
                peak_tilt = max(peak_tilt,
                                abs(np.degrees(values[0]['th_b'])))
            if (grounded >= 430 and peak_tilt < 13.0 and result.mode == 2):
                scene, fsm = cand, cand_fsm
                break
        if scene is None:
            continue
        max_speed = float(np.interp(avg_len,
                                    [0.11, 0.20, 0.28, 0.33],
                                    [1.25, 1.25, 0.65, 0.30]))
        phases = []
        for _p in range(4):
            phases.append((float(rng.uniform(0.30, 0.45)),
                           float(rng.uniform(-max_speed, max_speed)),
                           float(rng.uniform(-0.6, 0.6)) if _p % 2 else 0.0))
        phases[0] = (phases[0][0], 0.0, 0.0)
        prev = None
        k = 0
        for duration, speed, yaw_rate in phases:
            for _step in range(int(duration * 1000)):
                values, result = scene.step(fsm, speed=speed,
                                            yaw_rate=yaw_rate)
                st = values[0]
                raw = values[7]
                supp = values[8]
                if prev is not None and k % 20 == 0 and raw[0] and raw[1] \
                        and result.mode == 2 and abs(st['th_b']) < 0.20 \
                        and abs(st['pr']) < 1.5 and supp[0] > 15.0 \
                        and supp[1] > 15.0:
                    rows.append(_noisy_feature(st, prev, supp, rng))
                prev = result
                k += 1
    return np.asarray(rows, dtype=float)


def _collect_episode(scene, fsm, rng, frames, speed=0.0):
    rows = []
    prev = None
    for k in range(frames):
        values, result = scene.step(fsm, speed=speed, yaw_rate=0.0)
        st = values[0]
        raw = values[7]
        if prev is not None and k % 20 == 0 and (not raw[0]) and (not raw[1]) \
                and not _touches_floor(scene) and result.mode in (2, 5):
            rows.append(_noisy_feature(st, prev, values[8], rng))
        prev = result
    return rows


def collect_airborne(episodes, rng):
    rows = []
    for ep in range(episodes):
        lL, lR = _random_lengths(rng, band=ep)
        height = float(rng.uniform(0.06, 0.40))
        pitch = float(rng.uniform(-0.12, 0.12))
        roll = float(rng.uniform(-0.10, 0.10))
        yaw = float(rng.uniform(-np.pi, np.pi))
        swings = (float(rng.uniform(-0.16, 0.16)),
                  float(rng.uniform(-0.16, 0.16)))
        debounce = bool(ep % 2)
        scene = _quiet_scene(pitch=pitch, roll=roll, yaw=yaw,
                             lengths=(lL, lR), swings=swings,
                             contact_debounce=debounce)
        _randomize_physics(scene, rng)
        fsm = FirmwareFsm('mature', fall_seq=True, liftoff_knn=False)
        scene.data.qpos[2] += height
        vf = float(rng.uniform(-1.5, 1.5))
        vl = float(rng.uniform(-0.35, 0.35))
        vz = float(rng.uniform(-0.35, 0.35))
        rates = [float(rng.uniform(-0.5, 0.5)),
                 float(rng.uniform(-0.5, 0.5)),
                 float(rng.uniform(-1.0, 1.0))]
        _init_free_velocity(scene, yaw, vf, vl, vz, rates)
        mujoco.mj_forward(scene.model, scene.data)
        rows.extend(_collect_episode(scene, fsm, rng, 650))
    return rows


def collect_platform(episodes, rng):
    rows = []
    for ep in range(episodes):
        lL, lR = _random_lengths(rng, band=ep)
        ph = float(rng.uniform(0.14, 0.28))
        front = float(rng.uniform(0.32, 0.48))
        pitch = float(rng.uniform(-0.08, 0.08))
        yaw = float(rng.uniform(-0.35, 0.35))
        scene = _quiet_scene(pitch=pitch, roll=0.0, yaw=yaw,
                             lengths=(lL, lR),
                             swings=(float(rng.uniform(-0.08, 0.08)),
                                     float(rng.uniform(-0.08, 0.08))),
                             platform_height=ph, platform_half_x=0.6,
                             platform_half_y=0.8, platform_front_y=front,
                             contact_debounce=bool(ep % 2))
        _randomize_physics(scene, rng)
        fsm = FirmwareFsm('mature', fall_seq=True, liftoff_knn=False)
        speed = float(rng.uniform(0.85, 1.55))
        rows.extend(_collect_episode(scene, fsm, rng, 2100, speed=speed))
    return rows


def write_csv(path, rows):
    with open(path, 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(HEADER)
        w.writerows(rows.tolist())
    print(f'{path}: {len(rows)} samples')


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out-dir', default='/tmp/liftoff_sim')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--ground-episodes', type=int, default=25)
    ap.add_argument('--air-episodes', type=int, default=64)
    ap.add_argument('--platform-episodes', type=int, default=6)
    args = ap.parse_args()
    rng = np.random.RandomState(args.seed)
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    ground = collect_ground(args.ground_episodes, rng)
    air = collect_airborne(args.air_episodes, rng)
    if args.platform_episodes > 0:
        platform = np.asarray(
            collect_platform(args.platform_episodes, rng), dtype=float)
        if len(platform) and len(air):
            air = np.vstack((air, platform))
        elif len(platform):
            air = platform
    write_csv(out / 'ground.csv', ground)
    write_csv(out / 'airborne.csv', air)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
