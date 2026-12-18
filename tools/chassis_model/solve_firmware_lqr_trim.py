"""Validate a loaded trim with the real C leg loop and its learned integral.

The integral is part of the operating point. A separate cold-controller replay
records the startup transient. Only the initialized steady-state replay can
qualify the point for local linearization.
"""
import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

import identify_lqr_table as sim
from output_host import FirmwareLegLength
from solve_loaded_lqr_trim import solve as solve_mechanical


def replay(qpos, inputs, length, integral, horizon_ms=50, support_trim=None):
    data = mujoco.MjData(sim.m)
    data.qpos[:] = qpos
    mujoco.mj_forward(sim.m, data)
    initial = sim.x10(data)
    leg = FirmwareLegLength()
    if support_trim is not None:
        leg.set_support_trim(support_trim)
    leg.set_integral(integral)
    snapshot = leg.snapshot()
    force = np.zeros(2)
    maxima = dict(body_speed=0., angular_rate=0., leg_rate=0., wheel_rim_speed=0.)
    contact_ok = True
    for tick in range(horizon_ms):
        st = sim.state(data)
        if tick % 2 == 0:
            force = leg.command(sim.m, data, [length, length], st['th_b'])
        sim.apply_ctrl(data, *force, *inputs[2:])
        sim.step_control_period(sim.m, data)
        mujoco.mj_forward(sim.m, data)
        st = sim.state(data)
        touching = set()
        for contact in data.contact:
            touching.update((contact.geom1, contact.geom2))
        contact_ok &= set(sim.WHEEL_CONTACT_IDS).issubset(touching)
        maxima['body_speed'] = max(maxima['body_speed'], abs(st['s_d']))
        maxima['angular_rate'] = max(maxima['angular_rate'],
                                    *(abs(st[k]) for k in ('thLd', 'thRd', 'pr', 'phi_d')))
        maxima['leg_rate'] = max(maxima['leg_rate'], abs(st['lLd']), abs(st['lRd']))
        maxima['wheel_rim_speed'] = max(maxima['wheel_rim_speed'], *(
            abs(data.qvel[sim.m.jnt_dofadr[sim.jid(n)]] * sim.Rw)
            for n in ('wheel_L', 'wheel_R')))
    valid = (contact_ok and np.all(np.isfinite(data.qpos))
             and maxima['body_speed'] < .01 and maxima['angular_rate'] < .05
             and maxima['leg_rate'] < .01 and maxima['wheel_rim_speed'] < .01)
    return snapshot, {
        **{k: float(v) for k, v in maxima.items()},
        'valid': bool(valid), 'wheel_contact_throughout': bool(contact_ok),
        'state_change': (sim.x10(data) - initial).tolist(),
        'final_leg_length_m': [float(st['lL']), float(st['lR'])],
    }


def solve(length, seed_path=None, horizon_ms=50, force_init=-10.0):
    if seed_path:
        # Use the previous trim's pose only as the initial guess for the new
        # plant equilibrium (mass/CoM/gas-spring aware solve), not as a fixed
        # solution: old equilibrium is no longer valid after plant changes.
        with np.load(seed_path) as seed:
            qpos_seed = seed['qpos'].copy()
        qpos, inputs, residual = solve_mechanical(length, qpos_seed, force_init)
    else:
        qpos, inputs, residual = solve_mechanical(length, None, force_init)
    data = mujoco.MjData(sim.m)
    data.qpos[:] = qpos
    mujoco.mj_forward(sim.m, data)
    st = sim.state(data)
    if max(abs(st['lL'] - length), abs(st['lR'] - length)) > .0005:
        raise ValueError('Loaded trim must be within the leg PID deadband')
    # Mature schedules the loaded axial trim then divides by world-leg cos.
    # inputs[:2] is the actuator virtual force; the physical gas spring adds
    # gas_spring_force_l(length) outward. LegLengthCtrl subtracts spring_ff
    # from the actuator force, so the support_trim that cancels gravity must
    # include both actuator and spring: support_trim/cos = force + spring.
    gas = np.array([sim.gas_spring_force_l(st['lL']),
                    sim.gas_spring_force_l(st['lR'])])
    support_trim = (inputs[:2] + gas) * np.cos(
        np.array([st['thL'], st['thR']]) - st['th_b'])
    leg = FirmwareLegLength()
    leg.set_support_trim(support_trim)
    baseline = leg.command(sim.m, data, [length, length], st['th_b'])
    integral = inputs[:2] - baseline
    if np.max(np.abs(integral)) > 50.:
        raise ValueError('Required support integral exceeds firmware limit')
    snapshot, steady = replay(qpos, inputs, length, integral, horizon_ms, support_trim)
    _, cold = replay(qpos, inputs, length, [0., 0.], horizon_ms, support_trim)
    trim = np.array([*inputs, st['thL'], st['thR'], st['th_b'], 0.])
    return qpos, trim, snapshot, {
        'status': 'stationary' if steady['valid'] else 'diagnostic',
        'length_ref_m': length, 'mechanical_residual_norm': float(np.linalg.norm(residual)),
        'input_force_hip_wheel': inputs.tolist(), 'leg_integral_n': integral.tolist(),
        'support_trim_n': support_trim.tolist(),
        'trim_swing_pitch_rad': [float(st[k]) for k in ('thL', 'thR', 'th_b')],
        'validation_horizon_ms': horizon_ms, 'initialized_leg_loop': steady,
        'cold_leg_loop': cold,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--length', type=float, default=.19)
    parser.add_argument('--seed', type=Path)
    parser.add_argument('--horizon-ms', type=int, default=50)
    parser.add_argument('--force-init', type=float, default=-10.0)
    parser.add_argument('--output', type=Path,
                        default=Path(__file__).with_name('k_tuning_20261209') /
                        'firmware_trim_019')
    args = parser.parse_args()
    if args.horizon_ms < 50:
        parser.error('stationarity validation requires at least 50 ms')
    qpos, trim, snapshot, report = solve(args.length, args.seed, args.horizon_ms, args.force_init)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    np.savez(args.output.with_suffix('.npz'), qpos=qpos, trim=trim,
             leg_state=np.frombuffer(snapshot, dtype=np.uint8))
    args.output.with_suffix('.json').write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
