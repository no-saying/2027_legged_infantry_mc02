"""Static loaded-pose diagnostic, including MuJoCo soft-constraint deflection.

The free-force solve is only a mechanical equilibrium, not a firmware leg-loop
equilibrium. Both constant-force and actual C leg-loop rollouts are recorded.
"""
import argparse
import json
from pathlib import Path

import mujoco
import numpy as np
from scipy.optimize import least_squares

import identify_lqr_table as sim


def solve(length, seed=None, force_init=-10.0):
    q0 = sim.pose_at_free(length, 0., 0., 0.) if seed is None else seed.copy()
    fixed = [sim.jq(n) for n in ('base_y', 'base_yaw', 'wheel_L', 'wheel_R')]
    free = np.array([j for j in range(sim.m.nq) if j not in fixed])
    n = len(free)
    # 气弹簧物理外撑力 ~100~200N 已计入 plant, 电机虚拟力可能为负;
    # 静态平衡求解必须允许负执行器力并扣掉 qfrc_applied 气弹簧项。
    x = np.r_[q0[free], [force_init, force_init, -5., -5., 0., 0.]]
    lo = np.r_[q0[free] - .3, [-300., -300., -25., -25., -3., -3.]]
    hi = np.r_[q0[free] + .3, [300., 300., 25., 25., 3., 3.]]
    scales = np.r_[np.full(n, .05), [80., 80., 5., 5., 3., 3.]]
    steps = np.r_[np.full(n, 1e-5), [.01, .01, .002, .002, .002, .002]]

    def residual(v):
        data = mujoco.MjData(sim.m)
        data.qpos[:] = q0
        data.qpos[free] = v[:n]
        sim.apply_ctrl(data, *v[n:])
        mujoco.mj_forward(sim.m, data)
        sim.apply_gas_spring(sim.m, data)
        data.qacc[:] = 0.
        mujoco.mj_inverse(sim.m, data)
        st = sim.state(data)
        return np.r_[data.qfrc_inverse - data.qfrc_actuator -
                     data.qfrc_applied,
                     100. * (st['lL'] - length),
                     100. * (st['lR'] - length)]

    def jacobian(v):
        columns = []
        for j in range(len(v)):
            plus, minus = v.copy(), v.copy()
            plus[j] += steps[j]
            minus[j] -= steps[j]
            columns.append((residual(plus) - residual(minus)) / (2. * steps[j]))
        return np.column_stack(columns)

    for count, geometry_step in ((100, 1e-5), (500, 2e-6)):
        steps[:n] = geometry_step
        if geometry_step == 2e-6:
            steps[n:] = [.03, .03, .003, .003, .003, .003]
        # keep force-scale consistent with actuator range
        result = least_squares(residual, x, bounds=(lo, hi), jac=jacobian,
                               x_scale=scales, max_nfev=count,
                               ftol=1e-12, xtol=1e-12, gtol=1e-12)
        x = result.x
    q = q0.copy()
    q[free] = x[:n]
    return q, x[n:], residual(x)


def rollout(qpos, inputs, length, use_leg_controller):
    data = mujoco.MjData(sim.m)
    data.qpos[:] = qpos
    mujoco.mj_forward(sim.m, data)
    initial = sim.x10(data)
    maxima = dict(body_speed=0., angular_rate=0., leg_rate=0., wheel_rim_speed=0.)
    for _ in range(50):
        if use_leg_controller:
            sim.apply_ctrl_servo(data, length, *inputs[2:])
        else:
            sim.apply_ctrl(data, *inputs)
        sim.step_control_period(sim.m, data)
        st = sim.state(data)
        maxima['body_speed'] = max(maxima['body_speed'], abs(st['s_d']))
        maxima['angular_rate'] = max(maxima['angular_rate'],
                                    abs(st['thLd']), abs(st['thRd']),
                                    abs(st['pr']), abs(st['phi_d']))
        maxima['leg_rate'] = max(maxima['leg_rate'], abs(st['lLd']), abs(st['lRd']))
        maxima['wheel_rim_speed'] = max(maxima['wheel_rim_speed'], *(
            abs(data.qvel[sim.m.jnt_dofadr[sim.jid(n)]] * sim.Rw)
            for n in ('wheel_L', 'wheel_R')))
    final = sim.state(data)
    return {**{k: float(v) for k, v in maxima.items()},
            'valid': bool(maxima['body_speed'] < .01 and maxima['angular_rate'] < .05
                          and maxima['leg_rate'] < .01 and maxima['wheel_rim_speed'] < .01),
            'state_change': (sim.x10(data) - initial).tolist(),
            'final_leg_length_m': [float(final['lL']), float(final['lR'])]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--length', type=float, default=.19)
    parser.add_argument('--output', type=Path,
                        default=Path(__file__).with_name('k_tuning_20261209') / 'loaded_trim')
    args = parser.parse_args()
    q, u, residual = solve(args.length)
    report = dict(length_ref_m=args.length, residual_norm=float(np.linalg.norm(residual)),
                  inputs_force_hip_wheel=u.tolist(),
                  constant_force=rollout(q, u, args.length, False),
                  firmware_leg_loop=rollout(q, u, args.length, True))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    np.savez(args.output.with_suffix('.npz'), qpos=q, inputs=u, residual=residual)
    args.output.with_suffix('.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
