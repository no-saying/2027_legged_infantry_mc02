#!/usr/bin/env python3
"""Re-solve the complete discrete LQR using a saved design's A/B and trims.

Writes a diagnostic JSON only. Export a candidate with write_firmware_lqr.py
and validate it with validate_fsm_control.py before exporting firmware tables.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.linalg import solve_discrete_are

from output_host import STATE_BASIS


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('design', type=Path)
    parser.add_argument('--speed-weight', type=float, required=True)
    parser.add_argument('--position-weight', type=float)
    parser.add_argument('--swing-weight', type=float)
    parser.add_argument('--swing-rate-weight', type=float)
    parser.add_argument('--pitch-rate-weight', type=float)
    parser.add_argument('--wheel-r-weight', type=float)
    parser.add_argument('--hip-r-weight', type=float)
    parser.add_argument('--long-leg-start', type=float)
    parser.add_argument('--long-leg-end', type=float)
    parser.add_argument('--long-hip-r-weight', type=float)
    parser.add_argument('--long-wheel-r-weight', type=float)
    parser.add_argument('--long-speed-weight', type=float)
    parser.add_argument('--swing-difference-weight', type=float, default=0.)
    parser.add_argument('--short-leg-hold', type=float)
    parser.add_argument('--short-leg-end', type=float)
    parser.add_argument('--short-wheel-r-weight', type=float)
    parser.add_argument('--short-hip-r-weight', type=float)
    parser.add_argument('--short-swing-rate-weight', type=float)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not np.isfinite(args.speed_weight) or args.speed_weight <= 0.:
        parser.error('--speed-weight must be finite and positive')
    source = args.design.read_bytes()
    design = json.loads(source)
    if design['state_basis'] != STATE_BASIS or design['control_period_s'] != .001:
        raise ValueError('design must use the firmware state basis and 1 ms period')
    A, B = np.asarray(design['A']), np.asarray(design['B'])
    q, r = np.array(design['Q_diagonal']), np.array(design['R_diagonal'])
    n = len(design['leg_length_grid_m'])
    if (A.shape != (n,10,10) or B.shape != (n,10,4) or q.shape != (10,) or r.shape != (4,)
            or not all(np.all(np.isfinite(x)) for x in (A,B,q,r))
            or np.any(q < 0.) or np.any(r <= 0.)):
        raise ValueError('invalid design matrices or weights')
    q[1] = args.speed_weight
    for value, index, option in ((args.position_weight, 0, '--position-weight'),
                                 (args.swing_rate_weight, None, '--swing-rate-weight'),
                                 (args.pitch_rate_weight, 9, '--pitch-rate-weight')):
        if value is not None:
            if not np.isfinite(value) or value <= 0.:
                parser.error(option + ' must be finite and positive')
            if index is None:
                q[[5, 7]] = value
            else:
                q[index] = value
    for value, indices, option in ((args.wheel_r_weight, slice(0, 2), '--wheel-r-weight'),
                                   (args.hip_r_weight, slice(2, 4), '--hip-r-weight')):
        if value is not None:
            if not np.isfinite(value) or value <= 0.:
                parser.error(option + ' must be finite and positive')
            r[indices] = value
    if args.swing_weight is not None:
        if not np.isfinite(args.swing_weight) or args.swing_weight <= 0.:
            parser.error('--swing-weight must be finite and positive')
        q[[4,6]] = args.swing_weight
    Q, R = np.diag(q), np.diag(r)
    if not np.isfinite(args.swing_difference_weight) or args.swing_difference_weight < 0.:
        parser.error('--swing-difference-weight must be finite and nonnegative')
    difference = np.zeros(10)
    difference[4], difference[6] = 1., -1.
    Q += args.swing_difference_weight * np.outer(difference, difference)
    short = (args.short_leg_hold, args.short_leg_end,
             args.short_wheel_r_weight, args.short_swing_rate_weight)
    use_short = any(x is not None for x in short)
    if args.short_hip_r_weight is not None and not use_short:
        parser.error('--short-hip-r-weight requires the short-leg schedule')
    if args.short_hip_r_weight is not None and (
            not np.isfinite(args.short_hip_r_weight) or args.short_hip_r_weight <= 0.):
        parser.error('--short-hip-r-weight must be finite and positive')
    long = (args.long_leg_start, args.long_leg_end, args.long_hip_r_weight)
    use_long = any(x is not None for x in long)
    if use_long and (any(x is None or not np.isfinite(x) for x in long) or
                     not design['leg_length_grid_m'][0] <= long[0] < long[1] <= design['leg_length_grid_m'][-1] or long[2] <= 0.):
        parser.error('long-leg schedule needs finite start < end in the grid and positive hip weight')
    for value in (args.long_wheel_r_weight, args.long_speed_weight):
        if value is not None and (not use_long or not np.isfinite(value) or value <= 0.):
            parser.error('long wheel/speed weights require a valid long-leg schedule and must be positive')
    if use_short and (any(x is None or not np.isfinite(x) for x in short)
                      or not design['leg_length_grid_m'][0] <= short[0] < short[1] <= design['leg_length_grid_m'][-1]
                      or short[2] <= 0. or short[3] <= 0.):
        parser.error('short-leg schedule needs finite hold < end in the grid and positive weights')
    gains, radii, qs, rs = [], [], [], []
    for length, a, b in zip(design['leg_length_grid_m'], A, B):
        q_node, r_node = q.copy(), r.copy()
        if use_short:
            blend = np.clip((short[1]-length)/(short[1]-short[0]), 0., 1.)
            q_node[[5,7]] += blend * (short[3]-q_node[[5,7]])
            r_node[:2] += blend * (short[2]-r_node[:2])
            if args.short_hip_r_weight is not None:
                r_node[2:] += blend * (args.short_hip_r_weight-r_node[2:])
        if use_long:
            blend = np.clip((length-long[0])/(long[1]-long[0]), 0., 1.)
            r_node[2:] += blend * (long[2]-r_node[2:])
            if args.long_wheel_r_weight is not None:
                r_node[:2] += blend * (args.long_wheel_r_weight-r_node[:2])
            if args.long_speed_weight is not None:
                q_node[1] += blend * (args.long_speed_weight-q_node[1])
        q_matrix = np.diag(q_node) + args.swing_difference_weight*np.outer(difference,difference)
        r_matrix = np.diag(r_node)
        p = solve_discrete_are(a,b,q_matrix,r_matrix)
        k = np.linalg.solve(r_matrix+b.T@p@b, b.T@p@a)
        radius = float(np.max(np.abs(np.linalg.eigvals(a-b@k))))
        if not np.all(np.isfinite(k)) or radius >= 1.:
            raise ValueError('new local DARE solution is nonfinite or unstable')
        gains.append(k.tolist())
        radii.append(radius)
        qs.append(q_matrix.tolist())
        rs.append(r_matrix.tolist())
    design.update(K=gains, Q_diagonal=q.tolist(), R_diagonal=r.tolist(), closed_loop_radius_full=radii,
                  Q_matrix=Q.tolist(), swing_difference_weight=args.swing_difference_weight,
                  Q_by_node=qs, R_by_node=rs,
                  short_leg_weights=(dict(hold_until_m=short[0], end_m=short[1],
                                         wheel_r=short[2], swing_rate_q=short[3],
                                         hip_r=args.short_hip_r_weight) if use_short else None),
                  long_leg_weights=(dict(start_m=long[0], end_m=long[1], hip_r=long[2],
                                         wheel_r=args.long_wheel_r_weight, speed_q=args.long_speed_weight) if use_long else None),
                  gain_postprocessing='none',
                  parent_design_sha256=hashlib.sha256(source).hexdigest())
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(design, indent=2)+'\n')
    print('Q_speed:', args.speed_weight, 'local radius max:', max(radii),
          'output:', args.output)


if __name__ == '__main__':
    main()
