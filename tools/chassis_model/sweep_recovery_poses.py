#!/usr/bin/env python3
"""Extended Recovery pose sweep: denser pitch/roll grid + yaw/asymmetric poses.

Reuses validate_recovery_control.run_case so the control path and metrics are
identical to the standard 34-scenario suite.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

import validate_recovery_control as vrc

ANGLES = (-150, -120, -90, -60, -45, -30, 0, 30, 45, 60, 90, 120, 150)


def cases():
    out = []
    for p in ANGLES:
        for r in ANGLES:
            out.append(dict(name=f'sweep_p{p:+04d}_r{r:+04d}',
                            pitch=float(np.radians(p)),
                            roll=float(np.radians(r)),
                            lengths=[.20, .20]))
    for yaw in (60, 120, 180):
        for p, r in ((90, 0), (-90, 0), (0, 90), (0, -90), (120, 120), (-120, -120)):
            out.append(dict(name=f'sweep_y{yaw:03d}_p{p:+04d}_r{r:+04d}',
                            pitch=float(np.radians(p)), roll=float(np.radians(r)),
                            yaw=float(np.radians(yaw)), lengths=[.20, .20]))
    for name, p, r, l, s in (
            ('sweep_asym_mild', 30, -30, [.15, .25], [.3, -.3]),
            ('sweep_asym_wide', 0, 0, [.10, .33], [-.8, .8]),
            ('sweep_asym_inv', 150, 150, [.12, .30], [-.5, .5]),
            ('sweep_short_legs', 0, 0, [.10, .10], [0., 0.]),
            ('sweep_long_legs', 0, 0, [.33, .33], [0., 0.]),
            ('test_flat_80', 0, 0, [.25, .25], [1.40, 1.40])):
        out.append(dict(name=name, pitch=float(np.radians(p)),
                        roll=float(np.radians(r)), lengths=l, swings=s))
    # 实车当前姿态快照 (2026-12-13, 地面躺姿): len 278/265mm swing 76.5/75.0deg
    # pitch -0.82deg roll -0.27deg
    out.append(dict(name='test_current_pose', pitch=-0.0143, roll=-0.0047,
                    lengths=[.278, .265], swings=[1.335, 1.309]))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--jobs', type=int, default=8)
    ap.add_argument('--duration', type=float, default=25.)
    ap.add_argument('--output', type=Path, default=Path('/tmp/recovery_sweep'))
    a = ap.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    traj = a.output/'traj'
    traj.mkdir(exist_ok=True)
    tasks = [(c, a.duration, str(traj), None, None, False, None) for c in cases()]
    with ProcessPoolExecutor(max_workers=a.jobs) as pool:
        results = list(pool.map(vrc.run_case, tasks))
    failed = [r for r in results if not r['passed']]
    for r in failed:
        print(f"FAIL {r['scenario']['name']}: takeover={r['completed_time_s']}, "
              f"pitch={r['final_pitch_rad']:+.2f}, roll={r['final_roll_rad']:+.2f}, "
              f"v={r['final_speed_mps']:+.2f} {r['failure'] or ''}")
    print(f"{len(results)-len(failed)}/{len(results)} passed "
          f"(duration {a.duration:.0f}s); trajectories: {traj}")


if __name__ == '__main__':
    main()
