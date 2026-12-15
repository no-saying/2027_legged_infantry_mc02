#!/usr/bin/env python3
"""Interactive MuJoCo viewer for one Recovery scenario (firmware C in the loop).

Examples:
  python3 tools/chassis_model/gui_recovery.py --case roll_+180 --duration 20
  python3 tools/chassis_model/gui_recovery.py --case sweep_p+000_r+060 --speed 0.5
  python3 tools/chassis_model/gui_recovery.py --list
"""
import argparse
import time

import mujoco
import numpy as np
import mujoco.viewer

import validate_recovery_control as vrc
import sweep_recovery_poses as sweep
from recovery_scene import RecoveryScene
from fsm_host import FirmwareFsm, MODES


def all_cases():
    out = {c['name']: c for c in vrc.SCENARIOS}
    out.update({c['name']: c for c in sweep.cases()})
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--case', default='crouched')
    ap.add_argument('--duration', type=float, default=20.0,
                    help='simulated seconds; <=0 keeps the window open')
    ap.add_argument('--speed', type=float, default=1.0, help='real-time factor')
    ap.add_argument('--settle', type=int, default=200, help='settle ms before arm')
    ap.add_argument('--start-delay', type=float, default=1.5,
                    help='wall seconds to wait after the window opens')
    ap.add_argument('--azimuth', type=float, default=90.0, help='相机方位角')
    ap.add_argument('--list', action='store_true')
    a = ap.parse_args()

    cases = all_cases()
    if a.list:
        print('\n'.join(sorted(cases)))
        return

    case = cases.get(a.case)
    if case is None:
        raise SystemExit(f'unknown case {a.case!r}; use --list')

    scene = RecoveryScene(**{k: v for k, v in case.items()
                             if k not in ('name', 'settle_ms')})
    fsm = FirmwareFsm('recovery', gain_table=None, fall_seq=True)
    fsm.use_fault_detect()
    for _ in range(a.settle):
        scene.step()

    period = 1.0 / max(a.speed, 1e-3)
    t0 = time.time()
    tick = 0
    last_mode = None
    with mujoco.viewer.launch_passive(scene.model, scene.data) as viewer:
        viewer.cam.distance = 1.6
        viewer.cam.elevation = -18.
        viewer.cam.azimuth = a.azimuth
        print('viewer window ready', flush=True)
        if a.start_delay > 0:
            t_end = time.time() + a.start_delay
            while time.time() < t_end and viewer.is_running():
                viewer.sync()
                time.sleep(1.0 / 60.0)
        t0 = time.time()
        while viewer.is_running():
            values, r = scene.step(fsm)
            tick += 1
            sim_t = tick * 0.001
            if r.mode != last_mode:
                print(f"t={sim_t:.2f}s mode={r.mode} phase={r.recovery_phase} "
                      f"hard_stop={r.hard_stop}")
                last_mode = r.mode
            if tick % 16 == 0:
                viewer.sync()
            if tick % 100 == 0:
                print(f"t={sim_t:5.2f} mode={r.mode} ph={r.recovery_phase} "
                      f"len={values[0]['lL']*1000:5.1f}/{values[0]['lR']*1000:5.1f}mm "
                      f"sw={np.degrees(values[0]['thL']):+6.1f}/{np.degrees(values[0]['thR']):+6.1f}deg "
                      f"M={r.output[2]:+6.1f}/{r.output[3]:+6.1f} tq={r.joint_tau if r.joint_tau_valid else None}",
                      flush=True)
            if a.duration > 0 and sim_t >= a.duration:
                viewer.sync()
                # keep the last frame visible until the user closes it
                while viewer.is_running():
                    viewer.sync()
                    time.sleep(1.0 / 60.0)
                break
            if r.hard_stop:
                print(f"hard stop at t={sim_t:.2f}s phase={r.recovery_phase}")
            # real-time pacing
            target = t0 + sim_t / max(a.speed, 1e-3)
            now = time.time()
            if now < target:
                time.sleep(min(target - now, 0.02))


if __name__ == '__main__':
    main()
