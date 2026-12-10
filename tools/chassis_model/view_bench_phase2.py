#!/usr/bin/env python3
"""Interactive GUI replay of the recorded phase2 bench-withdrawal experiment."""
import os
os.environ['MUJOCO_GL'] = 'glfw'

import argparse
import csv
import gzip
from pathlib import Path
import time

import glfw
import mujoco
from mujoco import viewer
import numpy as np

from sim_balance import FLOOR, build_xml

ROOT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', default='diagnostic_1ms_fixed', choices=(
        'diagnostic_1ms_withdrawn', 'diagnostic_1ms_fixed',
        'current_C_withdrawn', 'current_C_fixed'))
    parser.add_argument('--speed', type=float, default=.5)
    parser.add_argument('--robust-case', help='Case name from robustness_1ms/results.json')
    parser.add_argument('--firmware-sync', action='store_true',
                        help='Replay the latest exported K with C handover and C balance control')
    parser.add_argument('--current-mjcf-case', choices=(
        'standard', 'legs_touch_floor', 'legs_touch_floor_push20N'),
        help='Replay a run made with the currently exported firmware table')
    args = parser.parse_args()
    if not np.isfinite(args.speed) or args.speed <= 0:
        parser.error('--speed must be finite and positive')
    if sum(bool(x) for x in (args.robust_case, args.firmware_sync,
                             args.current_mjcf_case)) > 1:
        parser.error('choose only one replay source')
    if args.current_mjcf_case:
        folder=ROOT/'lqr_speed_weight_sweep'/'current_firmware_mjcf'
        logfile=folder/f'{args.current_mjcf_case}.csv.gz'
        if not logfile.is_file():
            parser.error('current firmware MJCF case is missing; rerun validate_current_firmware_mjcf.py')
        with gzip.open(logfile,'rt') as f:
            rows=list(csv.DictReader(f))
        poses=np.load(folder/f'{args.current_mjcf_case}_poses.npz')
        case_name=f'active firmware table + C balance/hand-over; {args.current_mjcf_case}'
    elif args.robust_case:
        folder=ROOT/'robustness_1ms'
        logfile=folder/f'{args.robust_case}.csv.gz'
        if logfile.parent!=folder or not logfile.is_file():
            parser.error('unknown robustness case; run validate_lqr_1ms_robustness.py first')
        with gzip.open(logfile,'rt') as f:
            rows=list(csv.DictReader(f))
        poses=np.load(folder/f'{args.robust_case}_poses.npz')
        case_name=args.robust_case
    elif args.firmware_sync:
        folder=ROOT/'firmware_sync_1ms'
        source_case='bench_kept_legs_touch_floor'
        with gzip.open(folder/f'{source_case}.csv.gz','rt') as f:
            rows=list(csv.DictReader(f))
        poses=np.load(folder/f'{source_case}_poses.npz')
        case_name='latest K + C handover + C balance; feet touch floor, bench supports body'
    else:
        with (ROOT / 'bench_phase2_withdrawal.csv').open() as f:
            rows = [r for r in csv.DictReader(f) if r['case'] == args.case]
        poses = np.load(ROOT / f'bench_phase2_{args.case}_poses.npz')
        case_name=args.case
    stamps = np.array([float(r['t']) for r in rows])
    duration = stamps[-1] + .001
    scene = '/tmp/bench_phase2_gui.xml'
    build_xml(FLOOR, bench_height=.100, xml_path=scene, with_joint_limits=True)
    model = mujoco.MjModel.from_xml_path(scene)
    data = mujoco.MjData(model)
    assert poses['qpos'].shape == (len(rows), model.nq)
    assert poses['qvel'].shape == (len(rows), model.nv)
    # This model uses only scalar slide/hinge joints, so interpolate every
    # generalized coordinate between captured 1 ms samples for display.
    assert model.nq == model.nv
    bench = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, 'bench')
    bench_pos = model.geom_pos[bench].copy()
    controls = dict(paused=False, restart=False)

    def on_key(key):
        if key == glfw.KEY_SPACE:
            controls['paused'] = not controls['paused']
        elif key == glfw.KEY_R:
            controls['restart'] = True

    data.qpos[:] = poses['qpos'][0]
    mujoco.mj_forward(model, data)
    with viewer.launch_passive(model, data, key_callback=on_key,
                               show_left_ui=False, show_right_ui=False) as window:
        with window.lock():
            window.cam.lookat[:] = [0., .015, -.135]
            window.cam.distance = .90
            window.cam.azimuth = 0.
            window.cam.elevation = -7.
        print(f'GUI ready: {case_name}, {args.speed}x playback, looping {duration:.3f} s.', flush=True)
        print('Recorded simulation replay; SPACE pauses, R restarts, close window to exit.', flush=True)
        cursor, previous = 0., time.monotonic()
        while window.is_running():
            now = time.monotonic()
            elapsed, previous = now-previous, now
            if controls['restart']:
                cursor = 0.
                controls['restart'] = False
            elif not controls['paused']:
                cursor = (cursor + elapsed*args.speed) % duration
            i = int(np.clip(np.searchsorted(stamps, cursor, side='right')-1, 0, len(rows)-1))
            j = min(i+1,len(rows)-1)
            fraction=float(np.clip((cursor-stamps[i])/(stamps[j]-stamps[i]),0.,1.)) if j>i else 0.
            row = rows[i]
            present = row['bench_present'] == 'True'
            with window.lock():
                model.geom_pos[bench] = bench_pos
                if not present:
                    model.geom_pos[bench, 2] = FLOOR-10.
                model.geom_rgba[bench] = [.20, .38, .54, .78 if present else 0.]
                data.qpos[:] = poses['qpos'][i] + fraction*(poses['qpos'][j]-poses['qpos'][i])
                data.qvel[:] = poses['qvel'][i] + fraction*(poses['qvel'][j]-poses['qvel'][i])
                data.time = cursor
                # Kinematics only: display the captured trajectory, never integrate it.
                mujoco.mj_kinematics(model, data)
                mujoco.mj_comPos(model, data)
                window.cam.lookat[1] = data.xpos[1, 1]
                window.user_scn.ngeom=0
                push=float(row.get('external_force_y',0.))
                if push:
                    # Visual arrow follows the recorded force at the base COM.
                    origin=data.xipos[1].copy()
                    origin[0]+=.13
                    endpoint=origin+np.array([0.,.01*push,0.])
                    geom=window.user_scn.geoms[0]
                    mujoco.mjv_initGeom(geom,mujoco.mjtGeom.mjGEOM_ARROW,
                        np.zeros(3),origin,np.eye(3).ravel(),np.array([1.,.1,.05,1.]))
                    mujoco.mjv_connector(geom,mujoco.mjtGeom.mjGEOM_ARROW,.008,origin,endpoint)
                    window.user_scn.ngeom=1
            title = (
                'Current firmware K + C handover + C balance' if args.current_mjcf_case else
                '1 ms K + C handover + C balance' if args.firmware_sync else
                '1 ms diagnostic K' if args.robust_case or args.case.startswith('diagnostic')
                else 'Current firmware K')
            window.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150,
                mujoco.mjtGridPos.mjGRID_TOPLEFT,
                f'{title} | interpolated 1 ms replay\n'
                f'{case_name}\n'
                f"t={cursor:.3f}s | phase={row['firmware_phase']} | blend={float(row['blend']):.2f}\n"
                f"pitch={np.degrees(float(row['pitch'])):+.3f} deg | speed={float(row['speed']):+.4f} m/s\n"
                f"Bench: {'PRESENT' if present else 'REMOVED at phase2'}\n"
                f"Body / bench force: {float(row['bench_normal']):.1f} N\n"
                f"COM push: {float(row.get('external_force_y',0.)):+.1f} N along world Y\n"
                f"Playback {args.speed:g}x | {'PAUSED' if controls['paused'] else 'LOOPING'}\n"
                'SPACE: pause / resume | R: restart | mouse: rotate / zoom', ''))
            window.sync()
            time.sleep(1/60)


if __name__ == '__main__':
    main()
