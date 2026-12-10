#!/usr/bin/env python3
"""Replay a saved six-DOF recovery validation trajectory (not a live controller)."""
import os
os.environ['MUJOCO_GL'] = 'glfw'
import argparse
from pathlib import Path
import time
import glfw
import mujoco
from mujoco import viewer
import numpy as np
from sim_balance import build_xml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', default='clear_roll_+180')
    parser.add_argument('--speed', type=float, default=.5)
    parser.add_argument('--directory', type=Path, help='directory containing recorded trajectories')
    args = parser.parse_args()
    if not np.isfinite(args.speed) or args.speed <= 0:
        parser.error('speed must be positive')
    root = Path(__file__).resolve().parents[2]
    directory = (args.directory or root/'doc/validation/recovery_document_grounded_20261210').resolve()
    path = directory/(args.case+'.npz')
    if path.parent != directory or not path.is_file():
        parser.error('unknown case')
    with np.load(path) as p:
        poses, rows = p['qpos'].copy(), p['rows'].copy()
        columns = {str(c):i for i,c in enumerate(p['columns'])}
    if not len(rows):
        parser.error('no recorded frames')
    scene = '/tmp/zzu_recovery_replay.xml'
    build_xml(0., xml_path=scene, free_base=True, rotary_front=True)
    model = mujoco.MjModel.from_xml_path(scene)
    data = mujoco.MjData(model)
    if poses.shape != (len(rows),model.nq):
        raise ValueError('trajectory does not match model')
    stamps = rows[:,columns['t']]
    duration = float(stamps[-1])
    state = {'paused':False, 'restart':False}
    def on_key(key):
        if key == glfw.KEY_SPACE: state['paused'] = not state['paused']
        if key == glfw.KEY_R: state['restart'] = True
    data.qpos[:] = poses[0]
    mujoco.mj_forward(model,data)
    with viewer.launch_passive(model,data,key_callback=on_key,
                               show_left_ui=False,show_right_ui=False) as window:
        with window.lock():
            window.cam.lookat[:] = data.xpos[1]
            window.cam.distance = 1.15
            window.cam.azimuth = 135
            window.cam.elevation = -18
        print(f'GUI ready: {args.case}, {duration:.2f}s recorded, {args.speed}x; SPACE pause, R restart.',flush=True)
        cursor, previous = 0., time.monotonic()
        while window.is_running():
            now = time.monotonic()
            if state['restart']:
                cursor = 0.; state['restart'] = False
            elif not state['paused']:
                cursor = min(cursor+(now-previous)*args.speed, duration)
            previous = now
            t = min(cursor,duration)
            i = int(np.clip(np.searchsorted(stamps,t,side='right')-1,0,len(rows)-1))
            j = min(i+1,len(rows)-1)
            frac = (t-stamps[i])/(stamps[j]-stamps[i]) if j>i else 0.
            p0,p1 = poses[i],poses[j].copy()
            if np.dot(p0[3:7],p1[3:7]) < 0: p1[3:7] *= -1
            q = p0+(p1-p0)*frac
            q[3:7] /= np.linalg.norm(q[3:7])
            row=rows[i]
            with window.lock():
                data.qpos[:] = q
                mujoco.mj_forward(model,data)
                window.cam.lookat[:] = data.xpos[1]
            window.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150,
                mujoco.mjtGridPos.mjGRID_TOPLEFT,
                f'Recorded recovery simulation: {args.case}\n'
                f't={t:.2f} / {duration:.2f}s   playback {args.speed:g}x\n'
                f"roll={np.degrees(row[columns['roll']]):+.1f} deg  pitch={np.degrees(row[columns['pitch']]):+.1f} deg\n"
                f"speed={row[columns['speed']]:+.2f} m/s  phase={row[columns['phase']]:.0f}\n"
                f"{'End of recording; press R to replay' if cursor >= duration else 'Recorded simulation replay'}\n"
                'SPACE pause / resume   R restart   Mouse rotate / zoom', ''))
            window.sync()
            time.sleep(1/60)


if __name__ == '__main__':
    main()
