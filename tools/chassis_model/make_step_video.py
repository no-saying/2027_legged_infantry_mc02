#!/usr/bin/env python3
"""Standalone 20 cm step-up simulation video on the hybrid chassis+gimbal model.

Uses the active randomized payload model by default (load moves across the
chassis, including rear spots, and reacts to accel/brake/tilt/yaw motion).
Pass --empty for a zero-load reference video.
"""
import os
os.environ.setdefault('MUJOCO_GL', 'egl')
import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
import mujoco
from PIL import Image

from make_feature_video import (
    Recorder, overlay, renderer_for, cam_follow, FPS,
    random_payload, make_scene, wobble_payload, pl_desc,
    MODE_NAMES, STEP_PHASES,
)
from fsm_host import FirmwareFsm, MODES


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, default=20261222)
    ap.add_argument('--empty', action='store_true', help='zero payload reference')
    ap.add_argument('--duration', type=float, default=9.0)
    ap.add_argument('--out', type=str,
                    default='tools/chassis_model/hybrid_step_video.mp4')
    args = ap.parse_args()
    out = Path(args.out)
    if not out.is_absolute():
        out = Path(__file__).resolve().parents[2] / out
    out.parent.mkdir(parents=True, exist_ok=True)

    rng = np.random.default_rng(args.seed)
    pl = random_payload(rng)
    if args.empty:
        pl.mass = 0.0

    sc = make_scene(pl, pitch=np.radians(.5), lengths=(.115, .115),
                    swings=(0., 0.), step_up_height=0.2,
                    step_up_front_y=0.55, contact_debounce=True)
    fsm = FirmwareFsm('mature', fall_seq=True)
    fsm.set_auto_step(True)
    rec = Recorder(str(out))
    ren = renderer_for(sc)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE

    n = int(args.duration / 0.001)
    next_frame = 0.0
    last_mode = None
    last_phase = None
    returned = False
    events = []
    max_pitch = 0.0
    max_roll = 0.0
    max_leg_diff = 0.0
    t_start = time.monotonic()

    for k in range(n):
        t = k * 0.001
        speed = 0.3 if (last_mode == MODES['mature'] and not returned) else 0.0
        sc.gimbal_ref = (0.,) * 6
        wobble_payload(sc, pl, t)
        vals, res = sc.step(fsm, speed=speed, yaw_rate=0.)
        st = vals[0]
        phase, _ = fsm.step_debug()
        max_pitch = max(max_pitch, abs(math.degrees(st['th_b'])))
        max_roll = max(max_roll, abs(math.degrees(vals[3])))
        max_leg_diff = max(max_leg_diff,
                           abs(st['lL'] - st['lR']) * 1000.0)
        if res.mode != last_mode:
            events.append(dict(t=round(t, 3), from_mode=last_mode,
                               to_mode=int(res.mode), phase=int(phase),
                               hard_stop=int(res.hard_stop),
                               y=round(float(sc.data.qpos[1]), 3),
                               z=round(float(sc.data.qpos[2]), 3)))
            print(f'step mode {last_mode}->{res.mode} t={t:.2f}s '
                  f'phase={phase} hard={res.hard_stop}', flush=True)
            last_mode = res.mode
            if res.mode == MODES['mature'] and k > 2000:
                returned = True
        ph = STEP_PHASES[phase] if 0 <= phase < len(STEP_PHASES) else str(phase)
        if t + 1e-9 >= next_frame or k == n - 1:
            next_frame += 1.0 / FPS
            cam_follow(sc, cam, dist=1.72, elev=-15., azim=102., zoff=0.02)
            ren.update_scene(sc.data, camera=cam)
            img = Image.fromarray(ren.render())
            rec.write(overlay(img, [
                f't={t:5.2f}s  mode={MODE_NAMES.get(res.mode, res.mode)}  '
                f'phase={ph if res.mode == MODES["step"] else "-"}  '
                f'hard_stop={int(res.hard_stop)}  cmd_v={speed:.2f}',
                f'len={st["lL"]*1000:.0f}/{st["lR"]*1000:.0f}mm  '
                f'diff={abs(st["lL"]-st["lR"])*1000:.0f}mm  '
                f'y={sc.data.qpos[1]:+.2f}m  z={sc.data.qpos[2]:+.2f}m  '
                f'pitch={math.degrees(st["th_b"]):+.1f}deg  roll={math.degrees(vals[3]):+.1f}deg  '
                f'{pl_desc(pl)}',
            ], '上台阶 20cm：' + ('空载' if args.empty else '随机活动载重（位置随运动变化）')
                + '（老底盘 + 新云台，当前固件 C）'))
    ren.close()
    rec.close()
    final = dict(mode=int(res.mode), hard_stop=int(res.hard_stop),
                 y=float(sc.data.qpos[1]), z=float(sc.data.qpos[2]),
                 max_pitch_deg=max_pitch, max_roll_deg=max_roll,
                 max_leg_diff_mm=max_leg_diff, returned=returned)
    print(f'final mode={res.mode} hard={res.hard_stop} y={final["y"]:+.3f} '
          f'z={final["z"]:+.3f} returned={returned}', flush=True)
    out.with_suffix('.log').write_text(
        '\n'.join([f'mode={res.mode} hard={res.hard_stop} y={final["y"]:+.3f} '
                   f'z={final["z"]:+.3f} max_pitch={max_pitch:.1f} '
                   f'max_roll={max_roll:.1f} max_leg_diff={max_leg_diff:.1f}mm']
                  + [json.dumps(e) for e in events]) + '\n', encoding='utf-8')
    out.with_suffix('.json').write_text(json.dumps(dict(
        seed=args.seed, empty=bool(args.empty),
        payload=dict(segment='step', **pl.record()),
        final=final, events=events, wall_s=time.monotonic() - t_start), indent=2),
        encoding='utf-8')
    print(f'wrote {out}', flush=True)


if __name__ == '__main__':
    main()
