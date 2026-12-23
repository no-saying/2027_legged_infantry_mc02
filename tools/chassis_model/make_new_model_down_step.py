#!/usr/bin/env python3
"""Down-step 20 cm + Flight(passive airborne) sub-FSM on the new model."""
import os
os.environ.setdefault('MUJOCO_GL', 'egl')
import math, argparse
from pathlib import Path
import numpy as np, mujoco
from PIL import Image
from make_feature_video import ActivePayload, Recorder, overlay, renderer_for, cam_follow, MODE_NAMES
from fsm_host import MODES
import make_new_model_full_flow as flow

HERE = Path(__file__).resolve().parent


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, default=20261222)
    ap.add_argument('--out', default=str(HERE / 'new_model_down_step_flight.mp4'))
    ap.add_argument('--no-video', action='store_true')
    args = ap.parse_args()
    rng = np.random.default_rng(args.seed)
    for _ in range(7):
        ActivePayload(rng)
    pl = ActivePayload(rng)
    sc = flow.make_scene(pl, ride_length=.115, free_base=True,
                         platform_height=.2, platform_front_y=.4,
                         platform_half_x=.6, platform_half_y=.8,
                         contact_debounce=True)
    sc.fsm.set_auto_step(False)
    out = Path(args.out)
    rec = None if args.no_video else Recorder(str(out))
    ren = None if args.no_video else renderer_for(sc)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    n = int(3.0 / .001); next_f = 0.; last = None; modes = []; res = None
    for k in range(n):
        t = k * .001
        flow.update_payload(sc, pl, t)
        st, res, _ = sc.step(speed=1.2, yaw_rate=0., gimbal_ref=(0.,) * 6)
        if res.mode != last:
            print(f'down-step mode {last}->{res.mode} t={t:.2f} hard={res.hard_stop}', flush=True)
            last = res.mode; modes.append(res.mode)
        if rec and (t + 1e-9 >= next_f or k == n - 1):
            next_f += 1.0 / 30.0
            cam_follow(sc, cam, dist=2.05, elev=-12., azim=135., zoff=-.02)
            ren.update_scene(sc.d, camera=cam)
            img = Image.fromarray(ren.render())
            bp = sc.d.xpos[sc.base]
            rec.write(overlay(img, [
                f't={t:4.2f}s mode={MODE_NAMES.get(res.mode, res.mode)} hard={int(res.hard_stop)} cmd_v=1.20  {pl.desc()}',
                f'len={st["lL"]*1000:.0f}/{st["lR"]*1000:.0f}mm pos=({bp[0]:+.2f},{bp[1]:+.2f})m '
                f'z={bp[2]:+.2f}m pitch={math.degrees(st["th_b"]):+.1f}deg',
            ], '新模型：下台阶 20cm + Flight 被动腾空'))
    if ren: ren.close()
    if rec: rec.close()
    ok = MODES['flight'] in modes and res.mode == MODES['mature'] and not res.hard_stop
    print(f'final mode={res.mode} hard={res.hard_stop} flight={int(MODES["flight"] in modes)} '
          f'y={sc.d.xpos[sc.base][1]:+.2f} pitch={math.degrees(st["th_b"]):+.1f} ok={ok}', flush=True)
    if not args.no_video:
        out.with_suffix('.log').write_text(
            f'final mode={res.mode} hard={res.hard_stop} flight={int(MODES["flight"] in modes)} '
            f'y={sc.d.xpos[sc.base][1]:+.2f} pitch={math.degrees(st["th_b"]):+.1f}\n', encoding='utf-8')
        print('wrote', out, flush=True)


if __name__ == '__main__':
    main()
