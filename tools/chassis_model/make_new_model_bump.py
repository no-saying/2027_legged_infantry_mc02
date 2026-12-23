#!/usr/bin/env python3
"""5 cm high x 15 cm wide bump crossing in MATURE on the new model."""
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
    ap.add_argument('--speed', type=float, default=0.45)
    ap.add_argument('--out', default=str(HERE / 'new_model_bump5cm.mp4'))
    ap.add_argument('--no-video', action='store_true')
    args = ap.parse_args()
    rng = np.random.default_rng(args.seed)
    for _ in range(7):
        ActivePayload(rng)
    pl = ActivePayload(rng); pl.mass = 0.0  # empty load for pure bump test
    sc = flow.make_scene(pl, ride_length=.20, free_base=True,
                         bump_height=.05, bump_width=.15,
                         bump_front_y=.65, bump_half_x=.6,
                         contact_debounce=True)
    sc.fsm.set_auto_step(False)
    sc.fsm.use_fault_detect()
    out = Path(args.out)
    rec = None if args.no_video else Recorder(str(out))
    ren = None if args.no_video else renderer_for(sc)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    n = int(3.0 / .001); next_f = 0.; last = None; modes = []; res = None; maxp = 0.0
    for k in range(n):
        t = k * .001
        flow.update_payload(sc, pl, t)
        st, res, _ = sc.step(speed=args.speed if t < 2.6 else 0.0,
                             yaw_rate=0., gimbal_ref=(0.,) * 6)
        bp = sc.d.xpos[sc.base]
        maxp = max(maxp, abs(math.degrees(st['th_b'])))
        if res.mode != last:
            print(f'bump mode {last}->{res.mode} t={t:.2f} y={bp[1]:+.2f} hard={res.hard_stop}', flush=True)
            last = res.mode; modes.append(res.mode)
        if rec and (t + 1e-9 >= next_f or k == n - 1):
            next_f += 1.0 / 30.0
            cam_follow(sc, cam, dist=2.15, elev=-12., azim=138., zoff=-.03)
            ren.update_scene(sc.d, camera=cam)
            img = Image.fromarray(ren.render())
            rec.write(overlay(img, [
                f't={t:4.2f}s mode={MODE_NAMES.get(res.mode, res.mode)} hard={int(res.hard_stop)} '
                f'cmd_v={args.speed:.2f}  {pl.desc()}',
                f'len={st["lL"]*1000:.0f}/{st["lR"]*1000:.0f}mm pos=({bp[0]:+.2f},{bp[1]:+.2f})m '
                f'z={bp[2]:+.2f}m pitch={math.degrees(st["th_b"]):+.1f}deg',
            ], '新模型：5cm 高 × 15cm 宽小坎（MATURE 过坎）'))
    if ren: ren.close()
    if rec: rec.close()
    R = sc.d.xmat[sc.base].reshape(3, 3)
    roll = math.degrees(math.atan2(-R[2, 0], R[2, 2]))
    ok = (res.mode == MODES['mature'] and not res.hard_stop and
          sc.d.xpos[sc.base][1] > 1.0 and abs(math.degrees(st['th_b'])) < 10.0 and
          abs(roll) < 10.0 and min(sc.last_support) > 30.0)
    print(f'final mode={res.mode} hard={res.hard_stop} y={sc.d.xpos[sc.base][1]:+.2f} '
          f'pitch={math.degrees(st["th_b"]):+.1f} maxpitch={maxp:.1f} ok={ok}', flush=True)
    if not args.no_video:
        out.with_suffix('.log').write_text(
            f'final mode={res.mode} hard={res.hard_stop} y={sc.d.xpos[sc.base][1]:+.2f} '
            f'pitch={math.degrees(st["th_b"]):+.1f} maxpitch={maxp:.1f} ok={ok}\n', encoding='utf-8')
        print('wrote', out, flush=True)

if __name__ == '__main__':
    main()
