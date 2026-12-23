#!/usr/bin/env python3
"""Jump over the 5 cm high x 15 cm wide bump on the new model."""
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
    ap.add_argument('--speed', type=float, default=0.45)
    ap.add_argument('--jump-y', type=float, default=0.35)
    ap.add_argument('--out', default=str(HERE / 'new_model_bump_jump5cm.mp4'))
    ap.add_argument('--no-video', action='store_true')
    args = ap.parse_args()
    # zero payload for deterministic jump-over-bump test
    rng = np.random.default_rng(20261222)
    for _ in range(7):
        ActivePayload(rng)
    pl = ActivePayload(rng); pl.mass = 0.0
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
    n = int(3.4 / .001); next_f = 0.; last = None; modes = []; res = None
    jumped = False; maxdz = 0.0; z0 = float(sc.d.xpos[sc.base][2])
    for k in range(n):
        t = k * .001
        bp = sc.d.xpos[sc.base]
        jump = False
        if not jumped and bp[1] >= args.jump_y:
            jump = True; jumped = True
        st, res, _ = sc.step(speed=args.speed, yaw_rate=0., jump=jump, gimbal_ref=(0.,)*6)
        bp = sc.d.xpos[sc.base]; maxdz = max(maxdz, float(bp[2]) - z0)
        if res.mode != last:
            print(f'jump-bump mode {last}->{res.mode} t={t:.2f} y={bp[1]:+.2f} hard={res.hard_stop}', flush=True)
            last = res.mode; modes.append(res.mode)
        if rec and (t + 1e-9 >= next_f or k == n - 1):
            next_f += 1.0 / 30.0
            cam_follow(sc, cam, dist=2.15, elev=-12., azim=138., zoff=-.03)
            ren.update_scene(sc.d, camera=cam)
            img = Image.fromarray(ren.render())
            rec.write(overlay(img, [
                f't={t:4.2f}s mode={MODE_NAMES.get(res.mode, res.mode)} hard={int(res.hard_stop)} '
                f'cmd_v={args.speed:.2f} jump={"Y" if jumped else "-"}',
                f'len={st["lL"]*1000:.0f}/{st["lR"]*1000:.0f}mm pos=({bp[0]:+.2f},{bp[1]:+.2f})m '
                f'z={bp[2]:+.2f}m pitch={math.degrees(st["th_b"]):+.1f}deg',
            ], '新模型：5cm 高 × 15cm 宽小坎 —— JUMP 跳过'))
    if ren: ren.close()
    if rec: rec.close()
    R = sc.d.xmat[sc.base].reshape(3, 3)
    roll = math.degrees(math.atan2(-R[2, 0], R[2, 2]))
    ok = (res.mode == MODES['mature'] and not res.hard_stop and
          bp[1] > 1.0 and abs(math.degrees(st['th_b'])) < 10.0 and
          abs(roll) < 10.0 and min(sc.last_support) > 30.0)
    print(f'final mode={res.mode} hard={res.hard_stop} y={bp[1]:+.2f} pitch={math.degrees(st["th_b"]):+.1f} '
          f'roll={roll:+.1f} maxdz={maxdz:.3f} support={np.round(sc.last_support,0)} ok={ok}', flush=True)
    if not args.no_video:
        out.with_suffix('.log').write_text(
            f'final mode={res.mode} hard={res.hard_stop} y={bp[1]:+.2f} pitch={math.degrees(st["th_b"]):+.1f} '
            f'roll={roll:+.1f} maxdz={maxdz:.3f} ok={ok}\n', encoding='utf-8')
        print('wrote', out, flush=True)

if __name__ == '__main__':
    main()
