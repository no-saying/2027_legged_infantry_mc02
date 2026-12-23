#!/usr/bin/env python3
"""Full feature flow on the fixed luntui v0.1 model (old firmware C on host)."""
import os
os.environ.setdefault('MUJOCO_GL', 'egl')
import argparse, json, math, time, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np, mujoco
from PIL import Image

import new_model_sim as nm
from make_feature_video import (
    Recorder, overlay, ActivePayload, MODE_NAMES, JUMP_PHASES, STEP_PHASES,
)
from fsm_host import MODES

HERE = Path(__file__).resolve().parent
W, H, FPS = 1000, 620, 30


class FlowScene(nm.NewModelScene):
    def step(self, *args, **kwargs):
        # Feed chassis/gimbal relative yaw to work mode WORK_FOLLOW.
        raw_h, _ = self._gimbal_raw_angles()
        Rb = self.d.xmat[self.base].reshape(3, 3)
        bh = math.atan2(Rb[1, 1], Rb[0, 1])
        off = math.atan2(math.sin(raw_h - bh), math.cos(raw_h - bh))
        self.fsm.set_offset_angle(off)
        return super().step(*args, **kwargs)


def inject_payload_xml(path, mass, offset):
    if mass <= 0.0:
        return
    tree = ET.parse(path); root = tree.getroot()
    base = next(b for b in root.iter('body') if b.get('name') == 'base_link')
    if any(b.get('name') == 'payload' for b in base.findall('body')):
        return
    pb = ET.SubElement(base, 'body', {'name': 'payload',
        'pos': f'{offset[0]:.9f} {offset[1]:.9f} {offset[2]:.9f}'})
    ET.SubElement(pb, 'inertial', {'mass': f'{mass:.9f}',
        'diaginertia': '0.001 0.001 0.001', 'pos': '0 0 0'})
    ET.indent(tree, space='  ')
    tree.write(path, encoding='utf-8', xml_declaration=True)


def make_scene(pl, **kwargs):
    kwargs.setdefault('free_base', True)
    orig = nm._make_xml
    def wrapped(floor_z, path, **kw):
        orig(floor_z, path, **kw)
        inject_payload_xml(path, pl.mass, pl.offset)
    nm._make_xml = wrapped
    try:
        sc = FlowScene(**kwargs)
    finally:
        nm._make_xml = orig
    # ActivePayload expects RecoveryScene-style attributes.
    sc.model, sc.data, sc.payload_id = sc.m, sc.d, -1
    if pl.mass > 0.0:
        sc.payload_id = mujoco.mj_name2id(sc.m, mujoco.mjtObj.mjOBJ_BODY, 'payload')
        sc.m.body_pos[sc.payload_id] = pl.pos.tolist()
        mujoco.mj_forward(sc.m, sc.d)
    return sc


def update_payload(sc, pl, t):
    if sc.payload_id < 0:
        return
    pl.update(sc, t)


def roll_rad(sc):
    R = sc.d.xmat[sc.base].reshape(3, 3)
    return float(math.atan2(-R[2, 0], R[2, 2]))


def base_xyz(sc):
    return sc.d.xpos[sc.base]


def cam_follow(sc, cam, dist=1.6, elev=-14., azim=105., zoff=0.02):
    bp = base_xyz(sc)
    cam.distance = dist; cam.elevation = elev; cam.azimuth = azim
    cam.lookat[:] = [bp[0], bp[1], bp[2] + zoff]


def renderer_for(sc):
    sc.m.vis.global_.offwidth = W; sc.m.vis.global_.offheight = H
    return mujoco.Renderer(sc.m, H, W)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, default=20261222)
    ap.add_argument('--out', default=str(HERE / 'new_model_full_flow.mp4'))
    ap.add_argument('--no-video', action='store_true')
    args = ap.parse_args()
    rng = np.random.default_rng(args.seed)
    out = Path(args.out)
    rec = None if args.no_video else Recorder(str(out))
    logs = []
    pl_records = []

    def new_pl(seg):
        pl = ActivePayload(rng)
        pl_records.append((seg, pl))
        return pl

    # 1 stand + gimbal
    pl = new_pl('stand_gimbal')
    sc = make_scene(pl, ride_length=.20, contact_debounce=True)
    fsm = sc.fsm
    ren = None if args.no_video else renderer_for(sc)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    start_yaw = math.atan2(math.sin(sc.gz0 - sc.forward_heading0),
                           math.cos(sc.gz0 - sc.forward_heading0))
    start_yaw = max(-math.pi + .05, min(math.pi - .05, start_yaw))
    n = int(6.0 / .001); next_f = 0.; st = res = None
    for k in range(n):
        t = k * .001
        update_payload(sc, pl, t)
        if t < .5: ref = (start_yaw, 0., 0., 0., 0., 0.)
        elif t < 2.0:
            T = 1.5; u = (t - .5) / T; ss = 3*u*u - 2*u*u*u
            ang = start_yaw * (1 - ss)
            ref = (ang, start_yaw * 6*u*(1-u)/T, start_yaw * 6*(1-2*u)/(T*T), 0., 0., 0.)
        else:
            ref = nm.gimbal_sweep_ref(t - 2.0, 12., 3., .25)
        st, res, _ = sc.step(speed=0., work_mode='depart', gimbal_ref=ref)
        if rec and (t + 1e-9 >= next_f or k == n - 1):
            next_f += 1.0 / FPS
            cam_follow(sc, cam, dist=1.55, elev=-12., azim=110., zoff=.05)
            ren.update_scene(sc.d, camera=cam); img = Image.fromarray(ren.render())
            rec.write(overlay(img, [
                f't={t:4.2f}s mode={MODE_NAMES.get(res.mode,res.mode)} hard={int(res.hard_stop)} '
                f'len={st["lL"]*1000:.1f}/{st["lR"]*1000:.1f}mm pitch={math.degrees(st["th_b"]):+.1f}deg  {pl.desc()}',
                f'gimbal yaw {math.degrees(sc.gimbal_meas[0]):+5.1f}/{math.degrees(sc.gimbal_tgt[0]):+5.1f}deg '
                f'pitch {math.degrees(sc.gimbal_meas[1]):+4.1f}/{math.degrees(sc.gimbal_tgt[1]):+4.1f}deg',
            ], '1/8 新模型闭链修正：站立 + 云台自瞄扫频'))
    if ren: ren.close()
    logs.append(f'[1] stand: mode={res.mode} hard={res.hard_stop} l={st["lL"]*1000:.1f}/{st["lR"]*1000:.1f}')
    print(logs[-1], flush=True)

    # 2 follow: start with head rotated ~180 deg backward to exercise FOLLOW
    pl = new_pl('follow')
    sc = make_scene(pl, ride_length=.20, contact_debounce=True)
    jy = nm._jid(sc.m, 'yuntai_joint')
    sc.d.qpos[sc.m.jnt_qposadr[jy]] += math.pi
    mujoco.mj_forward(sc.m, sc.d)
    sc.gz0, sc.gp0 = sc._gimbal_raw_angles()
    sc.prev_gangles = None
    y0 = math.atan2(math.sin(sc.gz0 - sc.forward_heading0),
                    math.cos(sc.gz0 - sc.forward_heading0))
    tgt = max(-math.pi + .05, min(math.pi - .05, y0))
    ren = None if args.no_video else renderer_for(sc)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    n = int(7.0 / .001); next_f = 0.; off0 = tgt; final_off = off0; st = res = None
    for k in range(n):
        t = k * .001; update_payload(sc, pl, t)
        st, res, _ = sc.step(speed=0., work_mode='follow', gimbal_ref=(tgt,0.,0.,0.,0.,0.))
        final_off = sc.fsm.get_offset_angle() if hasattr(sc.fsm, 'get_offset_angle') else tgt
        # compute from geometry for display
        raw_h, _ = sc._gimbal_raw_angles(); Rb = sc.d.xmat[sc.base].reshape(3,3)
        final_off = math.atan2(math.sin(raw_h - math.atan2(Rb[1,1],Rb[0,1])),
                               math.cos(raw_h - math.atan2(Rb[1,1],Rb[0,1])))
        if rec and (t + 1e-9 >= next_f or k == n - 1):
            next_f += 1.0 / FPS
            cam_follow(sc, cam, dist=1.55, elev=-12., azim=110., zoff=.05)
            ren.update_scene(sc.d, camera=cam); img = Image.fromarray(ren.render())
            rec.write(overlay(img, [
                f't={t:4.2f}s mode={MODE_NAMES.get(res.mode,res.mode)} hard={int(res.hard_stop)} '
                f'offset={math.degrees(final_off):+6.1f}deg phi={math.degrees(st["phi"]):+6.1f}deg  {pl.desc()}',
            ], '2/8 FOLLOW：头初始朝后 offset≈180° → 底盘跟随对齐朝前 0°'))
    if ren: ren.close()
    logs.append(f'[2] follow: off0={math.degrees(off0):+.1f} final_off={math.degrees(final_off):+.1f} phi={math.degrees(st["phi"]):+.1f}')
    print(logs[-1], flush=True)

    # 3 drive / back / turn
    pl = new_pl('drive_turn')
    sc = make_scene(pl, ride_length=.20, contact_debounce=True)
    ren = None if args.no_video else renderer_for(sc)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    n = int(5.0 / .001); next_f = 0.; maxp = 0.; st = res = None
    for k in range(n):
        t = k * .001; update_payload(sc, pl, t)
        if .5 <= t < 1.8: sp, yaw = .15, 0.
        elif 1.8 <= t < 2.2: sp, yaw = 0., 0.
        elif 2.2 <= t < 3.0: sp, yaw = -.12, 0.
        elif 3.0 <= t < 3.4: sp, yaw = 0., 0.
        elif 3.4 <= t < 4.0: sp, yaw = 0., .5
        elif 4.0 <= t < 4.5: sp, yaw = 0., -.5
        else: sp, yaw = 0., 0.
        st, res, _ = sc.step(speed=sp, yaw_rate=yaw, work_mode='depart', gimbal_ref=(0.,)*6)
        maxp = max(maxp, abs(math.degrees(st['th_b'])))
        if rec and (t + 1e-9 >= next_f or k == n - 1):
            next_f += 1.0 / FPS
            cam_follow(sc, cam, dist=1.55, elev=-15., azim=105., zoff=.02)
            ren.update_scene(sc.d, camera=cam); img = Image.fromarray(ren.render())
            bp = base_xyz(sc)
            rec.write(overlay(img, [
                f't={t:4.2f}s mode={MODE_NAMES.get(res.mode,res.mode)} hard={int(res.hard_stop)} '
                f'cmd v={sp:+.2f} yaw={yaw:+.2f} pitch={math.degrees(st["th_b"]):+.1f}deg  {pl.desc()}',
                f'pos=({bp[0]:+.2f},{bp[1]:+.2f})m v={st["s_d"]:+.2f}m/s phi={math.degrees(st["phi"]):+.1f}deg '
                f'len={st["lL"]*1000:.0f}/{st["lR"]*1000:.0f}mm',
            ], '3/8 新模型：前进 / 后退 / 转向'))
    if ren: ren.close()
    logs.append(f'[3] drive: mode={res.mode} hard={res.hard_stop} maxpitch={maxp:.1f} l={st["lL"]*1000:.0f}/{st["lR"]*1000:.0f}')
    print(logs[-1], flush=True)

    # 4 gyro
    pl = new_pl('gyro')
    sc = make_scene(pl, ride_length=.20, contact_debounce=True)
    ren = None if args.no_video else renderer_for(sc)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    n = int(4.0 / .001); next_f = 0.; maxp = 0.; st = res = None
    for k in range(n):
        t = k * .001; update_payload(sc, pl, t)
        wm = 'gyro' if .4 <= t < 3.5 else 'depart'; yaw = 1.4 if .4 <= t < 3.5 else 0.
        st, res, _ = sc.step(speed=0., yaw_rate=yaw, work_mode=wm, gimbal_ref=(0.,)*6)
        maxp = max(maxp, abs(math.degrees(st['th_b'])))
        if rec and (t + 1e-9 >= next_f or k == n - 1):
            next_f += 1.0 / FPS
            cam_follow(sc, cam, dist=1.65, elev=-15., azim=105., zoff=.02)
            ren.update_scene(sc.d, camera=cam); img = Image.fromarray(ren.render())
            rec.write(overlay(img, [
                f't={t:4.2f}s work={wm} yaw_cmd={yaw:+.2f} mode={MODE_NAMES.get(res.mode,res.mode)} '
                f'hard={int(res.hard_stop)} pitch={math.degrees(st["th_b"]):+.1f}deg  {pl.desc()}',
                f'phi={math.degrees(st["phi"]):+6.1f}deg len={st["lL"]*1000:.0f}/{st["lR"]*1000:.0f}mm',
            ], '4/8 新模型：小陀螺 GYRO'))
    if ren: ren.close()
    logs.append(f'[4] gyro: mode={res.mode} hard={res.hard_stop} maxpitch={maxp:.1f} phi={math.degrees(st["phi"]):+.1f} l={st["lL"]*1000:.0f}/{st["lR"]*1000:.0f}')
    print(logs[-1], flush=True)

    # 5 jump
    pl = new_pl('jump')
    sc = make_scene(pl, ride_length=.115, contact_debounce=True)
    ren = None if args.no_video else renderer_for(sc)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    z0 = float(base_xyz(sc)[2]); max_dz = 0.; n = int(3.5 / .001); next_f = 0.; st = res = None
    last_mode = None
    for k in range(n):
        t = k * .001; update_payload(sc, pl, t)
        st, res, _ = sc.step(speed=0., yaw_rate=0., jump=(k == 500), gimbal_ref=(0.,)*6)
        dz = float(base_xyz(sc)[2]) - z0; max_dz = max(max_dz, dz)
        phase, _ = sc.fsm.jump_debug()
        ph = JUMP_PHASES[phase] if 0 <= phase < len(JUMP_PHASES) else str(phase)
        if res.mode != last_mode:
            print(f'  jump mode {last_mode}->{res.mode} t={t:.2f}', flush=True); last_mode = res.mode
        if rec and (t + 1e-9 >= next_f or k == n - 1):
            next_f += 1.0 / FPS
            bp = base_xyz(sc); cam.distance = 1.65; cam.elevation = -12.; cam.azimuth = 105.
            cam.lookat[:] = [bp[0], bp[1], z0 + .05]
            ren.update_scene(sc.d, camera=cam); img = Image.fromarray(ren.render())
            rec.write(overlay(img, [
                f't={t:4.2f}s mode={MODE_NAMES.get(res.mode,res.mode)} phase={ph if res.mode==MODES["jump"] else "-"} '
                f'dz={dz:+.2f}m max={max_dz:.2f}m hard={int(res.hard_stop)}  {pl.desc()}',
                f'len={st["lL"]*1000:.0f}/{st["lR"]*1000:.0f}mm pitch={math.degrees(st["th_b"]):+.1f}deg',
            ], '5/8 新模型：JUMP 起跳与落地'))
    if ren: ren.close()
    logs.append(f'[5] jump: mode={res.mode} hard={res.hard_stop} max_dz={max_dz:.3f} pitch={math.degrees(st["th_b"]):+.1f}')
    print(logs[-1], flush=True)

    # 6 step-up
    pl = new_pl('step')
    sc = make_scene(pl, ride_length=.115, step_up_height=.2, step_up_front_y=.55, contact_debounce=True)
    ren = None if args.no_video else renderer_for(sc)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    n = int(8.5 / .001); next_f = 0.; last_mode = None; returned = False; st = res = None
    for k in range(n):
        t = k * .001; update_payload(sc, pl, t)
        speed = .3 if (last_mode == MODES['mature'] and not returned) else 0.
        st, res, _ = sc.step(speed=speed, yaw_rate=0., gimbal_ref=(0.,)*6)
        if res.mode != last_mode:
            print(f'  step mode {last_mode}->{res.mode} t={t:.2f} hard={res.hard_stop}', flush=True)
            last_mode = res.mode
            if res.mode == MODES['mature'] and k > 2000: returned = True
        phase, _ = sc.fsm.step_debug()
        ph = STEP_PHASES[phase] if 0 <= phase < len(STEP_PHASES) else str(phase)
        if rec and (t + 1e-9 >= next_f or k == n - 1):
            next_f += 1.0 / FPS
            cam_follow(sc, cam, dist=1.75, elev=-15., azim=102., zoff=.02)
            ren.update_scene(sc.d, camera=cam); img = Image.fromarray(ren.render())
            bp = base_xyz(sc)
            rec.write(overlay(img, [
                f't={t:4.2f}s mode={MODE_NAMES.get(res.mode,res.mode)} phase={ph if res.mode==MODES["step"] else "-"} '
                f'hard={int(res.hard_stop)} cmd_v={speed:.2f}  {pl.desc()}',
                f'len={st["lL"]*1000:.0f}/{st["lR"]*1000:.0f}mm pos=({bp[0]:+.2f},{bp[1]:+.2f})m '
                f'pitch={math.degrees(st["th_b"]):+.1f}deg',
            ], '6/8 新模型：20cm 上台阶'))
    if ren: ren.close()
    logs.append(f'[6] step: mode={res.mode} phase={phase} hard={res.hard_stop} l={st["lL"]*1000:.0f}/{st["lR"]*1000:.0f}')
    print(logs[-1], flush=True)

    # 7 recovery
    pl = new_pl('recovery')
    sc = make_scene(pl, ride_length=.20, free_base=True, fsm_mode='recovery', pose_roll=math.pi)
    y0 = math.atan2(math.sin(sc.gz0 - sc.forward_heading0),
                    math.cos(sc.gz0 - sc.forward_heading0))
    rec_tgt = max(-math.pi + .05, min(math.pi - .05, y0))
    ren = None if args.no_video else renderer_for(sc)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    n = int(12.0 / .001); next_f = 0.; last_mode = None; t_mature = None; st = res = None
    for k in range(n):
        t = k * .001; update_payload(sc, pl, t)
        st, res, _ = sc.step(speed=0., yaw_rate=0., gimbal_ref=(rec_tgt,0.,0.,0.,0.,0.))
        if res.mode != last_mode:
            print(f'  recovery mode {last_mode}->{res.mode} t={t:.2f} ph={res.recovery_phase} hard={res.hard_stop}', flush=True)
            last_mode = res.mode
            if res.mode == MODES['mature'] and t_mature is None: t_mature = t
        if rec and (t + 1e-9 >= next_f or k == n - 1):
            next_f += 1.0 / FPS
            cam_follow(sc, cam, dist=1.75, elev=-18., azim=100., zoff=.05)
            ren.update_scene(sc.d, camera=cam); img = Image.fromarray(ren.render())
            rec.write(overlay(img, [
                f't={t:4.2f}s mode={MODE_NAMES.get(res.mode,res.mode)} phase={res.recovery_phase} '
                f'hard={int(res.hard_stop)}' + (f' mature@{t_mature:.2f}s' if t_mature is not None else '') + f'  {pl.desc()}',
                f'len={st["lL"]*1000:.0f}/{st["lR"]*1000:.0f}mm swing={math.degrees(st["thL"]):+.0f}/{math.degrees(st["thR"]):+.0f}deg '
                f'pitch={math.degrees(st["th_b"]):+.0f}deg',
            ], '7/8 新模型：倒地恢复 RECOVERY'))
        if t_mature is not None and t >= t_mature + 1.5: break
    if ren: ren.close()
    logs.append(f'[7] recovery: mode={res.mode} hard={res.hard_stop} t_mature={t_mature} ph={res.recovery_phase}')
    print(logs[-1], flush=True)

    # 8 down-step 20cm: drive off platform -> passive Flight -> land on Mature
    pl = new_pl('down_step')
    sc = make_scene(pl, ride_length=.115, free_base=True, platform_height=.2,
                    platform_front_y=.4, platform_half_x=.6, platform_half_y=.8,
                    contact_debounce=True)
    sc.fsm.set_auto_step(False)
    ren = None if args.no_video else renderer_for(sc)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    n = int(3.0 / .001); next_f = 0.; last_mode = None; modes = []; st = res = None
    for k in range(n):
        t = k * .001; update_payload(sc, pl, t)
        speed = 1.2
        st, res, _ = sc.step(speed=speed, yaw_rate=0., gimbal_ref=(0.,)*6)
        if res.mode != last_mode:
            print(f'  down-step mode {last_mode}->{res.mode} t={t:.2f} hard={res.hard_stop}', flush=True)
            last_mode = res.mode; modes.append(res.mode)
        if rec and (t + 1e-9 >= next_f or k == n - 1):
            next_f += 1.0 / FPS
            cam_follow(sc, cam, dist=2.05, elev=-12., azim=135., zoff=-.02)
            ren.update_scene(sc.d, camera=cam); img = Image.fromarray(ren.render())
            bp = base_xyz(sc)
            rec.write(overlay(img, [
                f't={t:4.2f}s mode={MODE_NAMES.get(res.mode,res.mode)} hard={int(res.hard_stop)} '
                f'cmd_v={speed:.2f}  {pl.desc()}',
                f'len={st["lL"]*1000:.0f}/{st["lR"]*1000:.0f}mm pos=({bp[0]:+.2f},{bp[1]:+.2f})m '
                f'z={bp[2]:+.2f}m pitch={math.degrees(st["th_b"]):+.1f}deg',
            ], '8/8 新模型：下台阶 20cm + Flight 被动腾空'))
    if ren: ren.close()
    hit_flight = MODES['flight'] in modes
    logs.append(f'[8] down-step/Flight: mode={res.mode} hard={res.hard_stop} flight={int(hit_flight)} '
                f'y={base_xyz(sc)[1]:+.2f} pitch={math.degrees(st["th_b"]):+.1f}')
    print(logs[-1], flush=True)

    if rec: rec.close()
    if not args.no_video:
        out.with_suffix('.log').write_text('\n'.join(logs) + '\n', encoding='utf-8')
        payload_json = [dict(segment=seg, **pl.record()) for seg, pl in pl_records]
        out.with_suffix('.json').write_text(json.dumps(dict(seed=args.seed, payloads=payload_json, logs=logs), indent=2), encoding='utf-8')
        print('wrote', out, flush=True)
    else:
        print('\n'.join(logs))


if __name__ == '__main__':
    main()
