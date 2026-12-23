#!/usr/bin/env python3
"""Record current chassis + gimbal firmware on hybrid model:
old validated chassis/legs + real luntui v0.1 gimbal."""
import os
os.environ.setdefault('MUJOCO_GL', 'egl')
import argparse
import sys, math, time, subprocess, json
from pathlib import Path
import numpy as np
import mujoco
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))
from hybrid_scene import HybridScene
from fsm_host import FirmwareFsm, MODES
import new_model_sim as nm  # only for gimbal_sweep_ref helper

W, H, FPS = 1000, 620, 30
OUT = HERE / 'hybrid_payload_features_demo.mp4'
MODE_NAMES = {0: 'DEAD', 2: 'MATURE', 3: 'RECOVERY', 4: 'JUMP', 5: 'FLIGHT', 6: 'STEP'}
JUMP_PHASES = ['Init', 'PreCompress', 'Jump', 'Recovery', 'Air', 'Return']
STEP_PHASES = ['Init', 'Backoff', 'SettlePre', 'Lift', 'Advance', 'Motion1', 'Hook1', 'Hook2', 'Settle', 'Return']

try:
    FONT = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc', 16)
    FONT_S = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc', 14)
except OSError:
    FONT = FONT_S = ImageFont.load_default()


class Recorder:
    def __init__(self, path):
        self.proc = subprocess.Popen([
            'ffmpeg', '-hide_banner', '-loglevel', 'error', '-y',
            '-f', 'rawvideo', '-pix_fmt', 'rgb24',
            '-s', f'{W}x{H}', '-r', str(FPS), '-i', '-',
            '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-preset', 'medium',
            '-crf', '22', str(path)], stdin=subprocess.PIPE)
        self.frames = 0
    def write(self, img):
        self.proc.stdin.write(img.convert('RGB').tobytes())
        self.frames += 1
    def close(self):
        self.proc.stdin.close()
        if self.proc.wait() != 0:
            raise RuntimeError('ffmpeg failed')


def overlay(img, lines, title):
    draw = ImageDraw.Draw(img)
    draw.multiline_text((10, 8), title, font=FONT, fill=(255, 235, 120),
                        stroke_width=2, stroke_fill=(0, 0, 0), spacing=3)
    bbox = draw.multiline_textbbox((10, 8), title, font=FONT, spacing=3)
    draw.multiline_text((10, bbox[3] + 8), '\n'.join(lines), font=FONT_S,
                        fill=(255, 255, 255), stroke_width=2,
                        stroke_fill=(0, 0, 0), spacing=3)
    return img


def renderer_for(scene):
    scene.model.vis.global_.offwidth = W
    scene.model.vis.global_.offheight = H
    return mujoco.Renderer(scene.model, H, W)


def cam_follow(scene, cam, dist=1.5, elev=-15., azim=105., zoff=0.02):
    q = scene.data.qpos
    cam.distance = dist; cam.elevation = elev; cam.azimuth = azim
    cam.lookat[:] = [q[0], q[1], q[2] + zoff]


class ActivePayload:
    """Random load that moves across multiple spots on the chassis.

    Unlike a fixed-offset sine wobble, the load:
      - visits multiple random locations on the chassis (including rear spots),
      - slides opposite chassis acceleration / braking,
      - shifts under gravity when the chassis pitches/rolls,
      - reacts to yaw rotation (tangential + centrifugal apparent force),
      - continues moving during gyro, retraction/step, accel/decel events.
    """

    def __init__(self, rng):
        self.mass = float(rng.uniform(0.0, 2.0))
        self.offset_r = float(rng.uniform(0.02, 0.05))
        self.angle_rad = float(rng.uniform(0.0, 2.0 * math.pi))
        self.z = 0.04
        self.offset = (self.offset_r * math.sin(self.angle_rad),
                       self.offset_r * math.cos(self.angle_rad), self.z)
        # Random route between multiple positions on the chassis, with
        # several explicitly rear-biased waypoints (negative CAD y).
        self.route = [[self.offset[0], self.offset[1], self.z]]
        for i in range(6):
            r = float(rng.uniform(0.015, 0.050))
            if i in (1, 4) or rng.random() < 0.35:
                a = math.pi + float(rng.uniform(-1.0, 1.0))
            else:
                a = float(rng.uniform(0.0, 2.0 * math.pi))
            self.route.append([r * math.sin(a), r * math.cos(a), self.z])
        self.wp_times = []
        tt = float(rng.uniform(0.35, 0.75))
        for _ in range(14):
            self.wp_times.append(tt)
            tt += float(rng.uniform(0.65, 1.35))
        self.next_wp = 1
        self.pending_idx = 0
        self.waypoint = np.array(self.route[1][:2], dtype=float)
        self.pos = np.array([self.offset[0], self.offset[1], self.z], dtype=float)
        self.vel = np.zeros(2)
        self.prev_vlocal = None
        self.prev_wz = 0.0
        self.acc = np.zeros(2)
        self.wz_alpha = 0.0
        self.last_t = None
        self.k_acc = float(rng.uniform(0.008, 0.016))
        self.max_r = 0.055

    def record(self):
        return dict(mass=self.mass, offset=list(self.offset),
                    offset_r=self.offset_r,
                    angle_deg=math.degrees(self.angle_rad),
                    route=[list(x) for x in self.route],
                    final_pos=[float(x) for x in self.pos],
                    k_acc=self.k_acc, max_radius=self.max_r)

    def desc(self):
        x, y = self.pos[0] * 100.0, self.pos[1] * 100.0
        return (f'load={self.mass:.2f}kg pos=({x:+.1f},{y:+.1f})cm '
                f'r={math.hypot(x, y):.1f}cm')

    def update(self, sc, t):
        if sc.payload_id < 0:
            return
        model, data = sc.model, sc.data
        dt = 0.001 if self.last_t is None else float(
            np.clip(t - self.last_t, 1e-4, 0.01))
        self.last_t = t
        while (self.pending_idx < len(self.wp_times) and
               t >= self.wp_times[self.pending_idx]):
            self.waypoint = np.array(
                self.route[self.next_wp % len(self.route)][:2], dtype=float)
            self.next_wp += 1
            self.pending_idx += 1
        loc = np.zeros(6)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_XBODY,
                                 sc.base, loc, 1)
        vloc = loc[3:5].copy()
        wz = float(loc[2])
        if self.prev_vlocal is None:
            self.acc[:] = 0.0
            self.wz_alpha = 0.0
        else:
            a_raw = np.clip((vloc - self.prev_vlocal) / dt, -15.0, 15.0)
            alpha = dt / (0.04 + dt)
            self.acc += alpha * (a_raw - self.acc)
            az = float(np.clip((wz - self.prev_wz) / dt, -10.0, 10.0))
            self.wz_alpha += alpha * (az - self.wz_alpha)
        self.prev_vlocal = vloc
        self.prev_wz = wz
        R = data.xmat[sc.base].reshape(3, 3)
        g_loc = R.T @ np.array([0.0, 0.0, -9.81])
        px, py = self.pos[0], self.pos[1]
        # Frame acceleration at payload point due yaw rotation; apparent
        # (inertial) acceleration on a loose load is the opposite sign.
        a_rot = np.array([
            -self.wz_alpha * py - wz * wz * px,
            self.wz_alpha * px - wz * wz * py])
        a_app = g_loc[:2] - self.acc - a_rot
        shift = self.k_acc * a_app
        sn = float(np.linalg.norm(shift))
        if sn > 0.040:
            shift *= 0.040 / sn
        des = self.waypoint + shift
        rd = float(np.linalg.norm(des))
        if rd > self.max_r:
            des *= self.max_r / rd
        # Critically damped spring toward the moving target spot.
        k_spring, c_damp = 18.0, 8.5
        acc_dyn = k_spring * (des - self.pos[:2]) - c_damp * self.vel
        self.vel += acc_dyn * dt
        self.pos[:2] += self.vel * dt
        r = float(np.linalg.norm(self.pos[:2]))
        if r > self.max_r:
            self.pos[:2] *= self.max_r / r
            self.vel *= 0.5
        self.pos[2] = self.z
        model.body_pos[sc.payload_id] = self.pos.tolist()
        mujoco.mj_forward(model, data)


def random_payload(rng):
    return ActivePayload(rng)


def make_scene(pl, **kwargs):
    sc = HybridScene(payload_mass=pl.mass, payload_offset=pl.offset, **kwargs)
    if sc.payload_id >= 0:
        sc.model.body_pos[sc.payload_id] = pl.pos.tolist()
        mujoco.mj_forward(sc.model, sc.data)
    return sc


def wobble_payload(sc, pl, t):
    pl.update(sc, t)


def pl_desc(pl):
    return pl.desc()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, default=20261222)
    ap.add_argument('--out', type=str, default=str(OUT))
    args = ap.parse_args()
    out = Path(args.out)
    rng = np.random.default_rng(args.seed)
    pl_records = []
    t0_wall = time.monotonic()
    rec = Recorder(str(out))
    logs = []

    # ---- 1. stand + gimbal sweep ----
    pl = random_payload(rng); pl_records.append(('stand_gimbal', pl))
    sc = make_scene(pl, pitch=np.radians(.5), lengths=(.185, .185),
                    swings=(0., 0.), contact_debounce=True)
    fsm = FirmwareFsm('mature', fall_seq=True); fsm.set_auto_step(True)
    ren = renderer_for(sc); cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    n = int(7.0 / 0.001); next_frame = 0.0
    start_yaw = sc.gimbal_yaw_meas()
    # Avoid landing exactly on the host controller's ±π branch cut.
    start_yaw = max(-math.pi + 0.05, min(math.pi - 0.05, start_yaw))
    for k in range(n):
        t = k * 0.001
        wobble_payload(sc, pl, t)
        # Initially the CAD head faces backwards: yaw = ±180 deg relative
        # robot forward. Hold/follow that, ramp to forward 0 deg, then sweep
        # around forward as auto-aim reference.
        if t < 0.5:
            sc.gimbal_ref = (start_yaw, 0., 0., 0., 0., 0.)
        elif t < 2.5:
            T = 2.0; u = (t - 0.5) / T
            ss = 3*u*u - 2*u*u*u
            ang = start_yaw * (1.0 - ss)
            vel = start_yaw * 6.0 * u * (1.0 - u) / T
            acc = start_yaw * 6.0 * (1.0 - 2.0 * u) / (T * T)
            sc.gimbal_ref = (ang, vel, acc, 0., 0., 0.)
        else:
            sc.gimbal_ref = nm.gimbal_sweep_ref(t - 2.5, 15.0, 4.0, 0.28)
        vals, res = sc.step(fsm, speed=0., yaw_rate=0., work_mode='depart')
        st = vals[0]
        if t + 1e-9 >= next_frame or k == n - 1:
            next_frame += 1.0 / FPS
            cam_follow(sc, cam, dist=1.45, elev=-12., azim=110., zoff=0.06)
            ren.update_scene(sc.data, camera=cam)
            img = Image.fromarray(ren.render())
            rec.write(overlay(img, [
                f't={t:5.2f}s  mode={MODE_NAMES.get(res.mode, res.mode)}  hard_stop={int(res.hard_stop)}  '
                f'len={st["lL"]*1000:.1f}/{st["lR"]*1000:.1f}mm  pitch={math.degrees(st["th_b"]):+.1f}deg',
                f'gimbal yaw {math.degrees(sc.gimbal_meas[0]):+5.1f}/{math.degrees(sc.gimbal_tgt[0]):+5.1f}deg  '
                f'pitch {math.degrees(sc.gimbal_meas[1]):+4.1f}/{math.degrees(sc.gimbal_tgt[1]):+4.1f}deg  '
                f'tau {sc.gimbal_tau[0]:+.2f}/{sc.gimbal_tau[1]:+.2f}N·m  {pl_desc(pl)}',
            ], '1/7  老底盘（已验证）+ 新云台：头初始朝后 yaw=±180° → 前向追踪0° → 自瞄跟踪'))
    ren.close()
    logs.append(f'[1] stand+gimbal: mode={res.mode} hard={res.hard_stop} legs={st["lL"]*1000:.1f}/{st["lR"]*1000:.1f}')
    print(logs[-1], flush=True)

    # ---- 2. follow mode: backward head aligns chassis to calibrated forward ----
    pl = random_payload(rng); pl_records.append(('follow', pl))
    sc = make_scene(pl, pitch=np.radians(.5), lengths=(.185, .185),
                    swings=(0., 0.), contact_debounce=True)
    fsm = FirmwareFsm('mature', fall_seq=True); fsm.set_auto_step(True)
    ren = renderer_for(sc); cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    n = int(7.5 / 0.001); next_frame = 0.0
    off0 = sc.gimbal_offset_angle(); final_off = off0
    follow_tgt = sc.gimbal_yaw_meas()
    follow_tgt = max(-math.pi + 0.05, min(math.pi - 0.05, follow_tgt))
    for k in range(n):
        t = k * 0.001
        # Hold the head's initial backward world yaw; FOLLOW must rotate the
        # chassis until head yaw relative chassis returns to calibrated 0 deg.
        sc.gimbal_ref = (follow_tgt, 0., 0., 0., 0., 0.)
        wobble_payload(sc, pl, t)
        vals, res = sc.step(fsm, speed=0., yaw_rate=0., work_mode='follow')
        st = vals[0]
        off = sc.gimbal_offset_angle()
        final_off = off
        if t + 1e-9 >= next_frame or k == n - 1:
            next_frame += 1.0 / FPS
            cam_follow(sc, cam, dist=1.45, elev=-12., azim=110., zoff=0.06)
            ren.update_scene(sc.data, camera=cam)
            img = Image.fromarray(ren.render())
            rec.write(overlay(img, [
                f't={t:5.2f}s  work_mode=FOLLOW  mode={MODE_NAMES.get(res.mode, res.mode)}  '
                f'hard_stop={int(res.hard_stop)}  {pl_desc(pl)}',
                f'offset={math.degrees(off):+6.1f}deg (init {math.degrees(off0):+5.1f})  '
                f'phi={math.degrees(st["phi"]):+6.1f}deg  pitch={math.degrees(st["th_b"]):+.1f}deg  '
                f'len={st["lL"]*1000:.0f}mm',
            ], '2/7  FOLLOW：云台头初始朝后 offset≈±180° → 底盘跟随转180°对齐标定朝前0°'))
    ren.close()
    logs.append(f'[2] follow: off0={math.degrees(off0):+.1f} final_off={math.degrees(final_off):+.1f} '
                f'phi={math.degrees(st["phi"]):+.1f} mode={res.mode} hard={res.hard_stop}')
    print(logs[-1], flush=True)

    # ---- 2. drive/back/turn ----
    pl = random_payload(rng); pl_records.append(('drive_turn', pl))
    sc = make_scene(pl, pitch=np.radians(.5), lengths=(.185, .185),
                    swings=(0., 0.), contact_debounce=True)
    fsm = FirmwareFsm('mature', fall_seq=True); fsm.set_auto_step(True)
    ren = renderer_for(sc); cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    n = int(6.5 / 0.001); next_frame = 0.0; maxp = 0.0
    for k in range(n):
        t = k * 0.001
        wobble_payload(sc, pl, t)
        if 0.5 <= t < 2.2: speed, yaw = 0.18, 0.0
        elif 2.2 <= t < 2.8: speed, yaw = 0.0, 0.0
        elif 2.8 <= t < 4.0: speed, yaw = -0.15, 0.0
        elif 4.0 <= t < 4.6: speed, yaw = 0.0, 0.0
        elif 4.6 <= t < 5.3: speed, yaw = 0.0, 0.65
        elif 5.3 <= t < 6.0: speed, yaw = 0.0, -0.65
        else: speed, yaw = 0.0, 0.0
        sc.gimbal_ref = (0.,) * 6
        vals, res = sc.step(fsm, speed=speed, yaw_rate=yaw, work_mode='depart')
        st = vals[0]
        maxp = max(maxp, abs(math.degrees(st['th_b'])))
        if t + 1e-9 >= next_frame or k == n - 1:
            next_frame += 1.0 / FPS
            cam_follow(sc, cam, dist=1.45, elev=-15., azim=105., zoff=0.02)
            ren.update_scene(sc.data, camera=cam)
            img = Image.fromarray(ren.render())
            rec.write(overlay(img, [
                f't={t:5.2f}s  mode={MODE_NAMES.get(res.mode, res.mode)}  hard_stop={int(res.hard_stop)}  '
                f'cmd v={speed:+.2f}m/s yaw={yaw:+.2f}rad/s',
                f'y={sc.data.qpos[1]:+.3f}m  v={st["s_d"]:+.3f}m/s  '
                f'phi={math.degrees(st["phi"]):+5.1f}deg  pitch={math.degrees(st["th_b"]):+.1f}deg  '
                f'len={st["lL"]*1000:.0f}mm  {pl_desc(pl)}',
            ], '3/7  MATURE：前进 / 后退 / 转向（当前固件 C）'))
    ren.close()
    logs.append(f'[3] drive/turn: y={sc.data.qpos[1]:+.3f} phi={math.degrees(st["phi"]):+.1f} maxpitch={maxp:.1f} mode={res.mode} hard={res.hard_stop}')
    print(logs[-1], flush=True)

    # ---- 3. gyro ----
    pl = random_payload(rng); pl_records.append(('gyro', pl))
    sc = make_scene(pl, pitch=np.radians(.5), lengths=(.185, .185),
                    swings=(0., 0.), contact_debounce=True)
    fsm = FirmwareFsm('mature', fall_seq=True); fsm.set_auto_step(True)
    ren = renderer_for(sc); cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    n = int(4.5 / 0.001); next_frame = 0.0; maxp = 0.0
    for k in range(n):
        t = k * 0.001
        wobble_payload(sc, pl, t)
        wm = 'gyro' if 0.4 <= t < 4.0 else 'depart'
        yaw = 1.4 if 0.4 <= t < 4.0 else 0.0
        sc.gimbal_ref = (0.,) * 6
        vals, res = sc.step(fsm, speed=0., yaw_rate=yaw, work_mode=wm)
        st = vals[0]
        maxp = max(maxp, abs(math.degrees(st['th_b'])))
        if t + 1e-9 >= next_frame or k == n - 1:
            next_frame += 1.0 / FPS
            cam_follow(sc, cam, dist=1.55, elev=-15., azim=105., zoff=0.02)
            ren.update_scene(sc.data, camera=cam)
            img = Image.fromarray(ren.render())
            rec.write(overlay(img, [
                f't={t:5.2f}s  work_mode={wm}  yaw_rate_cmd={yaw:+.2f}rad/s  '
                f'mode={MODE_NAMES.get(res.mode, res.mode)}  hard_stop={int(res.hard_stop)}',
                f'phi={math.degrees(st["phi"]):+6.1f}deg  phi_dot={st["phi_d"]:+.2f}rad/s  '
                f'pitch={math.degrees(st["th_b"]):+.1f}deg (max {maxp:.1f})  len={st["lL"]*1000:.0f}mm  {pl_desc(pl)}',
            ], '4/7  小陀螺 GYRO：原地自转（当前固件 C）'))
    ren.close()
    logs.append(f'[4] gyro: phi={math.degrees(st["phi"]):+.1f} maxpitch={maxp:.1f} mode={res.mode} hard={res.hard_stop}')
    print(logs[-1], flush=True)

    # ---- 4. jump ----
    pl = random_payload(rng); pl_records.append(('jump', pl))
    sc = make_scene(pl, pitch=np.radians(.5), lengths=(.115, .115),
                    swings=(0., 0.), contact_debounce=True)
    fsm = FirmwareFsm('mature', fall_seq=True)
    z0 = float(sc.data.qpos[2]); max_dz = 0.0
    ren = renderer_for(sc); cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    n = int(3.5 / 0.001); next_frame = 0.0; last_mode = None; last_phase = None
    for k in range(n):
        t = k * 0.001
        sc.gimbal_ref = (0.,) * 6
        wobble_payload(sc, pl, t)
        vals, res = sc.step(fsm, speed=0., yaw_rate=0., jump=(k == 500))
        st = vals[0]; dz = float(sc.data.qpos[2]) - z0; max_dz = max(max_dz, dz)
        phase, _ = fsm.jump_debug()
        ph = JUMP_PHASES[phase] if 0 <= phase < len(JUMP_PHASES) else str(phase)
        if last_mode is None:
            last_mode = res.mode; last_phase = None
        if res.mode != last_mode:
            print(f'  jump mode {last_mode}->{res.mode} t={t:.2f}s', flush=True)
            last_mode = res.mode; last_phase = None
        if t + 1e-9 >= next_frame or k == n - 1:
            next_frame += 1.0 / FPS
            cam.distance = 1.55; cam.elevation = -12.; cam.azimuth = 105.
            cam.lookat[:] = [0.0, float(sc.data.qpos[1]), z0 + 0.05]
            ren.update_scene(sc.data, camera=cam)
            img = Image.fromarray(ren.render())
            rec.write(overlay(img, [
                f't={t:5.2f}s  mode={MODE_NAMES.get(res.mode, res.mode)}  '
                f'phase={ph if res.mode == MODES["jump"] else "-"}  dz={dz:+.2f}m  max={max_dz:.2f}m',
                f'len={st["lL"]*1000:.0f}/{st["lR"]*1000:.0f}mm  pitch={math.degrees(st["th_b"]):+.1f}deg  '
                f'hard_stop={int(res.hard_stop)}  {pl_desc(pl)}',
            ], '5/7  JUMP：垂直跳起并落地恢复（当前固件 C）'))
    ren.close()
    logs.append(f'[5] jump: max_dz={max_dz:.3f} mode={res.mode} hard={res.hard_stop} pitch={math.degrees(st["th_b"]):+.1f}')
    print(logs[-1], flush=True)

    # ---- 5. step-up 20cm ----
    pl = random_payload(rng); pl_records.append(('step', pl))
    sc = make_scene(pl, pitch=np.radians(.5), lengths=(.115, .115),
                    swings=(0., 0.), step_up_height=0.2,
                    step_up_front_y=0.55, contact_debounce=True)
    fsm = FirmwareFsm('mature', fall_seq=True); fsm.set_auto_step(True)
    ren = renderer_for(sc); cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    n = int(8.5 / 0.001); next_frame = 0.0; last_mode = None; returned = False
    for k in range(n):
        t = k * 0.001
        speed = 0.3 if (last_mode == MODES['mature'] and not returned) else 0.0
        sc.gimbal_ref = (0.,) * 6
        wobble_payload(sc, pl, t)
        vals, res = sc.step(fsm, speed=speed, yaw_rate=0.)
        st = vals[0]
        if res.mode != last_mode:
            print(f'  step mode {last_mode}->{res.mode} t={t:.2f}s hard={res.hard_stop}', flush=True)
            last_mode = res.mode
            if res.mode == MODES['mature'] and k > 2000:
                returned = True
        phase, _ = fsm.step_debug()
        ph = STEP_PHASES[phase] if 0 <= phase < len(STEP_PHASES) else str(phase)
        if t + 1e-9 >= next_frame or k == n - 1:
            next_frame += 1.0 / FPS
            cam_follow(sc, cam, dist=1.7, elev=-15., azim=100., zoff=0.02)
            m, d = sc.model, sc.data
            wl = d.xpos[m.body('wheel_L').id]
            ren.update_scene(sc.data, camera=cam)
            img = Image.fromarray(ren.render())
            rec.write(overlay(img, [
                f't={t:5.2f}s  mode={MODE_NAMES.get(res.mode, res.mode)}  '
                f'phase={ph if res.mode == MODES["step"] else "-"}  hard_stop={int(res.hard_stop)}  cmd_v={speed:.2f}',
                f'len={st["lL"]*1000:.0f}/{st["lR"]*1000:.0f}mm  '
                f'y={d.qpos[1]:+.2f}m  wheel_z={wl[2]:+.2f}m  '
                f'pitch={math.degrees(st["th_b"]):+.1f}deg  {pl_desc(pl)}',
            ], '6/7  STEP：20cm 台阶自动检测/收腿/上车/恢复（当前固件 C）'))
    ren.close()
    logs.append(f'[6] step: mode={res.mode} phase={phase} hard={res.hard_stop} y={sc.data.qpos[1]:+.2f} z={sc.data.qpos[2]:+.2f}')
    print(logs[-1], flush=True)

    # ---- 6. recovery ----
    pl = random_payload(rng); pl_records.append(('recovery', pl))
    sc = make_scene(pl, roll=float(np.radians(180)))
    fsm = FirmwareFsm('recovery', fall_seq=True); fsm.use_fault_detect()
    for _ in range(200):
        sc.step()
    ren = renderer_for(sc); cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    n = int(9.0 / 0.001); next_frame = 0.0; last_mode = None; t_mature = None
    rec_tgt = sc.gimbal_yaw_meas()
    rec_tgt = max(-math.pi + 0.05, min(math.pi - 0.05, rec_tgt))
    for k in range(n):
        t = k * 0.001
        # Recovery keeps gimbal near its initial back-facing hold (encoder-hold
        # is used by real Recovery mode instead of LQR aiming).
        sc.gimbal_ref = (rec_tgt, 0., 0., 0., 0., 0.)
        wobble_payload(sc, pl, t)
        vals, res = sc.step(fsm)
        st = vals[0]
        if res.mode != last_mode:
            print(f'  recovery mode {last_mode}->{res.mode} t={t:.2f}s phase={res.recovery_phase} hard={res.hard_stop}', flush=True)
            last_mode = res.mode
            if res.mode == MODES['mature'] and t_mature is None:
                t_mature = t
        if t + 1e-9 >= next_frame or k == n - 1:
            next_frame += 1.0 / FPS
            cam_follow(sc, cam, dist=1.7, elev=-18., azim=100., zoff=0.05)
            ren.update_scene(sc.data, camera=cam)
            img = Image.fromarray(ren.render())
            rec.write(overlay(img, [
                f't={t:5.2f}s  mode={MODE_NAMES.get(res.mode, res.mode)}  '
                f'phase={res.recovery_phase}  hard_stop={int(res.hard_stop)}'
                + (f'  mature@{t_mature:.2f}s' if t_mature is not None else ''),
                f'len={st["lL"]*1000:.0f}/{st["lR"]*1000:.0f}mm  '
                f'swing={math.degrees(st["thL"]):+.0f}/{math.degrees(st["thR"]):+.0f}deg  '
                f'pitch={math.degrees(st["th_b"]):+.0f}deg  {pl_desc(pl)}',
            ], '7/7  倒地恢复 RECOVERY：翻倒后摆腿回到 MATURE（当前固件 C）'))
        if t_mature is not None and t >= t_mature + 1.5:
            break
    ren.close()
    logs.append(f'[7] recovery: t_mature={t_mature} mode={res.mode} hard={res.hard_stop} l={st["lL"]*1000:.0f}')
    print(logs[-1], flush=True)

    rec.close()
    print(f'wrote {out} frames={rec.frames} wall={time.monotonic()-t0_wall:.1f}s', flush=True)
    out.with_suffix('.log').write_text('\n'.join(logs) + '\n', encoding='utf-8')
    payload_json = [dict(segment=seg, **pl.record()) for seg, pl in pl_records]
    out.with_suffix('.json').write_text(json.dumps(dict(seed=args.seed, payloads=payload_json,
                                                       logs=logs), indent=2), encoding='utf-8')


if __name__ == '__main__':
    main()
