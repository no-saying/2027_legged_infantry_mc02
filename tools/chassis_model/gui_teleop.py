#!/usr/bin/env python3
"""Interactive chassis teleop in a custom Tk+MuJoCo-renderer window.

Mouse camera and keyboard control do not go through MuJoCo's built-in viewer,
so MuJoCo's own WASD camera / display-option shortcuts cannot conflict.

Keys (X11 key state, only while this window has focus):
  W / S        forward / backward speed command
  A / D        turn left / right (differential drive; no lateral strafe)
  G            toggle small-gyro work mode (constant spin; A/D reverses spin)
  J            trigger Jump mode (one-shot, Mature only)
  T            trigger Step-up mode manually (one-shot, Mature only)
  R            request Recovery mode (works from standby/DEAD too)
  Space        emergency disable (latched, outputs forced zero)
  Enter        clear emergency disable; stays DEAD until R starts Recovery
  Mouse        left-drag rotate, right-drag pan, wheel zoom
"""
import argparse
import ctypes
import ctypes.util
import os
import time
from pathlib import Path

os.environ.setdefault('MUJOCO_GL', 'egl')
import mujoco
import numpy as np
import tkinter as tk
from PIL import Image, ImageDraw, ImageFont, ImageTk

from recovery_scene import RecoveryScene
from fsm_host import FirmwareFsm, MODES

PHASES = {
    'jump': ['Init', 'PreCompress', 'Jump', 'Recovery', 'Air', 'Return'],
    'step': ['Init', 'Backoff', 'SettlePre', 'Lift', 'Advance',
             'Motion1', 'Hook1', 'Hook2', 'Settle', 'Return'],
}
MODE_NAMES = {
    0: 'DEAD', 1: 'RESURRECT', 2: 'MATURE', 3: 'RECOVERY',
    4: 'JUMP', 5: 'FLIGHT', 6: 'STEP',
}
KEY_NAMES = ('w', 's', 'a', 'd', 'g', 'j', 'r', 't', 'space', 'Return')
WINDOW_TITLE = 'Chassis Teleop - RMUL 2027'


class X11Keyboard:
    """X11 keyboard state poller, active only while the teleop window is focused."""

    def __init__(self, window_match=WINDOW_TITLE):
        libname = ctypes.util.find_library('X11')
        if not libname:
            raise RuntimeError('libX11 not found')
        self.lib = ctypes.CDLL(libname)
        self.lib.XOpenDisplay.argtypes = [ctypes.c_char_p]
        self.lib.XOpenDisplay.restype = ctypes.c_void_p
        self.lib.XStringToKeysym.argtypes = [ctypes.c_char_p]
        self.lib.XStringToKeysym.restype = ctypes.c_ulong
        self.lib.XKeysymToKeycode.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
        self.lib.XKeysymToKeycode.restype = ctypes.c_ubyte
        self.lib.XQueryKeymap.argtypes = [ctypes.c_void_p,
                                          ctypes.POINTER(ctypes.c_ubyte)]
        self.lib.XQueryKeymap.restype = ctypes.c_int
        self.lib.XCloseDisplay.argtypes = [ctypes.c_void_p]
        self.lib.XGetInputFocus.argtypes = [ctypes.c_void_p,
                                            ctypes.POINTER(ctypes.c_ulong),
                                            ctypes.POINTER(ctypes.c_int)]
        self.lib.XGetInputFocus.restype = ctypes.c_int
        self.lib.XFetchName.argtypes = [ctypes.c_void_p, ctypes.c_ulong,
                                        ctypes.POINTER(ctypes.c_void_p)]
        self.lib.XFetchName.restype = ctypes.c_int
        self.lib.XFree.argtypes = [ctypes.c_void_p]
        class XClassHint(ctypes.Structure):
            _fields_ = [('res_name', ctypes.c_void_p),
                        ('res_class', ctypes.c_void_p)]
        self._XClassHint = XClassHint
        self.lib.XGetClassHint.argtypes = [ctypes.c_void_p, ctypes.c_ulong,
                                           ctypes.POINTER(XClassHint)]
        self.lib.XGetClassHint.restype = ctypes.c_int
        self.display = self.lib.XOpenDisplay(None)
        if not self.display:
            raise RuntimeError('cannot open X11 display')
        self.window_match = window_match.encode()
        self.focus_id = 0
        self.focus_ok = False
        self.codes = {}
        for name in KEY_NAMES:
            sym = self.lib.XStringToKeysym(name.encode())
            code = self.lib.XKeysymToKeycode(self.display, sym)
            if code:
                self.codes[name] = int(code)
        if not self.codes:
            raise RuntimeError('X11 keymap empty')
        self.buf = (ctypes.c_ubyte * 32)()

    def _focused_window_ok(self):
        focus = ctypes.c_ulong()
        revert = ctypes.c_int()
        self.lib.XGetInputFocus(self.display, ctypes.byref(focus),
                                ctypes.byref(revert))
        if focus.value == self.focus_id:
            return self.focus_ok
        self.focus_id = focus.value
        is_ok = False
        if focus.value:
            name_ptr = ctypes.c_void_p()
            if self.lib.XFetchName(self.display, focus,
                                   ctypes.byref(name_ptr)) and name_ptr.value:
                is_ok = self.window_match in ctypes.string_at(name_ptr.value)
                self.lib.XFree(name_ptr)
            if not is_ok:
                hint = self._XClassHint()
                if self.lib.XGetClassHint(self.display, focus,
                                          ctypes.byref(hint)):
                    res_name = ctypes.string_at(hint.res_name) if hint.res_name else b''
                    res_class = ctypes.string_at(hint.res_class) if hint.res_class else b''
                    # Tk toplevel res_name is usually the lower-case script name;
                    # title matching above is authoritative, keep class fallback broad.
                    is_ok = self.window_match in res_name or self.window_match in res_class
                    if hint.res_name:
                        self.lib.XFree(hint.res_name)
                    if hint.res_class:
                        self.lib.XFree(hint.res_class)
        self.focus_ok = bool(is_ok)
        return self.focus_ok

    def read(self):
        if not self._focused_window_ok():
            return {name: False for name in self.codes}
        self.lib.XQueryKeymap(self.display, self.buf)
        return {name: bool(self.buf[code // 8] & (1 << (code % 8)))
                for name, code in self.codes.items()}

    def close(self):
        if getattr(self, 'display', None):
            self.lib.XCloseDisplay(self.display)
            self.display = None


class TeleopController:
    """Turn edge/hold keys into firmware speed, yaw, mode and event requests."""

    def __init__(self, max_speed=.45, turn_rate=1.0, gyro_rate=1.8,
                 speed_accel=1.5, yaw_accel=12.0):
        self.max_speed = max_speed
        self.turn_rate = turn_rate
        self.gyro_rate = gyro_rate
        self.speed_accel = speed_accel
        self.yaw_accel = yaw_accel
        self.speed = 0.0
        self.yaw = 0.0
        self.gyro = False
        self.estop = False
        self.standby = False
        self.prev = {}
        self.recovery_req = False
        self.jump_req = False
        self.step_req = False
        self.work_mode = 'depart'

    @staticmethod
    def _edge(now, before):
        return bool(now) and not bool(before)

    def update(self, keys, mode, dt):
        """Return (speed, yaw, work_mode, recovery_req, jump_req, step_req, hold_estop)."""
        self.recovery_req = False
        self.jump_req = False
        self.step_req = False
        prev = self.prev
        space_edge = self._edge(keys.get('space', False), prev.get('space', False))
        enter_edge = self._edge(keys.get('Return', False), prev.get('Return', False))
        g_edge = self._edge(keys.get('g', False), prev.get('g', False))
        j_edge = self._edge(keys.get('j', False), prev.get('j', False))
        r_edge = self._edge(keys.get('r', False), prev.get('r', False))
        t_edge = self._edge(keys.get('t', False), prev.get('t', False))
        self.prev = dict(keys)

        if space_edge:
            self.estop = True
            self.standby = False
            self.gyro = False
            self.speed = self.yaw = 0.0
        if enter_edge and not keys.get('space', False):
            if self.estop:
                # Clear E-STOP, but deliberately stay DEAD until explicit R.
                self.estop = False
                self.standby = True
        if r_edge and not self.estop and not keys.get('space', False):
            if self.standby or mode in (MODES['mature'], MODES['dead'], 1):
                self.recovery_req = True
                self.standby = False
                self.gyro = False
                self.speed = self.yaw = 0.0

        hold = (self.estop or self.standby) and not self.recovery_req
        if hold:
            return 0.0, 0.0, 'depart', self.recovery_req, False, False, True

        if g_edge:
            self.gyro = not self.gyro
            self.yaw = 0.0
        if j_edge and mode == MODES['mature']:
            self.jump_req = True
        if t_edge and mode == MODES['mature']:
            self.step_req = True
            self.speed = self.yaw = 0.0

        motion_ok = mode in (MODES['mature'], MODES['jump'])
        fwd = (1.0 if keys.get('w') else 0.0) - (1.0 if keys.get('s') else 0.0)
        turn = (1.0 if keys.get('a') else 0.0) - (1.0 if keys.get('d') else 0.0)
        if motion_ok:
            target_speed = fwd * self.max_speed
            if self.gyro:
                spin = self.gyro_rate
                if keys.get('d') and not keys.get('a'):
                    spin = -self.gyro_rate
                target_yaw = spin
                self.work_mode = 'gyro'
            else:
                target_yaw = turn * self.turn_rate
                self.work_mode = 'depart'
        else:
            target_speed = 0.0
            target_yaw = 0.0
            self.work_mode = 'depart'

        max_ds = self.speed_accel * dt
        max_dy = self.yaw_accel * dt
        self.speed += float(np.clip(target_speed - self.speed, -max_ds, max_ds))
        self.yaw += float(np.clip(target_yaw - self.yaw, -max_dy, max_dy))
        if not motion_ok:
            self.work_mode = 'depart'
            if mode not in (MODES['mature'], MODES['jump']):
                self.gyro = False
        return (self.speed, self.yaw, self.work_mode, self.recovery_req,
                self.jump_req, self.step_req, False)


def _load_font(size):
    for path in ('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',
                 '/usr/share/fonts/truetype/liberation2/LiberationSans-Regular.ttf'):
        try:
            return ImageFont.truetype(path, size)
        except OSError:
            pass
    return ImageFont.load_default()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--duration', type=float, default=0.0,
                    help='simulated seconds; <=0 keeps window open until closed')
    ap.add_argument('--speed-scale', type=float, default=1.0,
                    help='simulation real-time factor')
    ap.add_argument('--start-delay', type=float, default=.5,
                    help='wall seconds to wait before simulation starts')
    ap.add_argument('--azimuth', type=float, default=90.0)
    ap.add_argument('--elevation', type=float, default=-15.0)
    ap.add_argument('--width', type=int, default=960)
    ap.add_argument('--height', type=int, default=540)
    ap.add_argument('--max-speed', type=float, default=.45)
    ap.add_argument('--turn-rate', type=float, default=1.0)
    ap.add_argument('--gyro-rate', type=float, default=1.8)
    ap.add_argument('--length', type=float, default=None,
                    help='initial ride length; default 0.115 with map (Step FSM), 0.185 flat')
    ap.add_argument('--pitch-deg', type=float, default=-1.0)
    ap.add_argument('--no-map', action='store_true',
                    help='use the old flat infinite floor instead of RMUL 2027 map')
    ap.add_argument('--map-root', type=Path, default=None,
                    help='RMUL2027_map_transfer_* directory (default: auto/env)')
    ap.add_argument('--map-spawn', type=float, nargs=2, default=(1.25, 6.75),
                    metavar=('X', 'Y'), help='map spawn point in metres')
    ap.add_argument('--map-yaw-deg', type=float, default=-90.0,
                    help='robot heading at spawn; -90 faces map +X/east')
    a = ap.parse_args()

    map_root = None
    if not a.no_map:
        from rmul2027_map import find_map_root
        map_root = find_map_root(a.map_root)
    ride_length = a.length if a.length is not None else (
        .115 if map_root is not None else .185)
    kwargs = dict(pitch=np.radians(a.pitch_deg),
                  lengths=(ride_length, ride_length), swings=(0., 0.),
                  contact_debounce=True)
    if map_root is not None:
        kwargs.update(rmul_map=map_root, map_spawn=tuple(a.map_spawn),
                      yaw=np.radians(a.map_yaw_deg))
        print(f'loaded RMUL2027 map: {map_root} spawn={tuple(a.map_spawn)} '
              f'length={ride_length:.3f}', flush=True)
    elif not a.no_map:
        print('RMUL2027 map not found; using flat floor', flush=True)
    scene = RecoveryScene(**kwargs)
    fsm = FirmwareFsm('mature', fall_seq=True)
    fsm.set_auto_step(True)
    ctrl = TeleopController(max_speed=a.max_speed, turn_rate=a.turn_rate,
                            gyro_rate=a.gyro_rate)

    width, height = max(320, int(a.width)), max(240, int(a.height))
    scene.model.vis.global_.offwidth = width
    scene.model.vis.global_.offheight = height
    renderer = mujoco.Renderer(scene.model, height, width)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.distance = 2.4 if map_root is not None else 1.7
    cam.elevation = a.elevation
    cam.azimuth = a.azimuth

    keyboard = X11Keyboard()
    root = tk.Tk()
    root.title(WINDOW_TITLE)
    canvas = tk.Canvas(root, width=width, height=height,
                       highlightthickness=0, background='black')
    canvas.pack(fill='both', expand=True)
    image_item = canvas.create_image(0, 0, anchor='nw')
    font = _load_font(15)
    font_small = _load_font(13)
    drag = {'button': None, 'x': 0, 'y': 0}
    pan = np.zeros(2)
    running = {'value': True}

    def on_close():
        running['value'] = False
        try:
            root.destroy()
        except tk.TclError:
            pass

    def on_press(event):
        canvas.focus_set()
        drag['button'] = event.num
        drag['x'], drag['y'] = event.x, event.y

    def on_drag(event):
        dx = event.x - drag['x']
        dy = event.y - drag['y']
        drag['x'], drag['y'] = event.x, event.y
        if drag['button'] == 1:
            cam.azimuth = (cam.azimuth - dx * 0.35) % 360.0
            cam.elevation = max(-89.0, min(89.0, cam.elevation - dy * 0.30))
        elif drag['button'] == 3:
            az = np.radians(cam.azimuth)
            right = np.array([np.cos(az), -np.sin(az)])
            up = np.array([np.sin(az), np.cos(az)])
            scale = cam.distance * 0.0015
            pan[:] -= right * dx * scale
            pan[:] += up * dy * scale
            pan[:] = np.clip(pan, -8.0, 8.0)

    def on_release(event):
        drag['button'] = None

    def on_zoom(event):
        step = -1 if getattr(event, 'num', None) == 4 else 1
        if hasattr(event, 'delta') and event.delta:
            step = -1 if event.delta > 0 else 1
        cam.distance = max(.5, min(30.0, cam.distance * (1.12 if step > 0 else 0.9)))

    root.protocol('WM_DELETE_WINDOW', on_close)
    canvas.bind('<ButtonPress>', on_press)
    canvas.bind('<B1-Motion>', on_drag)
    canvas.bind('<B3-Motion>', on_drag)
    canvas.bind('<ButtonRelease>', on_release)
    canvas.bind('<Button-4>', on_zoom)
    canvas.bind('<Button-5>', on_zoom)
    canvas.bind('<MouseWheel>', on_zoom)
    root.update()
    try:
        root.focus_force()
    except tk.TclError:
        pass
    canvas.focus_set()
    print('window ready: click the teleop window first; '
          'W/S Fwd/Back  A/D turn  G gyro  J jump  T step  R recovery  '
          'Space E-STOP  Enter re-enable(wait R)', flush=True)

    # Initial frame and optional delay so the window is mapped before input.
    cam.lookat[:] = [scene.data.qpos[0], scene.data.qpos[1], scene.data.qpos[2] + .05]
    renderer.update_scene(scene.data, camera=cam)
    last_img = Image.fromarray(renderer.render())
    photo = ImageTk.PhotoImage(last_img)
    canvas.itemconfigure(image_item, image=photo)
    root.update()
    if a.start_delay > 0:
        end = time.monotonic() + a.start_delay
        while time.monotonic() < end and running['value']:
            root.update()
            time.sleep(1.0 / 60.0)

    tick = 0
    last_mode = None
    last_phase = None
    last_wall = time.monotonic()
    sim_accum = 0.0
    logged_estop = False
    logged_standby = False
    last_st = None
    last_r = None
    try:
        while running['value']:
            frame_start = time.monotonic()
            try:
                root.update()
            except tk.TclError:
                break
            if not running['value']:
                break
            now = time.monotonic()
            dt_wall = min(now - last_wall, .05)
            last_wall = now
            keys = keyboard.read()
            sim_accum += dt_wall * max(a.speed_scale, 1e-3)
            steps = 0
            while sim_accum >= .001 and steps < 60:
                if a.duration > 0 and tick * .001 >= a.duration:
                    sim_accum = 0.0
                    break
                speed, yaw, work_mode, rec, jump, step_req, hold = ctrl.update(
                    keys, fsm.mode, .001)
                values, r = scene.step(fsm, speed=speed, yaw_rate=yaw,
                                       work_mode=work_mode, step=step_req,
                                       jump=jump, recovery=rec, estop=hold,
                                       enabled=not hold)
                tick += 1
                sim_accum -= .001
                steps += 1
                st = values[0]
                last_st, last_r = st, r
                sim_t = tick * .001
                if r.mode != last_mode:
                    print(f't={sim_t:.2f}s mode={MODE_NAMES.get(r.mode, r.mode)} '
                          f'gyro={int(ctrl.gyro)} estop={int(ctrl.estop)} '
                          f'standby={int(ctrl.standby)}', flush=True)
                    last_mode = r.mode
                    last_phase = None
                if r.mode == MODES['jump']:
                    phase, _ = fsm.jump_debug()
                    if phase != last_phase:
                        last_phase = phase
                        names = PHASES['jump']
                        print(f'  jump phase={names[phase] if 0 <= phase < len(names) else phase} '
                              f't={sim_t:.2f}s', flush=True)
                elif r.mode == MODES['step']:
                    phase, _ = fsm.step_debug()
                    if phase != last_phase:
                        last_phase = phase
                        names = PHASES['step']
                        print(f'  step phase={names[phase] if 0 <= phase < len(names) else phase} '
                              f't={sim_t:.2f}s', flush=True)
                if rec:
                    print(f'>>> recovery request at t={sim_t:.2f}s', flush=True)
                if jump:
                    print(f'>>> jump trigger at t={sim_t:.2f}s', flush=True)
                if step_req:
                    print(f'>>> manual step trigger at t={sim_t:.2f}s', flush=True)
                if ctrl.estop and not logged_estop:
                    logged_estop = True
                    print('>>> emergency disable active', flush=True)
                elif not ctrl.estop:
                    logged_estop = False
                if ctrl.standby and not logged_standby:
                    logged_standby = True
                    print('>>> E-STOP cleared; waiting for R to start Recovery', flush=True)
                elif not ctrl.standby:
                    logged_standby = False
                if r.hard_stop:
                    print(f'hard stop at t={sim_t:.2f}s', flush=True)
                if tick % 100 == 0:
                    print(f't={sim_t:5.2f} mode={MODE_NAMES.get(r.mode, r.mode):9s} '
                          f'speed={r.reference.speed_ref:+.2f} yaw={r.reference.yaw_rate_ref:+.2f} '
                          f'gyro={int(ctrl.gyro)} estop={int(ctrl.estop)} '
                          f'standby={int(ctrl.standby)} '
                          f'len={st["lL"]*1000:5.1f}/{st["lR"]*1000:5.1f}mm '
                          f'pitch={np.degrees(st["th_b"]):+5.1f}deg '
                          f'x={scene.data.qpos[0]:+.2f} y={scene.data.qpos[1]:+.2f}', flush=True)

            # Render frame
            cam.lookat[:] = [scene.data.qpos[0] + pan[0],
                             scene.data.qpos[1] + pan[1],
                             scene.data.qpos[2] + .05]
            renderer.update_scene(scene.data, camera=cam)
            img = Image.fromarray(renderer.render())
            if last_st is not None and last_r is not None:
                draw = ImageDraw.Draw(img)
                mode_text = MODE_NAMES.get(last_r.mode, str(last_r.mode))
                state = ('E-STOP' if ctrl.estop else
                         ('READY: PRESS R FOR RECOVERY' if ctrl.standby else
                          ('GYRO' if ctrl.gyro else 'NORMAL')))
                focus = 'FOCUSED' if keyboard.focus_ok else 'CLICK WINDOW'
                lines = [
                    'CHASSIS TELEOP - RMUL 2027   [' + focus + ']',
                    'W/S Fwd/Back  A/D Turn L/R  G Gyro  J Jump  T Step  R Recovery',
                    'Space E-STOP  Enter Re-enable (wait R)  Mouse L/R drag + wheel',
                    f'mode={mode_text}  state={state}  gyro={int(ctrl.gyro)}',
                    f'cmd v={last_r.reference.speed_ref:+.2f}m/s  '
                    f'w={last_r.reference.yaw_rate_ref:+.2f}rad/s',
                    f'len={last_st["lL"]*1000:.0f}/{last_st["lR"]*1000:.0f}mm  '
                    f'pitch={np.degrees(last_st["th_b"]):+.1f}deg  '
                    f'xy=({scene.data.qpos[0]:+.2f},{scene.data.qpos[1]:+.2f})',
                ]
                draw.multiline_text((10, 8), '\n'.join(lines), font=font,
                                    fill=(255, 255, 255), stroke_width=2,
                                    stroke_fill=(0, 0, 0), spacing=4)
            photo = ImageTk.PhotoImage(img)
            canvas.itemconfigure(image_item, image=photo)
            try:
                root.update_idletasks()
                root.update()
            except tk.TclError:
                break
            elapsed = time.monotonic() - frame_start
            if elapsed < 1.0 / 60.0:
                time.sleep(1.0 / 60.0 - elapsed)
    finally:
        keyboard.close()
        try:
            renderer.close()
        except Exception:
            pass
        try:
            root.destroy()
        except tk.TclError:
            pass


if __name__ == '__main__':
    main()
