#!/usr/bin/env python3
"""Interactive MuJoCo viewer: run-up Jump onto a 20 cm step (firmware C)."""
import argparse
import time

import numpy as np
import mujoco.viewer

from recovery_scene import RecoveryScene
from fsm_host import FirmwareFsm, MODES

PHASES = ['Init', 'PreCompress', 'Jump', 'Recovery', 'Air', 'Return']


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--duration', type=float, default=0.0)
    ap.add_argument('--speed', type=float, default=1.0)
    ap.add_argument('--approach-speed', type=float, default=1.0)
    ap.add_argument('--trigger-y', type=float, default=0.54)
    ap.add_argument('--start-delay', type=float, default=1.5)
    ap.add_argument('--azimuth', type=float, default=90.0)
    a = ap.parse_args()

    scene = RecoveryScene(pitch=np.radians(.5), lengths=(.19, .19),
                          swings=(0., 0.), step_up_height=0.20,
                          step_up_front_y=1.20, step_up_depth=1.5,
                          contact_debounce=True)
    fsm = FirmwareFsm('mature', fall_seq=True)
    z0 = float(scene.data.qpos[2])

    tick = 0
    fired = False
    last_mode = None
    last_phase = None
    max_dz = 0.0
    with mujoco.viewer.launch_passive(scene.model, scene.data) as viewer:
        viewer.cam.distance = 2.2
        viewer.cam.elevation = -14.
        viewer.cam.azimuth = a.azimuth
        print('viewer window ready', flush=True)
        if a.start_delay > 0:
            t_end = time.time() + a.start_delay
            while time.time() < t_end and viewer.is_running():
                viewer.sync()
                time.sleep(1.0 / 60.0)
        t0 = time.time()
        while viewer.is_running():
            speed = a.approach_speed if not fired else 0.0
            fire = (not fired and float(scene.data.qpos[1]) >= a.trigger_y)
            values, r = scene.step(fsm, speed=speed, yaw_rate=0., jump=fire)
            if fire:
                fired = True
                print(f'>>> jump trigger at t={tick / 1000:.2f}s', flush=True)
            tick += 1
            sim_t = tick * 0.001
            st = values[0]
            dz = float(scene.data.qpos[2]) - z0
            max_dz = max(max_dz, dz)
            phase, _ = fsm.jump_debug()
            if r.mode != last_mode:
                last_mode = r.mode
                name = ('MATURE' if r.mode == MODES['mature'] else
                        'JUMP' if r.mode == MODES['jump'] else str(r.mode))
                print(f't={sim_t:.2f}s mode={name} y={scene.data.qpos[1]:+.3f}m '
                      f'dz={dz:+.3f}m pitch={np.degrees(st["th_b"]):+5.1f}deg',
                      flush=True)
                if r.mode == MODES['jump']:
                    last_phase = None
            if r.mode == MODES['jump'] and phase != last_phase:
                last_phase = phase
                name = PHASES[phase] if 0 <= phase < len(PHASES) else str(phase)
                print(f'  phase={name} ({phase}) t={sim_t:.2f}s', flush=True)
            if tick % 16 == 0:
                viewer.cam.lookat[:] = [0.0, float(scene.data.qpos[1]) + 0.15,
                                        float(scene.data.qpos[2]) + 0.02]
                viewer.sync()
            if tick % 100 == 0:
                m, d = scene.model, scene.data
                wl = d.xpos[m.body('wheel_L').id]
                print(f't={sim_t:5.2f} mode={r.mode} '
                      f'base_y={d.qpos[1]:+.3f} base_z={d.qpos[2]:.3f} '
                      f'wheel=({wl[1]:+.3f},{wl[2]:.3f}) '
                      f'len={st["lL"]*1000:5.1f}/{st["lR"]*1000:5.1f}mm '
                      f'pitch={np.degrees(st["th_b"]):+5.1f}deg '
                      f'max_dz={max_dz:.3f}m', flush=True)
            if r.hard_stop:
                print(f'hard stop at t={sim_t:.2f}s', flush=True)
            if a.duration > 0 and sim_t >= a.duration:
                viewer.sync()
                while viewer.is_running():
                    viewer.sync()
                    time.sleep(1.0 / 60.0)
                break
            target = t0 + sim_t / max(a.speed, 1e-3)
            now = time.time()
            if now < target:
                time.sleep(min(target - now, 0.02))


if __name__ == '__main__':
    main()
