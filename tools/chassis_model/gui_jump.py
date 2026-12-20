#!/usr/bin/env python3
"""Interactive MuJoCo viewer for active Jump (firmware C in the loop)."""
import argparse
import time

import numpy as np
import mujoco.viewer

from recovery_scene import RecoveryScene
from fsm_host import FirmwareFsm, MODES

PHASES = ['Init', 'PreCompress', 'Jump', 'Recovery', 'Air', 'Return']


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--duration', type=float, default=0.0,
                    help='simulated seconds; <=0 keeps window open until closed')
    ap.add_argument('--speed', type=float, default=1.0, help='real-time factor')
    ap.add_argument('--trigger-ms', type=int, default=1000,
                    help='simulated ms after start when Jump is triggered')
    ap.add_argument('--start-delay', type=float, default=1.5,
                    help='wall seconds to wait after the window opens')
    ap.add_argument('--azimuth', type=float, default=90.0)
    a = ap.parse_args()

    scene = RecoveryScene(pitch=np.radians(.5), lengths=(.115, .115),
                          swings=(0., 0.), contact_debounce=True)
    fsm = FirmwareFsm('mature', fall_seq=True)
    z0 = float(scene.data.qpos[2])
    # 固定相机竖直 lookat, 让跳跃时车体/轮子相对画面明显抬升;
    # 若跟随 qpos[2], 车体会一直停在画面中央, 看起来像只有腿在伸缩.
    cam_look_z = z0 + 0.05

    tick = 0
    last_mode = None
    last_phase = None
    max_dz = 0.0
    with mujoco.viewer.launch_passive(scene.model, scene.data) as viewer:
        viewer.cam.distance = 1.6
        viewer.cam.elevation = -12.
        viewer.cam.azimuth = a.azimuth
        print('viewer window ready', flush=True)
        if a.start_delay > 0:
            t_end = time.time() + a.start_delay
            while time.time() < t_end and viewer.is_running():
                viewer.sync()
                time.sleep(1.0 / 60.0)
        t0 = time.time()
        while viewer.is_running():
            fire = (tick == a.trigger_ms)
            values, r = scene.step(fsm, speed=0., yaw_rate=0., jump=fire)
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
                print(f't={sim_t:.2f}s mode={name} dz={dz:+.3f}m '
                      f'pitch={np.degrees(st["th_b"]):+5.1f}deg', flush=True)
                if r.mode == MODES['jump']:
                    last_phase = None
            if r.mode == MODES['jump'] and phase != last_phase:
                last_phase = phase
                name = PHASES[phase] if 0 <= phase < len(PHASES) else str(phase)
                print(f'  phase={name} ({phase}) t={sim_t:.2f}s', flush=True)
            if fire:
                print(f'>>> jump trigger at t={sim_t:.2f}s', flush=True)
            if tick % 16 == 0:
                viewer.cam.lookat[:] = [0.0, float(scene.data.qpos[1]),
                                        cam_look_z]
                viewer.sync()
            if tick % 100 == 0:
                print(f't={sim_t:5.2f} mode={r.mode} dz={dz:+.3f}m '
                      f'len={st["lL"]*1000:5.1f}/{st["lR"]*1000:5.1f}mm '
                      f'pitch={np.degrees(st["th_b"]):+5.1f}deg max_dz={max_dz:.3f}m',
                      flush=True)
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
