#!/usr/bin/env python3
"""Interactive MuJoCo viewer for Onestep/Twostep 20 cm step-up (firmware C)."""
import argparse
import time

import numpy as np
import mujoco
import mujoco.viewer

from recovery_scene import RecoveryScene
from fsm_host import FirmwareFsm, MODES

PHASES = ['Init', 'Backoff', 'SettlePre', 'Lift', 'Advance',
          'Motion1', 'Hook1', 'Hook2', 'Settle', 'Return']


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--duration', type=float, default=0.0,
                    help='simulated seconds; <=0 keeps window open until closed')
    ap.add_argument('--speed', type=float, default=1.0, help='real-time factor')
    ap.add_argument('--approach', type=float, default=0.3,
                    help='approach speed before step detection (m/s)')
    ap.add_argument('--start-delay', type=float, default=1.5,
                    help='wall seconds to wait after the window opens')
    ap.add_argument('--azimuth', type=float, default=90.0)
    a = ap.parse_args()

    scene = RecoveryScene(pitch=np.radians(.5), lengths=(.115, .115),
                          swings=(0., 0.), step_up_height=0.2,
                          step_up_front_y=0.55, contact_debounce=True)
    fsm = FirmwareFsm('mature', fall_seq=True)
    fsm.set_auto_step(True)

    t0 = time.time()
    tick = 0
    last_mode = None
    last_phase = None
    returned = False
    with mujoco.viewer.launch_passive(scene.model, scene.data) as viewer:
        viewer.cam.distance = 1.7
        viewer.cam.elevation = -15.
        viewer.cam.azimuth = a.azimuth
        print('viewer window ready', flush=True)
        if a.start_delay > 0:
            t_end = time.time() + a.start_delay
            while time.time() < t_end and viewer.is_running():
                viewer.sync()
                time.sleep(1.0 / 60.0)
        t0 = time.time()
        while viewer.is_running():
            speed = 0.3 if (last_mode == MODES['mature'] and not returned) else 0.0
            values, r = scene.step(fsm, speed=speed, yaw_rate=0.)
            tick += 1
            sim_t = tick * 0.001
            st = values[0]
            phase, _ = fsm.step_debug()
            if r.mode != last_mode:
                print(f't={sim_t:.2f}s mode={r.mode} '
                      f'mode_name={"STEP" if r.mode == MODES["step"] else "MATURE" if r.mode == MODES["mature"] else r.mode}')
                last_mode = r.mode
                if r.mode == MODES['step']:
                    last_phase = None
                elif r.mode == MODES['mature'] and tick > 2000:
                    returned = True
            if r.mode == MODES['step'] and phase != last_phase:
                last_phase = phase
                name = PHASES[phase] if 0 <= phase < len(PHASES) else str(phase)
                print(f'  phase={name} ({phase}) t={sim_t:.2f}s', flush=True)
            if tick % 16 == 0:
                viewer.cam.lookat[:] = [0.0, float(scene.data.qpos[1]),
                                        float(scene.data.qpos[2]) + 0.05]
                viewer.sync()
            if tick % 100 == 0:
                m, d = scene.model, scene.data
                wl = d.xpos[m.body('wheel_L').id]
                print(f't={sim_t:5.2f} mode={r.mode} '
                      f'len={st["lL"]*1000:5.1f}/{st["lR"]*1000:5.1f}mm '
                      f'y={d.qpos[1]:+.3f} z={d.qpos[2]:.3f} '
                      f'pitch={np.degrees(st["th_b"]):+5.1f}deg '
                      f'wheel_z={wl[2]:.3f}', flush=True)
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
