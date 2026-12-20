#!/usr/bin/env python3
"""MuJoCo GUI for the PPO jump policy trained with jump_mjbatch.py.

Run with mjbatch venv:
  PYTHONPATH=tools/chassis_model:tools/chassis_model/rl_training \
    <venv-python> tools/chassis_model/rl_training/gui_jump_rl.py \
    --policy runs/jump_mjbatch_25cm/policy.pt --speed 0.1
"""
import argparse
import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'tools/chassis_model'))
sys.path.insert(0, str(ROOT / 'tools/chassis_model/rl_training'))

import jump_mjbatch as jm  # noqa: E402
import sim_balance as sim  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--policy', type=Path,
                    default=ROOT / 'runs/jump_mjbatch_25cm/policy.pt')
    ap.add_argument('--speed', type=float, default=0.1)
    ap.add_argument('--duration', type=float, default=0.0,
                    help='simulated seconds; <=0 keeps window open')
    ap.add_argument('--seed', type=int, default=7)
    ap.add_argument('--no-randomize', action='store_true')
    ap.add_argument('--start-delay', type=float, default=0.8)
    ap.add_argument('--azimuth', type=float, default=90.0)
    a = ap.parse_args()

    ckpt = torch.load(str(a.policy), map_location='cpu', weights_only=False)
    env = jm.JumpEnv(num_envs=1, seed=a.seed, target_height=0.25,
                     randomize=not a.no_randomize, moving=False)
    net = jm.ActorCritic(env.obs_dim, 6, hidden=128)
    net.load_state_dict(ckpt['model'])
    net.eval()
    obs_mean = torch.tensor(ckpt['obs_mean'], dtype=torch.float32)
    obs_std = torch.sqrt(torch.tensor(ckpt['obs_var'], dtype=torch.float32) + 1e-8)

    # Separate MjData for the viewer; env advances its own mjbatch state.
    render_data = mujoco.MjData(env.model)
    def sync_render():
        render_data.qpos[:] = env.qpos[0]
        render_data.qvel[:] = env.qvel[0]
        mujoco.mj_forward(env.model, render_data)
    sync_render()
    z0 = float(env.qpos[0, env.qidx['base_z']])
    cam_look_z = float(env.model.body_pos[env.base_body][2] * 0.0) + z0 + 0.06
    # floor in this model is at sim.FLOOR; center camera slightly above it
    cam_look_z = sim.FLOOR + 0.30

    obs = env._last_obs
    tick = 0
    last_clear = 0.0
    max_clear = 0.0
    with mujoco.viewer.launch_passive(env.model, render_data) as viewer:
        viewer.cam.distance = 2.0
        viewer.cam.elevation = -12.0
        viewer.cam.azimuth = a.azimuth
        viewer.cam.lookat[:] = [0.0, 0.0, cam_look_z]
        print('viewer window ready (trained PPO policy)', flush=True)
        if a.start_delay > 0:
            t_end = time.time() + a.start_delay
            while time.time() < t_end and viewer.is_running():
                viewer.sync()
                time.sleep(1.0 / 60.0)
        t0 = time.time()
        sim_t = 0.0
        while viewer.is_running():
            with torch.no_grad():
                obs_n = torch.clamp((torch.from_numpy(obs) - obs_mean) /
                                    obs_std, -10.0, 10.0)
                action = net.actor(obs_n).numpy()
            obs, rew, done, info = env.step(action)
            sync_render()
            tick += 1
            sim_t = tick * env.control_dt
            clearance = float(info['clearance'][0])
            max_clear = max(max_clear, clearance)
            if tick % 2 == 0:
                viewer.cam.lookat[:] = [0.0, float(env.qpos[0, env.qidx['base_y']]),
                                        cam_look_z]
                viewer.sync()
            if tick % 10 == 0:
                q = env.qpos[0]
                qv = env.qvel[0]
                print(f"t={sim_t:5.2f}s ep_t={float(env.ep_time[0]):.2f}s "
                      f"clear={clearance*100:5.1f}cm max={max_clear*100:5.1f}cm "
                      f"base_h={(float(q[env.qidx['base_z']])-sim.FLOOR)*100:5.1f}cm "
                      f"pitch={np.degrees(float(q[env.qidx['base_pitch']])):+5.1f}deg "
                      f"len={info['leg_len'][0,0]*1000:.0f}/{info['leg_len'][0,1]*1000:.0f}mm "
                      f"v={float(qv[env.didx['base_y']]):+.2f} rpm={rew[0]:+.2f}",
                      flush=True)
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
