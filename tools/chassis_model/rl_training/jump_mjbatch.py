#!/usr/bin/env python3
"""Jump RL training with mjbatch parallel MuJoCo environments.

Run with the mjbatch virtualenv (MuJoCo 3.14 + mjbatch + torch):

  PYTHONPATH=tools/chassis_model python tools/chassis_model/rl_training/jump_mjbatch.py \
      --iters 300 --envs 256 --horizon 32 --output runs/jump_mjbatch

Task: from a standing pose, use virtual leg forces (F_L/F_R), virtual hip
moments (M_L/M_R) and wheel torques (T_wL/T_wR) to jump vertically, keep
upright, and land.  The action is held 10 ms; physics is 0.1 ms (100 substeps)
with the physical gas-spring table applied every 1 ms.
"""
import argparse
import json
import os
import re
import sys
import tempfile
import time
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
CHASSIS_MODEL = ROOT / 'tools/chassis_model'
if str(CHASSIS_MODEL) not in sys.path:
    sys.path.insert(0, str(CHASSIS_MODEL))

from mjbatch import Batch  # noqa: E402
import sim_balance as sim  # noqa: E402

try:
    import torch
    import torch.nn as nn
except ImportError as e:  # pragma: no cover
    raise SystemExit('需要 torch（使用 mjbatch venv）: ' + str(e))


def poly2_vec(c, a, b):
    """Vectorized sim_balance.p2: returns (value, d/da, d/db)."""
    a2 = a * a; a3 = a2 * a; a4 = a3 * a; a5 = a4 * a
    b2 = b * b; b3 = b2 * b; b4 = b3 * b; b5 = b4 * b
    v = (c[0] + c[1] * a + c[2] * b + c[3] * a2 + c[4] * a * b +
         c[5] * b2 + c[6] * a3 + c[7] * a2 * b + c[8] * a * b2 +
         c[9] * b3 + c[10] * a4 + c[11] * a3 * b + c[12] * a2 * b2 +
         c[13] * a * b3 + c[14] * b4 + c[15] * a5 + c[16] * a4 * b +
         c[17] * a3 * b2 + c[18] * a2 * b3 + c[19] * a * b4 + c[20] * b5)
    da = (c[1] + 2 * c[3] * a + c[4] * b + 3 * c[6] * a2 + 2 * c[7] * a * b +
          c[8] * b2 + 4 * c[10] * a3 + 3 * c[11] * a2 * b + 2 * c[12] * a * b2 +
          c[13] * b3 + 5 * c[15] * a4 + 4 * c[16] * a3 * b +
          3 * c[17] * a2 * b2 + 2 * c[18] * a * b3 + c[19] * b4)
    db = (c[2] + c[4] * a + 2 * c[5] * b + c[7] * a2 + 2 * c[8] * a * b +
          3 * c[9] * b2 + c[11] * a3 + 2 * c[12] * a2 * b +
          3 * c[13] * a * b2 + 4 * c[14] * b3 + c[16] * a4 +
          2 * c[17] * a3 * b + 3 * c[18] * a2 * b2 + 4 * c[19] * a * b3 +
          5 * c[20] * b4)
    return v, da, db


def load_lqr_tables():
    """Parse the current firmware LQR table for the RL takeover baseline."""
    root = Path(__file__).resolve().parents[3]
    path = root / 'application/chassis/model/lqr_ident_table/lqr_ident_table.c'
    text = path.read_text()

    def body(name, nested=False):
        m = re.search(rf'const\s+float\s+{name}\[[^=]*=\s*(.*?);',
                      text, re.S)
        if not m:
            raise RuntimeError('missing LQR table ' + name)
        vals = re.findall(r'[-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?f?',
                          m.group(1))
        return np.array([float(v.rstrip('f')) for v in vals], np.float64)

    grid = body('lqr_ident_grid')
    K = body('lqr_ident_K', True).reshape(len(grid), 4, 10)
    ud = body('lqr_ident_ud', True).reshape(len(grid), 4)
    trim_pitch = body('lqr_ident_trim_pitch')
    trim_swing_lr = body('lqr_ident_trim_swing_lr', True).reshape(len(grid), 2)
    return grid, K, ud, trim_pitch, trim_swing_lr


class RunningStats:
    def __init__(self, shape):
        self.mean = np.zeros(shape, np.float64)
        self.var = np.ones(shape, np.float64)
        self.count = 1e-4

    def update(self, x):
        x = np.asarray(x, np.float64)
        n = x.shape[0]
        if n == 0:
            return
        batch_mean = x.mean(axis=0)
        batch_var = x.var(axis=0)
        delta = batch_mean - self.mean
        total = self.count + n
        self.mean += delta * n / total
        m2 = self.var * self.count + batch_var * n + delta**2 * self.count * n / total
        self.var = m2 / total
        self.count = total

    def normalize(self, x, clip=10.0):
        x = np.asarray(x, np.float64)
        return np.clip((x - self.mean) / np.sqrt(self.var + 1e-8), -clip, clip).astype(np.float32)


class JumpEnv:
    """Physics: planar CAD model + gas spring before every 1 ms chunk."""
    def __init__(self, num_envs=256, seed=0, control_dt=0.01, episode_seconds=1.5,
                 target_height=0.25, randomize=True, moving=False,
                 speed_min=0.15, speed_max=0.55, speed_gain=0.0,
                 takeoff=False):
        self.num_envs = int(num_envs)
        self.control_dt = float(control_dt)
        self.episode_seconds = float(episode_seconds)
        self.target_height = float(target_height)
        self.randomize = bool(randomize)
        self.moving = bool(moving)
        self.speed_min = float(speed_min)
        self.speed_max = float(speed_max)
        self.speed_gain = float(speed_gain)
        self.takeoff = bool(takeoff)
        # 起跳阶段路径点: 轮子离地高度从 20% 到 100% 目标高度 (默认 5/10/15/20/25cm)
        self.n_waypoints = 5
        self.wp_heights = np.linspace(self.target_height / self.n_waypoints,
                                      self.target_height, self.n_waypoints)
        self.wp_count = np.zeros(self.num_envs, np.int32)
        self.wp_prev_pr = np.zeros(self.num_envs, np.float64)
        self.wp_pitch = np.full((self.num_envs, self.n_waypoints), np.nan, np.float64)
        self.target_speed = np.zeros(self.num_envs, np.float64)
        self.dt_phys = sim.PHYSICS_DT
        self.substeps = int(round(self.control_dt / self.dt_phys))
        self.max_steps = int(round(self.episode_seconds / self.control_dt))
        # 1 ms chunks so gas spring updates with qpos.
        self.chunk = max(1, int(round(0.001 / self.dt_phys)))
        self.n_chunks = max(1, self.substeps // self.chunk)

        xml_path = Path(tempfile.gettempdir()) / f'jump_mjbatch_scene_{os.getpid()}.xml'
        sim.build_xml(sim.FLOOR, xml_path=str(xml_path), with_joint_limits=True)
        self.model = mujoco.MjModel.from_xml_path(str(xml_path))
        if not np.isclose(self.model.opt.timestep, self.dt_phys, rtol=0, atol=1e-12):
            raise RuntimeError('unexpected timestep')
        self.batch = Batch(self.model, self.num_envs)
        self.qpos = self.batch.bind('qpos')
        self.qvel = self.batch.bind('qvel')
        self.ctrl = self.batch.bind('ctrl')
        self.qfrc = self.batch.bind('qfrc_applied')
        self.geom_xpos = self.batch.bind('geom_xpos')

        j = lambda name: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
        a = lambda name: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
        self.qidx = {name: int(self.model.jnt_qposadr[j(name)])
                     for name in ('base_y', 'base_z', 'base_pitch', 'base_yaw',
                                  'thigh_R', 'rocker_R1_joint', 'thigh_L',
                                  'rocker_L1_joint ', 'wheel_L', 'wheel_R')}
        self.didx = {name: int(self.model.jnt_dofadr[j(name)])
                     for name in self.qidx}
        self.aidx = {name: a(name)
                     for name in ('thigh_R_motor', 'wheel_R_motor',
                                  'rocker_R1_joint_motor', 'thigh_L_motor',
                                  'wheel_L_motor', 'rocker_L1_joint _motor')}
        self.wheel_contact_ids = list(sim.WHEEL_CONTACT_IDS)
        self.wheel_radii = np.asarray(sim.WHEEL_RADII, np.float32)
        self.base_body = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, 'base_link')
        self.gs_len, self.gs_force = sim.gas_spring_table()
        # 在线域随机化: 质量/质心/摩擦 (mjbatch expand) 与电机滞后
        self.mass_par = self.batch.expand('body_mass')
        self.ipos_par = self.batch.expand('body_ipos')
        self.inertia_par = self.batch.expand('body_inertia')
        self.friction_par = self.batch.expand('geom_friction')
        self.base_mass0 = float(self.model.body_mass[self.base_body])
        self.base_ipos0 = np.asarray(self.model.body_ipos[self.base_body], np.float64).copy()
        self.base_inertia0 = np.asarray(self.model.body_inertia[self.base_body], np.float64).copy()
        self.base_total_mass0 = float(self.model.body_mass.sum())
        self.payload_mass = np.zeros(self.num_envs, np.float64)
        self.com_offset_y = np.zeros(self.num_envs, np.float64)
        self.com_wobble_amp = np.zeros(self.num_envs, np.float64)
        self.com_wobble_freq = np.zeros(self.num_envs, np.float64)
        self.com_wobble_phase = np.zeros(self.num_envs, np.float64)
        self.motor_tau = np.full(self.num_envs, 0.005, np.float64)
        self.motor_gain = np.ones(self.num_envs, np.float64)
        self.ctrl_actual = np.zeros((self.num_envs, 6), np.float32)
        # 当前固件 LQR 表: 起跳训练接管基线 + 不同 LQR 姿态域随机化
        (self.lqr_grid, self.lqr_K, self.lqr_ud,
         self.lqr_trim_pitch, self.lqr_trim_swing_lr) = load_lqr_tables()
        self.pose_lengths = np.asarray(self.lqr_grid, np.float64)
        self.poses = [sim.pose_at_length(float(l)) for l in self.pose_lengths]
        self.stand_height = float(np.mean([p[self.qidx['base_z']] for p in self.poses]) - sim.FLOOR)
        self.len_ref = np.zeros((self.num_envs, 2), np.float64)
        self.lqr_s_ref = np.zeros(self.num_envs, np.float64)
        self.lqr_yaw_ref = np.zeros(self.num_envs, np.float64)
        self.lqr_prev_pr = np.zeros(self.num_envs, np.float64)

        self.rng = np.random.default_rng(seed)
        self.steps = np.zeros(self.num_envs, np.int32)
        self.ep_time = np.zeros(self.num_envs, np.float32)
        self.ep_return = np.zeros(self.num_envs, np.float32)
        self.ep_peak = np.zeros(self.num_envs, np.float32)
        self.z_start = np.zeros(self.num_envs, np.float32)
        self.y_start = np.zeros(self.num_envs, np.float32)
        self.prev_action = np.zeros((self.num_envs, 6), np.float32)
        self.alive = np.zeros(self.num_envs, bool)
        self.last_info = {}
        self._last_obs = np.zeros((self.num_envs, self.obs_dim), np.float32)
        self.reset(np.arange(self.num_envs))

    @property
    def obs_dim(self):
        # y, wheel_clearance, base_height, pitch, yaw, vy, vz, pitch_rate,
        # yaw_rate, leg R/L (length, length_dot, swing, swing_dot),
        # wheel rates, contacts, previous action 6, time fraction
        return 5 + 4 + 8 + 2 + 2 + 6 + 1 + 1

    def _pose_arrays(self, ids):
        n = ids.size
        # LQR 不同腿长/配平姿态下接管: 从当前固件 LQR 表的 11 个腿长点抽取
        pick = self.rng.integers(0, len(self.poses), size=n)
        q = np.stack(self.poses, axis=0)[pick].copy()
        q[:, self.qidx['base_z']] += 0.003
        if self.randomize:
            lengths = self.pose_lengths[pick]
            trim_p = np.interp(lengths, self.lqr_grid, self.lqr_trim_pitch)
            # 接管时允许 LQR 正在收敛的姿态偏差: 不同配平 pitch + 扰动
            q[:, self.qidx['base_y']] += self.rng.uniform(-0.01, 0.01, n)
            q[:, self.qidx['base_pitch']] = trim_p + self.rng.uniform(-0.02, 0.02, n)
            q[:, self.qidx['base_yaw']] += self.rng.uniform(-0.01, 0.01, n)
        return q

    def reset(self, ids):
        ids = np.asarray(ids, np.int64)
        if ids.size == 0:
            return
        self.batch.reset(ids)
        q = self._pose_arrays(ids)
        self.qpos[ids] = q
        self.qvel[ids] = 0.0
        if self.randomize:
            self.qvel[ids] = self.rng.uniform(-0.015, 0.015,
                                              (ids.size, self.model.nv))
            # LQR 接管态随机化: 俯仰/速度/偏航扰动在 LQR 可接管范围内
            self.qvel[ids, self.didx['base_y']] = self.rng.uniform(-0.04, 0.04, ids.size)
            self.qvel[ids, self.didx['base_pitch']] = self.rng.uniform(-0.06, 0.06, ids.size)
            self.qvel[ids, self.didx['base_yaw']] = self.rng.uniform(-0.02, 0.02, ids.size)
        if self.moving:
            v_cmd = self.rng.uniform(self.speed_min, self.speed_max, ids.size)
            self.target_speed[ids] = v_cmd
            # 前向 +y 滚动, 轮关节世界轴 +x: 纯滚动角速度 w=-v/R
            vy0 = v_cmd + self.rng.uniform(-0.05, 0.05, ids.size)
            self.qvel[ids, self.didx['base_y']] = vy0
            self.qvel[ids, self.didx['wheel_L']] = -vy0 / self.wheel_radii[0]
            self.qvel[ids, self.didx['wheel_R']] = -vy0 / self.wheel_radii[1]
        else:
            self.target_speed[ids] = 0.0
        self.ctrl[ids] = 0.0
        self.ctrl_actual[ids] = 0.0
        self.qfrc[ids] = 0.0
        # 载重 0~2kg + 质心偏置 2~5cm (随机方向) + 动态晃动;
        # body_ipos 用总质心偏移反推, 保持总 CoM 偏移为 2~5cm 量级.
        n = ids.size
        if self.randomize:
            m_load = self.rng.uniform(0.0, 2.0, n)
            off = self.rng.uniform(0.02, 0.05, n) * self.rng.choice([-1.0, 1.0], n)
            amp = self.rng.uniform(0.004, 0.012, n)
            freq = self.rng.uniform(0.4, 1.5, n)
            phase = self.rng.uniform(0.0, 2.0 * np.pi, n)
            self.payload_mass[ids] = m_load
            self.com_offset_y[ids] = off
            self.com_wobble_amp[ids] = amp
            self.com_wobble_freq[ids] = freq
            self.com_wobble_phase[ids] = phase
            self.motor_tau[ids] = self.rng.uniform(0.002, 0.015, n)
            self.motor_gain[ids] = self.rng.uniform(0.90, 1.10, n)
            self.friction_par[ids, :, 0] = self.rng.uniform(0.45, 1.10, (n, 1))
        else:
            self.payload_mass[ids] = 0.0
            self.com_offset_y[ids] = 0.0
            self.com_wobble_amp[ids] = 0.0
            self.com_wobble_freq[ids] = 1.0
            self.com_wobble_phase[ids] = 0.0
            self.motor_tau[ids] = 0.002
            self.motor_gain[ids] = 1.0
            self.friction_par[ids, :, 0] = 0.7
        new_base_mass = self.base_mass0 + self.payload_mass[ids]
        new_total_mass = self.base_total_mass0 + self.payload_mass[ids]
        # 总 CoM 偏移 = body 质量占比 * body_ipos 偏移
        ipos_shift = self.com_offset_y[ids] * new_total_mass / np.maximum(new_base_mass, 1e-3)
        self.mass_par[ids, self.base_body] = new_base_mass
        self.ipos_par[ids, self.base_body, 0] = self.base_ipos0[0]
        self.ipos_par[ids, self.base_body, 1] = self.base_ipos0[1] + ipos_shift
        self.ipos_par[ids, self.base_body, 2] = self.base_ipos0[2]
        self.inertia_par[ids, self.base_body, :] =             self.base_inertia0 * (new_base_mass / self.base_mass0)[:, None]
        self.batch.set_const(ids)
        self.batch.forward(ids)
        ls0 = self._leg_state(self.qpos[ids], self.qvel[ids])
        self.len_ref[ids, 0] = np.clip(ls0[0], 0.10, 0.34)  # right
        self.len_ref[ids, 1] = np.clip(ls0[4], 0.10, 0.34)  # left
        self.lqr_s_ref[ids] = self.qpos[ids, self.qidx['base_y']]
        self.lqr_yaw_ref[ids] = self.qpos[ids, self.qidx['base_yaw']]
        self.lqr_prev_pr[ids] = 0.0
        self.steps[ids] = 0
        self.ep_time[ids] = 0.0
        self.ep_return[ids] = 0.0
        self.ep_peak[ids] = 0.0
        self.z_start[ids] = self.qpos[ids, self.qidx['base_z']]
        self.y_start[ids] = self.qpos[ids, self.qidx['base_y']]
        self.prev_action[ids] = 0.0
        self.wp_count[ids] = 0
        self.wp_prev_pr[ids] = 0.0
        self.wp_pitch[ids, :] = np.nan
        self.alive[ids] = True
        self._last_obs[ids] = self._observe(ids)

    def _apply_gas_spring(self, ids):
        q = self.qpos[ids]
        aR, bR = q[:, self.qidx['thigh_R']], q[:, self.qidx['rocker_R1_joint']]
        aL, bL = q[:, self.qidx['thigh_L']], q[:, self.qidx['rocker_L1_joint ']]
        lR, dlR_da, dlR_db = poly2_vec(sim.KLR, aR, bR)
        lL, dlL_da, dlL_db = poly2_vec(sim.KLL, aL, bL)
        fR = np.interp(lR, self.gs_len, self.gs_force)
        fL = np.interp(lL, self.gs_len, self.gs_force)
        self.qfrc[ids] = 0.0
        self.qfrc[ids, self.didx['thigh_R']] = dlR_da * fR
        self.qfrc[ids, self.didx['rocker_R1_joint']] = dlR_db * fR
        self.qfrc[ids, self.didx['thigh_L']] = dlL_da * fL
        self.qfrc[ids, self.didx['rocker_L1_joint ']] = dlL_db * fL

    def _leg_state(self, q, qv):
        aR, bR = q[:, self.qidx['thigh_R']], q[:, self.qidx['rocker_R1_joint']]
        aL, bL = q[:, self.qidx['thigh_L']], q[:, self.qidx['rocker_L1_joint ']]
        lR, dlR_a, dlR_b = poly2_vec(sim.KLR, aR, bR)
        thR, dtR_a, dtR_b = poly2_vec(sim.KTR, aR, bR)
        lL, dlL_a, dlL_b = poly2_vec(sim.KLL, aL, bL)
        thL, dtL_a, dtL_b = poly2_vec(sim.KTL, aL, bL)
        vRa, vRb = qv[:, self.didx['thigh_R']], qv[:, self.didx['rocker_R1_joint']]
        vLa, vLb = qv[:, self.didx['thigh_L']], qv[:, self.didx['rocker_L1_joint ']]
        lRd = dlR_a * vRa + dlR_b * vRb
        thRd = dtR_a * vRa + dtR_b * vRb
        lLd = dlL_a * vLa + dlL_b * vLb
        thLd = dtL_a * vLa + dtL_b * vLb
        return (lR, lRd, thR, thRd, lL, lLd, thL, thLd,
                dlR_a, dlR_b, dtR_a, dtR_b, dlL_a, dlL_b, dtL_a, dtL_b)

    def _observe(self, ids):
        q = self.qpos[ids]
        qv = self.qvel[ids]
        gx = self.geom_xpos[ids]
        contact = (gx[:, self.wheel_contact_ids, 2] -
                   self.wheel_radii[None, :] - sim.FLOOR) < 0.012
        (lR, lRd, thR, thRd, lL, lLd, thL, thLd, *_rest) = self._leg_state(q, qv)
        wheel_bottom = gx[:, self.wheel_contact_ids, 2] - self.wheel_radii[None, :]
        clearance = np.min(wheel_bottom - sim.FLOOR, axis=1)
        obs = np.column_stack([
            q[:, self.qidx['base_y']] - self.y_start[ids],
            clearance,
            q[:, self.qidx['base_z']] - sim.FLOOR - self.stand_height,
            q[:, self.qidx['base_pitch']],
            q[:, self.qidx['base_yaw']],
            qv[:, self.didx['base_y']],
            qv[:, self.didx['base_z']],
            qv[:, self.didx['base_pitch']],
            qv[:, self.didx['base_yaw']],
            self.target_speed[ids].astype(np.float32),
            lR - 0.20, lRd, thR, thRd,
            lL - 0.20, lLd, thL, thLd,
            qv[:, self.didx['wheel_R']] * 0.02,
            qv[:, self.didx['wheel_L']] * 0.02,
            contact[:, 0].astype(np.float32),
            contact[:, 1].astype(np.float32),
            self.prev_action[ids],
            self.ep_time[ids] / self.episode_seconds,
        ]).astype(np.float32)
        return obs

    def _map_action(self, action, ids):
        """[F_L, F_R, M_L, M_R, T_wL, T_wR] -> actuator torques."""
        action = np.clip(action, -1.0, 1.0)
        q = self.qpos[ids]
        qv = self.qvel[ids]
        (lR, lRd, thR, thRd, lL, lLd, thL, thLd,
         dlR_a, dlR_b, dtR_a, dtR_b, dlL_a, dlL_b, dtL_a, dtL_b) = self._leg_state(q, qv)
        # ---- 当前固件 LQR + 腿长支撑作为接管前基线 ----
        s0 = q[:, self.qidx['base_y']]
        sd0 = qv[:, self.didx['base_y']]
        phi0 = q[:, self.qidx['base_yaw']]
        phid0 = qv[:, self.didx['base_yaw']]
        thb0 = q[:, self.qidx['base_pitch']]
        thbd0 = qv[:, self.didx['base_pitch']]
        lavg = np.clip(0.5 * (lL + lR), self.lqr_grid[0], self.lqr_grid[-1])
        Ki = np.empty((ids.size, 4, 10), np.float64)
        for rr in range(4):
            for cc in range(10):
                Ki[:, rr, cc] = np.interp(lavg, self.lqr_grid,
                                          self.lqr_K[:, rr, cc])
        udi = np.empty((ids.size, 4), np.float64)
        for rr in range(4):
            udi[:, rr] = np.interp(lavg, self.lqr_grid, self.lqr_ud[:, rr])
        tp = np.interp(lavg, self.lqr_grid, self.lqr_trim_pitch)
        tsw = np.empty((ids.size, 2), np.float64)
        tsw[:, 0] = np.interp(lavg, self.lqr_grid, self.lqr_trim_swing_lr[:, 0])
        tsw[:, 1] = np.interp(lavg, self.lqr_grid, self.lqr_trim_swing_lr[:, 1])
        x = np.stack([-s0, -sd0, -phi0, phid0,
                      thL, thLd, thR, thRd, thb0, thbd0], axis=1)
        xr = np.zeros_like(x)
        xr[:, 0] = -self.lqr_s_ref[ids]
        xr[:, 2] = -self.lqr_yaw_ref[ids]
        xr[:, 4] = tsw[:, 0]
        xr[:, 6] = tsw[:, 1]
        xr[:, 8] = tp
        e = x - xr
        e[:, 2] = (e[:, 2] + np.pi) % (2.0 * np.pi) - np.pi
        # yaw deadband (同固件)
        e[np.abs(e[:, 2]) < 0.02, 2] = 0.0
        e[np.abs(e[:, 3]) < 0.03, 3] = 0.0
        lim = np.array([0.30, 1.0, 0.5, 1.0, 0.5, 2.0, 0.5, 2.0, 0.5, 2.0])
        e = np.clip(e, -lim, lim)
        u_lqr = udi - np.einsum('nij,nj->ni', Ki, e)
        u_lqr[:, 0:2] = np.clip(u_lqr[:, 0:2], -3.0, 3.0)
        u_lqr[:, 2:4] = np.clip(u_lqr[:, 2:4], -12.0, 12.0)
        # 腿长支撑基线: 重力前馈 - 气弹簧 + PID(保持接管时的腿长)
        mass_tot = self.base_total_mass0 + self.payload_mass[ids]
        load_n = 0.5 * mass_tot * sim.g
        gas_R = np.interp(lR, self.gs_len, self.gs_force)
        gas_L = np.interp(lL, self.gs_len, self.gs_force)
        thw_R = thR - thb0
        thw_L = thL - thb0
        F_base_R = (load_n * np.cos(thw_R) - gas_R +
                    800.0 * (self.len_ref[ids, 0] - lR) - 40.0 * lRd)
        F_base_L = (load_n * np.cos(thw_L) - gas_L +
                    800.0 * (self.len_ref[ids, 1] - lL) - 40.0 * lLd)
        F_base_R = np.clip(F_base_R, -380.0, 380.0)
        F_base_L = np.clip(F_base_L, -380.0, 380.0)
        # 策略动作是在当前 LQR/腿长支撑基线上的残差
        F_L = F_base_L + action[:, 0] * 200.0
        F_R = F_base_R + action[:, 1] * 200.0
        M_L = u_lqr[:, 2] + action[:, 2] * 10.0
        M_R = u_lqr[:, 3] + action[:, 3] * 10.0
        tw_L = u_lqr[:, 0] + action[:, 4] * 1.5
        tw_R = u_lqr[:, 1] + action[:, 5] * 1.5
        tau = np.zeros((ids.size, 6), np.float32)
        # actuator order: thigh_R, wheel_R, rocker_R, thigh_L, wheel_L, rocker_L
        tau[:, 0] = np.clip(dlR_a * F_R + dtR_a * M_R, -30.0, 30.0)
        tau[:, 1] = np.clip(tw_R, -3.0, 3.0)
        tau[:, 2] = np.clip(dlR_b * F_R + dtR_b * M_R, -30.0, 30.0)
        tau[:, 3] = np.clip(dlL_a * F_L + dtL_a * M_L, -30.0, 30.0)
        tau[:, 4] = np.clip(tw_L, -3.0, 3.0)
        tau[:, 5] = np.clip(dlL_b * F_L + dtL_b * M_L, -30.0, 30.0)
        return tau * self.motor_gain[ids, None]

    def step(self, actions):
        ids_all = np.arange(self.num_envs)
        actions = np.asarray(actions, np.float32)
        if actions.shape != (self.num_envs, 6):
            raise ValueError('actions must have shape (N, 6)')
        ctrl_cmd = self._map_action(actions, ids_all)
        # 每个 1ms chunk: 电机一阶滞后/增益随机化 + 动态质心晃动 + 气弹簧
        chunk_dt = self.chunk * self.dt_phys
        alpha_m = np.clip(1.0 - np.exp(-chunk_dt / np.maximum(self.motor_tau, 1e-4)),
                          0.0, 1.0).astype(np.float32)[:, None]
        if self.randomize and np.any(self.com_wobble_amp > 0.0):
            wob = self.com_wobble_amp * (
                np.sin(2.0 * np.pi * self.com_wobble_freq * self.ep_time + self.com_wobble_phase)
                - np.sin(self.com_wobble_phase))
            shift = (self.com_offset_y + wob) * \
                (self.base_total_mass0 + self.payload_mass) / \
                np.maximum(self.base_mass0 + self.payload_mass, 1e-3)
            self.ipos_par[:, self.base_body, 1] = self.base_ipos0[1] + shift
            self.batch.set_const()
        for _ in range(self.n_chunks):
            self.ctrl_actual += (ctrl_cmd - self.ctrl_actual) * alpha_m
            self.ctrl[:] = self.ctrl_actual
            self._apply_gas_spring(ids_all)
            self.batch.step(nstep=self.chunk)
        self.batch.forward(ids_all)
        self.steps += 1
        self.ep_time += self.control_dt
        q = self.qpos
        qv = self.qvel
        gx = self.geom_xpos
        contact = (gx[:, self.wheel_contact_ids, 2] -
                   self.wheel_radii[None, :] - sim.FLOOR) < 0.012
        any_contact = contact.any(axis=1)
        (lR, lRd, thR, thRd, lL, lLd, thL, thLd, *_rest) = self._leg_state(q, qv)
        height = q[:, self.qidx['base_z']] - sim.FLOOR
        wheel_bottom = gx[:, self.wheel_contact_ids, 2] - self.wheel_radii[None, :]
        clearance = np.min(wheel_bottom - sim.FLOOR, axis=1)
        dz = clearance
        vy = qv[:, self.didx['base_y']]
        vz = qv[:, self.didx['base_z']]
        pitch = q[:, self.qidx['base_pitch']]
        pr = qv[:, self.didx['base_pitch']]
        dy = q[:, self.qidx['base_y']] - self.y_start
        finite = np.all(np.isfinite(q), axis=1) & np.all(np.isfinite(qv), axis=1)
        swing_abs_max = np.maximum(np.abs(thR), np.abs(thL))
        terminated = (~finite) | (np.abs(pitch) > 0.90) | \
            (np.minimum(lL, lR) < 0.075) | (np.maximum(lL, lR) > 0.350) | \
            (height < 0.160) | (np.abs(dy) > 2.5) | \
            (swing_abs_max > 0.60)
        if self.takeoff:
            # 起跳阶段 pitch 主要由奖励强约束 (路径点要求/持续惩罚),
            # 终止门放宽到真实跌倒级别, 否则初始随机探索全在几拍内终止学不动.
            terminated |= (np.abs(pitch) > 0.70)

        dz_valid = np.where((height > 0.18) & (swing_abs_max <= 0.60), dz, 0.0)
        new_peak = np.maximum(0.0, dz_valid - self.ep_peak)
        self.ep_peak = np.maximum(self.ep_peak, dz_valid)
        lmax = np.maximum(lL, lR)
        lmin = np.minimum(lL, lR)
        r_sym = -1.0 * (thL - thR)**2 - 0.05 * (thLd - thRd)**2
        r_swing = -2.0 * (thR**2 + thL**2) - 0.15 * (thRd**2 + thLd**2)
        r_len = -20.0 * (lL - lR)**2
        r_len_soft = -80.0 * np.maximum(0.0, lmax - 0.335)**2 - \
                     20.0 * np.maximum(0.0, 0.12 - lmin)**2
        r_action = -0.0015 * np.sum(actions**2, axis=1)
        r_land = -0.10 * any_contact * np.maximum(-vz, 0.0)
        r_ext = 0.25 * any_contact * np.clip(lLd + lRd, 0.0, 3.0)

        if self.takeoff:
            # 路径点: 轮子离地高度依次达到 5/10/15/20/25cm, 每个路径点要求
            # |pitch|<=~8.6deg 才计入; 奖励在该点同时看 pitch 偏差和 pitch_rate.
            wp_bonus = np.zeros(self.num_envs, np.float64)
            for wi in range(self.n_waypoints):
                newly = ((self.wp_count == wi) &
                         (dz_valid >= self.wp_heights[wi]) &
                         (np.abs(pitch) <= 0.15) & (~terminated))
                if np.any(newly):
                    p_score = np.exp(-0.5 * (pitch / 0.04) ** 2)
                    r_score = np.exp(-0.5 * (pr / 0.40) ** 2)
                    wp_bonus[newly] += 10.0 * p_score[newly] * r_score[newly]
                    self.wp_pitch[newly, wi] = pitch[newly]
                    self.wp_count[newly] += 1
            praccel = (pr - self.wp_prev_pr) / self.control_dt
            self.wp_prev_pr = pr.copy()
            # pitch 平稳: 角度偏差、角速度、角加速度三层惩罚
            r_pitch = (-8.0 * pitch**2 - 0.8 * pr**2 -
                       0.00002 * np.clip(praccel, -100.0, 100.0)**2)
            r_action_smooth = -0.02 * np.sum((actions - self.prev_action)**2, axis=1)
            r_prog = 1.5 * new_peak / max(self.target_height, 1e-3)
            r_height = 0.6 * np.clip(dz_valid / max(self.target_height, 1e-3), 0.0, 1.2)
            # 轮子离地后要收腿: 空中腿长过长扣分
            r_tuck = -6.0 * np.maximum(0.0, lmax - 0.22) * (dz_valid > 0.03)
            if self.moving:
                r_y = -0.3 * dy**2 - 0.8 * (vy - self.target_speed)**2
            else:
                r_y = -1.5 * dy**2 - 0.2 * vy**2
            success = ((self.wp_count >= self.n_waypoints) &
                       (np.abs(pitch) < 0.18) & (np.abs(pr) < 1.0) &
                       (~terminated))
            timeout = (~terminated) & (~success) & (self.steps >= self.max_steps)
            done = terminated | success | timeout
            reward = (0.3 + r_prog + r_height + r_tuck + r_ext + r_pitch + r_y +
                      r_sym + r_swing + r_len + r_len_soft + r_action +
                      r_action_smooth + r_land + wp_bonus).astype(np.float32)
            reward += np.where(success, 40.0, 0.0).astype(np.float32)
            reward += np.where(timeout, 6.0 * self.wp_count / self.n_waypoints,
                               0.0).astype(np.float32)
            reward -= np.where(terminated, 20.0, 0.0).astype(np.float32)
        else:
            timeout = (~terminated) & (self.steps >= self.max_steps)
            done = terminated | timeout
            # 小的在线高度塑形 + 生存奖励；大的峰值奖励只在完整落地/存活到
            # 时限后发放，避免"跳起来摔死"比稳定落地收益更高。
            r_peak = 4.0 * new_peak / max(self.target_height, 1e-3)
            r_height = 2.0 * np.clip(dz_valid / max(self.target_height, 1e-3), -0.2, 1.0)
            r_alive = 0.5
            r_orient = -3.0 * pitch**2 - 0.2 * pr**2
            if self.moving:
                r_y = -0.3 * dy**2 - 0.8 * (vy - self.target_speed)**2
            else:
                r_y = -1.5 * dy**2 - 0.2 * vy**2
            reward = (r_alive + r_peak + r_height + r_ext + r_orient + r_y +
                      r_sym + r_swing + r_len + r_len_soft + r_action + r_land).astype(np.float32)
            if self.moving:
                v_err_end = np.abs(vy - self.target_speed)
            else:
                v_err_end = np.abs(vy)
            stable_end = timeout & (np.abs(pitch) < 0.25) & (np.abs(vz) < 0.5) & \
                         (v_err_end < 0.5) & (height > 0.20)
            # 存活到时限才给峰值高度奖励；摔死不给且扣分。
            reward += np.where(
                timeout,
                30.0 * np.clip(self.ep_peak / max(self.target_height, 1e-3), 0.0, 1.2),
                0.0).astype(np.float32)
            reward += np.where(stable_end, 8.0, 0.0).astype(np.float32)
            reward -= np.where(terminated, 20.0, 0.0).astype(np.float32)
            success = np.zeros(self.num_envs, bool)
        self.ep_return += reward
        self.prev_action = actions.copy()
        self.alive = ~done

        info = {
            'terminated': terminated,
            'timeout': timeout,
            'peak_dz': self.ep_peak.copy(),
            'clearance': clearance.copy(),
            'height': height.copy(),
            'contact': contact.copy(),
            'leg_len': np.stack([lL, lR], 1),
            'pitch': pitch.copy(),
            'pitch_rate': pr.copy(),
            'target_speed': self.target_speed.copy(),
            'wp_count': self.wp_count.copy(),
            'success': success.copy(),
        }
        if np.any(done):
            di = np.where(done)[0]
            self.last_info = {
                'episodes': len(di),
                'return': float(np.mean(self.ep_return[di])),
                'peak_dz': float(np.mean(self.ep_peak[di])),
                'max_peak_dz': float(np.max(self.ep_peak[di])),
                'terminated': int(np.sum(terminated[di])),
                'timeout': int(np.sum(timeout[di])),
                'steps': float(np.mean(self.steps[di])),
                'term_pitch': int(np.sum(np.abs(pitch[di]) > 0.75)),
                'term_len': int(np.sum((np.minimum(lL, lR) < 0.075)[di] |
                                        (np.maximum(lL, lR) > 0.350)[di])),
                'term_height': int(np.sum((height < 0.160)[di])),
                'term_y': int(np.sum((np.abs(dy) > 2.0)[di])),
                'term_swing': int(np.sum(((np.abs(thR) > 0.55) |
                                          (np.abs(thL) > 0.55))[di])),
                'success': int(np.sum(success[di])),
                'wp_mean': float(np.mean(self.wp_count[di])),
                'wp_pitch_abs_mean': (float(np.nanmean(np.abs(self.wp_pitch[di])))
                                      if np.any(np.isfinite(self.wp_pitch[di])) else float('nan')),
            }
            self.reset(di)
        obs = self._observe(ids_all)
        self._last_obs = obs
        return obs, reward, done, info


class ActorCritic(nn.Module):
    def __init__(self, obs_dim, act_dim=6, hidden=128):
        super().__init__()
        self.critic = nn.Sequential(
            nn.Linear(obs_dim, hidden), nn.Tanh(),
            nn.Linear(hidden, hidden), nn.Tanh(),
            nn.Linear(hidden, 1))
        self.actor = nn.Sequential(
            nn.Linear(obs_dim, hidden), nn.Tanh(),
            nn.Linear(hidden, hidden), nn.Tanh(),
            nn.Linear(hidden, act_dim))
        self.log_std = nn.Parameter(torch.full((act_dim,), np.log(0.20), dtype=torch.float32))
        self.apply(self._init)
        # actor 输出接近 0, 初始策略=基础轮平衡 PD 稳定站立, 而不是大幅乱打
        nn.init.orthogonal_(self.actor[4].weight, gain=0.01)
        nn.init.zeros_(self.actor[4].bias)
        nn.init.orthogonal_(self.critic[4].weight, gain=1.0)
        nn.init.zeros_(self.critic[4].bias)

    @staticmethod
    def _init(m):
        if isinstance(m, nn.Linear):
            nn.init.orthogonal_(m.weight, gain=np.sqrt(2))
            nn.init.zeros_(m.bias)

    def forward(self, obs):
        return self.actor(obs), self.log_std.exp().expand_as(self.actor(obs)), self.critic(obs).squeeze(-1)

    def act(self, obs, deterministic=False):
        mean, std, value = self.forward(obs)
        dist = torch.distributions.Normal(mean, std)
        action = mean if deterministic else dist.sample()
        return action, dist.log_prob(action).sum(-1), value

    def evaluate(self, obs, action):
        mean, std, value = self.forward(obs)
        dist = torch.distributions.Normal(mean, std)
        return dist.log_prob(action).sum(-1), dist.entropy().sum(-1), value


def evaluate_policy(env, net, obs_norm, n_steps=150):
    obs = env._last_obs
    peaks = []
    returns = []
    alive_steps = []
    for _ in range(n_steps):
        obs_n = torch.from_numpy(obs_norm.normalize(obs))
        with torch.no_grad():
            action = net.actor(obs_n)
        obs, reward, done, info = env.step(action.numpy())
        if done.any():
            # collect terminated stats via info? we only get last env
            pass
    return {}


def train(args):
    torch.manual_seed(args.seed)
    np.random.seed(args.seed)
    rng = np.random.default_rng(args.seed)
    env = JumpEnv(num_envs=args.envs, seed=args.seed,
                  control_dt=0.01, episode_seconds=args.episode_seconds,
                  target_height=args.target_height,
                  randomize=not args.no_randomize,
                  moving=args.moving,
                  speed_min=args.speed_min, speed_max=args.speed_max,
                  speed_gain=args.speed_gain, takeoff=args.takeoff)
    obs_dim = env.obs_dim
    act_dim = 6
    net = ActorCritic(obs_dim, act_dim, hidden=args.hidden)
    opt = torch.optim.Adam(net.parameters(), lr=args.lr, eps=1e-5)
    obs_stats = RunningStats((obs_dim,))
    if args.resume:
        ckpt = torch.load(args.resume, map_location='cpu', weights_only=False)
        net.load_state_dict(ckpt['model'])
        obs_stats.mean = np.asarray(ckpt['obs_mean'], np.float64).copy()
        obs_stats.var = np.asarray(ckpt['obs_var'], np.float64).copy()
        obs_stats.count = float(ckpt.get('obs_count', 1e4))
        print(f'resumed from {args.resume}', flush=True)
    else:
        obs = env._last_obs
        # seed observation normalization from a few random/zero rollouts
        for _ in range(3):
            o, *_ = env.step(np.zeros((args.envs, act_dim), np.float32))
            obs_stats.update(o)
    obs = env._last_obs
    obs_stats.update(obs)

    total_steps = 0
    t0 = time.time()
    best_peak = -1e9
    log_file = Path(args.output) / 'train_log.jsonl'
    log_file.parent.mkdir(parents=True, exist_ok=True)
    log_f = open(log_file, 'a')
    for it in range(args.iters):
        obs_buf = np.zeros((args.horizon, args.envs, obs_dim), np.float32)
        act_buf = np.zeros((args.horizon, args.envs, act_dim), np.float32)
        logp_buf = np.zeros((args.horizon, args.envs), np.float32)
        rew_buf = np.zeros((args.horizon, args.envs), np.float32)
        done_buf = np.zeros((args.horizon, args.envs), np.float32)
        val_buf = np.zeros((args.horizon, args.envs), np.float32)
        ep_stats = []
        for t in range(args.horizon):
            obs_n = obs_stats.normalize(obs)
            with torch.no_grad():
                a_t, logp_t, val = net.act(torch.from_numpy(obs_n))
            a_np = a_t.numpy()
            obs_next, rew, done, _ = env.step(a_np)
            obs_buf[t] = obs_n
            act_buf[t] = a_np
            logp_buf[t] = logp_t.numpy()
            rew_buf[t] = rew
            done_buf[t] = done.astype(np.float32)
            val_buf[t] = val.numpy()
            if env.last_info:
                ep_stats.append(env.last_info)
            obs = obs_next
            total_steps += args.envs
        # observation normalization update on collected normalized source? update raw before normalize: we didn't store raw; approximate update on obs current
        obs_stats.update(obs)
        with torch.no_grad():
            last_val = net.critic(torch.from_numpy(obs_stats.normalize(obs))).squeeze(-1)
        adv = np.zeros_like(rew_buf)
        last_gae = np.zeros(args.envs, np.float32)
        for t in reversed(range(args.horizon)):
            next_val = last_val.numpy() if t == args.horizon - 1 else val_buf[t + 1]
            nonterminal = 1.0 - done_buf[t]
            delta = rew_buf[t] + args.gamma * next_val * nonterminal - val_buf[t]
            last_gae = delta + args.gamma * args.lam * nonterminal * last_gae
            adv[t] = last_gae
        ret = adv + val_buf
        # tensors
        b_obs = torch.from_numpy(obs_buf.reshape(-1, obs_dim))
        b_act = torch.from_numpy(act_buf.reshape(-1, act_dim))
        b_logp = torch.from_numpy(logp_buf.reshape(-1))
        b_adv = torch.from_numpy(adv.reshape(-1))
        b_ret = torch.from_numpy(ret.reshape(-1))
        b_adv = (b_adv - b_adv.mean()) / (b_adv.std() + 1e-8)
        n = b_obs.shape[0]
        mb = max(1, n // args.minibatches)
        for _ in range(args.epochs):
            perm = torch.randperm(n)
            for start in range(0, n, mb):
                idx = perm[start:start + mb]
                logp, ent, val = net.evaluate(b_obs[idx], b_act[idx])
                ratio = torch.exp(logp - b_logp[idx])
                s1 = ratio * b_adv[idx]
                s2 = torch.clamp(ratio, 1 - args.clip, 1 + args.clip) * b_adv[idx]
                policy_loss = -torch.min(s1, s2).mean()
                value_loss = 0.5 * (val - b_ret[idx]).pow(2).mean()
                loss = policy_loss + args.vf_coef * value_loss - args.ent_coef * ent.mean()
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(net.parameters(), 0.5)
                opt.step()
        # LR schedule
        lr_now = args.lr + (args.lr_end - args.lr) * min(1.0, it / max(1, args.iters))
        for g in opt.param_groups:
            g['lr'] = lr_now

        # eval stats
        if ep_stats:
            ret_mean = float(np.mean([x['return'] for x in ep_stats]))
            peak_mean = float(np.mean([x['peak_dz'] for x in ep_stats]))
            peak_max = float(np.max([x['max_peak_dz'] for x in ep_stats]))
            term_ratio = float(np.sum([x['terminated'] for x in ep_stats]) /
                               max(1, sum(x['episodes'] for x in ep_stats)))
            term_pitch = sum(x.get('term_pitch', 0) for x in ep_stats)
            term_len = sum(x.get('term_len', 0) for x in ep_stats)
            term_height = sum(x.get('term_height', 0) for x in ep_stats)
            term_y = sum(x.get('term_y', 0) for x in ep_stats)
            ep_len = float(np.mean([x['steps'] for x in ep_stats]))
            wp_mean = float(np.mean([x.get('wp_mean', 0.0) for x in ep_stats]))
            wp_success = sum(x.get('success', 0) for x in ep_stats)
            wp_pitch = float(np.nanmean([x.get('wp_pitch_abs_mean', np.nan)
                                         for x in ep_stats])) if any(
                x.get('wp_pitch_abs_mean') is not None and np.isfinite(x.get('wp_pitch_abs_mean', np.nan))
                for x in ep_stats) else float('nan')
        else:
            ret_mean = peak_mean = peak_max = term_ratio = float('nan')
            term_pitch = term_len = term_height = term_y = 0
            ep_len = 0.0
            wp_mean = 0.0
            wp_success = 0
            wp_pitch = float('nan')
        rec = {
            'iter': it, 'steps': total_steps, 'time': time.time() - t0,
            'reward': ret_mean, 'peak_dz': peak_mean, 'max_peak_dz': peak_max,
            'terminated_ratio': term_ratio, 'lr': lr_now,
            'mean_abs_action': float(np.mean(np.abs(act_buf))),
            'obs_mean_norm': float(np.mean(obs_stats.mean)),
            'wp_mean': wp_mean, 'wp_success': wp_success,
            'wp_pitch_abs_mean': wp_pitch,
        }
        log_f.write(json.dumps(rec) + '\n'); log_f.flush()
        if ep_stats:
            best_peak = max(best_peak, peak_max)
        if it % args.log_every == 0 or it == args.iters - 1:
            print(f"it {it:4d} steps {total_steps/1e6:6.2f}M time {rec['time']:6.1f}s "
                  f"rew {ret_mean:7.2f} peak {peak_max*100:5.1f}cm "
                  f"term {term_ratio:.2f} len {ep_len:4.0f} "
                  f"[p{term_pitch} l{term_len} h{term_height} y{term_y}] "
                  f"|a| {rec['mean_abs_action']:.2f} "
                  f"best {best_peak*100:5.1f}cm "
                  + (f"wp {wp_mean:.1f} ok{wp_success} p{np.degrees(wp_pitch):.1f}deg"
                     if args.takeoff else ""), flush=True)
        if it % args.save_every == 0 or it == args.iters - 1:
            args_json = {k: (str(v) if isinstance(v, Path) else v)
                         for k, v in vars(args).items()}
            ckpt = {
                'model': net.state_dict(),
                'obs_mean': obs_stats.mean,
                'obs_var': obs_stats.var,
                'obs_count': obs_stats.count,
                'args': args_json,
            }
            torch.save(ckpt, Path(args.output) / 'policy.pt')
            (Path(args.output) / 'config.json').write_text(json.dumps(args_json, indent=2))
    log_f.close()
    print('done; saved', Path(args.output) / 'policy.pt')


def smoke(args):
    env = JumpEnv(num_envs=min(args.envs, 8), seed=args.seed,
                  target_height=args.target_height,
                  randomize=not args.no_randomize,
                  moving=args.moving,
                  speed_min=args.speed_min, speed_max=args.speed_max,
                  speed_gain=args.speed_gain, takeoff=args.takeoff)
    obs = env._last_obs
    print('obs_dim', env.obs_dim, 'act_dim', 6, 'contact', env.last_info)
    a = np.zeros((env.num_envs, 6), np.float32)
    for k in range(5):
        obs, r, d, info = env.step(a)
        print(k, 'reward', float(r.mean()), 'done', int(d.sum()),
              'clearance', float(info['clearance'].mean()),
              'height', float(info['height'].mean()),
              'speed', float(info['target_speed'].mean()),
              'contact', info['contact'].mean(0))
    print('smoke ok')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--iters', type=int, default=300)
    ap.add_argument('--envs', type=int, default=256)
    ap.add_argument('--horizon', type=int, default=32)
    ap.add_argument('--seed', type=int, default=2026)
    ap.add_argument('--episode-seconds', type=float, default=1.5)
    ap.add_argument('--target-height', type=float, default=0.25)
    ap.add_argument('--moving', action='store_true', help='带前向速度起跳训练')
    ap.add_argument('--takeoff', action='store_true', help='起跳阶段路径点+姿态平稳训练')
    ap.add_argument('--speed-min', type=float, default=0.15)
    ap.add_argument('--speed-max', type=float, default=0.55)
    ap.add_argument('--speed-gain', type=float, default=0.0)
    ap.add_argument('--no-randomize', action='store_true')
    ap.add_argument('--resume', type=Path, default=None, help='从已有 policy.pt 继续训练')
    ap.add_argument('--lr', type=float, default=1e-3)
    ap.add_argument('--lr-end', type=float, default=3e-4)
    ap.add_argument('--gamma', type=float, default=0.99)
    ap.add_argument('--lam', type=float, default=0.95)
    ap.add_argument('--clip', type=float, default=0.2)
    ap.add_argument('--epochs', type=int, default=4)
    ap.add_argument('--minibatches', type=int, default=4)
    ap.add_argument('--ent-coef', type=float, default=0.003)
    ap.add_argument('--vf-coef', type=float, default=0.5)
    ap.add_argument('--hidden', type=int, default=128)
    ap.add_argument('--output', type=Path, default=Path('runs/jump_mjbatch'))
    ap.add_argument('--log-every', type=int, default=1)
    ap.add_argument('--save-every', type=int, default=10)
    ap.add_argument('--smoke', action='store_true')
    args = ap.parse_args()
    if args.smoke:
        smoke(args)
    else:
        train(args)


if __name__ == '__main__':
    main()
