"""Gymnasium environment for phase-2 balancing on the current wheel-leg MJCF.

Actions replace the LQR wheel and virtual-hip moments. A conventional leg-length
support loop holds each leg near 190 mm so a policy can first learn balancing.
This is a training scaffold over the planar CAD model, not a full firmware twin.
"""
from pathlib import Path
import tempfile

import gymnasium as gym
from gymnasium import spaces
import mujoco
import numpy as np

from sim_balance import (CONTROL_DT, PHYSICS_DT, PHYSICS_SUBSTEPS, FLOOR,
                         Q_STAND, WHEEL_CONTACT_IDS, WHEEL_RADII,
                         build_xml, ik, close, state as model_state,
                         jq as source_qpos)
from output_host import FirmwareLegLength, FirmwareOutput


class WheelLegBalanceEnv(gym.Env):
    """Balance in place, initialized around the 178–200 mm phase-2 posture.

    Observation order:
      position, body speed, yaw, yaw rate,
      left swing/rate, right swing/rate, pitch/pitch rate,
      left length error/rate, right length error/rate,
      left/right wheel surface speed, left/right floor contact flags.

    Action order is `[wheel_left, wheel_right, hip_left, hip_right]`, normalized
    to [-1, 1]. In default residual_lqr mode, this adds ±1.5 N·m wheel and ±6
    N·m virtual hip corrections to compiled HEAD C-LQR output. In direct mode,
    it replaces LQR and maps to ±3/±12 N·m. The action is held for `frame_skip`
    1 ms control ticks; each tick integrates ten 0.1 ms MuJoCo steps.
    """
    metadata = {'render_modes': []}

    def __init__(self, target_leg_length=0.190, frame_skip=10,
                 episode_seconds=10.0, randomize_reset=True,
                 control_mode='residual_lqr'):
        super().__init__()
        if not 0.178 <= target_leg_length <= 0.200:
            raise ValueError('target_leg_length must be in the phase-2 range [0.178, 0.200] m')
        if frame_skip < 1 or episode_seconds <= 0:
            raise ValueError('frame_skip and episode_seconds must be positive')
        if control_mode not in ('residual_lqr', 'direct'):
            raise ValueError("control_mode must be 'residual_lqr' or 'direct'")
        self.target_leg_length = float(target_leg_length)
        self.frame_skip = int(frame_skip)
        self.episode_seconds = float(episode_seconds)
        self.randomize_reset = bool(randomize_reset)
        self.control_mode = control_mode
        self.action_space = spaces.Box(-1.0, 1.0, shape=(4,), dtype=np.float32)
        # The generous finite bounds keep SB3's checker happy while accepting
        # every in-domain state and the documented reset randomization.
        self.observation_space = spaces.Box(-10.0, 10.0, shape=(18,), dtype=np.float32)

        self._scene_dir = tempfile.TemporaryDirectory(prefix='wheelleg_rl_scene_')
        scene_path = Path(self._scene_dir.name) / 'phase2.xml'
        build_xml(FLOOR, xml_path=str(scene_path), with_joint_limits=True)
        self.model = mujoco.MjModel.from_xml_path(str(scene_path))
        if not np.isclose(self.model.opt.timestep, PHYSICS_DT, rtol=0.0, atol=1e-12):
            raise RuntimeError('unexpected MuJoCo physical timestep')
        self.data = mujoco.MjData(self.model)

        self._qadr = {}
        self._dadr = {}
        for name in ('base_y', 'base_z', 'base_pitch', 'base_yaw',
                     'thigh_R', 'rocker_R1_joint', 'thigh_L', 'rocker_L1_joint ',
                     'wheel_L', 'wheel_R'):
            joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if joint_id < 0:
                raise RuntimeError(f'MJCF is missing required joint: {name!r}')
            self._qadr[name] = int(self.model.jnt_qposadr[joint_id])
            self._dadr[name] = int(self.model.jnt_dofadr[joint_id])
        self._act = {
            name: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            for name in ('thigh_R_motor', 'rocker_R1_joint_motor',
                         'thigh_L_motor', 'rocker_L1_joint _motor',
                         'wheel_L_motor', 'wheel_R_motor')
        }
        if any(value < 0 for value in self._act.values()):
            raise RuntimeError('MJCF actuator names do not match the checked model')
        self._floor_geom = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_GEOM, 'floor')
        self._wheel_bodies = [mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, name) for name in ('wheel_L', 'wheel_R')]
        self._wheel_geoms = [int(index) for index in WHEEL_CONTACT_IDS]
        self._wheel_radius = list(map(float, WHEEL_RADII))
        self._leg_control = FirmwareLegLength()
        self._output = FirmwareOutput()
        self._tick = 0
        self._elapsed = 0.0
        self._last_action = np.zeros(4, dtype=np.float32)
        self._last_torque = np.zeros(4, dtype=np.float32)
        self._last_baseline_torque = np.zeros(4, dtype=np.float32)
        self._last_residual_torque = np.zeros(4, dtype=np.float32)
        self._last_leg_force = np.zeros(2, dtype=np.float32)
        self._last_contacts = np.zeros(2, dtype=np.float32)

    def _set_reset_pose(self):
        # Clear MuJoCo warm-start, actuator, and solver state between episodes.
        mujoco.mj_resetData(self.model, self.data)
        q = Q_STAND.copy()
        rng = self.np_random
        if self.randomize_reset:
            lengths = rng.uniform(0.178, 0.200, size=2)
            swings = rng.uniform(-0.035, 0.035, size=2)
            pitch = float(rng.uniform(-0.045, 0.045))
            position = float(rng.uniform(-0.03, 0.03))
        else:
            lengths = np.array([self.target_leg_length] * 2)
            swings = np.zeros(2)
            pitch = position = 0.0
        seed_right = (q[source_qpos('thigh_R')], q[source_qpos('rocker_R1_joint')])
        seed_left = (q[source_qpos('thigh_L')], q[source_qpos('rocker_L1_joint ')])
        q[source_qpos('thigh_R')], q[source_qpos('rocker_R1_joint')] = ik(
            'R', float(lengths[1]), float(swings[1]), seed_right)
        q[source_qpos('thigh_L')], q[source_qpos('rocker_L1_joint ')] = ik(
            'L', float(lengths[0]), float(swings[0]), seed_left)
        q = close(q)
        q[self._qadr['base_y']] = position
        q[self._qadr['base_pitch']] = pitch
        q[self._qadr['base_yaw']] = 0.0
        self.data.qpos[:] = q
        self.data.qvel[:] = 0.0
        mujoco.mj_forward(self.model, self.data)
        wheel_bottom = min(float(self.data.geom_xpos[index, 2] - radius)
                           for index, radius in zip(self._wheel_geoms, self._wheel_radius))
        self.data.qpos[self._qadr['base_z']] += (FLOOR - 0.001) - wheel_bottom
        mujoco.mj_forward(self.model, self.data)

    def _contact_flags(self):
        contact = np.zeros(2, dtype=np.float32)
        for index in range(self.data.ncon):
            pair = self.data.contact[index]
            if self._floor_geom not in (pair.geom1, pair.geom2):
                continue
            other = pair.geom2 if pair.geom1 == self._floor_geom else pair.geom1
            body = int(self.model.geom_bodyid[other])
            for side, wheel_body in enumerate(self._wheel_bodies):
                if body == wheel_body:
                    contact[side] = 1.0
        return contact

    def _apply_action(self, action):
        st = model_state(self.data)
        if self._tick % 2 == 0:
            self._last_leg_force[:] = self._leg_control.command(
                self.model, self.data, [self.target_leg_length] * 2,
                st['th_b'], dt=0.002)

        if self.control_mode == 'residual_lqr':
            swing_ref = [-0.0085 - 0.0106 * self.target_leg_length] * 2
            baseline = np.asarray(self._lqr.command(
                st, self._position_reference, 0.0, swing_ref,
                integral_enabled=False, speed_err_limit=1.0), dtype=np.float64)
            residual = np.asarray(action, dtype=np.float64) * np.array(
                [1.5, 1.5, 6.0, 6.0])
            command = baseline + residual
        else:
            baseline = np.zeros(4, dtype=np.float64)
            residual = np.asarray(action, dtype=np.float64) * np.array(
                [3.0, 3.0, 12.0, 12.0])
            command = residual
        command[:2] = np.clip(command[:2], -3.0, 3.0)
        command[2:] = np.clip(command[2:], -12.0, 12.0)
        self._output.apply(self.model, self.data, self._last_leg_force, command)
        self._last_torque[:] = command
        self._last_baseline_torque[:] = baseline
        self._last_residual_torque[:] = residual

    def _observation(self):
        st = model_state(self.data)
        wheel_l = self.data.qvel[self._dadr['wheel_L']] * self._wheel_radius[1]
        wheel_r = self.data.qvel[self._dadr['wheel_R']] * self._wheel_radius[0]
        return np.asarray([
            st['s'], st['s_d'], st['phi'], st['phi_d'],
            st['thL'], st['thLd'], st['thR'], st['thRd'],
            st['th_b'], st['pr'],
            st['lL'] - self.target_leg_length, st['lLd'],
            st['lR'] - self.target_leg_length, st['lRd'],
            wheel_l, wheel_r,
            self._last_contacts[0], self._last_contacts[1],
        ], dtype=np.float32)

    def _termination(self, st):
        if not np.all(np.isfinite([st['s'], st['s_d'], st['th_b'], st['pr'],
                                   st['thL'], st['thR'], st['lL'], st['lR']])):
            return True, 'nonfinite_state'
        if abs(st['th_b']) > 0.60:
            return True, 'pitch_limit'
        if max(abs(st['thL']), abs(st['thR'])) > 0.75:
            return True, 'swing_limit'
        if min(st['lL'], st['lR']) < 0.125 or max(st['lL'], st['lR']) > 0.325:
            return True, 'leg_length_limit'
        if abs(st['s']) > 2.0:
            return True, 'position_limit'
        if self.data.qpos[self._qadr['base_z']] < FLOOR + 0.10:
            return True, 'base_contact'
        return False, ''

    def step(self, action):
        action = np.asarray(action, dtype=np.float32)
        if action.shape != (4,) or not np.all(np.isfinite(action)):
            raise ValueError('action must be a finite vector with shape (4,)')
        action = np.clip(action, -1.0, 1.0)
        self._last_action = action.copy()
        for _ in range(self.frame_skip):
            self._apply_action(action)
            for _ in range(PHYSICS_SUBSTEPS):
                mujoco.mj_step(self.model, self.data)
            self._tick += 1
        self._elapsed += self.frame_skip * CONTROL_DT
        self._last_contacts = self._contact_flags()
        st = model_state(self.data)
        observation = self._observation()
        terminated, reason = self._termination(st)
        pitch_cost = 3.0 * st['th_b']**2 + 0.20 * st['pr']**2
        swing_cost = 0.80 * (st['thL']**2 + st['thR']**2) + \
            0.08 * (st['thLd']**2 + st['thRd']**2)
        travel_cost = 1.2 * st['s_d']**2 + 0.25 * st['s']**2
        height_cost = 8.0 * ((st['lL'] - self.target_leg_length)**2 +
                             (st['lR'] - self.target_leg_length)**2)
        action_cost = 0.02 * float(np.dot(action, action))
        reward_terms = {'survival': 1.0, 'pitch': -pitch_cost, 'swing': -swing_cost,
                        'travel': -travel_cost, 'leg_height': -height_cost,
                        'action': -action_cost}
        reward = float(sum(reward_terms.values()))
        if terminated:
            reward -= 5.0
        truncated = bool(not terminated and self._elapsed >= self.episode_seconds)
        info = {
            'termination_reason': reason,
            'elapsed_seconds': self._elapsed,
            'leg_lengths_m': (float(st['lL']), float(st['lR'])),
            'contact_flags': self._last_contacts.copy(),
            'applied_torques_Nm': self._last_torque.copy(),
            'baseline_lqr_torques_Nm': self._last_baseline_torque.copy(),
            'policy_residual_torques_Nm': self._last_residual_torque.copy(),
            'control_mode': self.control_mode,
            'leg_support_forces_N': self._last_leg_force.copy(),
            'reward_terms': reward_terms,
            'physics_timestep_s': PHYSICS_DT,
            'control_timestep_s': self.frame_skip * CONTROL_DT,
        }
        return observation, reward, terminated, truncated, info

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self._set_reset_pose()
        self._tick = 0
        self._elapsed = 0.0
        self._last_action[:] = 0.0
        self._last_torque[:] = 0.0
        self._last_baseline_torque[:] = 0.0
        self._last_residual_torque[:] = 0.0
        self._last_leg_force[:] = 0.0
        self._leg_control = FirmwareLegLength()
        self._last_contacts = self._contact_flags()
        self._position_reference = float(model_state(self.data)['s'])
        if self.control_mode == 'residual_lqr':
            from balance_host import FirmwareBalance
            self._lqr = FirmwareBalance()
        st = model_state(self.data)
        return self._observation(), {
            'elapsed_seconds': 0.0,
            'leg_lengths_m': (float(st['lL']), float(st['lR'])),
            'contact_flags': self._last_contacts.copy(),
            'physics_timestep_s': PHYSICS_DT,
            'control_timestep_s': self.frame_skip * CONTROL_DT,
        }

    def close(self):
        self._scene_dir.cleanup()
