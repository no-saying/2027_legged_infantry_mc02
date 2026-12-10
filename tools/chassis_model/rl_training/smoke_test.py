#!/usr/bin/env python3
"""Check the Gymnasium API, model assets, and a short rollout."""
import argparse

import numpy as np
from gymnasium.utils.env_checker import check_env

from rl_training import WheelLegBalanceEnv


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--steps', type=int, default=20)
    parser.add_argument('--control-mode', choices=('residual_lqr', 'direct'),
                        default='residual_lqr')
    args = parser.parse_args()
    env = WheelLegBalanceEnv(randomize_reset=False, control_mode=args.control_mode)
    try:
        check_env(env, skip_render_check=True)
        observation, info = env.reset(seed=2026)
        total = 0.0
        for _ in range(args.steps):
            observation, reward, terminated, truncated, info = env.step(
                np.zeros(env.action_space.shape, dtype=np.float32))
            total += reward
            if terminated or truncated:
                observation, info = env.reset()
        print({'observation_shape': observation.shape,
               'action_shape': env.action_space.shape,
               'smoke_steps': args.steps,
               'cumulative_reward': total,
               'last_leg_lengths_m': info['leg_lengths_m'],
               'last_contacts': info['contact_flags'].tolist()})
    finally:
        env.close()


if __name__ == '__main__':
    main()
