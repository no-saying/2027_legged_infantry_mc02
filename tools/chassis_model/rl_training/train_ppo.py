#!/usr/bin/env python3
"""Baseline Stable-Baselines3 PPO runner; this does not claim a tuned policy."""
import argparse
from pathlib import Path

from stable_baselines3 import PPO
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.monitor import Monitor

from rl_training import WheelLegBalanceEnv


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timesteps', type=int, default=2_000_000)
    parser.add_argument('--envs', type=int, default=1)
    parser.add_argument('--seed', type=int, default=2026)
    parser.add_argument('--output', type=Path, default=Path('runs/ppo_phase2'))
    parser.add_argument('--control-mode', choices=('residual_lqr', 'direct'),
                        default='residual_lqr')
    parser.add_argument('--tensorboard', action='store_true',
                        help='enable TensorBoard logging (requires tensorboard package)')
    args = parser.parse_args()
    if args.timesteps <= 0 or args.envs <= 0:
        parser.error('--timesteps and --envs must be positive')
    args.output.mkdir(parents=True, exist_ok=True)
    env = make_vec_env(
        lambda: Monitor(WheelLegBalanceEnv(control_mode=args.control_mode)),
        n_envs=args.envs, seed=args.seed)
    try:
        model = PPO('MlpPolicy', env, verbose=1, seed=args.seed,
                    tensorboard_log=(str(args.output/'tensorboard')
                                     if args.tensorboard else None),
                    n_steps=1024, batch_size=256, learning_rate=3e-4,
                    gamma=0.99, gae_lambda=0.95, ent_coef=0.0,
                    device='auto')
        model.learn(total_timesteps=args.timesteps, progress_bar=False)
        model.save(str(args.output/'ppo_phase2'))
    finally:
        env.close()


if __name__ == '__main__':
    main()
