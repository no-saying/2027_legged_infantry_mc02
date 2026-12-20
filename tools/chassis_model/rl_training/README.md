# Wheel-leg RL training environment

This package exposes the current phase-2 balance plant through Gymnasium and a
minimal Stable-Baselines3 PPO runner. It does not train, export, or flash a
controller by itself.

## Scope and control interface

Each episode begins in a randomized, near-upright, double-wheel-grounded pose
with both legs between 178 and 200 mm. A conventional axial leg-support loop
holds a 190 mm target. By default the policy learns a residual around the
compiled current C-LQR output, preserving its balance feedback while PPO learns
corrections. `--control-mode direct` trains wheel and hip torques from scratch.
Stand-up, phase transitions, contact admission, roll, and real motor or CAN
delay are outside this initial training task.

The policy action is a four-element vector in `[-1, 1]`:

| Index | Command | Physical range |
|---:|---|---:|
| 0, 1 | Left/right wheel correction (residual) or torque (direct) | ±1.5 / ±3 N·m |
| 2, 3 | Left/right virtual hip correction (residual) or moment (direct) | ±6 / ±12 N·m |

The action is held for 10 control ticks by default (10 ms). Each 1 ms tick
advances ten 0.1 ms MuJoCo physics steps. The 18 observations are position,
body speed, yaw/rate, both leg swing angles/rates, pitch/rate, both leg-length
errors/rates, wheel surface speeds, and wheel contact flags. The reward favors
upright balance near zero speed and position while maintaining leg height; its
individual terms are returned in `info['reward_terms']` for inspection.

The episode uses the current CAD-derived planar model and the current HEAD LQR
table is left untouched. Residual mode calls the compiled LQR from the current
source table; direct mode bypasses it. This is a research plant and starter
reward, not a hardware-safe controller or a validated model of the full robot.

## Install and smoke-test

The tested source environment used Python 3.10.12, MuJoCo 3.12.0, NumPy 2.2.6,
SciPy 1.15.3, Gymnasium 1.3.0, and Stable-Baselines3 2.9.0. Install in a fresh
virtual environment from the repository root. A host C compiler (`cc`) is also
needed because residual mode compiles the current C balance controller for the
host:

```bash
python3 -m venv .venv
. .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r tools/chassis_model/rl_training/requirements-rl.txt
PYTHONPATH=tools/chassis_model python tools/chassis_model/rl_training/smoke_test.py
```

To test the direct torque mode instead, add
`--control-mode direct` to the smoke-test or trainer command.

For GPU training, install the PyTorch build appropriate for the host before or
alongside Stable-Baselines3. The trainer uses `device='auto'`.

## Train and inspect a policy

```bash
PYTHONPATH=tools/chassis_model python tools/chassis_model/rl_training/train_ppo.py \
  --timesteps 2000000 --envs 1 --seed 2026 --control-mode residual_lqr \
  --output runs/ppo_phase2
```

The output checkpoint is `runs/ppo_phase2/ppo_phase2.zip`; episode monitoring is
written beside it. Add `--tensorboard` and install `tensorboard` if you want
TensorBoard logs. Before longer runs, inspect reset states, action saturations,
episode termination reasons, reward terms, and multiple random seeds. Increasing
`--envs` uses independent MuJoCo model/data instances in a single-process vector
environment.

The package is relocatable: it uses the bundled
`tools/chassis_model/assets/model/` MJCF and meshes. To deliberately use another
model tree, set `ZZU_MODEL_ROOT` to a directory containing `mjcf/` and `meshes/`.


## Jump training with mjbatch

`jump_mjbatch.py` 使用 mjbatch 并行 MuJoCo + PPO 训练主动跳跃（虚拟腿力/摆矩 + 轮矩残差）：
- 动作：`[F_L, F_R, M_L, M_R, T_wL, T_wR]`，叠加在基础轮平衡 PD 上；
- 已包含气弹簧表、随机初态、落地/超时判据和 0~2kg 将来可扩展域随机化入口；
- 运行（使用 mjbatch venv）：

```bash
PY=/data/ZZU_LEG_CODE/log/history/simulation_project/MJCF/.venv-mjbatch/bin/python
PYTHONPATH=tools/chassis_model $PY tools/chassis_model/rl_training/jump_mjbatch.py \
  --iters 800 --envs 256 --horizon 32 --output runs/jump_mjbatch
```
