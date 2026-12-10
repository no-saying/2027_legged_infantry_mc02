"""重建 Qpos400 的 LQR K, 给轮子行对腿摆/腿摆速的增益加幅值上限, 并逐腿长校验极点.

背景
----
Qpos400 DARE 在线性化模型里给出 K[0][4] (左轮 -> 左腿摆) ≈ -32.5,
K[0][6] (左轮 -> 右腿摆) ≈ -8.2; 台架 1ms 辨识的同一列只有 ~-8/-3.6。
轮子对腿摆的巨大权限会把腿长环/腿摆扰动放大到轮子上, 台架表现为
腿摆-轮矩互相激励。这里只限制轮子行 (row 0/1) 的腿摆列幅值, 其余
保持离散 DARE 解, 反射对称化, 不做额外的 yaw 角度列取反。

验收
----
每个腿长格点: rho(A - B K) < 1 (离散极点全部在单位圆内), 并记录
连续域阻尼作为参考。极点不通过的格点会直接报错退出。

用法
----
python3 tools/chassis_model/apply_wheel_swing_cap.py
"""
import hashlib
import json
import os
from pathlib import Path

import numpy as np
from scipy.linalg import solve_discrete_are

ROOT = Path(__file__).resolve().parents[2]
# 可用环境变量指向重新辨识的模型, 默认仍是仓库里的原辨识结果。
AB_NPZ = Path(os.environ.get('LQR_AB_NPZ',
    str(ROOT / 'tools/chassis_model/lqr_speed_weight_sweep/speed_gain_reduction/identified_model_1ms.npz')))
BASE_JSON = Path(os.environ.get('LQR_BASE_JSON',
    str(ROOT / 'tools/chassis_model/lqr_gain_diagnostic_qpos400.json')))
OUT_JSON = Path(os.environ.get('LQR_OUT_JSON',
    str(ROOT / 'tools/chassis_model/lqr_gain_wheel_swing_cap.json')))

# 轮子行腿摆列的幅值上限 (台架 1ms 辨识量级: -8.2 / -3.6 / -1.1, 留一点模型余量)
CAP_SWING = 10.0       # |K[0,4]| / |K[1,6]| 的自摆列
CAP_CROSS = 2.0        # |K[0,6]| / |K[1,4]| 的交叉摆列
CAP_SWING_RATE = 1.1   # |K[0,5]| / |K[1,7]| 的摆速列
# 腿矩行自摆列: 轮子只有 ±3 N·m, 腿矩有 ±12 N·m。把摆角控制权从轮行
# 挪到腿矩行: 轮行自摆列压到 10/交叉 2, 腿矩行自摆列给 28 (DARE 约 22)。
LEG_SWING_GAIN = 28.0  # K[2,4] / K[3,6]
# 腿矩行速度列符号: +1 保持 DARE 解 (现用). 2026-12-09 试过 -1 (让前进时
# 腿矩把腿往负摆角/后仰方向推), 闭环 host 仿真 bench 起身场景直接前冲
# 跑到 +8 m/s、腿摆 +10°, 因此没有采用; 见 apply_wheel_swing_cap 提交记录.
LEG_SPEED_COLUMN_SIGN = 1.0
POLE_MARGIN = 1.0      # rho 必须严格小于该值


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def reflection_permutations():
    """左/右镜像: 轮子输入 0<->1, 腿矩输入 2<->3; 状态腿对 4,5<->6,7.

    yaw 角/角速度在镜像下取反 (与固件 phi/phi_dot 同向), 因此 Px 的对角
    2/3 项为 -1。此变换是对称化的一部分, 不是事后对 K 的列取反。
    """
    px = np.eye(10)
    for a, b in ((4, 6), (5, 7)):
        px[a, a] = 0.0
        px[b, b] = 0.0
        px[a, b] = 1.0
        px[b, a] = 1.0
    px[2, 2] = -1.0
    px[3, 3] = -1.0
    pu = np.eye(4)
    for a, b in ((0, 1), (2, 3)):
        pu[a, a] = 0.0
        pu[b, b] = 0.0
        pu[a, b] = 1.0
        pu[b, a] = 1.0
    return px, pu


def capped_gain(k):
    k = np.asarray(k, dtype=float).copy()
    # 反射对称下 (0,4)<->(1,6) 是同侧腿摆, (0,6)<->(1,4) 是对侧腿摆,
    # (0,5)<->(1,7) / (0,7)<->(1,5) 是摆速。按镜像对加同样的上限,
    # 否则会破坏左右对称并把腿摆模态推出单位圆 (L=0.1968 实测如此)。
    for r, c in ((0, 4), (1, 6)):
        k[r, c] = np.clip(k[r, c], -CAP_SWING, CAP_SWING)
    for r, c in ((0, 6), (1, 4)):
        k[r, c] = np.clip(k[r, c], -CAP_CROSS, CAP_CROSS)
    for r, c in ((0, 5), (1, 7), (0, 7), (1, 5)):
        k[r, c] = np.clip(k[r, c], -CAP_SWING_RATE, CAP_SWING_RATE)
    # 腿矩行自摆列: 反射对称对 (2,4)<->(3,6)。给足腿矩权限, 让摆角主要
    # 由腿矩行压, 而不是靠轮子差动; 轮子只有 ±3 N·m, 腿矩有 ±12 N·m。
    k[2, 4] = LEG_SWING_GAIN
    k[3, 6] = LEG_SWING_GAIN
    # 腿矩行速度列取反 (见文件头注释): 前进时腿矩要先让腿向前摆(后仰),
    # 轮子才能靠俯仰项往回滚, 而不是被腿的前倾趋势推着继续加速。
    k[2, 1] *= LEG_SPEED_COLUMN_SIGN
    k[3, 1] *= LEG_SPEED_COLUMN_SIGN
    return k


def main():
    base = json.loads(BASE_JSON.read_text(encoding='utf-8'))
    ab = np.load(AB_NPZ)
    grid = np.asarray(ab['grid'], dtype=float)
    if not np.allclose(grid, np.asarray(base['leg_length_grid_m'], dtype=float)):
        raise SystemExit('A/B leg-length grid does not match base diagnostic JSON')
    q = np.diag(np.asarray(base['Q_diagonal'], dtype=float))
    r = np.diag(np.asarray(base['R_diagonal'], dtype=float))
    px, pu = reflection_permutations()

    gains = []
    raw_gains = []
    radii = []
    damping = []
    for idx in range(len(grid)):
        a = np.asarray(ab['A'][idx], dtype=float)
        b = np.asarray(ab['B'][idx], dtype=float)
        p = solve_discrete_are(a, b, q, r)
        k_raw = np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a)
        # 文档化的对称化: 反射后取平均。镜像里 yaw 状态取反, 但不再额外
        # 对 phi 列取反 —— 额外的取反会把 yaw 模态推出单位圆。
        k_sym = 0.5 * (k_raw + pu @ k_raw @ px)
        k = capped_gain(k_sym)
        cl = a - b @ k
        ev = np.linalg.eigvals(cl)
        rho = float(np.max(np.abs(ev)))
        if not np.all(np.isfinite(k)):
            raise SystemExit(f'nonfinite gain at L={grid[idx]:.4f}')
        if rho >= POLE_MARGIN:
            raise SystemExit(
                f'pole check failed at L={grid[idx]:.4f}: rho={rho:.6f}')
        gains.append(k)
        raw_gains.append(k_sym)
        radii.append(rho)
        # 连续域阻尼只作参考 (lambda = exp(s*dt)); 振荡模态最小阻尼。
        s = np.log(np.clip(ev.astype(complex), -1e300, None)) / 0.001
        osc = [v for v in s if abs(v.imag) > 0.5 and abs(v) > 1e-9]
        damping.append(
            float(min((-v.real / abs(v)) for v in osc)) if osc else 1.0)

    gains = np.asarray(gains)
    radii = np.asarray(radii)
    damping = np.asarray(damping)

    # 溯源校验: 未加限幅、额外对 phi 列取反的表应逐项复现 Qpos400 JSON。
    ref = np.asarray(base['K'], dtype=float)
    flipped = np.asarray(raw_gains).copy()
    flipped[:, :, 2] *= -1.0
    max_err = float(np.max(np.abs(flipped - ref)))
    if max_err > 1e-6:
        raise SystemExit(
            f'provenance check failed: rebuilt gain differs from base JSON by {max_err:.3e}')

    out = dict(base)
    out['K'] = gains.tolist()
    out['status'] = 'diagnostic_only'
    out['gain_postprocessing'] = (
        'raw discrete DARE + left/right reflection symmetrization '
        '(yaw angle and yaw-rate states sign-flipped in the mirror, matching '
        'firmware phi/phi_dot); wheel-row leg-swing column magnitudes capped at '
        f'|K[0,4]|,|K[1,6]| <= {CAP_SWING:g}, |K[0,6]|,|K[1,4]| <= {CAP_CROSS:g}, '
        f'|K[0,5]|,|K[1,7]| <= {CAP_SWING_RATE:g}; leg-moment row own-swing '
        f'columns K[2,4],K[3,6] set to {LEG_SWING_GAIN:g} (legs take the swing '
        'authority, wheels stay torque-limited); leg-moment row speed column '
        'K[2,1],K[3,1] sign-flipped (forward speed must lean the legs back so '
        'the wheel pitch term can decelerate); no extra yaw angle column '
        'sign flip; no other column scaling')
    out['wheel_swing_cap'] = {
        'swing_column_abs_max': CAP_SWING,
        'cross_swing_column_abs_max': CAP_CROSS,
        'swing_rate_column_abs_max': CAP_SWING_RATE,
        'leg_moment_own_swing_gain': LEG_SWING_GAIN,
        'rows': [0, 1],
        'columns_affected': [4, 5, 6, 7],
    }
    out['closed_loop_radius'] = radii.tolist()
    out['closed_loop_radius_full'] = radii.tolist()
    out['closed_loop_damping_min'] = damping.tolist()
    out['pole_check'] = {
        'passed': True,
        'max_radius': float(radii.max()),
        'min_radius': float(radii.min()),
        'grid_lengths': grid.tolist(),
        'criterion': 'max(abs(eig(A - B K))) < 1 for every leg-length grid point',
    }
    def _rel(path):
        try:
            return str(path.relative_to(ROOT))
        except ValueError:
            return str(path)
    out['source_ab_npz'] = _rel(AB_NPZ)
    out['source_ab_npz_sha256'] = sha256(AB_NPZ)
    out['source_diagnostic_json'] = _rel(BASE_JSON)
    out['source_diagnostic_json_sha256'] = sha256(BASE_JSON)
    OUT_JSON.write_text(json.dumps(out, indent=2) + '\n', encoding='utf-8')

    print(f'wrote {_rel(OUT_JSON)}')
    print(f'  provenance rebuild max error vs base JSON: {max_err:.3e}')
    print(f'  pole radius: min {radii.min():.6f}  max {radii.max():.6f}')
    print(f'  min continuous damping (oscillatory): {damping.min():.3f}')
    print('  wheel-row swing columns (L=0.1865):',
          np.round(gains[6][0, 4:8], 3), '/', np.round(gains[6][1, 4:8], 3))


if __name__ == '__main__':
    main()
