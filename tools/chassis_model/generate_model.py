#!/usr/bin/env python3
"""Generate application/chassis/model/model_generated/model_generated.h from the MuJoCo model.

Inputs:
  - MJCF: /home/yeht/ZZU_LEG_CODE/model/mjcf/urdf总装_mujoco.xml
  - PDF:  《串联腿机器人建模与控制开源文档》第 3~8 节

The script:
  1. solves the five-bar closures and sweeps the leg workspace;
  2. computes leg composite mass/CoM/pitch inertia vs virtual leg length l;
  3. fits poly3 for l_b(l), l_w(l), I_leg(l) (PDF 7.1);
  4. assembles A_orig / B_u / B_x / B_offset (PDF 40-60), the 10-state
     A_L/B_L and static feedforward U_d (PDF 36, 63);
  5. solves a discrete LQR for a 2-D leg-length grid (PDF 5, 13.15);
  6. writes a C header with constants, poly3 coefficients and K tables.

The MJCF mass and inertias are uniformly scaled to --target-mass-kg (default 16.1 kg,
the measured complete-robot mass); geometry and center-of-mass positions are unchanged.

Run:
  python3 tools/chassis_model/generate_model.py
"""
import argparse
import json
import os
import struct
from pathlib import Path

import numpy as np
import mujoco
from scipy.linalg import expm, solve_discrete_are
from scipy.optimize import least_squares

ROOT = Path(__file__).resolve().parents[2]
PACKAGED_MJCF = Path(__file__).resolve().parent/'assets'/'model'/'mjcf'/'urdf总装_mujoco.xml'
DEFAULT_MJCF = Path(os.environ.get('ZZU_MODEL_ROOT',
    str(PACKAGED_MJCF.parent.parent if PACKAGED_MJCF.is_file() else
        Path('/home/yeht/ZZU_LEG_CODE/model'))))/'mjcf'/'urdf总装_mujoco.xml'

ACTIVE = ('thigh_R', 'rocker_R1_joint', 'thigh_L', 'rocker_L1_joint ')
PASSIVE = ('knee_R', 'coupler_R1_join', 'rocker_R2_joint', 'coupler_R2_joint',
           'knee_L', 'coupler_L1_joint', 'rocker_L2_joint', 'coupler_L2_joint')
WHEELS = ('wheel_R', 'wheel_L')
# Current generator convention labels MJCF R (+X) as RIGHT and L (-X) as LEFT.
# STL filenames have the opposite suffix; do not use them to select a model group.
# q_active is ordered as the R pair then the L pair. Physical side correspondence
# is not independently established by this convention or by model self-tests.
MJCF_SIDE = {'RIGHT': 'R', 'LEFT': 'L'}
LEG_BODIES = {'RIGHT': [2, 3, 5, 6, 7, 8], 'LEFT': [9, 10, 12, 13, 14, 15]}

# LQR weights (TODO: tune on hardware). State order:
# [s, s_dot, phi, phi_dot, th_l, th_l_dot, th_r, th_r_dot, th_b, th_b_dot]
LQR_Q = np.diag([100.0, 10.0, 100.0, 10.0, 500.0, 20.0, 500.0, 20.0, 2000.0, 100.0])
# 输入顺序 [Twl, Twr, Tbl, Tbr]; 腿矩 R 放大到 10, 让 LQR 少用腿矩平衡俯仰、
# 俯仰主要由轮子承担, 否则腿大幅摆动、轮子力矩拉满(曾损坏减速箱)。
LQR_R = np.diag([0.5, 0.5, 10.0, 10.0])
LQR_PERIOD_S = 0.001


def qmat(quat):
    mat = np.empty(9)
    mujoco.mju_quat2Mat(mat, np.asarray(quat, dtype=np.float64))
    return mat.reshape(3, 3)


def body_inertia_world(model, data, body):
    """body_iquat orients principal inertia axes, never the body's COM vector."""
    rotation = data.xmat[body].reshape(3, 3) @ qmat(model.body_iquat[body])
    return rotation @ np.diag(model.body_inertia[body]) @ rotation.T


def build_kinematics(model, data):
    jid = lambda name: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    active = np.array([jid(n) for n in ACTIVE])
    passive = np.array([jid(n) for n in PASSIVE])
    wheels = np.array([jid(n) for n in WHEELS])
    aq = model.jnt_qposadr[active]
    pq = model.jnt_qposadr[passive]
    bodies = np.stack([model.eq_obj1id, model.eq_obj2id], axis=1).ravel()
    anchors = model.eq_data[:, :6].reshape(8, 3)

    def forward(q):
        data.qpos[:] = q
        mujoco.mj_kinematics(model, data)

    def closure(q):
        forward(q)
        points = data.xpos[bodies] + np.einsum(
            'nij,nj->ni', data.xmat[bodies].reshape(-1, 3, 3), anchors)
        return (points[::2] - points[1::2]).ravel()

    def close(coords, seed):
        q = np.zeros(model.nq)
        q[aq] = coords

        def residual(value):
            q[pq] = value
            return closure(q)

        sol = least_squares(residual, seed, xtol=1e-13, ftol=1e-13,
                            gtol=1e-13, max_nfev=150)
        q[pq] = sol.x
        assert np.max(np.abs(closure(q))) < 1e-7
        return q

    return active, passive, wheels, aq, pq, forward, close


def leg_stats(model, data, q, physical_side):
    mjcf_side = MJCF_SIDE[physical_side]
    # Use the generator's side-label-to-MJCF map above, independently of STL names.
    hip_joint = 'thigh_L' if mjcf_side == 'L' else 'thigh_R'
    wheel_joint = 'wheel_L' if mjcf_side == 'L' else 'wheel_R'
    jid = lambda name: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    data.qpos[:] = q
    mujoco.mj_kinematics(model, data)
    hip = data.xanchor[jid(hip_joint)].copy()
    wheel = data.xanchor[jid(wheel_joint)].copy()
    ids = np.array(LEG_BODIES[physical_side])
    mass = model.body_mass[ids].sum()
    com = np.zeros(3)
    for body in ids:
        rot = data.xmat[body].reshape(3, 3)
        com += model.body_mass[body] * (data.xpos[body] + rot @ model.body_ipos[body])
    com /= mass
    inertia_x = 0.0
    for body in ids:
        rot = data.xmat[body].reshape(3, 3)
        inertia_world = body_inertia_world(model, data, body)
        offset = data.xpos[body] + rot @ model.body_ipos[body] - com
        inertia_x += inertia_world[0, 0] + model.body_mass[body] * (
            offset[1] ** 2 + offset[2] ** 2)
    delta = wheel - hip  # CAD: X lateral, Y forward, Z up
    length = np.hypot(delta[1], delta[2])
    # PDF 8.1: theta>0 = 腿向后摆 / 髋关节相对轮心前移
    swing = np.arctan2(-delta[1], -delta[2])
    com_from_hip = com - hip
    com_from_wheel = com - wheel
    lb = np.hypot(com_from_hip[1], com_from_hip[2])
    lw = np.hypot(com_from_wheel[1], com_from_wheel[2])
    q_front = float(data.qpos[model.jnt_qposadr[jid(hip_joint)]])
    q_rear = float(data.qpos[model.jnt_qposadr[jid('rocker_L1_joint ' if mjcf_side == 'L' else 'rocker_R1_joint')]])
    return dict(l=float(length), theta=float(swing), lb=float(lb),
                lw=float(lw), ileg=float(inertia_x), front=q_front, rear=q_rear,
                side=physical_side, com=com, hip=hip, wheel=wheel)


def stl_radius(path):
    raw = path.read_bytes()
    count = struct.unpack('<I', raw[80:84])[0]
    tris = np.frombuffer(raw[84:84 + count * 50], dtype=np.uint8).reshape(count, 50)
    verts = np.frombuffer(tris[:, 12:48].tobytes(), dtype='<f4').reshape(-1, 3)
    return float(np.max(np.hypot(verts[:, 0], verts[:, 1])))


def fit_poly3(x, y):
    descending = np.polyfit(np.asarray(x), np.asarray(y), 3)
    error = np.max(np.abs(np.polyval(descending, x) - y))
    return descending[::-1], float(error)


def fit_poly3_robust(x, y, threshold=1.0e-3, iterations=4):
    """poly3 拟合 + 迭代剔除装配分支离群点 (折叠段 IK 可能落到另一组膝解,
    lb 会跳 ~7 mm)。阈值单位与 y 相同。"""
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    mask = np.ones(len(x), dtype=bool)
    for _ in range(iterations):
        descending = np.polyfit(x[mask], y[mask], 3)
        residual = np.polyval(descending, x) - y
        new_mask = np.abs(residual) < threshold
        if new_mask.sum() < 20 or np.array_equal(new_mask, mask):
            break
        mask = new_mask
    error = np.max(np.abs(np.polyval(descending, x[mask]) - y[mask]))
    return descending[::-1], float(error), int(mask.sum())


def design2d(a, b):
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    return np.stack([np.ones_like(a), a, b, a * a, a * b, b * b,
                     a ** 3, a * a * b, a * b * b, b ** 3,
                     a ** 4, a ** 3 * b, a * a * b * b, a * b ** 3, b ** 4,
                     a ** 5, a ** 4 * b, a ** 3 * b * b, a * a * b ** 3,
                     a * b ** 4, b ** 5], axis=1)


def fit_poly2d(a, b, value, weights=None):
    A = design2d(a, b)
    value = np.asarray(value, dtype=float)
    if weights is None:
        coeff, *_ = np.linalg.lstsq(A, value, rcond=None)
    else:
        w = np.sqrt(np.asarray(weights, dtype=float))
        coeff, *_ = np.linalg.lstsq(A * w[:, None], value * w, rcond=None)
    error = np.max(np.abs(A @ coeff - value))
    return coeff, float(error)


def model_matrices(p, l_l, l_r):
    """Lagrangian model eq. (40)-(63). p is the parameter dict."""
    m_b, i_b, i_zz = p['m_body'], p['i_body_pitch'], p['i_body_yaw']
    m_w, i_w = p['m_wheel'], p['i_wheel_axis']
    m_ll, m_lr = p['m_leg_l'], p['m_leg_r']
    i_ll, i_lr = p['i_leg_l'], p['i_leg_r']
    l_c, phi_c = p['l_c'], p['phi_c']
    r_w, r_l = p['r_wheel'], p['r_half_track']

    def sigma(l, lb, lw):
        ratio = (lb * lb + l * l - lw * lw) / (2.0 * lb * l)
        return float(np.sqrt(max(0.0, 1.0 - ratio * ratio)))

    sl = sigma(l_l, p['lb_l'], p['lw_l'])
    sr = sigma(l_r, p['lb_r'], p['lw_r'])
    lb_l, lw_l = p['lb_l'], p['lw_l']
    lb_r, lw_r = p['lb_r'], p['lw_r']

    # ---- A_orig: 对称质量矩阵 M = ∂²T/∂Θ̇² (拉格朗日直接推导) ----
    # Θ = [θ_wl, θ_wr, θ_ll, θ_lr, θ_b]; 行/列严格对称 (质量矩阵性质)。
    # 注意: PDF 式(40)-(53) 的行序错位 (第3/4/5行是前进/俯仰/偏航),
    # 腿摆方程整个缺失; 这里用动能直接推导, 修正该 bug。
    cp = np.cos(phi_c)
    a = np.zeros((5, 5))
    a[0, 0] = (r_w ** 2 * m_b / 4.0 + r_w ** 2 * m_ll + r_w ** 2 * m_w + i_w
               + r_w ** 2 * i_zz / (4.0 * r_l ** 2))
    a[0, 1] = r_w ** 2 * (r_l ** 2 * m_b - i_zz) / (4.0 * r_l ** 2)
    a[0, 2] = r_w * (r_l ** 2 * (l_l ** 2 * m_b
                                 + 2.0 * m_ll * (-lb_l ** 2 + l_l ** 2 + lw_l ** 2))
                     + i_zz * l_l ** 2) / (4.0 * r_l ** 2 * l_l)
    a[0, 3] = r_w * l_r * (r_l ** 2 * m_b - i_zz) / (4.0 * r_l ** 2)
    a[0, 4] = r_w * l_c * m_b * cp / 2.0
    a[1, 1] = (r_w ** 2 * m_b / 4.0 + r_w ** 2 * m_lr + r_w ** 2 * m_w + i_w
               + r_w ** 2 * i_zz / (4.0 * r_l ** 2))
    a[1, 2] = r_w * l_l * (r_l ** 2 * m_b - i_zz) / (4.0 * r_l ** 2)
    a[1, 3] = r_w * (r_l ** 2 * (l_r ** 2 * m_b
                                 + 2.0 * m_lr * (-lb_r ** 2 + l_r ** 2 + lw_r ** 2))
                     + i_zz * l_r ** 2) / (4.0 * r_l ** 2 * l_r)
    a[1, 4] = r_w * l_c * m_b * cp / 2.0
    a[2, 2] = (i_ll + lb_l ** 2 * m_ll * sl ** 2 + l_l ** 2 * m_b / 4.0
               + m_ll * (-lb_l ** 2 + l_l ** 2 + lw_l ** 2) ** 2 / (4.0 * l_l ** 2)
               + i_zz * l_l ** 2 / (4.0 * r_l ** 2))
    a[2, 3] = l_l * l_r * (r_l ** 2 * m_b - i_zz) / (4.0 * r_l ** 2)
    a[2, 4] = l_c * l_l * m_b * cp / 2.0
    a[3, 3] = (i_lr + lb_r ** 2 * m_lr * sr ** 2 + l_r ** 2 * m_b / 4.0
               + m_lr * (-lb_r ** 2 + l_r ** 2 + lw_r ** 2) ** 2 / (4.0 * l_r ** 2)
               + i_zz * l_r ** 2 / (4.0 * r_l ** 2))
    a[3, 4] = l_c * l_r * m_b * cp / 2.0
    a[4, 4] = i_b + l_c ** 2 * m_b
    for i in range(5):
        for j in range(i + 1, 5):
            a[j, i] = a[i, j]

    # ---- B_u: 执行器广义力 ----
    # Twl: +θ_wl -θ_ll ; Twr: +θ_wr -θ_lr ; Tbl: +θ_ll -θ_b ; Tbr: +θ_lr -θ_b
    b_u = np.zeros((5, 4))
    b_u[0, 0] = 1.0
    b_u[1, 1] = 1.0
    b_u[2, 0] = -1.0
    b_u[2, 2] = 1.0
    b_u[3, 1] = -1.0
    b_u[3, 3] = 1.0
    b_u[4, 2] = -1.0
    b_u[4, 3] = -1.0

    # ---- B_x: 重力刚度 (列 = [θ_ll, θ_lr, θ_b]) ----
    b_x = np.zeros((5, 3))
    b_x[2, 0] = 9.81 * (l_l ** 2 * (m_b + m_lr)
                        + m_ll * (-lb_l ** 2 + lw_l ** 2)) / (2.0 * l_l)
    b_x[3, 1] = 9.81 * (l_r ** 2 * (m_b + m_ll)
                        + m_lr * (-lb_r ** 2 + lw_r ** 2)) / (2.0 * l_r)
    b_x[4, 2] = 9.81 * l_c * m_b * cp

    # ---- B_offset: 重力常数 (腿行直接承载腿自重矩, 原 PDF 错塞进轮子行) ----
    b_offset = np.zeros(5)
    b_offset[2] = -9.81 * lb_l * m_ll * sl
    b_offset[3] = -9.81 * lb_r * m_lr * sr
    b_offset[4] = 9.81 * l_c * m_b * np.sin(phi_c)

    t_acc = np.zeros((5, 5))
    t_acc[0, 0] = r_w / 2.0
    t_acc[0, 1] = r_w / 2.0
    t_acc[1, 0] = -r_w / (2 * r_l)
    t_acc[1, 1] = r_w / (2 * r_l)
    t_acc[1, 2] = -l_l / (2 * r_l)
    t_acc[1, 3] = l_r / (2 * r_l)
    t_acc[2, 2] = 1.0
    t_acc[3, 3] = 1.0
    t_acc[4, 4] = 1.0

    m = t_acc @ np.linalg.inv(a)
    b_acc = m @ b_u
    a_stiff = m @ b_x

    a10 = np.zeros((10, 10))
    b10 = np.zeros((10, 4))
    for row in (0, 2, 4, 6, 8):
        a10[row, row + 1] = 1.0
    for row, acc_row in ((1, 0), (3, 1), (5, 2), (7, 3), (9, 4)):
        a10[row, [4, 6, 8]] = a_stiff[acc_row]
        b10[row, :] = b_acc[acc_row]
    u_d = np.linalg.lstsq(b_u, -b_offset, rcond=None)[0]
    return a10, b10, u_d, a, b_u, b_x, b_offset


def lqr_gain(a10, b10, l=0.2):
    cont = np.zeros((14, 14))
    cont[:10, :10] = a10
    cont[:10, 10:] = b10
    zoh = expm(LQR_PERIOD_S * cont)
    ad, bd = zoh[:10, :10], zoh[:10, 10:]
    q = LQR_Q.copy()
    r = LQR_R.copy()
    if l < 0.140:
        # 短腿段单独权重: 实车短腿交付后俯仰 -8°、摆角散到 25°、单向漂.
        # 轮矩更便宜、俯仰/摆角/位置权重加大.
        r[0, 0] = r[1, 1] = 0.15
        q[8, 8] = 4000.0
        q[4, 4] = q[6, 6] = 1200.0
        q[0, 0] = 200.0
    p = solve_discrete_are(ad, bd, q, r)
    k = np.linalg.solve(r + bd.T @ p @ bd, bd.T @ p @ ad)
    radius = float(np.max(np.abs(np.linalg.eigvals(ad - bd @ k))))
    return k, radius


def carray(values, fmt='.9g'):
    if isinstance(values, (list, tuple, np.ndarray)):
        return '{' + ', '.join(carray(v, fmt) for v in values) + '}'
    return format(float(values), fmt)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mjcf', type=Path, default=DEFAULT_MJCF)
    parser.add_argument('--out', type=Path,
                        default=ROOT / 'application/chassis/model/model_generated/model_generated.h')
    parser.add_argument('--lmin', type=float, default=0.100)
    parser.add_argument('--lmax', type=float, default=0.330)
    parser.add_argument('--grid', type=int, default=9)
    parser.add_argument('--kin-tol', type=float, default=5.0e-4,
                        help='运动学 2D 拟合允许的最大误差 (m/rad); 0.34 m 末端可放宽到 ~1.5e-3')
    parser.add_argument('--target-mass-kg', type=float, default=16.1,
                        help='scale MJCF masses/inertias to the measured robot total mass')
    args = parser.parse_args()

    model = mujoco.MjModel.from_xml_path(str(args.mjcf))
    data = mujoco.MjData(model)
    mjcf_mass = float(model.body_mass.sum())
    if not np.isfinite(args.target_mass_kg) or args.target_mass_kg <= 0.0:
        raise ValueError('--target-mass-kg must be a positive finite value')
    mass_scale = args.target_mass_kg / mjcf_mass
    active, passive, wheels, aq, pq, forward, close = build_kinematics(model, data)

    q0 = close(np.zeros(4), np.zeros(8))
    jid = lambda name: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    wheel_axis = model.jnt_axis[jid('wheel_R')]
    wheel_rot = qmat(model.body_iquat[4])
    wheel_inertia_axis = float(wheel_axis @ wheel_rot @ np.diag(model.body_inertia[4])
                               @ wheel_rot.T @ wheel_axis) * mass_scale

    # ---- targeted sampling over the real operating range -------------------
    # 两组主动关节零位不对称, 分别对生成器标作右侧(MJCF R)和左侧(MJCF L)
    # 的关节组反解/拟合, 不做镜像假设。R/L 指 body/joint, 不是 STL 文件名；
    # 该标签不构成实车物理侧别的独立验证。
    q_cal = close(np.array([3.83288538, 2.28721236, -2.45030296, 2.24642859]),
                  np.zeros(8))
    active_pair = {'RIGHT': (0, 1), 'LEFT': (2, 3)}
    state = {
        'RIGHT': dict(v=np.array([3.83288538, 2.28721236]), p=q_cal[pq].copy()),
        'LEFT':  dict(v=np.array([-2.45030296, 2.24642859]), p=q_cal[pq].copy()),
    }
    samples = {'RIGHT': [], 'LEFT': []}

    def eval_leg(side, v, passive_seed):
        i, j = active_pair[side]
        active = np.zeros(4)
        active[i], active[j] = v[0], v[1]
        q = close(active, passive_seed)
        return q, leg_stats(model, data, q, side)

    def solve_target(side, target_l, target_theta):
        st0 = state[side]
        def residual(v):
            _, st = eval_leg(side, v, st0['p'])
            return np.array([st['l'] - target_l, st['theta'] - target_theta])

        try:
            sol = least_squares(residual, st0['v'], xtol=1e-10, ftol=1e-10,
                                gtol=1e-10, max_nfev=60)
            q, st = eval_leg(side, sol.x, st0['p'])
        except (AssertionError, ValueError, RuntimeError):
            return None
        if (sol.success and abs(st['l'] - target_l) < 2e-4
                and abs(st['theta'] - target_theta) < 2e-3):
            st0['v'] = sol.x.copy()
            st0['p'] = q[pq].copy()
            return st
        return None

    for side in ('RIGHT', 'LEFT'):
        for target_l in np.linspace(args.lmax, args.lmin, 10):
            for target_theta in np.linspace(-1.2, 1.2, 9):
                st = solve_target(side, target_l, target_theta)
                if st is not None:
                    samples[side].append(st)
        for target_theta in (-np.pi / 2, 0.0, np.pi / 2):
            st = solve_target(side, args.lmax, target_theta)
            if st is not None:
                samples[side].append(st)

    for side in ('RIGHT', 'LEFT'):
        if len(samples[side]) < 20:
            raise RuntimeError(f'targeted sampling failed for {side}')
    # CoM 距离 lb/lw 只应是 l 的函数。lmax 处的 ±90° 翻身极值姿态可能落到
    # 另一组装配分支 (lb 突变 ~7 mm), 会把 poly3 全局拟合带偏; 这里限制在
    # 正常工作摆角内取样本。运动学拟合仍使用全部样本。
    used = [s for s in samples['RIGHT'] + samples['LEFT']
            if abs(s['theta']) <= 1.2]
    l_used = np.array([s['l'] for s in used])

    kin = {}
    l_mid = 0.5 * (args.lmin + args.lmax)
    for side, key in (('RIGHT', 'right'), ('LEFT', 'left')):
        arr = samples[side]
        # 0.33~0.34 m 是新增的末端延伸段, 采样点少且接近机构奇异; 降权,
        # 保证 0.10~0.33 的正常工作区精度不被拉低。
        w = [1.0 if s['l'] <= 0.330 else 0.25 for s in arr]
        kin[f'l_{key}'], kin[f'err_l_{key}'] = fit_poly2d(
            [s['front'] for s in arr], [s['rear'] for s in arr],
            [s['l'] for s in arr], w)
        kin[f'theta_{key}'], kin[f'err_theta_{key}'] = fit_poly2d(
            [s['front'] for s in arr], [s['rear'] for s in arr],
            [s['theta'] for s in arr], w)
        if kin[f'err_l_{key}'] > args.kin_tol or kin[f'err_theta_{key}'] > args.kin_tol:
            raise RuntimeError(
                f'{side}: kinematic fit exceeds tolerance '
                f'(length={kin[f"err_l_{key}"]:.3g} m, '
                f'theta={kin[f"err_theta_{key}"]:.3g} rad)')
        nominal = min(arr, key=lambda s: abs(s['l'] - l_mid) + 5.0 * abs(s['theta']))
        kin[f'front_nom_{key}'] = float(nominal['front'])
        kin[f'rear_nom_{key}'] = float(nominal['rear'])
        kin[f'l_nom_{key}'] = float(nominal['l'])
        kin[f'theta_nom_{key}'] = float(nominal['theta'])
        A = design2d([s['front'] for s in arr], [s['rear'] for s in arr])
        l_arr = np.array([s['l'] for s in arr])
        inner = l_arr <= 0.330
        for name in ('l', 'theta'):
            res = np.abs(A @ kin[f'{name}_{key}']
                         - np.array([s[name] for s in arr]))
            print(f'{side}: kin {name} err inner={res[inner].max():.2e} '
                  f'ext={res[~inner].max() if (~inner).any() else 0:.2e}')
        print(f'{side}: kin max err l={kin[f"err_l_{key}"]:.2e} '
              f'theta={kin[f"err_theta_{key}"]:.2e}')

    poly_lb, err_lb, n_lb = fit_poly3_robust(l_used, [s['lb'] for s in used])
    poly_lw, err_lw, n_lw = fit_poly3_robust(l_used, [s['lw'] for s in used])
    poly_ileg, err_ileg, n_ileg = fit_poly3_robust(
        l_used, [s['ileg'] * mass_scale for s in used])
    print(f'poly3 used lb/lw/ileg: {n_lb}/{n_lw}/{n_ileg} of {len(used)} samples')

    def eval_poly(c, l):
        return c[0] + c[1] * l + c[2] * l * l + c[3] * l ** 3

    m_leg = float(model.body_mass[LEG_BODIES['LEFT']].sum()) * mass_scale
    m_leg_r = float(model.body_mass[LEG_BODIES['RIGHT']].sum()) * mass_scale
    base_mass = float(model.body_mass[1]) * mass_scale
    forward(q0)
    base_inertia = body_inertia_world(model, data, 1) * mass_scale
    # COM is body_ipos transformed by the BODY pose (xmat), not body_iquat.
    base_com_world = data.xipos[1] - data.xpos[1]
    com_x = float(base_com_world[1])  # CAD forward +Y
    com_z = float(base_com_world[2])  # CAD up +Z; COM can be below hip
    l_c = float(np.hypot(com_x, com_z))
    phi_c = float(np.arctan2(com_x, com_z))
    r_wheel = stl_radius(Path(args.mjcf).parent.parent / 'meshes' / 'wheel_R.STL')
    forward(close(np.zeros(4), np.zeros(8)))
    wheel_centers = data.xanchor[wheels]
    r_half_track = float(abs(wheel_centers[1][0] - wheel_centers[0][0]) / 2.0)

    # leg-length grid and LQR tables (symmetric legs; TODO: 2-D grid)
    grid = np.linspace(args.lmin, args.lmax, args.grid)
    gains = []
    uds = []
    radii = []
    for l in grid:
        params = dict(
            m_body=base_mass, i_body_pitch=float(base_inertia[0, 0]),
            i_body_yaw=float(base_inertia[2, 2]),
            m_wheel=float(model.body_mass[4]) * mass_scale,
            i_wheel_axis=wheel_inertia_axis, m_leg_l=m_leg, m_leg_r=m_leg_r,
            i_leg_l=eval_poly(poly_ileg, l), i_leg_r=eval_poly(poly_ileg, l),
            l_c=l_c, phi_c=phi_c, r_wheel=r_wheel, r_half_track=r_half_track,
            lb_l=eval_poly(poly_lb, l), lw_l=eval_poly(poly_lw, l),
            lb_r=eval_poly(poly_lb, l), lw_r=eval_poly(poly_lw, l))
        a10, b10, ud, *_ = model_matrices(params, l, l)
        k, radius = lqr_gain(a10, b10, l)
        gains.append(k)
        uds.append(ud)
        radii.append(radius)
    if max(radii) >= 1.0:
        raise RuntimeError(f'LQR unstable, max radius {max(radii)}')
    gains = np.array(gains)
    uds = np.array(uds)

    summary = dict(
        mjcf=str(args.mjcf), samples=len(used),
        coordinate_convention='CAD +Y forward, +Z up, +X right; body_iquat is inertia only',
        body_com_relative_to_hip_world_m=base_com_world.tolist(),
        body_inertia_world_kg_m2=base_inertia.tolist(),
        gain_validation='analytical diagnostic only; requires firmware-basis nonlinear validation',
        mjcf_mass_total=mjcf_mass, target_mass_total=float(args.target_mass_kg),
        mass_scale=float(mass_scale),
        l_range=[float(l_used.min()), float(l_used.max())],
        poly3_max_error=dict(lb=err_lb, lw=err_lw, ileg=err_ileg),
        kin2d_max_error=dict(
            right=[kin['err_l_right'], kin['err_theta_right']],
            left=[kin['err_l_left'], kin['err_theta_left']]),
        kin_nominal=dict(
            right=[kin['front_nom_right'], kin['rear_nom_right'],
                   kin['l_nom_right'], kin['theta_nom_right']],
            left=[kin['front_nom_left'], kin['rear_nom_left'],
                  kin['l_nom_left'], kin['theta_nom_left']]),
        m_body=base_mass, m_wheel=float(model.body_mass[4]) * mass_scale, m_leg=m_leg,
        i_body_pitch=float(base_inertia[0, 0]), i_body_yaw=float(base_inertia[2, 2]),
        i_wheel_axis=wheel_inertia_axis, l_c=l_c, phi_c=phi_c,
        r_wheel=r_wheel, r_half_track=r_half_track,
        lqr_radius_max=float(max(radii)), grid=list(grid),
        k_max=float(np.max(np.abs(gains))))
    summary_path = Path(args.out).with_suffix('.json')
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + '\n')

    header = [
        '/* Generated by tools/chassis_model/generate_model.py. Do not edit. */',
        '#ifndef MODEL_GENERATED_H',
        '#define MODEL_GENERATED_H',
        '',
        f'/* source: {args.mjcf} */',
        f'#define MODEL_LEG_GRID_N {args.grid}',
        f'#define MODEL_LQR_PERIOD_S {LQR_PERIOD_S:.9g}f',
        f'#define MODEL_MASS_SCALE {mass_scale:.9g}f',
        '',
        '/* body / wheel / leg parameters (SI) */',
        f'#define MODEL_M_BODY {base_mass:.9g}f',
        f'#define MODEL_I_BODY_PITCH {float(base_inertia[0, 0]):.9g}f',
        f'#define MODEL_I_BODY_YAW {float(base_inertia[2, 2]):.9g}f',
        f'#define MODEL_M_WHEEL {float(model.body_mass[4]) * mass_scale:.9g}f',
        f'#define MODEL_I_WHEEL_AXIS {wheel_inertia_axis:.9g}f',
        f'#define MODEL_M_LEG_L {m_leg:.9g}f',
        f'#define MODEL_M_LEG_R {m_leg_r:.9g}f',
        f'#define MODEL_L_C {l_c:.9g}f',
        f'#define MODEL_PHI_C {phi_c:.9g}f',
        f'#define MODEL_R_WHEEL {r_wheel:.9g}f',
        f'#define MODEL_R_HALF_TRACK {r_half_track:.9g}f',
        '',
        '/* poly3: value = c0 + c1*l + c2*l^2 + c3*l^3 */',
        '/* forward kinematics: l,theta = poly2d(front,rear), per physical side */',
        'extern const float model_kin_l_right[21];',
        'extern const float model_kin_theta_right[21];',
        'extern const float model_kin_l_left[21];',
        'extern const float model_kin_theta_left[21];',
        f'#define MODEL_KIN_FRONT_NOM_RIGHT {kin["front_nom_right"]:.9g}f',
        f'#define MODEL_KIN_REAR_NOM_RIGHT {kin["rear_nom_right"]:.9g}f',
        f'#define MODEL_KIN_L_NOM_RIGHT {kin["l_nom_right"]:.9g}f',
        f'#define MODEL_KIN_THETA_NOM_RIGHT {kin["theta_nom_right"]:.9g}f',
        f'#define MODEL_KIN_FRONT_NOM_LEFT {kin["front_nom_left"]:.9g}f',
        f'#define MODEL_KIN_REAR_NOM_LEFT {kin["rear_nom_left"]:.9g}f',
        f'#define MODEL_KIN_L_NOM_LEFT {kin["l_nom_left"]:.9g}f',
        f'#define MODEL_KIN_THETA_NOM_LEFT {kin["theta_nom_left"]:.9g}f',
        '',
        'extern const float model_poly3_lb[4];',
        'extern const float model_poly3_lw[4];',
        'extern const float model_poly3_ileg[4];',
        '',
        'extern const float model_leg_grid[MODEL_LEG_GRID_N];',
        'extern const float model_ud[MODEL_LEG_GRID_N][4];',
        'extern const float model_lqr_K[MODEL_LEG_GRID_N][4][10];',
        '',
        '#endif /* MODEL_GENERATED_H */',
        '']
    source = [
        '/* Generated by tools/chassis_model/generate_model.py. Do not edit. */',
        '#include "model_generated.h"',
        '',
        'const float model_kin_l_right[21] = ' + carray(kin['l_right']) + ';',
        'const float model_kin_theta_right[21] = ' + carray(kin['theta_right']) + ';',
        'const float model_kin_l_left[21] = ' + carray(kin['l_left']) + ';',
        'const float model_kin_theta_left[21] = ' + carray(kin['theta_left']) + ';',
        '',
        'const float model_poly3_lb[4] = ' + carray(poly_lb) + ';',
        'const float model_poly3_lw[4] = ' + carray(poly_lw) + ';',
        'const float model_poly3_ileg[4] = ' + carray(poly_ileg) + ';',
        '',
        'const float model_leg_grid[MODEL_LEG_GRID_N] = ' + carray(grid) + ';',
        'const float model_ud[MODEL_LEG_GRID_N][4] = ' + carray(uds) + ';',
        'const float model_lqr_K[MODEL_LEG_GRID_N][4][10] = ' + carray(gains) + ';',
        '']
    Path(args.out).write_text('\n'.join(header))
    Path(args.out).with_suffix('.c').write_text('\n'.join(source))
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
