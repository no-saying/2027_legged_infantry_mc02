#!/usr/bin/env python3
"""从轮毂速度阶跃数据拟合速度环闭环特性。

数据来自固件 WHEEL_IDENT_SPEED_STEP 模式的 RTT 输出: 速度参考方波, 录下
输出轴速度响应。把每一段阶跃看作二阶闭环阶跃响应:

    v(t) = v_inf * [1 - e^{-zeta*wn*t} (cos(wd t) + zeta/sqrt(1-zeta^2) sin(wd t))]

拟合 wn / zeta, 并给出上升时间、超调、调节时间。若给出输出轴等效惯量 J
(电机转子惯量 * 减速比^2 + 负载折算), 反推速度环 PI 增益建议:

    Ki = wn^2 * J,   Kp = 2*zeta*wn*J      (忽略粘性阻尼)

用法:
    python3 tools/wheel_ident/fit_speed_loop.py /tmp/wheel_step_rtt.log
    python3 tools/wheel_ident/fit_speed_loop.py log --inertia 0.02
"""
import argparse
import sys

import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, __file__.rsplit('/', 1)[0])
from rtt_parse import parse_wheel_ident  # noqa: E402


def second_order(t, v0, v_inf, wn, zeta, t0):
    """从 v0 到 v_inf 的二阶闭环阶跃响应 (t0 为阶跃时刻)。"""
    t = np.maximum(t - t0, 0.0)
    if zeta >= 1.0:
        tau = 1.0 / (wn * (zeta - np.sqrt(zeta * zeta - 1.0) + 1e-9))
        s = 1.0 - np.exp(-t / max(tau, 1e-3))
    else:
        wd = wn * np.sqrt(1.0 - zeta * zeta)
        e = np.exp(-zeta * wn * t)
        s = 1.0 - e * (np.cos(wd * t) + (zeta / np.sqrt(1 - zeta * zeta)) * np.sin(wd * t))
    return v0 + (v_inf - v0) * s


def fit_step(t, v, v_target):
    """拟合单段阶跃, 返回 (wn, zeta, rmse)。"""
    p0 = [v[0], v_target, 40.0, 0.7, t[0]]
    lo = [-10.0, -10.0, 2.0, 0.05, t[0] - 0.2]
    hi = [10.0, 10.0, 500.0, 3.0, t[0] + 0.2]
    res = least_squares(lambda p: second_order(t, *p) - v, p0, bounds=(lo, hi),
                        max_nfev=20000, xtol=1e-12, ftol=1e-12, gtol=1e-12)
    rmse = float(np.sqrt(np.mean((second_order(t, *res.x) - v) ** 2)))
    return res.x[2], res.x[3], rmse


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('log', help='RTT 日志文件 (含 WI 行, mode=2)')
    ap.add_argument('--inertia', type=float, default=None,
                    help='输出轴等效惯量 kg·m^2, 给出则输出 Kp/Ki 建议')
    args = ap.parse_args()

    rows = parse_wheel_ident(args.log)
    step = [r for r in rows if r['mode'] == 2]
    if not step:
        print('没有 mode==2 的 WI 行', file=sys.stderr)
        return 2

    side = step[0]['side']
    vkey = 'vL' if side in (0, 2) else 'vR'
    # 100 Hz 采样
    t = np.array([r['tick'] for r in step], float) * 0.001
    v = np.array([r[vkey] for r in step], float)
    vref = np.array([r['v_ref'] for r in step], float)

    # 找 v_ref 跳变沿 (方波)
    edges = np.where(np.abs(np.diff(vref)) > 1e-3)[0] + 1
    if len(edges) == 0:
        print('未检测到 v_ref 跳变, 检查是否进了 SPEED_STEP 模式', file=sys.stderr)
        return 2

    results = []
    for i, e0 in enumerate(edges):
        e1 = edges[i + 1] if i + 1 < len(edges) else len(t)
        # 跳变后至少 0.25 s 且稳态后才拟合
        seg = slice(e0, min(e0 + 250, e1))
        if seg.stop - seg.start < 15:
            continue
        target = vref[e0]
        wn, zeta, rmse = fit_step(t[seg], v[seg], target)
        results.append((target, wn, zeta, rmse))
        print(f'edge @t={t[e0]:.3f}s  target={target:+.3f} rad/s  '
              f'wn={wn:.2f} rad/s  zeta={zeta:.3f}  rmse={rmse:.4f}')

    if not results:
        print('有效阶跃段不足', file=sys.stderr)
        return 2

    wn_med = float(np.median([r[1] for r in results]))
    zeta_med = float(np.median([r[2] for r in results]))
    print(f'\n中位数: wn={wn_med:.2f} rad/s, zeta={zeta_med:.3f}')
    if zeta_med < 1.0:
        wd = wn_med * np.sqrt(1 - zeta_med ** 2)
        tr = (np.pi - np.arctan2(np.sqrt(1 - zeta_med ** 2), zeta_med)) / wd
        mp = 100.0 * np.exp(-np.pi * zeta_med / np.sqrt(1 - zeta_med ** 2))
        print(f'  上升时间 ~{tr * 1000:.1f} ms, 超调 ~{mp:.1f}%')
    if args.inertia:
        J = args.inertia
        Kp = 2.0 * zeta_med * wn_med * J
        Ki = wn_med ** 2 * J
        print(f'\n按 J={J:.5f} kg·m^2 推速度环 PI: Kp≈{Kp:.4f}, Ki≈{Ki:.4f}')
        print('  (忽略粘性阻尼, 实车按超调再微调)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
