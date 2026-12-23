#!/usr/bin/env python3
"""从轮毂摩擦扫点数据拟合 Stribeck 摩擦模型。

数据来自固件 WHEEL_IDENT_STRIBECK 模式的 RTT 输出 (见 modules/wheel_ident):
速度环闭环, 按对数速度点扫描, 每点保持 0.5 s, 稳态速度环输出力矩 = 摩擦力矩。

模型 (与 dji_motor.c 一致, delta=1):
    tau(v) = c + (fs - c) * exp(-v / ws) + b * v
正反方向各拟合一套 c/fs/ws/b, 单位: tau[N·m], v[rad/s, 输出轴]。

用法:
    python3 tools/wheel_ident/fit_stribeck.py /tmp/wheel_rtt.log
固件速度环扫点 (WI,1,0 左 / WI,1,1 右) 期间力矩限幅为 2 N·m。
输出直接可填入 DJI_FrictionFF_s 的参数, 另写 <输入>.stribeck.json。
"""
import argparse
import json
import sys

import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, __file__.rsplit('/', 1)[0])
from rtt_parse import parse_wheel_ident  # noqa: E402


def _model(v, c, fs, ws, b):
    """|v| 输入的 Stribeck 幅值。"""
    return c + (fs - c) * np.exp(-np.abs(v) / ws) + b * np.abs(v)


def _resid(p, v, tau):
    c, fs, ws, b = p
    sign = np.sign(v)
    pred = sign * _model(v, c, fs, ws, b)
    return tau - pred


def fit_one(v, tau):
    """拟合单方向 (v 同号) 的 Stribeck 参数, 返回 (c, fs, ws, b, rmse)。"""
    v = np.asarray(v, float)
    tau = np.asarray(tau, float)
    # 初始猜测: 台架空载轮摩擦 ~0.15 N·m, Stribeck 项很弱
    p0 = [0.15, 0.20, 0.3, 0.01]
    lo = [0.0, 0.0, 0.05, -0.05]
    hi = [1.0, 1.0, 2.0, 0.10]
    res = least_squares(_resid, p0, args=(v, tau), bounds=(lo, hi),
                        max_nfev=10000, xtol=1e-10, ftol=1e-10, gtol=1e-10)
    c, fs, ws, b = res.x
    rmse = float(np.sqrt(np.mean(_resid(res.x, v, tau) ** 2)))
    # 数据没有明显 Stribeck 峰时, 无约束拟合可能给出 fs<c 或 b<0 的
    # 非物理结果; 回退到 Coulomb+viscous (fs=c, b>=0) 的物理约束拟合。
    if fs < c or b < 0.0:
        sign = np.sign(v)

        def resid_cv(p):
            cc, bb = p
            return tau - sign * (cc + bb * np.abs(v))

        r2 = least_squares(resid_cv, [0.15, 0.0],
                           bounds=([0.0, 0.0], [1.0, 0.1]),
                           max_nfev=10000, xtol=1e-10, ftol=1e-10, gtol=1e-10)
        c, b = float(r2.x[0]), float(r2.x[1])
        fs, ws = c, 0.5
        rmse = float(np.sqrt(np.mean(resid_cv(r2.x) ** 2)))
    return c, fs, ws, b, rmse


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('log', help='RTT 日志文件 (含 WI 行)')
    ap.add_argument('--hold-tail', type=float, default=0.3,
                    help='每个扫点取末尾多少秒做稳态均值 (默认 0.3)')
    args = ap.parse_args()

    rows = parse_wheel_ident(args.log)
    stribeck = [r for r in rows if r['mode'] == 1]
    if not stribeck:
        print('没有 mode==1 的 WI 行, 检查日志/辨识是否启动', file=sys.stderr)
        return 2

    active_side = stribeck[0]['side']
    # side: 0=左, 1=右, 2=双。识别单轮时另一轮 tau/v 都是 0，不能拿来拟合。
    sides = ('L', 'R') if active_side == 2 else (('L',) if active_side == 0 else ('R',))
    # 采样率 100 Hz; 每点保持 0.5 s = 50 样本, 稳态取末尾 hold_tail 秒
    tail = max(1, int(round(args.hold_tail * 100.0)))

    # 按 v_ref 分组取稳态均值
    pts = {}  # v_ref -> {'v':[], 'tauL':[], 'tauR':[]}
    cur_ref = None
    buf = []
    for r in stribeck:
        if r['v_ref'] != cur_ref:
            if cur_ref is not None:
                pts.setdefault(cur_ref, []).append(buf)
            cur_ref = r['v_ref']
            buf = []
        buf.append(r)
    if cur_ref is not None:
        pts.setdefault(cur_ref, []).append(buf)

    def steady_mean(vals):
        return float(np.mean(vals[-tail:]))

    summary = []
    for vref in sorted(pts, key=lambda x: (x >= 0, abs(x))):
        # 可能一个速度点因环形被拆成两段, 全部样本按时间序合并后取末尾
        flat = [r for seg in pts[vref] for r in seg]
        for side_key, vkey, tkey in (('L', 'vL', 'tauL'), ('R', 'vR', 'tauR')):
            vs = [r[vkey] for r in flat]
            ts = [r[tkey] for r in flat]
            summary.append((vref, side_key, steady_mean(vs), steady_mean(ts)))

    # 台架辨识力矩上限现在是 ±2 N·m；检查是否有长时间顶到限幅。
    for side_key in sides:
        tkey = 'tauL' if side_key == 'L' else 'tauR'
        tmax = max((abs(r[tkey]) for r in stribeck), default=0.0)
        if tmax > 2.05:
            print(f'[WARN] side {side_key} 记录到 |tau|={tmax:.3f} N·m > 2 N·m 限幅')

    # 正反分离
    for side_key in sides:
        v_pos, t_pos = [], []
        v_neg, t_neg = [], []
        for vref, sk, v, t in summary:
            if sk != side_key:
                continue
            if v >= 0:
                v_pos.append(v)
                t_pos.append(t)
            else:
                v_neg.append(v)
                t_neg.append(t)
        if len(v_pos) < 4 or len(v_neg) < 4:
            print(f'[side {side_key}] 数据点不足 (pos={len(v_pos)}, neg={len(v_neg)}), 至少各 4 点')
            continue

        cp, fsp, wsp, bp, rp = fit_one(v_pos, t_pos)
        cn, fsn, wsn, bn, rn = fit_one(v_neg, t_neg)
        print(f'== side {side_key} ==')
        print(f'  pos: c={cp:.4f} fs={fsp:.4f} ws={wsp:.4f} b={bp:.4f}  rmse={rp:.4f} N·m')
        print(f'  neg: c={cn:.4f} fs={fsn:.4f} ws={wsn:.4f} b={bn:.4f}  rmse={rn:.4f} N·m')
        print('  -> 填入 DJI_FrictionFF_s:')
        print(f'     .c_pos={cp:.4f}f, .fs_pos={fsp:.4f}f, .ws_pos={wsp:.4f}f, .b_pos={bp:.4f}f,')
        print(f'     .c_neg={cn:.4f}f, .fs_neg={fsn:.4f}f, .ws_neg={wsn:.4f}f, .b_neg={bn:.4f}f;')

        out = {
            'side': side_key,
            'c_pos': cp, 'fs_pos': fsp, 'ws_pos': wsp, 'b_pos': bp, 'rmse_pos': rp,
            'c_neg': cn, 'fs_neg': fsn, 'ws_neg': wsn, 'b_neg': bn, 'rmse_neg': rn,
        }
        with open(f'{args.log}.stribeck_{side_key}.json', 'w') as f:
            json.dump(out, f, indent=2)
        print(f'  (已写 {args.log}.stribeck_{side_key}.json)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
