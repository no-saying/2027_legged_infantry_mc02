#!/usr/bin/env python3
"""Fit a continuous-time A/B from a 34-channel balance log (~1 kHz).

States follow the identified-model convention used by the firmware's LQR input:
  x = [s, s_dot, phi, phi_dot, thL, thLd, thR, thRd, thb, thbd]
The firmware logs s/s_dot forward-positive; the model uses backward-positive,
so x[0], x[1] are negated here (matching balance_control.c). phi is not logged
per-axis angle in this layout (only the LQR yaw error), so the yaw block is
skipped by zeroing its regressors.

Inputs u = [TwL, TwR, ML, MR] use the logged wheel torque commands (ch8/9) and
the post-blend virtual leg moments (ch15/16). The plant rows of interest:
  x1_dot  (longitudinal acceleration)
  x5_dot  (left leg swing acceleration)
  x7_dot  (right leg swing acceleration)
  x9_dot  (pitch acceleration)
Derivatives are estimated by differentiating Savitzky-Golay smoothed rates.

Usage:
  python3 tools/chassis_model/identify_from_log.py /tmp/run_newK.csv
"""
import argparse
import numpy as np
from pathlib import Path
from scipy.signal import savgol_filter

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('csv', type=Path)
parser.add_argument('--flags-mask', type=int, default=32,
                    help='require this bit set (default 32 = LQR output mapped)')
parser.add_argument('--min-alpha', type=float, default=1.0,
                    help='only use samples with handover alpha >= this')
parser.add_argument('--window', type=int, default=21, help='Savitzky-Golay window (odd)')
parser.add_argument('--ridge', type=float, default=1e-2)
parser.add_argument('--tw-max', type=float, default=2.9,
                    help='drop samples where |Tw| exceeds this (saturation)')
parser.add_argument('--m-max', type=float, default=11.9,
                    help='drop samples where |leg moment| exceeds this')
args = parser.parse_args()

d = np.genfromtxt(args.csv, delimiter=',', names=True)
n = len(d['time_s'])
cols = d.dtype.names


def col(name):
    return np.asarray(d[name], dtype=float)


t = col('time_s')
flags = col('flags').astype(int)
alpha = col('handover_alpha')

# --- states (firmware log -> model convention) ---
s = -col('s')
s_d = -col('s_dot')
thL = col('theta_L'); thLd = col('theta_L_dot')
thR = col('theta_R'); thRd = col('theta_R_dot')
thb = col('theta_b'); thbd = col('theta_b_dot')
# yaw angle/rate not logged in this layout -> leave zero
phi = np.zeros(n); phid = np.zeros(n)

x = np.stack([s, s_d, phi, phid, thL, thLd, thR, thRd, thb, thbd], axis=1)

# --- inputs ---
u = np.stack([col('Tw_L'), col('Tw_R'), col('leg_torque_L'), col('leg_torque_R')], axis=1)

# --- validity mask: LQR active, alpha complete, finite ---
mask = ((flags & args.flags_mask) != 0) & (alpha >= args.min_alpha)
mask &= np.all(np.isfinite(x), axis=1) & np.all(np.isfinite(u), axis=1)
mask &= np.all(np.abs(u[:, :2]) <= args.tw_max, axis=1)
mask &= np.all(np.abs(u[:, 2:]) <= args.m_max, axis=1)
print(f'samples: {n}, usable (LQR+alpha): {int(mask.sum())}')

# time step (median)
dt = float(np.median(np.diff(t)))

# --- smooth and differentiate ---
def deriv(sig):
    win = min(args.window, (len(sig) // 2) * 2 - 1)
    win = max(win, 5)
    sm = savgol_filter(sig, win, 3)
    return savgol_filter(sig, win, 3, deriv=1, delta=dt), sm

xdot = np.zeros_like(x)
for j in range(10):
    if j in (2, 3):
        continue
    xdot[:, j], _ = deriv(x[:, j])

# identify rows: x1_dot (accel), x5_dot (legL accel), x7_dot (legR accel), x9_dot (pitch accel)
rows = {1: 's_dot_dot', 5: 'thL_dot_dot', 7: 'thR_dot_dot', 9: 'thb_dot_dot'}

# regressors: states + inputs (skip phi columns -> zero)
Z = np.concatenate([x, u], axis=1)
Z[:, 2] = 0.0
Z[:, 3] = 0.0
m = mask
Zm = Z[m]
mu = Zm.mean(axis=0)
sig = Zm.std(axis=0); sig[sig < 1e-9] = 1.0
Zs = (Zm - mu) / sig
ZtZ = Zs.T @ Zs + args.ridge * len(Zs) * np.eye(Zs.shape[1])

np.set_printoptions(precision=4, suppress=True, linewidth=220)
print('\ncontinuous A/B fit (rows of interest), model convention')
print('state order: s, sdot, phi, phid, thL, thLd, thR, thRd, thb, thbd')
print('input order: TwL, TwR, ML, MR\n')
for r, name in rows.items():
    y = xdot[m, r]
    coef_s = np.linalg.solve(ZtZ, Zs.T @ y)
    coef = coef_s / sig
    resid = y - Zm @ coef
    print(f'{name}: rmse={np.sqrt(np.mean(resid**2)):.4f}')
    print('  A row:', np.round(coef[:10], 4))
    print('  B row:', np.round(coef[10:], 4))
    print()

# key signs summary
coefA = np.zeros((10, 10))
coefB = np.zeros((10, 4))
for r in rows:
    c = np.linalg.solve(ZtZ, Zs.T @ xdot[m, r]) / sig
    coefA[r] = c[:10]; coefB[r] = c[10:]
print('KEY:')
print('  A[1,4] legL->accel  = %+.4f' % coefA[1, 4])
print('  A[1,6] legR->accel  = %+.4f' % coefA[1, 6])
print('  A[9,4] legL->pitch  = %+.4f  (bench physical: negative)' % coefA[9, 4])
print('  A[9,6] legR->pitch  = %+.4f' % coefA[9, 6])
print('  A[9,8] pitch->pitch = %+.4f  (inverted pendulum: positive)' % coefA[9, 8])
print('  B[9,2] ML->pitch    = %+.4f' % coefB[9, 2])
print('  B[9,3] MR->pitch    = %+.4f' % coefB[9, 3])
print('  B[1,0] TwL->accel   = %+.4f' % coefB[1, 0])
print('  B[1,1] TwR->accel   = %+.4f' % coefB[1, 1])
