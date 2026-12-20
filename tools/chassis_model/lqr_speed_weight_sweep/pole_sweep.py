#!/usr/bin/env python3
"""Inspect poles of current-model DARE gains before any firmware export."""
from pathlib import Path

import numpy as np
from scipy.linalg import solve_discrete_are


ROOT = Path(__file__).resolve().parent
DATA = np.load("/tmp/lqr_speed_weight_base.npz")
GRID, AS, BS = DATA["grid"], DATA["A"], DATA["B"]

SWAP = np.zeros((10, 10))
for row, col, sign in ((0, 0, 1), (1, 1, 1), (2, 2, -1), (3, 3, -1),
                       (4, 6, 1), (5, 7, 1), (6, 4, 1), (7, 5, 1),
                       (8, 8, 1), (9, 9, 1)):
    SWAP[row, col] = sign


def symmetrize(gain):
    result = gain.copy()
    for left, right in ((0, 1), (2, 3)):
        row = .5 * (gain[left] + gain[right] @ SWAP)
        result[left] = row
        result[right] = row @ SWAP
    return result


def gains(q, r):
    out = []
    for A, B in zip(AS, BS):
        P = solve_discrete_are(A, B, np.diag(q), np.diag(r))
        raw = np.linalg.solve(np.diag(r) + B.T @ P @ B, B.T @ P @ A)
        reflected = symmetrize(raw)
        exported = reflected.copy()
        exported[:, 0] *= 2.
        exported[:, 1] *= 2.
        out.append((raw, reflected, exported))
    return out


def summarize(name, q, r):
    rows = gains(q, r)
    radii = {kind: [] for kind in ("raw", "symmetric", "exported")}
    for A, B, (raw, symmetric, exported) in zip(AS, BS, rows):
        for kind, K in (("raw", raw), ("symmetric", symmetric), ("exported", exported)):
            radii[kind].append(float(np.max(np.abs(np.linalg.eigvals(A - B @ K)))))
    print(name, "max rho", {key: round(max(value), 7) for key, value in radii.items()},
          "unstable nodes", {key: int(np.sum(np.asarray(value) >= 1.0))
                             for key, value in radii.items()},
          "unstable lengths", [round(float(GRID[i]), 5)
              for i, rho in enumerate(radii["exported"]) if rho >= 1.0])


base = np.array([100., 40., 100., 10., 100., 60., 100., 60., 2000., 200.])
for angle_weight, rate_weight, wheel_r, leg_r in (
        (100., 60., 2., 3.), (100., 60., 4., 3.),
        (150., 1500., 2., 1.), (150., 1500., 4., 1.),
        (150., 300., 4., 3.), (150., 1500., 4., 3.),
        (150., 1500., 4., 1.5), (100., 600., 4., 1.5),
        (300., 1500., 4., 1.5), (300., 3000., 4., .75)):
    q = base.copy()
    q[4] = q[6] = angle_weight
    q[5] = q[7] = rate_weight
    r = [wheel_r, wheel_r, leg_r, leg_r]
    summarize(f"Qtheta={angle_weight:g}, Qthetadot={rate_weight:g}, Rw={wheel_r:g}, Rleg={leg_r:g}", q, r)

print("Coarse search: Qtheta in {100,150,300}, Qthetadot in {30,60,150,300,600,1500,3000}, Rwheel in {1,2,4,8}, Rleg in {0.5,1,2,3,6}.")
ranked = []
for angle_weight in (100., 150., 300.):
    for rate_weight in (30., 60., 150., 300., 600., 1500., 3000.):
        for wheel_r in (1., 2., 4., 8.):
            for leg_r in (.5, 1., 2., 3., 6.):
                q = base.copy()
                q[4] = q[6] = angle_weight
                q[5] = q[7] = rate_weight
                poles = gains(q, [wheel_r, wheel_r, leg_r, leg_r])
                rho = []
                for A, B, (_, _, K) in zip(AS, BS, poles):
                    rho.append(float(np.max(np.abs(np.linalg.eigvals(A - B @ K)))))
                ranked.append((max(rho), int(np.sum(np.asarray(rho) >= 1.0)),
                               angle_weight, rate_weight, wheel_r, leg_r))
for entry in sorted(ranked)[:12]:
    print("best max-rho / unstable / Qtheta / Qthetadot / Rwheel / Rleg:", entry)

print("At 186.5 mm, dominant exported closed-loop eigenvalue for default weights:")
i = int(np.argmin(np.abs(GRID - .1865)))
raw, symmetric, exported = gains(base, [4., 4., 3., 3.])[i]
for kind, K in (("raw", raw), ("symmetrized", symmetric), ("exported with doubled position/speed columns", exported)):
    poles = np.linalg.eigvals(AS[i] - BS[i] @ K)
    pole = poles[int(np.argmax(np.abs(poles)))]
    print(kind, pole, "rho", abs(pole))
