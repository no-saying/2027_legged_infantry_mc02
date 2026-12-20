#!/usr/bin/env python3
"""Build a host-only raw DARE table to isolate postprocessing pole effects."""
import json
from pathlib import Path

import numpy as np
from scipy.linalg import solve_discrete_are


ROOT = Path(__file__).resolve().parent
source = json.loads((ROOT / "wheelR4.json").read_text(encoding="utf-8"))
data = np.load("/tmp/lqr_speed_weight_wheelR4.npz")
Q = np.diag(source["Q_diagonal"])
R = np.diag(source["R_diagonal"])
gains = []
radii = []
for A, B in zip(data["A"], data["B"]):
    P = solve_discrete_are(A, B, Q, R)
    K = np.linalg.solve(R + B.T @ P @ B, B.T @ P @ A)
    gains.append(K)
    radii.append(float(np.max(np.abs(np.linalg.eigvals(A - B @ K)))) )
source["K"] = np.asarray(gains).tolist()
source["postprocessing"] = "raw DARE K; no reflection symmetrization or column scaling"
source["raw_dare_closed_loop_radius"] = radii
source["equilibrium_valid"] = [False] * len(radii)
source["status"] = "diagnostic_only"
out = ROOT / "wheelR4_raw_dare.json"
out.write_text(json.dumps(source, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
print("wrote", out)
print("raw DARE max radius", max(radii), "unstable nodes", sum(r >= 1. for r in radii))
