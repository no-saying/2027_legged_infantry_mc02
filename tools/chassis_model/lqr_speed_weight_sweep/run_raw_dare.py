#!/usr/bin/env python3
"""Host-only C-loop simulation for the unmodified DARE gains."""
import csv
import gzip
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from run_compare import summarize
from sim_balance import CONTROL_DT, PHYSICS_DT, PHYSICS_SUBSTEPS, run_bench_standup


ROOT = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--diagnostic", type=Path, default=ROOT / "wheelR4_raw_dare.json")
parser.add_argument("--table-dir", type=Path, default=ROOT / "wheelR4_raw_dare_table")
args = parser.parse_args()
diagnostic_path = args.diagnostic.resolve()
diagnostic_bytes = diagnostic_path.read_bytes()
source = json.loads(diagnostic_bytes)
K = np.asarray(source["K"], dtype=float)
ud = np.asarray(source["ud_wheel_then_hip"], dtype=float)
grid = np.asarray(source["leg_length_grid_m"], dtype=float)
trim = np.asarray(source["trim_force_moment_wheel_theta_pitch_dz"], dtype=float)[:, 8]
table_dir = args.table_dir.resolve()
table = (table_dir / "lqr_ident_table.c", table_dir / "lqr_ident_table.h")
report = {
    "control_period_s": CONTROL_DT,
    "physics_timestep_s": PHYSICS_DT,
    "physics_substeps_per_control": PHYSICS_SUBSTEPS,
    "gain_source": str(diagnostic_path),
    "gain_source_sha256": hashlib.sha256(diagnostic_bytes).hexdigest(),
    "acceptance_goal": "Allow bench contact; pass when both wheels stay grounded and pitch/swing/speed/height remain within balance limits during the final 2 seconds.",
    "gain_processing": source.get("gain_postprocessing", source.get("postprocessing", "unspecified")),
    "limitation": "Host-only diagnostic. Planar MuJoCo, ideal state; compiled C balance and handover; no motor/CAN delay. Static trim remains invalid.",
    "cases": {},
}
for name, left, right, pushes in (
        ("standard", (.147, np.radians(3.)), (.148, np.radians(-3.)), ()),
        ("legs_touch_floor", (.1797, np.radians(3.)), (.1798, np.radians(-3.)), ()),
        ("legs_touch_floor_push20N", (.1797, np.radians(3.)),
         (.1798, np.radians(-3.)), ((5., .1, -20.),)),
):
    rows = []
    run_bench_standup(K, ud, grid, bench_height=.100,
        init_left=left, init_right=right, dur=20., verbose=False,
        trim_pitch_tab=trim, trajectory_out=rows, balance_backend="candidate_c",
        candidate_gain_table=table, remove_bench_on_phase2=False,
        handover_pushes=pushes)
    result = summarize(rows)
    result["passed"] = bool(result["settled_tail"])
    report["cases"][name] = result
    with gzip.open(ROOT / f"{diagnostic_path.stem}_{name}.csv.gz", "wt", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(name, json.dumps(result, ensure_ascii=False), flush=True)
    (ROOT / f"{diagnostic_path.stem}_comparison.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
