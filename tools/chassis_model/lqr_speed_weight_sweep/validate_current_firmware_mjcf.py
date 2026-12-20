#!/usr/bin/env python3
"""Run the active firmware gain table in MuJoCo through the C host adapter."""
import csv
import argparse
import gzip
import hashlib
import json
from pathlib import Path

import numpy as np

from run_compare import summarize
from sim_balance import (CONTROL_DT, PHYSICS_DT, PHYSICS_SUBSTEPS,
                         SRC, load_firmware_lqr_table, run_bench_standup)


ROOT = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--output-dir', type=Path,
                    help='Output folder; defaults to a folder named for the gain source hash.')
args = parser.parse_args()
gain_source_sha = hashlib.sha256(
    (ROOT.parents[2] / "tools/chassis_model/lqr_gain_diagnostic.json").read_bytes()).hexdigest()
OUT = args.output_dir or ROOT / 'active_firmware_mjcf' / gain_source_sha[:12]
OUT.mkdir(exist_ok=True)
grid, gain, ud, trim, _ = load_firmware_lqr_table()
cases = (
    ("standard", (.147, np.radians(3.)), (.148, np.radians(-3.)), ()),
    ("legs_touch_floor", (.1797, np.radians(3.)), (.1798, np.radians(-3.)), ()),
    ("legs_touch_floor_push20N", (.1797, np.radians(3.)),
     (.1798, np.radians(-3.)), ((5., .1, -20.),)),
)
report = {
    "backend": "firmware_c: compiled balance_control.c + active lqr_ident_table.c + C handover",
    "gain_source_sha256": gain_source_sha,
    "physics_model": str(SRC),
    "control_period_s": CONTROL_DT,
    "physics_timestep_s": PHYSICS_DT,
    "physics_substeps_per_control": PHYSICS_SUBSTEPS,
    "duration_s": 20.,
    "bench_height_m": .100,
    "acceptance": "Collision recovery: final 2 seconds meet settled-tail balance criteria.",
    "limitations": "Partial firmware host: chassis.c is not executed. Position-reference gate and soft takeover are not reproduced; pitch-reference slew differs. Planar MuJoCo, ideal state, no motor/CAN delay. Static trim remains invalid at 0/21 nodes.",
    "cases": {},
}

for name, left, right, pushes in cases:
    rows = []
    positions = []
    velocities = []
    def capture(model, data, _time):
        positions.append(data.qpos.copy())
        velocities.append(data.qvel.copy())
    legacy_strict_pass = run_bench_standup(
        gain, ud, grid, bench_height=.100,
        init_left=left, init_right=right, dur=20., verbose=False,
        trim_pitch_tab=trim, trajectory_out=rows,
        balance_backend="firmware_c", remove_bench_on_phase2=False,
        handover_pushes=pushes, snapshot_callback=capture)
    result = summarize(rows)
    result["collision_recovery_passed"] = bool(result["settled_tail"])
    result["legacy_strict_zero_recontact_passed"] = bool(legacy_strict_pass)
    report["cases"][name] = result
    with gzip.open(OUT / f"{name}.csv.gz", "wt", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    np.savez_compressed(OUT / f"{name}_poses.npz",
                        qpos=np.asarray(positions), qvel=np.asarray(velocities))
    (OUT / "results.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(name, json.dumps(result, ensure_ascii=False), flush=True)
