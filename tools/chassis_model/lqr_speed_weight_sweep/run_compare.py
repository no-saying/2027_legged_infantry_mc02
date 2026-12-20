#!/usr/bin/env python3
"""Compare current and reduced speed-state Q using the compiled C balance loop."""
import csv
import gzip
import json
from pathlib import Path

import numpy as np

from sim_balance import PHYSICS_DT, PHYSICS_SUBSTEPS, CONTROL_DT, run_bench_standup


ROOT = Path(__file__).resolve().parent


def load_case(name):
    data = json.loads((ROOT / f"{name}.json").read_text(encoding="utf-8"))
    table_dir = {
        "base": "base_table",
        "speed10_wheelR2": "speed10_table",
        "wheelR4": "wheelR4_table",
        "speed10_wheelR4": "speed10_wheelR4_table",
    }[name]
    return (np.asarray(data["K"], dtype=float),
            np.asarray(data["ud_wheel_then_hip"], dtype=float),
            np.asarray(data["leg_length_grid_m"], dtype=float),
            np.asarray(data["trim_force_moment_wheel_theta_pitch_dz"], dtype=float)[:, 8],
            (ROOT / table_dir / "lqr_ident_table.c",
             ROOT / table_dir / "lqr_ident_table.h"))


def summarize(rows):
    tail = rows[-2000:]
    wheel = np.array([[r["wheel_l"], r["wheel_r"]] for r in rows])
    tail_wheel = wheel[-2000:]
    return {
        "duration_s": rows[-1]["t"],
        "peak_abs_speed_mps": float(max(abs(r["speed"]) for r in rows)),
        "tail_peak_abs_speed_mps": float(max(abs(r["speed"]) for r in tail)),
        "peak_abs_pitch_deg": float(np.degrees(max(abs(r["pitch"]) for r in rows))),
        "tail_peak_abs_pitch_deg": float(np.degrees(max(abs(r["pitch"]) for r in tail))),
        "peak_abs_swing_deg": float(np.degrees(max(
            max(abs(r["swing_l"]), abs(r["swing_r"])) for r in rows))),
        "tail_peak_abs_swing_deg": float(np.degrees(max(
            max(abs(r["swing_l"]), abs(r["swing_r"])) for r in tail))),
        "peak_bench_force_N": float(max(r["bench_normal"] for r in rows)),
        "peak_abs_wheel_torque_Nm": float(np.max(np.abs(wheel))),
        "tail_peak_abs_wheel_torque_Nm": float(np.max(np.abs(tail_wheel))),
        "wheel_saturation_fraction": float(np.mean(np.abs(wheel) >= 2.999)),
        "tail_wheel_saturation_fraction": float(np.mean(np.abs(tail_wheel) >= 2.999)),
        "tail_both_wheels_grounded_fraction": float(np.mean(
            [r["wheel_ground_count"] == 2 for r in tail])),
        "tail_mean_leg_height_mm": float(500 * np.mean(
            [r["height_l"] + r["height_r"] for r in tail])),
        "tail_integral_speed": float(np.mean([r["integral_speed"] for r in tail])),
        "tail_integral_pitch": float(np.mean([r["integral_pitch"] for r in tail])),
        "settled_tail": bool(len(tail) == 2000 and all(
            r["phase"] == "LQR_BAL" and r["wheel_ground_count"] == 2
            and r["bench_normal"] < 1. and abs(r["pitch"]) < .15
            and abs(r["swing_l"]) < .15 and abs(r["swing_r"]) < .15
            and abs(r["speed"]) < .10
            and abs(r["height_l"] - .190) < .005
            and abs(r["height_r"] - .190) < .005 for r in tail)),
    }


def main():
    jobs = [
        ("standard", (.147, np.radians(3.)), (.148, np.radians(-3.))),
        ("legs_touch_floor", (.1797, np.radians(3.)), (.1798, np.radians(-3.))),
    ]
    report = json.loads((ROOT / "comparison.json").read_text(encoding="utf-8"))
    report.update({
        "control_period_s": CONTROL_DT,
        "physics_timestep_s": PHYSICS_DT,
        "physics_substeps_per_control": PHYSICS_SUBSTEPS,
        "Q_base": [100., 40., 100., 10., 100., 60., 100., 60., 2000., 200.],
        "Q_speed10": [100., 10., 100., 10., 100., 60., 100., 60., 2000., 200.],
        "R_wheel2": [2., 2., 3., 3.],
        "R_wheel4": [4., 4., 3., 3.],
        "limitations": "Planar MuJoCo, ideal state, compiled C balance controller and handover; other task loops are Python ports; no motor/CAN delay. Diagnostic equilibria remain invalid (0/21), so tables are host-only candidates.",
    })
    for case_name in ("wheelR4", "speed10_wheelR4"):
        K, ud, grid, trim, table = load_case(case_name)
        for scene, left, right in jobs:
            name = f"{case_name}_{scene}"
            rows = []
            run_bench_standup(K, ud, grid, bench_height=.100,
                init_left=left, init_right=right, dur=20., verbose=False,
                trim_pitch_tab=trim, trajectory_out=rows,
                balance_backend="candidate_c", candidate_gain_table=table,
                remove_bench_on_phase2=False)
            result = summarize(rows)
            report["cases"][name] = result
            with gzip.open(ROOT / f"{name}.csv.gz", "wt", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=list(rows[0]))
                writer.writeheader()
                writer.writerows(rows)
            print(name, json.dumps(result, ensure_ascii=False), flush=True)
            (ROOT / "comparison.json").write_text(
                json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")



if __name__ == "__main__":
    main()
