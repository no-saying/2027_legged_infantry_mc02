#!/usr/bin/env python3
"""Plot the three MJCF validation runs for the active firmware table."""
import csv
import gzip
import os
from pathlib import Path

os.environ.setdefault("MPLCONFIGDIR", "/tmp/mplconfig_current_firmware")
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parent / "current_firmware_mjcf"
CASES = (
    ("standard", "Normal stand-up", "#355c7d"),
    ("legs_touch_floor", "Both wheels touch floor", "#2a9d8f"),
    ("legs_touch_floor_push20N", "Floor contact + 20 N push", "#e76f51"),
)
fig, axes = plt.subplots(5, 1, figsize=(13, 12), sharex=True, constrained_layout=True)
push_axis = axes[4].twinx()
for name, label, color in CASES:
    with gzip.open(ROOT / f"{name}.csv.gz", "rt") as f:
        rows = list(csv.DictReader(f))
    t = np.asarray([float(r["t"]) for r in rows])
    speed = np.asarray([float(r["speed"]) for r in rows])
    pitch = np.degrees([float(r["pitch"]) for r in rows])
    swing = np.degrees([max(abs(float(r["swing_l"])), abs(float(r["swing_r"])))
                        for r in rows])
    wheel_torque = [max(abs(float(r["wheel_l"])), abs(float(r["wheel_r"])))
                    for r in rows]
    bench = [float(r["bench_normal"]) for r in rows]
    push = [float(r.get("external_force_y", 0.)) for r in rows]
    axes[0].plot(t, speed, color=color, label=label, lw=1.)
    axes[1].plot(t, pitch, color=color, lw=1.)
    axes[2].plot(t, swing, color=color, lw=1.)
    axes[3].plot(t, wheel_torque, color=color, lw=1.)
    axes[4].plot(t, bench, color=color, lw=1., label=label)
    if max(abs(x) for x in push) > 0.:
        push_axis.plot(t, push, color=color, lw=1., ls="--", alpha=.75,
                       label="Applied push")

axes[0].axhline(.10, color="gray", ls=":", lw=.8)
axes[0].axhline(-.10, color="gray", ls=":", lw=.8)
axes[1].axhline(8.59, color="gray", ls=":", lw=.8)
axes[1].axhline(-8.59, color="gray", ls=":", lw=.8)
axes[2].axhline(8.59, color="gray", ls=":", lw=.8)
axes[3].axhline(3., color="gray", ls=":", lw=.8)
axes[0].set_ylabel("Body speed (m/s)")
axes[1].set_ylabel("Pitch (deg)")
axes[2].set_ylabel("Max |leg swing| (deg)")
axes[3].set_ylabel("Max |wheel torque| (N·m)")
axes[4].set_ylabel("Bench normal (N)")
axes[4].set_xlabel("Time (s)")
push_axis.set_ylabel("Applied push (N)")
push_axis.set_ylim(-25., 25.)
for ax in axes:
    ax.grid(True, alpha=.25)
axes[0].legend(loc="upper right", ncol=3, fontsize=8)
lines_a, labels_a = axes[4].get_legend_handles_labels()
lines_b, labels_b = push_axis.get_legend_handles_labels()
axes[4].legend(lines_a + lines_b, labels_a + labels_b, loc="upper right", fontsize=8)
fig.suptitle("Active firmware K table — MuJoCo (0.1 ms physics / 1 ms control)")
out = ROOT / "comparison.png"
fig.savefig(out, dpi=160)
print(out)
