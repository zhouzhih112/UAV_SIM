#!/usr/bin/env python3
"""Plot the completed V6/R7 state-chain timing audit offline."""

import argparse
import csv
import json
import math
import os
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


COLORS = ("#1976d2", "#ef6c00", "#009e73", "#cc79a7")


def read_csv(path):
    with open(path, newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def f(row, key):
    value = row.get(key, "")
    if value in (None, ""):
        return float("nan")
    try:
        return float(value)
    except (TypeError, ValueError):
        return float("nan")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--metrics", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()

    with open(args.metrics, encoding="utf-8") as stream:
        metrics = json.load(stream)
    manifest_start = float(metrics["experiment_start_ros_time"])
    begin, end = metrics["formal_evaluation_window_ros_s"]
    timing = [row for row in read_csv(os.path.join(
        args.run_dir, "timing", "timing_diagnostics.csv"))
              if begin <= f(row, "ros_time") < end]

    grouped = defaultdict(dict)
    for row in timing:
        grouped[round(f(row, "ros_time"), 9)][int(float(row["uav_id"]))] = row
    groups = sorted(grouped)
    complete = [1.0 if all(f(grouped[t][i], "control_updated") > 0.5
                            for i in range(1, 5)) else 0.0
                for t in groups]

    fig, axes = plt.subplots(2, 2, figsize=(15, 9), constrained_layout=True)
    ax = axes[0, 0]
    labels = ["F2 source", "F3 callback", "F5 snapshot", "F6 update"]
    x = list(range(4))
    width = 0.19
    for offset, label in enumerate(labels):
        vals = []
        for i in range(1, 5):
            data = metrics["uav"][f"UAV{i}"]
            key = {
                "F2 source": "F2_mavros_odom_source",
                "F3 callback": "F3_python_observer_receive",
                "F5 snapshot": "F5_atomic_snapshot",
                "F6 update": "F6_new_state_control_update",
            }[label]
            vals.append(float(data[key]["rate_hz"]))
        ax.bar([value + (offset - 1.5) * width for value in x], vals,
               width=width, label=label)
    ax.axhline(49.0, color="black", linestyle="--", linewidth=1.0,
               label="49 Hz criterion")
    ax.set_xticks(x, ["UAV1", "UAV2", "UAV3", "UAV4"])
    ax.set_ylim(45, 51)
    ax.set_ylabel("Rate [Hz]")
    ax.set_title("F2–F6 measured rates")
    ax.grid(axis="y", alpha=0.25)
    ax.legend(fontsize=8, ncol=2)

    ax = axes[0, 1]
    for i in range(1, 5):
        rows = [row for row in timing if int(float(row["uav_id"])) == i]
        time_axis = [f(row, "ros_time") - manifest_start for row in rows]
        age = [f(row, "state_age_ms") for row in rows]
        ax.plot(time_axis, age, color=COLORS[i - 1], linewidth=0.65,
                label=f"UAV{i}")
    ax.axhline(20.0, color="black", linestyle="--", linewidth=0.8,
               label="20 ms")
    ax.set_xlabel("Experiment time [s]")
    ax.set_ylabel("State age [ms]")
    ax.set_title("Atomic snapshot state age")
    ax.set_xlim(8, 90)
    ax.grid(alpha=0.25)
    ax.legend(fontsize=8, ncol=3)

    ax = axes[1, 0]
    ax.step([t - manifest_start for t in groups], complete, where="post",
            color="#512da8", linewidth=0.8)
    ax.set_xlabel("Experiment time [s]")
    ax.set_ylabel("Complete all-four update")
    ax.set_title("Atomic gate: 1 = fresh snapshot for all four")
    ax.set_xlim(8, 90)
    ax.set_ylim(-0.08, 1.08)
    ax.set_yticks([0, 1], ["hold/skip", "update"])
    ax.grid(alpha=0.25)

    ax = axes[1, 1]
    for i in range(1, 5):
        rows = [row for row in timing if int(float(row["uav_id"])) == i]
        time_axis = [f(row, "ros_time") - manifest_start for row in rows]
        ctrl = [f(row, "controller_exec_ms") for row in rows]
        ax.plot(time_axis, ctrl, color=COLORS[i - 1], linewidth=0.65,
                label=f"UAV{i}")
    ax.axhline(20.0, color="black", linestyle="--", linewidth=0.8,
               label="20 ms tick")
    ax.set_xlabel("Experiment time [s]")
    ax.set_ylabel("Controller execution [ms]")
    ax.set_title("Controller computation cost")
    ax.set_xlim(8, 90)
    ax.grid(alpha=0.25)
    ax.legend(fontsize=8, ncol=3)

    fig.suptitle(
        "R7 4-UAV atomic state-chain timing audit — nominal 90 s",
        fontsize=15)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    fig.savefig(args.out, dpi=180)
    plt.close(fig)
    print(args.out)


if __name__ == "__main__":
    main()
