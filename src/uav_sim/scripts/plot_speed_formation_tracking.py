#!/usr/bin/env python3
"""Plot direct Vref/Vactual tracking and formation error comparisons."""
from __future__ import print_function
import argparse
import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


UAVS = ("uav1", "uav2", "uav3", "uav4")
ONSETS = {"uav1": 30.0, "uav2": 45.0, "uav3": 55.0, "uav4": None}


def rows(path):
    with open(path, newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def col(data, name):
    return np.asarray([float(row[name]) for row in data], dtype=float)


def speed_data(run_dir, name):
    actual = rows(os.path.join(run_dir, name + "_actual.csv"))
    reference = rows(os.path.join(run_dir, name + "_reference.csv"))
    t = col(actual, "Time")
    tr = col(reference, "Time")
    vr = col(reference, "V")
    return t, col(actual, "V"), np.interp(t, tr, vr)


def formation_data(run_dir, name):
    actual = rows(os.path.join(run_dir, name + "_actual.csv"))
    return col(actual, "Time"), col(actual, "formation_error_reference")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--nominal", required=True)
    parser.add_argument("--fault", required=True)
    parser.add_argument("--ftc", required=True)
    parser.add_argument("--out-dir", required=True)
    args = parser.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)
    runs = (("NORMAL", args.nominal, "tab:blue"),
            ("FAULT no-comp", args.fault, "tab:orange"),
            ("FAULT + known FTC", args.ftc, "tab:green"))

    fig, axes = plt.subplots(2, 2, figsize=(14, 9), sharex=True)
    for axis, name in zip(axes.flat, UAVS):
        reference_t, _, reference_v = speed_data(args.nominal, name)
        axis.plot(reference_t, reference_v, "k--", linewidth=1.5, label="Vref (Excel)")
        for label, directory, color in runs:
            t, v_actual, _ = speed_data(directory, name)
            axis.plot(t, v_actual, color=color, linewidth=1.0, label=label + " Vactual")
        if ONSETS[name] is not None:
            axis.axvline(ONSETS[name], color="k", linestyle=":", linewidth=.8)
        axis.set_title(name.upper())
        axis.set_ylabel("speed [m/s]")
        axis.grid(alpha=.25)
    axes[0, 0].legend(fontsize=8)
    axes[1, 0].set_xlabel("experiment time [s]")
    axes[1, 1].set_xlabel("experiment time [s]")
    fig.suptitle("Speed tracking: Excel Vref vs PX4/Gazebo Vactual")
    fig.tight_layout()
    fig.savefig(os.path.join(args.out_dir, "speed_tracking_actual_vs_reference.png"), dpi=180)
    plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(14, 9), sharex=True)
    for axis, name in zip(axes.flat, UAVS):
        for label, directory, color in runs:
            t, error = formation_data(directory, name)
            axis.plot(t, error, color=color, linewidth=1.0, label=label)
        if ONSETS[name] is not None:
            axis.axvline(ONSETS[name], color="k", linestyle=":", linewidth=.8)
        axis.set_title(name.upper())
        axis.set_ylabel("formation error [m]")
        axis.grid(alpha=.25)
    axes[0, 0].legend(fontsize=8)
    axes[1, 0].set_xlabel("experiment time [s]")
    axes[1, 1].set_xlabel("experiment time [s]")
    fig.suptitle("Formation error: NORMAL vs FAULT vs bounded FTC")
    fig.tight_layout()
    fig.savefig(os.path.join(args.out_dir, "formation_error_comparison.png"), dpi=180)
    plt.close(fig)
    print(os.path.join(args.out_dir, "speed_tracking_actual_vs_reference.png"))
    print(os.path.join(args.out_dir, "formation_error_comparison.png"))


if __name__ == "__main__":
    main()
