#!/usr/bin/env python3
"""Plot the complete 90 s P80 nominal speed and formation logs."""

import argparse
import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

UAVS = (1, 2, 3, 4)


def read_csv(path):
    with open(path, newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def values(rows, key):
    return np.asarray([float(row[key]) for row in rows], dtype=float)


def write_csv(path, columns, rows):
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        writer.writerows(rows)


def main(args):
    out_dir = os.path.abspath(args.out_dir)
    os.makedirs(out_dir, exist_ok=True)
    tag = args.label.lower()
    speed_summary = []

    fig, axes = plt.subplots(2, 2, figsize=(15, 8), sharex=True, sharey=True)
    for ax, uav in zip(axes.flat, UAVS):
        ref = read_csv(os.path.join(args.run_dir, "uav%d_reference.csv" % uav))
        actual = read_csv(os.path.join(args.run_dir, "uav%d_actual.csv" % uav))
        tr = values(ref, "Time")
        vr = values(ref, "V")
        ta = values(actual, "Time")
        va = values(actual, "V")
        va_i = np.interp(tr, ta, va)
        err = va_i - vr
        speed_summary.append([uav, np.sqrt(np.mean(err ** 2)), np.mean(np.abs(err)), np.max(np.abs(err)), np.min(va_i), np.max(va_i)])
        ax.plot(tr, vr, color="black", lw=1.2, label="Vref (Excel)")
        ax.plot(ta, va, color="#1479c9", lw=.9, label="Vactual (PX4/Gazebo)")
        ax.fill_between(tr, vr, va_i, color="#1479c9", alpha=.10)
        ax.axhline(0, color="0.55", lw=.6)
        ax.set_title("UAV%d  RMSE=%.3f m/s" % (uav, speed_summary[-1][1]))
        ax.grid(alpha=.25)
    axes[0, 0].legend(fontsize=8, loc="best")
    for ax in axes[:, 0]: ax.set_ylabel("speed [m/s]")
    for ax in axes[-1, :]: ax.set_xlabel("formal experiment time [s]")
    fig.suptitle("Complete %s nominal run — speed tracking (90 s)" % args.label.upper())
    fig.text(.5, .01, "Vd is not logged in this run because heavy R9/R10 diagnostics were OFF; this figure uses the original Excel Vref and PX4/Gazebo Vactual.", ha="center", fontsize=9)
    fig.tight_layout(rect=(0, .04, 1, .95))
    fig.savefig(os.path.join(out_dir, "speed_tracking_%s_90s.png" % tag), dpi=170)
    plt.close(fig)

    form_summary = []
    form_path = os.path.join(args.run_dir, "timing", "formation_timing_diagnostics.csv")
    rows = read_csv(form_path)
    fig, axes = plt.subplots(2, 2, figsize=(15, 8), sharex=True, sharey=True)
    for ax, uav in zip(axes.flat, UAVS):
        selected = [row for row in rows if int(float(row["uav_id"])) == uav]
        t = values(selected, "experiment_time")
        control = values(selected, "formation_error_control")
        atomic = values(selected, "formation_error_atomic")
        form_summary.append([uav, np.sqrt(np.mean(control ** 2)), np.max(np.abs(control)), np.sqrt(np.mean(atomic ** 2)), np.max(np.abs(atomic))])
        ax.plot(t, control, color="#d95f02", lw=1.0, label="control formation error")
        ax.plot(t, atomic, color="#1b9e77", lw=.85, label="atomic formation error")
        ax.axhline(0, color="0.55", lw=.6)
        ax.set_title("UAV%d  control RMSE=%.3f m" % (uav, form_summary[-1][1]))
        ax.grid(alpha=.25)
    axes[0, 0].legend(fontsize=8, loc="best")
    for ax in axes[:, 0]: ax.set_ylabel("formation error [m]")
    for ax in axes[-1, :]: ax.set_xlabel("formal experiment time [s]")
    fig.suptitle("Complete %s nominal run — formation error (90 s)" % args.label.upper())
    fig.tight_layout(rect=(0, 0, 1, .95))
    fig.savefig(os.path.join(out_dir, "formation_error_%s_90s.png" % tag), dpi=170)
    plt.close(fig)

    write_csv(os.path.join(out_dir, "speed_metrics_%s_90s.csv" % tag),
              ["uav_id", "speed_rmse_mps", "speed_mae_mps", "speed_max_abs_error_mps", "actual_speed_min_mps", "actual_speed_max_mps"], speed_summary)
    write_csv(os.path.join(out_dir, "formation_metrics_%s_90s.csv" % tag),
              ["uav_id", "control_rmse_m", "control_max_abs_m", "atomic_rmse_m", "atomic_max_abs_m"], form_summary)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--label", default="p80")
    main(parser.parse_args())
