#!/usr/bin/env python3
"""Plot speed tracking and formation errors from a completed R17 run."""

import argparse
import csv
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml


COLORS = ("#1976d2", "#ef6c00", "#009e73", "#cc79a7")


def read_csv(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def rmse(values):
    values = np.asarray(values, dtype=float)
    return float(np.sqrt(np.mean(values * values)))


def last_value_interpolation(rows, time_key, value_key, grid):
    by_time = {}
    for row in rows:
        by_time[float(row[time_key])] = float(row[value_key])
    times = np.asarray(sorted(by_time), dtype=float)
    values = np.asarray([by_time[item] for item in times], dtype=float)
    return np.interp(grid, times, values)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("run_directory", type=Path)
    parser.add_argument("output_directory", type=Path)
    args = parser.parse_args()
    args.output_directory.mkdir(parents=True, exist_ok=True)

    formal = read_csv(args.run_directory / "formal_synchronized_50hz.csv")
    formal_by_uav = {
        uav: [row for row in formal if int(row["uav_id"]) == uav]
        for uav in range(1, 5)
    }
    references = {
        uav: read_csv(args.run_directory / ("uav%d_reference.csv" % uav))
        for uav in range(1, 5)
    }
    actual_logs = {
        uav: read_csv(args.run_directory / ("uav%d_actual.csv" % uav))
        for uav in range(1, 5)
    }
    paper_rows = read_csv(
        args.run_directory / "timing" / "paper_reference_graph.csv")
    paper_by_uav = {
        uav: [row for row in paper_rows if int(row["uav_id"]) == uav]
        for uav in range(1, 5)
    }

    metrics = {"speed_source": "PX4/MAVROS ground-speed-like norm", "aircraft": {}}
    speed_data = {}
    formation_data = {}
    for uav in range(1, 5):
        grid = np.asarray([float(row["grid_time"]) for row in formal_by_uav[uav]])
        actual_speed = np.asarray([float(row["V"]) for row in formal_by_uav[uav]])
        ref_by_time = {
            round(float(row["Time"]), 8): float(row["V"])
            for row in references[uav]
        }
        reference_speed = np.asarray([ref_by_time[round(float(t), 8)] for t in grid])
        speed_error = actual_speed - reference_speed
        evaluation = grid >= 8.0
        speed_data[uav] = (grid, reference_speed, actual_speed, speed_error)

        legacy_formation = last_value_interpolation(
            actual_logs[uav], "Time", "formation_error_reference", grid)
        paper_tracking = np.sqrt(sum(
            last_value_interpolation(paper_by_uav[uav], "time",
                                     "paper_error_" + axis, grid) ** 2
            for axis in ("x", "y", "h")))
        paper_graph = np.sqrt(sum(
            last_value_interpolation(paper_by_uav[uav], "time",
                                     "eg_total_" + axis, grid) ** 2
            for axis in ("x", "y", "h")))
        formation_data[uav] = (
            grid, legacy_formation, paper_tracking, paper_graph)
        metrics["aircraft"]["UAV%d" % uav] = {
            "speed_rmse_0_30_mps": rmse(speed_error),
            "speed_rmse_8_30_mps": rmse(speed_error[evaluation]),
            "speed_mae_8_30_mps": float(np.mean(np.abs(speed_error[evaluation]))),
            "speed_max_abs_8_30_mps": float(np.max(np.abs(speed_error[evaluation]))),
            "legacy_formation_rmse_8_30_m": rmse(legacy_formation[evaluation]),
            "legacy_formation_max_8_30_m": float(np.max(legacy_formation[evaluation])),
            "paper_tracking_norm_rmse_8_30_m": rmse(paper_tracking[evaluation]),
            "paper_graph_norm_rmse_8_30_m": rmse(paper_graph[evaluation]),
        }

    fig, axes = plt.subplots(4, 2, figsize=(15, 13), sharex=True,
                             constrained_layout=True)
    for uav in range(1, 5):
        grid, reference, actual, error = speed_data[uav]
        left, right = axes[uav - 1]
        left.plot(grid, reference, color="black", linewidth=1.2,
                  label="Excel Vref")
        left.plot(grid, actual, color=COLORS[uav - 1], linewidth=0.9,
                  label="PX4/Gazebo Vactual")
        left.axvspan(0, 8, color="#bdbdbd", alpha=0.16)
        left.set_ylabel("Speed [m/s]")
        left.set_title("UAV%d speed" % uav)
        left.grid(alpha=0.25)
        left.legend(fontsize=8)
        right.plot(grid, error, color=COLORS[uav - 1], linewidth=0.9,
                   label="Vactual - Vref")
        right.axhline(0, color="black", linestyle="--", linewidth=0.7)
        right.axvspan(0, 8, color="#bdbdbd", alpha=0.16)
        value = metrics["aircraft"]["UAV%d" % uav]["speed_rmse_8_30_mps"]
        right.set_title("UAV%d signed error, RMSE[8,30)=%.3f m/s" % (uav, value))
        right.set_ylabel("Error [m/s]")
        right.grid(alpha=0.25)
    for axis in axes[-1]:
        axis.set_xlabel("Experiment time [s]")
    fig.suptitle("R17 P80 nominal speed tracking — complete formal 50 Hz grid",
                 fontsize=16)
    speed_path = args.output_directory / "speed_tracking_error_0_30.png"
    fig.savefig(speed_path, dpi=170)
    plt.close(fig)

    fig, axes = plt.subplots(2, 1, figsize=(14, 9), sharex=True,
                             constrained_layout=True)
    for uav in range(1, 5):
        grid, legacy, _paper_tracking, graph = formation_data[uav]
        legacy_rmse = metrics["aircraft"]["UAV%d" % uav][
            "legacy_formation_rmse_8_30_m"]
        graph_rmse = metrics["aircraft"]["UAV%d" % uav][
            "paper_graph_norm_rmse_8_30_m"]
        axes[0].plot(grid, legacy, color=COLORS[uav - 1], linewidth=0.9,
                     label="UAV%d RMSE=%.3f m" % (uav, legacy_rmse))
        axes[1].plot(grid, graph, color=COLORS[uav - 1], linewidth=0.9,
                     label="UAV%d RMSE=%.3f m" % (uav, graph_rmse))
    axes[0].set_title("Legacy relative formation error norm")
    axes[1].set_title("Paper unnormalized cooperative graph-error norm")
    for axis in axes:
        axis.axvspan(0, 8, color="#bdbdbd", alpha=0.16,
                     label="excluded startup" if axis is axes[0] else None)
        axis.set_ylabel("Error [m]")
        axis.grid(alpha=0.25)
        axis.legend(ncol=5, fontsize=8)
    axes[-1].set_xlabel("Experiment time [s]")
    fig.suptitle("R17 P80 nominal formation diagnostics", fontsize=16)
    formation_path = args.output_directory / "formation_error_0_30.png"
    fig.savefig(formation_path, dpi=170)
    plt.close(fig)

    with (args.output_directory / "speed_formation_metrics.yaml").open("w") as stream:
        yaml.safe_dump(metrics, stream, sort_keys=False)
    print(speed_path)
    print(formation_path)
    print(yaml.safe_dump(metrics, sort_keys=False))


if __name__ == "__main__":
    main()
