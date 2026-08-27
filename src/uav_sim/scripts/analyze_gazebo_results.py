#!/usr/bin/env python3
"""Recalculate paper metrics and plots from a GUI Gazebo export.

The calculation follows the GUI paper-mode definitions: evaluation begins at
8 s, tracking error is the three-dimensional position error, and formation
error is the norm of the mean pairwise relative-position error for each UAV.
"""

import argparse
import bisect
import csv
import json
import math
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from uav_sim.excel_workbook import UAV_NAMES, load_workbook


EVALUATION_START_TIME = 8.0


def read_actual_csv(path):
    with open(path, newline="") as stream:
        return [
            {name: float(value) for name, value in row.items()}
            for row in csv.DictReader(stream)
        ]


def reference_index(reference_times, time_value):
    index = bisect.bisect_right(reference_times, time_value + 1e-9) - 1
    return max(0, min(index, len(reference_times) - 1))


def rmse(values):
    return math.sqrt(sum(value * value for value in values) / len(values))


def wrap_angle(angle):
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def analyse(reference_path, export_dir):
    references = load_workbook(reference_path)
    reference_times = [row["Time"] for row in references[UAV_NAMES[0]]]
    actual = {
        name: read_actual_csv(
            os.path.join(export_dir, "%s_gazebo_actual.csv" % name.lower())
        )
        for name in UAV_NAMES
    }
    row_counts = {len(rows) for rows in actual.values()}
    if len(row_counts) != 1:
        raise ValueError("all four actual CSV files must have equal row counts")
    sample_count = row_counts.pop()
    for sample in range(sample_count):
        times = [actual[name][sample]["Time"] for name in UAV_NAMES]
        if max(times) - min(times) > 1e-9:
            raise ValueError("actual CSV time axes are not synchronized")

    series = {name: {} for name in UAV_NAMES}
    minimum_separation = math.inf
    evaluated_samples = 0
    for sample in range(sample_count):
        time_value = actual[UAV_NAMES[0]][sample]["Time"]
        ref_index = reference_index(reference_times, time_value)
        if time_value < EVALUATION_START_TIME - 1e-9:
            continue
        evaluated_samples += 1
        actual_positions = {
            name: np.asarray(
                [actual[name][sample][axis] for axis in ("x", "y", "h")],
                dtype=float,
            )
            for name in UAV_NAMES
        }
        desired_positions = {
            name: np.asarray(
                [references[name][ref_index][axis] for axis in ("x", "y", "h")],
                dtype=float,
            )
            for name in UAV_NAMES
        }
        for left in range(len(UAV_NAMES)):
            for right in range(left + 1, len(UAV_NAMES)):
                separation = np.linalg.norm(
                    actual_positions[UAV_NAMES[left]]
                    - actual_positions[UAV_NAMES[right]]
                )
                minimum_separation = min(minimum_separation, float(separation))
        for name in UAV_NAMES:
            row = actual[name][sample]
            reference = references[name][ref_index]
            position_error = actual_positions[name] - desired_positions[name]
            relative_errors = []
            for neighbor in UAV_NAMES:
                if neighbor == name:
                    continue
                relative_errors.append(
                    (actual_positions[name] - actual_positions[neighbor])
                    - (desired_positions[name] - desired_positions[neighbor])
                )
            formation_vector = np.mean(relative_errors, axis=0)
            values = series[name]
            values.setdefault("time", []).append(time_value)
            values.setdefault("tracking", []).append(
                float(np.linalg.norm(position_error))
            )
            values.setdefault("height", []).append(float(position_error[2]))
            values.setdefault("formation", []).append(
                float(np.linalg.norm(formation_vector))
            )
            values.setdefault("speed", []).append(row["V"] - reference["V"])
            values.setdefault("course", []).append(
                wrap_angle(row["chi"] - reference["chi"])
            )

    metrics = {}
    for name in UAV_NAMES:
        values = series[name]
        metrics[name] = {
            "samples": len(values["time"]),
            "tracking_rmse_m": rmse(values["tracking"]),
            "tracking_max_m": max(values["tracking"]),
            "height_rmse_m": rmse(values["height"]),
            "height_max_abs_m": max(abs(value) for value in values["height"]),
            "formation_rmse_m": rmse(values["formation"]),
            "formation_max_m": max(values["formation"]),
            "speed_rmse_mps": rmse(values["speed"]),
            "course_rmse_deg": math.degrees(rmse(values["course"])),
        }
    metrics["fleet"] = {
        "evaluation_start_s": EVALUATION_START_TIME,
        "evaluation_end_s": max(series[UAV_NAMES[0]]["time"]),
        "samples_per_uav": evaluated_samples,
        "mean_tracking_rmse_m": sum(
            metrics[name]["tracking_rmse_m"] for name in UAV_NAMES
        ) / len(UAV_NAMES),
        "mean_height_rmse_m": sum(
            metrics[name]["height_rmse_m"] for name in UAV_NAMES
        ) / len(UAV_NAMES),
        "mean_formation_rmse_m": sum(
            metrics[name]["formation_rmse_m"] for name in UAV_NAMES
        ) / len(UAV_NAMES),
        "minimum_separation_m": minimum_separation,
    }
    return references, actual, reference_times, series, metrics


def add_event_spans(axis):
    dos_events = (
        (10, 17), (15, 22), (20, 28), (35, 42),
        (40, 48), (50, 57), (65, 71),
    )
    fault_events = ((30, 90), (45, 90), (55, 90))
    for start, end in dos_events:
        axis.axvspan(start, end, color="#f59e0b", alpha=0.06, linewidth=0)
    for start, end in fault_events:
        axis.axvspan(start, end, color="#ef4444", alpha=0.025, linewidth=0)


def create_figure(references, actual, reference_times, series, output_path):
    colors = {
        "UAV1": "#2563eb", "UAV2": "#f59e0b",
        "UAV3": "#8b5cf6", "UAV4": "#10b981",
    }
    fig = plt.figure(figsize=(14, 10), constrained_layout=True)
    grid = fig.add_gridspec(3, 2)
    trajectory_axis = fig.add_subplot(grid[0, :])
    speed_axis = fig.add_subplot(grid[1, 0])
    height_axis = fig.add_subplot(grid[1, 1])
    tracking_axis = fig.add_subplot(grid[2, 0])
    formation_axis = fig.add_subplot(grid[2, 1])

    for name in UAV_NAMES:
        color = colors[name]
        ref = references[name]
        trajectory_axis.plot(
            [row["x"] for row in ref], [row["y"] for row in ref],
            linestyle="--", linewidth=1.2, color=color, alpha=0.75,
            label="%s reference" % name,
        )
        # Repeated start/end timestamps are harmless for plotting; retaining
        # them keeps this figure traceable to the exported file.
        rows = actual[name]
        trajectory_axis.plot(
            [row["x"] for row in rows], [row["y"] for row in rows],
            linewidth=1.1, color=color, label="%s actual" % name,
        )
        times = [row["Time"] for row in rows]
        ref_indices = [reference_index(reference_times, value) for value in times]
        speed_axis.plot(
            times, [references[name][index]["V"] for index in ref_indices],
            linestyle="--", linewidth=0.9, color=color, alpha=0.55,
        )
        speed_axis.plot(times, [row["V"] for row in rows], color=color, linewidth=1.0)
        height_axis.plot(
            times, [references[name][index]["h"] for index in ref_indices],
            linestyle="--", linewidth=0.9, color=color, alpha=0.55,
        )
        height_axis.plot(times, [row["h"] for row in rows], color=color, linewidth=1.0)
        tracking_axis.plot(series[name]["time"], series[name]["tracking"], color=color, linewidth=1.0, label=name)
        formation_axis.plot(series[name]["time"], series[name]["formation"], color=color, linewidth=1.0, label=name)

    trajectory_axis.set_title("Reference and Gazebo/PX4 Actual Trajectories")
    trajectory_axis.set_xlabel("x (m)")
    trajectory_axis.set_ylabel("y (m)")
    trajectory_axis.axis("equal")
    trajectory_axis.grid(True, alpha=0.25)
    trajectory_axis.legend(ncol=4, fontsize=8, loc="best")
    speed_axis.set_title("Speed magnitude: dashed reference / solid actual")
    speed_axis.set_ylabel("V (m/s)")
    height_axis.set_title("Altitude: dashed reference / solid actual")
    height_axis.set_ylabel("h (m)")
    tracking_axis.set_title("3-D Tracking Error (evaluation starts at 8 s)")
    tracking_axis.set_ylabel("error (m)")
    formation_axis.set_title("Formation Error")
    formation_axis.set_ylabel("error (m)")
    for axis in (speed_axis, height_axis, tracking_axis, formation_axis):
        add_event_spans(axis)
        axis.set_xlim(8, 90)
        axis.set_xlabel("experiment time (s)")
        axis.grid(True, alpha=0.25)
    tracking_axis.legend(ncol=2, fontsize=8)
    formation_axis.legend(ncol=2, fontsize=8)
    fig.suptitle(
        "Four-VTOL Combined DoS and Actuator-Fault Experiment\n"
        "orange shading: DoS windows; red shading: persistent fault windows",
        fontsize=14,
    )
    fig.savefig(output_path, dpi=180)
    plt.close(fig)


def write_metrics_csv(metrics, path):
    fields = (
        "UAV", "samples", "tracking_rmse_m", "tracking_max_m",
        "height_rmse_m", "height_max_abs_m", "formation_rmse_m",
        "formation_max_m", "speed_rmse_mps", "course_rmse_deg",
    )
    with open(path, "w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for name in UAV_NAMES:
            writer.writerow(dict(UAV=name, **metrics[name]))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--reference", required=True)
    parser.add_argument("--export-dir", required=True)
    parser.add_argument("--output-dir", required=True)
    arguments = parser.parse_args()
    output_dir = os.path.abspath(os.path.expanduser(arguments.output_dir))
    os.makedirs(output_dir, exist_ok=True)
    references, actual, reference_times, series, metrics = analyse(
        os.path.abspath(os.path.expanduser(arguments.reference)),
        os.path.abspath(os.path.expanduser(arguments.export_dir)),
    )
    with open(os.path.join(output_dir, "final_metrics.json"), "w") as stream:
        json.dump(metrics, stream, indent=2, sort_keys=True)
    write_metrics_csv(metrics, os.path.join(output_dir, "final_metrics.csv"))
    create_figure(
        references,
        actual,
        reference_times,
        series,
        os.path.join(output_dir, "final_gazebo_results.png"),
    )
    print(json.dumps(metrics, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
