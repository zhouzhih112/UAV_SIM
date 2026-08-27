#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Create publication-oriented summary tables and figures from one run."""

import argparse
import csv
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import yaml

from uav_sim.excel_workbook import UAV_NAMES


ERROR_PLOT_Y_MAX_M = 20.0


def read_numeric_csv(path):
    with open(path, newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        return [
            {key: float(value) for key, value in row.items()}
            for row in reader
        ]


def active_event_windows(config, scenario):
    options = config["scenarios"][scenario]
    dos = config.get("dos_events", []) if options["dos_enabled"] else []
    faults = config.get("fault_events", []) if options["faults_enabled"] else []
    return dos, faults


def add_event_spans(axis, dos_events, fault_events, labels=False):
    dos_label = "DoS" if labels else None
    fault_label = "Actuator fault" if labels else None
    for index, event in enumerate(dos_events):
        axis.axvspan(
            float(event["start"]), float(event["end"]),
            color="#F59E0B", alpha=0.10,
            label=dos_label if index == 0 else None,
        )
    for index, event in enumerate(fault_events):
        axis.axvspan(
            float(event["start"]), float(event["end"]),
            color="#EF4444", alpha=0.07,
            label=fault_label if index == 0 else None,
        )


def summarize(run_dir, actual_data):
    summary = {"aircraft": {}}
    for name in UAV_NAMES:
        rows = actual_data[name]
        tracking = [
            row.get("tracking_error_reference", row["tracking_error"])
            for row in rows
        ]
        formation = [
            row.get("formation_error_reference", row["formation_error"])
            for row in rows
        ]
        horizontal = [
            row["horizontal_error_reference"]
            for row in rows
            if "horizontal_error_reference" in row
        ]
        height = [
            row["height_error_reference"]
            for row in rows
            if "height_error_reference" in row
        ]
        summary["aircraft"][name] = {
            "samples": len(rows),
            "tracking_rmse_m": (
                math.sqrt(sum(value * value for value in tracking) / len(tracking))
                if tracking else None
            ),
            "tracking_max_m": max(tracking) if tracking else None,
            "horizontal_rmse_m": (
                math.sqrt(sum(value * value for value in horizontal) / len(horizontal))
                if horizontal else None
            ),
            "horizontal_max_m": max(horizontal) if horizontal else None,
            "height_rmse_m": (
                math.sqrt(sum(value * value for value in height) / len(height))
                if height else None
            ),
            "height_max_abs_m": max((abs(value) for value in height), default=None),
            "height_mean_signed_m": (
                sum(height) / len(height) if height else None
            ),
            "formation_rmse_m": (
                math.sqrt(sum(value * value for value in formation) / len(formation))
                if formation else None
            ),
            "formation_max_m": max(formation) if formation else None,
        }

    minimum = float("inf")
    length = min(len(actual_data[name]) for name in UAV_NAMES)
    for row_index in range(length):
        positions = [
            (
                actual_data[name][row_index]["x"],
                actual_data[name][row_index]["y"],
                actual_data[name][row_index]["h"],
            )
            for name in UAV_NAMES
        ]
        for left in range(len(positions)):
            for right in range(left + 1, len(positions)):
                distance = math.sqrt(
                    sum(
                        (positions[left][axis] - positions[right][axis]) ** 2
                        for axis in range(3)
                    )
                )
                minimum = min(minimum, distance)
    summary["minimum_pairwise_separation_m"] = (
        minimum if math.isfinite(minimum) else None
    )
    with open(os.path.join(run_dir, "analysis_summary.yaml"), "w", encoding="utf-8") as stream:
        yaml.safe_dump(summary, stream, allow_unicode=True, sort_keys=False)
    with open(
        os.path.join(run_dir, "analysis_summary.csv"),
        "w", newline="", encoding="utf-8",
    ) as stream:
        writer = csv.writer(stream)
        writer.writerow(
            (
                "UAV", "samples", "tracking_rmse_m", "tracking_max_m",
                "horizontal_rmse_m", "horizontal_max_m",
                "height_rmse_m", "height_max_abs_m", "height_mean_signed_m",
                "formation_rmse_m", "formation_max_m",
                "minimum_pairwise_separation_m",
            )
        )
        for name in UAV_NAMES:
            row = summary["aircraft"][name]
            writer.writerow(
                (
                    name,
                    row["samples"],
                    row["tracking_rmse_m"],
                    row["tracking_max_m"],
                    row["horizontal_rmse_m"],
                    row["horizontal_max_m"],
                    row["height_rmse_m"],
                    row["height_max_abs_m"],
                    row["height_mean_signed_m"],
                    row["formation_rmse_m"],
                    row["formation_max_m"],
                    summary["minimum_pairwise_separation_m"],
                )
            )
    return summary


def plot_errors(run_dir, actual_data, dos_events, fault_events):
    has_height_error = any(
        "height_error_reference" in row
        for rows in actual_data.values()
        for row in rows[:1]
    )
    row_count = 3 if has_height_error else 2
    figure, axes = plt.subplots(row_count, 1, figsize=(11, 9), sharex=True)
    colors = ("#2563EB", "#16A34A", "#9333EA", "#DC2626")
    for name, color in zip(UAV_NAMES, colors):
        rows = actual_data[name]
        axes[0].plot(
            [row["Time"] for row in rows],
            [row.get("tracking_error_reference", row["tracking_error"]) for row in rows],
            label=name, color=color, linewidth=1.2,
        )
        if has_height_error:
            axes[1].plot(
                [row["Time"] for row in rows],
                [row["height_error_reference"] for row in rows],
                label=name, color=color, linewidth=1.2,
            )
        axes[-1].plot(
            [row["Time"] for row in rows],
            [row.get("formation_error_reference", row["formation_error"]) for row in rows],
            label=name, color=color, linewidth=1.2,
        )
    add_event_spans(axes[0], dos_events, fault_events, labels=True)
    for axis in axes[1:]:
        add_event_spans(axis, dos_events, fault_events)
    axes[0].set_ylabel("Tracking error (m)")
    axes[0].set_ylim(0.0, ERROR_PLOT_Y_MAX_M)
    if has_height_error:
        axes[1].set_ylabel("Height error (m)")
        axes[1].axhline(0.0, color="#111827", linewidth=0.7, alpha=0.6)
    axes[-1].set_ylabel("Formation error (m)")
    axes[-1].set_ylim(0.0, ERROR_PLOT_Y_MAX_M)
    axes[-1].set_xlabel("Excel time (s)")
    axes[0].legend(ncol=6, fontsize=8)
    for axis in axes:
        axis.grid(True, alpha=0.25)
    figure.tight_layout()
    figure.savefig(os.path.join(run_dir, "tracking_and_formation_errors.png"), dpi=220)
    plt.close(figure)


def plot_trajectories(run_dir, actual_data, reference_data):
    figure = plt.figure(figsize=(10, 8))
    axis = figure.add_subplot(111, projection="3d")
    colors = ("#2563EB", "#16A34A", "#9333EA", "#DC2626")
    for name, color in zip(UAV_NAMES, colors):
        reference = reference_data[name]
        actual = actual_data[name]
        axis.plot(
            [row["x"] for row in reference],
            [row["y"] for row in reference],
            [row["h"] for row in reference],
            linestyle="--", linewidth=0.9, color=color, alpha=0.55,
        )
        axis.plot(
            [row["x"] for row in actual],
            [row["y"] for row in actual],
            [row["h"] for row in actual],
            linewidth=1.4, color=color, label=name,
        )
    axis.set_xlabel("x (m)")
    axis.set_ylabel("y (m)")
    axis.set_zlabel("h (m)")
    axis.legend()
    figure.tight_layout()
    figure.savefig(os.path.join(run_dir, "trajectory_3d.png"), dpi=220)
    plt.close(figure)


def plot_control(run_dir, name="UAV1"):
    lower = name.lower()
    paths = {
        kind: os.path.join(run_dir, "%s_control_%s.csv" % (lower, kind))
        for kind in ("nominal", "precompensated", "applied")
    }
    if not all(os.path.isfile(path) for path in paths.values()):
        return
    data = {kind: read_numeric_csv(path) for kind, path in paths.items()}
    figure, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    styles = {
        "nominal": ("#2563EB", "-"),
        "precompensated": ("#F59E0B", "--"),
        "applied": ("#DC2626", ":"),
    }
    for axis, field in zip(axes, ("T", "psi2", "psi3")):
        for kind in ("nominal", "precompensated", "applied"):
            rows = data[kind]
            color, linestyle = styles[kind]
            axis.plot(
                [row["Time"] for row in rows],
                [row[field] for row in rows],
                color=color, linestyle=linestyle, linewidth=1.1, label=kind,
            )
        axis.set_ylabel(field)
        axis.grid(True, alpha=0.25)
    axes[0].legend(ncol=3)
    axes[-1].set_xlabel("Excel time (s)")
    figure.tight_layout()
    figure.savefig(os.path.join(run_dir, "%s_control_comparison.png" % lower), dpi=220)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True, help="paper run result directory")
    arguments = parser.parse_args()
    run_dir = os.path.abspath(os.path.expanduser(arguments.run_dir))
    manifest_path = os.path.join(run_dir, "manifest.yaml")
    config_path = os.path.join(run_dir, "scenario_resolved.yaml")
    if not os.path.isfile(manifest_path) or not os.path.isfile(config_path):
        parser.error("run directory must contain manifest.yaml and scenario_resolved.yaml")
    with open(manifest_path, encoding="utf-8") as stream:
        manifest = yaml.safe_load(stream)
    with open(config_path, encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    actual_data = {}
    reference_data = {}
    for name in UAV_NAMES:
        lower = name.lower()
        actual_path = os.path.join(run_dir, "%s_actual.csv" % lower)
        reference_path = os.path.join(run_dir, "%s_reference.csv" % lower)
        if not os.path.isfile(actual_path) or not os.path.isfile(reference_path):
            parser.error("missing CSV output for %s" % name)
        actual_data[name] = read_numeric_csv(actual_path)
        reference_data[name] = read_numeric_csv(reference_path)
        if not actual_data[name]:
            parser.error("%s_actual.csv contains no samples" % lower)
    evaluation_start = float(manifest.get("evaluation_start_time_s", 0.0))
    actual_data = {
        name: [
            row for row in rows
            if row["Time"] >= evaluation_start - 1e-9
        ]
        for name, rows in actual_data.items()
    }
    if any(not rows for rows in actual_data.values()):
        parser.error(
            "no actual samples remain after evaluation_start_time_s=%.3f"
            % evaluation_start
        )
    dos_events, fault_events = active_event_windows(config, manifest["scenario"])
    summary = summarize(run_dir, actual_data)
    plot_errors(run_dir, actual_data, dos_events, fault_events)
    plot_trajectories(run_dir, actual_data, reference_data)
    plot_control(run_dir)
    print(yaml.safe_dump(summary, allow_unicode=True, sort_keys=False).strip())
    print("Analysis written to: %s" % run_dir)
    return 0


if __name__ == "__main__":
    sys.exit(main())
