#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Aggregate successful paper runs by scenario and controller."""

import argparse
import csv
import datetime
import os
import statistics
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import yaml


def mean_available(values):
    values = [float(value) for value in values if value is not None]
    return statistics.mean(values) if values else None


def discover_runs(results_root):
    runs = []
    for name in sorted(os.listdir(results_root)):
        run_dir = os.path.join(results_root, name)
        manifest_path = os.path.join(run_dir, "manifest.yaml")
        if not os.path.isdir(run_dir) or not os.path.isfile(manifest_path):
            continue
        with open(manifest_path, encoding="utf-8") as stream:
            manifest = yaml.safe_load(stream) or {}
        if not manifest.get("success", False):
            continue
        summary_path = os.path.join(run_dir, "analysis_summary.yaml")
        if not os.path.isfile(summary_path):
            summary_path = os.path.join(run_dir, "summary.yaml")
        if not os.path.isfile(summary_path):
            continue
        with open(summary_path, encoding="utf-8") as stream:
            summary = yaml.safe_load(stream) or {}
        aircraft = summary.get("aircraft", {})
        tracking = mean_available(
            [value.get("tracking_rmse_m") for value in aircraft.values()]
        )
        formation = mean_available(
            [value.get("formation_rmse_m") for value in aircraft.values()]
        )
        if tracking is None or formation is None:
            continue
        runs.append(
            {
                "run_id": manifest.get("run_id", name),
                "scenario": manifest["scenario"],
                "controller_mode": int(manifest["controller_mode"]),
                "controller_name": manifest.get("controller_name", "unknown"),
                "seed": manifest.get("gazebo_seed"),
                "tracking_rmse_m": tracking,
                "formation_rmse_m": formation,
                "minimum_separation_m": summary.get("minimum_pairwise_separation_m"),
            }
        )
    return runs


def aggregate(runs):
    groups = {}
    for run in runs:
        key = (run["scenario"], run["controller_mode"], run["controller_name"])
        groups.setdefault(key, []).append(run)
    rows = []
    for key, members in sorted(groups.items()):
        scenario, mode, name = key
        row = {
            "scenario": scenario,
            "controller_mode": mode,
            "controller_name": name,
            "runs": len(members),
        }
        for field in ("tracking_rmse_m", "formation_rmse_m", "minimum_separation_m"):
            values = [float(member[field]) for member in members if member[field] is not None]
            row[field + "_mean"] = statistics.mean(values) if values else None
            row[field + "_std"] = statistics.stdev(values) if len(values) >= 2 else 0.0 if values else None
            row[field + "_median"] = statistics.median(values) if values else None
        rows.append(row)
    return groups, rows


def write_outputs(output_dir, runs, groups, rows):
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    detail_path = os.path.join(output_dir, "paper_runs_%s.csv" % stamp)
    aggregate_path = os.path.join(output_dir, "paper_aggregate_%s.csv" % stamp)
    fields = (
        "run_id", "scenario", "controller_mode", "controller_name", "seed",
        "tracking_rmse_m", "formation_rmse_m", "minimum_separation_m",
    )
    with open(detail_path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(runs)
    aggregate_fields = (
        "scenario", "controller_mode", "controller_name", "runs",
        "tracking_rmse_m_mean", "tracking_rmse_m_std", "tracking_rmse_m_median",
        "formation_rmse_m_mean", "formation_rmse_m_std", "formation_rmse_m_median",
        "minimum_separation_m_mean", "minimum_separation_m_std", "minimum_separation_m_median",
    )
    with open(aggregate_path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=aggregate_fields)
        writer.writeheader()
        writer.writerows(rows)

    labels = []
    tracking_groups = []
    formation_groups = []
    for (scenario, mode, _name), members in sorted(groups.items()):
        labels.append("%s\nC%d" % (scenario, mode))
        tracking_groups.append([member["tracking_rmse_m"] for member in members])
        formation_groups.append([member["formation_rmse_m"] for member in members])
    figure, axes = plt.subplots(2, 1, figsize=(max(10, len(labels) * 0.9), 8))
    axes[0].boxplot(tracking_groups, labels=labels, showmeans=True)
    axes[0].set_ylabel("Mean tracking RMSE (m)")
    axes[1].boxplot(formation_groups, labels=labels, showmeans=True)
    axes[1].set_ylabel("Mean formation RMSE (m)")
    for axis in axes:
        axis.grid(True, axis="y", alpha=0.25)
        axis.tick_params(axis="x", labelrotation=35)
    figure.tight_layout()
    plot_path = os.path.join(output_dir, "paper_aggregate_%s.png" % stamp)
    figure.savefig(plot_path, dpi=220)
    plt.close(figure)
    return detail_path, aggregate_path, plot_path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results-root", default="~/uav_sim_results")
    parser.add_argument("--output-dir", default="")
    arguments = parser.parse_args()
    results_root = os.path.abspath(os.path.expanduser(arguments.results_root))
    output_dir = (
        os.path.abspath(os.path.expanduser(arguments.output_dir))
        if arguments.output_dir else results_root
    )
    if not os.path.isdir(results_root):
        parser.error("results root does not exist: %s" % results_root)
    os.makedirs(output_dir, exist_ok=True)
    runs = discover_runs(results_root)
    if not runs:
        parser.error("no successful paper runs with summary data were found")
    groups, rows = aggregate(runs)
    outputs = write_outputs(output_dir, runs, groups, rows)
    print("Successful runs: %d; groups: %d" % (len(runs), len(groups)))
    for path in outputs:
        print(path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
