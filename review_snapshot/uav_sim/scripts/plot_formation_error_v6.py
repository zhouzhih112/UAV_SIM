#!/usr/bin/env python3
"""Offline formation-error plot from completed paper-experiment CSV files."""

import argparse
import csv
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


COLORS = ("#1976d2", "#ef6c00", "#009e73", "#cc79a7")


def read_csv(path):
    with open(path, newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def plot(run_dir, out):
    frames = []
    for index in range(1, 5):
        rows = read_csv(os.path.join(run_dir, f"uav{index}_actual.csv"))
        time = [float(row["Time"]) for row in rows]
        error = [float(row["formation_error_reference"]) for row in rows]
        frames.append((time, error))

    fig, axes = plt.subplots(2, 2, figsize=(14, 8), sharex=True, sharey=True,
                             constrained_layout=True)
    all_values = []
    for index, (ax, (time, error)) in enumerate(zip(axes.flat, frames), 1):
        formal = [value for t, value in zip(time, error) if 8.0 <= t < 90.0]
        rmse = math.sqrt(sum(value * value for value in formal) / len(formal))
        ax.plot(time, error, color=COLORS[index - 1], linewidth=0.85,
                label=f"UAV{index}  RMSE={rmse:.3f} m")
        all_values.extend(error)
        ax.axvspan(0.0, 8.0, color="#bdbdbd", alpha=0.18,
                   label="excluded startup" if index == 1 else None)
        ax.axhline(0.0, color="black", linewidth=0.7, linestyle="--")
        ax.set_title(f"UAV{index}")
        ax.grid(alpha=0.25)
        ax.legend(loc="upper right", fontsize=9)
    for ax in axes[1, :]:
        ax.set_xlabel("Experiment time [s]")
    for ax in axes[:, 0]:
        ax.set_ylabel("Formation error [m]")
    limit = max(0.5, max(abs(value) for value in all_values) * 1.08)
    for ax in axes.flat:
        ax.set_xlim(0.0, 90.0)
        ax.set_ylim(-0.05, limit)
    fig.suptitle("4-UAV formation error — R7 nominal clean-start result",
                 fontsize=16)
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    fig.savefig(out, dpi=180)
    plt.close(fig)

    overlay = os.path.splitext(out)[0] + "_overlay.png"
    fig, ax = plt.subplots(figsize=(13, 5.5), constrained_layout=True)
    for index, (time, error) in enumerate(frames, 1):
        ax.plot(time, error, color=COLORS[index - 1], linewidth=0.9,
                label=f"UAV{index}")
    ax.axvspan(0.0, 8.0, color="#bdbdbd", alpha=0.18,
               label="excluded startup")
    ax.axhline(0.0, color="black", linewidth=0.8, linestyle="--")
    ax.set(xlim=(0.0, 90.0), xlabel="Experiment time [s]",
           ylabel="Formation error [m]",
           title="4-UAV formation error overlay — R7")
    ax.grid(alpha=0.25)
    ax.legend(ncol=5)
    fig.savefig(overlay, dpi=180)
    plt.close(fig)
    print(out)
    print(overlay)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    plot(args.run_dir, args.out)


if __name__ == "__main__":
    main()
