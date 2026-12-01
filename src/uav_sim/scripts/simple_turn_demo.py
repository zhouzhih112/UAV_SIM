#!/usr/bin/env python3
"""Separate 90-degree left-turn workbook and measured SIL result plots.

Never overwrites the default workbook or changes controller parameters.
The formation offsets stay fixed in the world frame, as in the baseline.
"""
import argparse
import hashlib
import json
import shutil
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import numpy as np
import pandas as pd
import yaml

from uav_sim.excel_workbook import (
    COLUMNS, LINK_NAMES, UAV_NAMES, load_workbook, load_communication_links,
    write_numeric_workbook,
)

ROOT = Path(__file__).resolve().parents[1]
COLORS = ("#0072B2", "#D55E00", "#009E73", "#CC79A7")


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def prepare(out):
    source = ROOT / "data/UAV_dataset_4uav_ros_vtol_combined.xlsx"
    target = out / "turn_90deg_reference.xlsx"
    if target.exists():
        raise RuntimeError("Refusing to overwrite an existing demo workbook")
    out.mkdir(parents=True, exist_ok=True)
    original_sha = sha(source)
    workbook = load_workbook(str(source))
    links = load_communication_links(str(source))
    sheets, trajectories = [], []
    t = np.array([row["Time"] for row in workbook["UAV1"]])
    s = np.clip((t - 20.0) / 45.0, 0, 1)
    chi = (np.pi / 2) * (10*s**3 - 15*s**4 + 6*s**5)
    chi_dot = (np.pi / 2) / 45 * (30*s**2 - 60*s**3 + 30*s**4)
    assert np.all(np.diff(chi) >= -1e-12)
    max_bank, max_kinematic_error = 0.0, 0.0
    for name in UAV_NAMES:
        df = pd.DataFrame(workbook[name])
        v = df.V.to_numpy()
        gamma = df.gamma.to_numpy()
        vx, vy = v*np.cos(gamma)*np.cos(chi), v*np.cos(gamma)*np.sin(chi)
        dt = np.diff(t)
        df["x"] = df.x.iloc[0] + np.r_[0, np.cumsum((vx[1:]+vx[:-1])*dt/2)]
        df["y"] = df.y.iloc[0] + np.r_[0, np.cumsum((vy[1:]+vy[:-1])*dt/2)]
        df["chi"] = chi
        df["mu"] = np.arctan2(v*chi_dot, 9.80665)
        df["p"] = np.gradient(df.mu.to_numpy(), t)
        df["r"] = chi_dot*np.cos(gamma)
        df["psi2"] = df.alpha*np.sin(df.mu)
        df["psi3"] = df.alpha*np.cos(df.mu)
        # V/h/gamma/alpha/beta/q/T and event labels remain as in the source.
        # The nominal scenario disables all event injection at runtime.
        assert np.isfinite(df[list(COLUMNS)].to_numpy()).all()
        max_bank = max(max_bank, float(np.abs(np.degrees(df.mu)).max()))
        kinematic_error = np.linalg.norm(np.column_stack((
            np.gradient(df.x, t)-vx, np.gradient(df.y, t)-vy)), axis=1)
        max_kinematic_error = max(max_kinematic_error, float(kinematic_error.max()))
        sheets.append((name, COLUMNS, df[list(COLUMNS)].to_numpy().tolist()))
        trajectories.append(df)
    for df in trajectories[1:]:
        offset = df[["x", "y", "h"]].to_numpy()-trajectories[0][["x", "y", "h"]].to_numpy()
        assert np.max(np.abs(offset-offset[0])) < 1e-7
    assert max_bank < 15.0
    assert max_kinematic_error < 0.01
    if links:
        columns = ("Time",) + LINK_NAMES
        sheets.append(("Communication_Links", columns,
                       [[row[key] for key in columns] for row in links]))
    write_numeric_workbook(str(target), sheets)
    assert sha(source) == original_sha
    snap = out / "baseline_snapshot"
    snap.mkdir(exist_ok=True)
    files = ["scripts/resilient_trajectory_controller.py", "src/uav_sim/resilient_control.py",
             "config/resilient_controller_common.yaml", "launch/paper_experiment.launch",
             "launch/fixed_wing_backend.launch", "src/uav_sim/tracking_start.py"]
    hashes = {}
    for filename in files:
        destination = snap / filename
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT / filename, destination)
        hashes[filename] = sha(ROOT / filename)
    scenario_source = ROOT / "config/paper_scenarios_single_fault_runtime.yaml"
    shutil.copy2(scenario_source, out / "scenario.yaml")
    details = dict(original_workbook_sha256=original_sha,
                   demo_workbook_sha256=sha(target), scenario="nominal",
                   controller="resilient_trajectory_controller.py", controller_mode=2,
                   dt_speed_test_mode="OFF", hil_execution_mode="sil",
                   turn_interval_s=[20, 65], turn_angle_deg=90,
                   source_rate_hz=80, control_rate_hz=50,
                   formation="unchanged world-fixed offsets; not heading-rotating",
                   source_heading_range_deg=np.degrees([
                       min(row["chi"] for row in workbook["UAV1"]),
                       max(row["chi"] for row in workbook["UAV1"])]).tolist(),
                   max_reference_bank_deg=max_bank,
                   max_horizontal_kinematic_error_mps=max_kinematic_error,
                   frozen_source_hashes=hashes)
    (out / "demo_specification.json").write_text(json.dumps(details, indent=2))
    fig, ax = plt.subplots(figsize=(8, 7))
    for name, color, df in zip(UAV_NAMES, COLORS, trajectories):
        ax.plot(df.x, df.y, color=color, label=name)
        ax.scatter(df.x.iloc[0], df.y.iloc[0], color=color, marker="o")
        ax.scatter(df.x.iloc[-1], df.y.iloc[-1], color=color, marker="^")
    ax.set(xlabel="East / x [m]", ylabel="North / y [m]",
           title="90-degree left turn: reference preview only")
    ax.axis("equal"); ax.grid(alpha=.25); ax.legend()
    fig.tight_layout(); fig.savefig(out / "reference_preview.png", dpi=180); plt.close(fig)
    print(json.dumps(details, indent=2))


def analyze(out):
    run = out / "nominal_90s"
    manifest = yaml.safe_load((run / "manifest.yaml").read_text())
    if not manifest.get("success") or manifest.get("approach_abort"):
        raise RuntimeError("Run failed integrity gate; no successful demo claimed")
    actual = [pd.read_csv(run / ("uav%d_actual.csv" % i)) for i in range(1, 5)]
    refs = [pd.read_csv(run / ("uav%d_reference.csv" % i)) for i in range(1, 5)]
    # Native actual CSVs are asynchronous. The separate 50-Hz recorder grid
    # contains interpolated rows; do not silently substitute it here.
    assert manifest["formal_logging"]["formal_written_samples"] == [4500]*4
    for a in actual:
        assert len(a) > 1 and np.all(np.diff(a.Time) >= 0)
        assert a.Time.iloc[0] < 0.1 and a.Time.iloc[-1] > 89.9
        assert np.isfinite(a[["x", "y", "h", "V", "chi", "formation_error_reference"]]).all().all()
    plots = out / "analysis"; plots.mkdir(exist_ok=True)
    plt.rcParams.update({"font.size": 12, "axes.labelsize": 13, "lines.linewidth": 1.3})
    fig, ax = plt.subplots(figsize=(9, 8))
    for name, c, a, r in zip(UAV_NAMES, COLORS, actual, refs):
        ax.plot(r.x, r.y, color=c, linestyle="--", alpha=.65)
        ax.plot(a.x, a.y, color=c, label=name)
        ax.scatter(a.x.iloc[-1], a.y.iloc[-1], color=c, marker="^")
    ax.set(xlabel="East / x [m]", ylabel="North / y [m]",
           title="Measured closed-loop turn — solid: actual; dashed: reference")
    ax.axis("equal"); ax.grid(alpha=.25); ax.legend()
    fig.tight_layout(); fig.savefig(plots / "01_turn_trajectory.png", dpi=180)
    fig.savefig(plots / "01_turn_trajectory.pdf"); plt.close(fig)
    metrics = {}
    for key, column, ylabel, scale in [("speed", "V", "Speed [m/s]", 1),
                                      ("course", "chi", "Course angle [deg]", 180/np.pi)]:
        fig, axes = plt.subplots(4, 1, figsize=(10, 9), sharex=True)
        for name, c, a, r, ax in zip(UAV_NAMES, COLORS, actual, refs, axes):
            ref = np.interp(a.Time, r.Time, r[column])
            ax.axvspan(20, 65, color="#eef2f6")
            ax.plot(a.Time, ref*scale, "k--", label="Reference")
            ax.plot(a.Time, a[column]*scale, color=c, label="Actual")
            ax.set(ylabel=ylabel, title=name, xlim=(0, 90)); ax.grid(alpha=.25)
            if key == "speed":
                metrics[name] = {"speed_rmse_mps": float(np.sqrt(np.mean((a.V-ref)**2))),
                                 "formation_rmse_m": float(np.sqrt(np.mean(a.formation_error_reference**2))),
                                 "formation_peak_m": float(a.formation_error_reference.max()),
                                 "altitude_rmse_m": float(np.sqrt(np.mean((a.h-np.interp(a.Time,r.Time,r.h))**2))),
                                 "final_course_deg": float(np.degrees(a.chi.iloc[-1])),
                                 "finite_actual": bool(np.isfinite(a[["x", "y", "h", "V", "chi"]]).all().all())}
        axes[0].legend(ncol=2); axes[-1].set_xlabel("Time [s]")
        fig.tight_layout(); fig.savefig(plots / ("02_"+key+"_tracking.png"), dpi=180)
        fig.savefig(plots / ("02_"+key+"_tracking.pdf")); plt.close(fig)
    fig, ax = plt.subplots(figsize=(10, 4.5))
    ax.axvspan(20, 65, color="#eef2f6", label="Turning interval")
    for name, c, a in zip(UAV_NAMES, COLORS, actual):
        ax.plot(a.Time, a.formation_error_reference, color=c, label=name)
    ax.set(xlabel="Time [s]", ylabel="Formation error norm [m]", xlim=(0, 90))
    ax.grid(alpha=.25); ax.legend(ncol=5, loc="lower center", bbox_to_anchor=(.5, 1.01), frameon=False)
    fig.tight_layout(); fig.savefig(plots / "03_formation_error.png", dpi=180)
    fig.savefig(plots / "03_formation_error.pdf"); plt.close(fig)
    report = {"success": manifest["success"], "approach_abort": manifest["approach_abort"],
              "samples": manifest.get("formal_logging", {}).get("formal_written_samples"),
              "actual_raw_samples": [len(a) for a in actual],
              "raw_duplicate_timestamps": [int(a.Time.duplicated().sum()) for a in actual],
              "formal_grid_interpolated_samples": manifest["formal_logging"].get("interpolated_samples_per_uav"),
              "metrics_source": "native actual CSV; sample-weighted RMSE; no display smoothing",
              "metrics_interval_s": [0, 90], "uav": metrics}
    (plots / "summary.json").write_text(json.dumps(report, indent=2))
    # Replay measured samples only: no trajectory or flight-state fabrication.
    fig, ax = plt.subplots(figsize=(7, 7))
    trails, markers = [], []
    for name, c, a, r in zip(UAV_NAMES, COLORS, actual, refs):
        ax.plot(r.x, r.y, color=c, linestyle="--", alpha=.35, linewidth=.8)
        trails.append(ax.plot([], [], color=c, label=name)[0])
        markers.append(ax.plot([], [], "o", color=c, markersize=7)[0])
    ax.set(xlabel="East / x [m]", ylabel="North / y [m]")
    ax.axis("equal"); ax.grid(alpha=.25); ax.legend(loc="upper left")
    title = ax.set_title("Recorded flight replay")
    fig.tight_layout()
    frames = np.arange(0, 90, .5)
    def update(now):
        for a, line, marker in zip(actual, trails, markers):
            index = min(int(np.searchsorted(a.Time.to_numpy(), now)), len(a)-1)
            line.set_data(a.x.iloc[:index+1], a.y.iloc[:index+1])
            marker.set_data([a.x.iloc[index]], [a.y.iloc[index]])
        title.set_text("Measured flight replay | t = %.1f s" % now)
        return trails + markers + [title]
    animation = FuncAnimation(fig, update, frames=frames, blit=False)
    animation.save(plots / "04_measured_turn_replay.gif", writer=PillowWriter(fps=15), dpi=100)
    plt.close(fig)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=("prepare", "analyze"))
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    (prepare if args.action == "prepare" else analyze)(args.out)
