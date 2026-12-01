#!/usr/bin/env python3
"""Offline DT effective-channel calibration from a completed run.

Replicates the MATLAB identification in ``dt_based_diamond_5agents.m``
section 10: for each UAV and each logged channel ``[T, psi2, psi3]`` fit

    dX2_j = a_j + b_j * U_j

where ``X2 = [V, chi, gamma]`` comes from ``uavN_actual.csv`` and ``U``
comes from ``uavN_control_applied.csv``.  Derivatives use the same
movmean/gradient/movmean smoothing as the MATLAB source.

The output is a candidate YAML only.  It is never loaded by the online
controller automatically; activate it only after reviewing the reported
excitation and R^2 diagnostics.
"""

import argparse
import json
import math
from pathlib import Path

import numpy as np
import pandas as pd
import yaml

UAVS = (1, 2, 3, 4)
CHANNELS = ("T", "psi2", "psi3")
STATE_FIELDS = ("V", "chi", "gamma")


def movmean_shrink(values, window):
    """MATLAB movmean(..., 'Endpoints', 'shrink')."""
    if len(values) < 3 or window <= 1:
        return np.asarray(values, dtype=float)
    half = window // 2
    out = np.empty(len(values), dtype=float)
    for index in range(len(values)):
        lo = max(0, index - half)
        hi = min(len(values), index + half + 1)
        out[index] = float(np.mean(values[lo:hi]))
    return out


def smooth_derivative(signal, dt, window=11):
    """MATLAB smooth_derivative: movmean, gradient, movmean."""
    smoothed = movmean_shrink(signal, window)
    derivative = np.gradient(smoothed, dt)
    return movmean_shrink(derivative, window)


def fit_channel(command, derivative):
    good = np.isfinite(command) & np.isfinite(derivative)
    command = command[good]
    derivative = derivative[good]
    if len(command) <= 30:
        return None
    excitation = float(np.std(command))
    if excitation <= 1.0e-7:
        return None
    design = np.column_stack([np.ones(len(command)), command])
    theta, *_ = np.linalg.lstsq(design, derivative, rcond=None)
    residual = derivative - design @ theta
    total = derivative - float(np.mean(derivative))
    ss_res = float(np.sum(residual ** 2))
    ss_tot = float(np.sum(total ** 2))
    r_squared = 1.0 - ss_res / ss_tot if ss_tot > 0.0 else 0.0
    a_value = float(theta[0])
    b_value = float(theta[1])
    if abs(b_value) < 1.0e-4:
        b_value = (1.0 if b_value >= 0.0 else -1.0) * 1.0e-4
    return {
        "a_nom": a_value,
        "b_nom": b_value,
        "samples": int(len(command)),
        "command_std": excitation,
        "r_squared": float(r_squared),
    }


def calibrate_run(run_dir, start_time=2.0, window=11):
    result = {}
    for uav in UAVS:
        actual_path = run_dir / f"uav{uav}_actual.csv"
        control_path = run_dir / f"uav{uav}_control_applied.csv"
        if not actual_path.exists() or not control_path.exists():
            continue
        actual = pd.read_csv(actual_path)
        control = pd.read_csv(control_path)
        time = actual["Time"].to_numpy(dtype=float)
        if len(time) < 3:
            continue
        dt = float(np.median(np.diff(time)))
        chi = np.unwrap(actual["chi"].to_numpy(dtype=float))
        states = np.column_stack([
            actual["V"].to_numpy(dtype=float),
            chi,
            actual["gamma"].to_numpy(dtype=float),
        ])
        derivatives = np.column_stack([
            smooth_derivative(states[:, index], dt, window)
            for index in range(3)
        ])
        commands = np.column_stack([
            np.interp(time, control["Time"], control[channel])
            for channel in CHANNELS
        ])
        mask = time > start_time
        channels = {}
        for index, channel in enumerate(CHANNELS):
            fit = fit_channel(commands[mask, index], derivatives[mask, index])
            if fit is None:
                channels[channel] = {
                    "a_nom": 0.0,
                    "b_nom": 1.0,
                    "samples": int(mask.sum()),
                    "command_std": float(np.std(commands[mask, index])),
                    "r_squared": None,
                    "note": "insufficient excitation; MATLAB fallback a=0 b=1",
                }
            else:
                channels[channel] = fit
        result[f"UAV{uav}"] = channels
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True, type=Path, action="append")
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--start-time", type=float, default=2.0)
    parser.add_argument("--window", type=int, default=11)
    parser.add_argument("--label", default="dt_channel_model_candidate")
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)

    report = {}
    for run_dir in args.run_dir:
        key = run_dir.name
        report[key] = calibrate_run(run_dir, args.start_time, args.window)
    if not report:
        raise RuntimeError("no run directory contained calibration data")

    # Prefer the first run for the candidate; every run stays in the report
    # so cross-run stability can be reviewed before activation.
    primary = next(iter(report.values()))
    candidate = {
        "source": "offline regression dX2 = a + b*U",
        "matlab_reference": "/home/lu/dt_based_diamond_5agents.m section 10",
        "activation_status": "candidate_only_not_activated",
        "uavs": primary,
    }
    yaml_path = args.output_dir / f"{args.label}.yaml"
    yaml_path.write_text(
        yaml.safe_dump(candidate, sort_keys=False, allow_unicode=True),
        encoding="utf-8",
    )
    json_path = args.output_dir / f"{args.label}_report.json"
    json_path.write_text(
        json.dumps(report, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )

    for run_name, per_uav in report.items():
        print(run_name)
        for uav_name, channels in per_uav.items():
            parts = []
            for channel in CHANNELS:
                fit = channels[channel]
                r2 = fit["r_squared"]
                parts.append(
                    "%s b=%.4g (std=%.3g, R2=%s)"
                    % (channel, fit["b_nom"], fit["command_std"],
                       "n/a" if r2 is None else "%.3f" % r2)
                )
            print("  %s: %s" % (uav_name, " | ".join(parts)))
    print("candidate yaml: %s" % yaml_path)


if __name__ == "__main__":
    main()
