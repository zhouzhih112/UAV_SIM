#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R11-B A/B audit for the MAVROS state-output Nyquist artifact.

The analyzer deliberately consumes completed runs only.  It compares the
legacy ``OFF`` state consumer with the opt-in causal timestamp resampler and
does not alter a controller parameter or replay a signal.  The state-source
CSV is the controller's own timestamped atomic snapshot diagnostic; PX4 is
read from the recorded ``vehicle_local_position`` ULog when available.
"""

import argparse
import csv
import glob
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

try:
    from pyulog import ULog
except ImportError:  # pragma: no cover - only affects environments without ULog
    ULog = None

UAVS = (1, 2, 3, 4)
AXES = ("x", "y", "z")
FS = 100.0
_PX4_CACHE = {}


def f(row, key, default=np.nan):
    try:
        value = float(row[key])
    except (KeyError, TypeError, ValueError):
        return float(default)
    return value if math.isfinite(value) else float(default)


def read_csv(path):
    if not os.path.isfile(path):
        return []
    with open(path, newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def read_yaml(path):
    if not os.path.isfile(path):
        return {}
    with open(path, encoding="utf-8") as stream:
        return yaml.safe_load(stream) or {}


def finite(values):
    return np.asarray([float(v) for v in values if math.isfinite(float(v))],
                      dtype=float)


def rms(values):
    values = finite(values)
    return float(np.sqrt(np.mean(values * values))) if len(values) else np.nan


def pctl(values, percentile):
    values = finite(values)
    return float(np.percentile(values, percentile)) if len(values) else np.nan


def points(times, values):
    pairs = sorted((float(t), float(v)) for t, v in zip(times, values)
                   if math.isfinite(float(t)) and math.isfinite(float(v)))
    unique = []
    for t, v in pairs:
        if unique and abs(t - unique[-1][0]) < 1.0e-9:
            unique[-1] = (t, 0.5 * (unique[-1][1] + v))
        else:
            unique.append((t, v))
    return unique


def uniform(times, values, begin, end, fs=FS):
    pairs = points(times, values)
    if len(pairs) < 16:
        return np.array([]), np.array([])
    t = np.asarray([p[0] for p in pairs])
    v = np.asarray([p[1] for p in pairs])
    lo, hi = max(float(begin), t[0]), min(float(end), t[-1])
    if hi <= lo:
        return np.array([]), np.array([])
    grid = lo + np.arange(int(math.floor((hi - lo) * fs)) + 1) / fs
    return grid, np.interp(grid, t, v)


def detrend(values):
    values = np.asarray(values, dtype=float)
    if len(values) < 3:
        return values - np.mean(values) if len(values) else values
    x = np.arange(len(values), dtype=float)
    return values - np.polyval(np.polyfit(x, values, 1), x)


def spectrum(times, values, begin, end, fs=FS):
    grid, signal = uniform(times, values, begin, end, fs)
    if len(signal) < 32:
        return np.array([]), np.array([]), grid, signal
    signal = detrend(signal)
    window = np.hanning(len(signal))
    scale = max(float(np.mean(window)), 1.0e-12)
    spec = np.abs(np.fft.rfft(signal * window)) * 2.0 / (len(signal) * scale)
    return np.fft.rfftfreq(len(signal), 1.0 / fs), spec, grid, signal


def band_amp(times, values, begin, end):
    freq, spec, _grid, _signal = spectrum(times, values, begin, end)
    mask = (freq >= 24.0) & (freq <= 26.0)
    return float(np.max(spec[mask])) if np.any(mask) else np.nan


def find_ulog(run_dir, uav):
    pattern = os.path.join(run_dir, "px4", "sitl_standard_vtol_%d" % (uav - 1),
                           "log", "**", "*.ulg")
    paths = glob.glob(pattern, recursive=True)
    return max(paths, key=os.path.getmtime) if paths else None


def px4_position(run_dir, uav, start_ros, axis, begin, end):
    path = find_ulog(run_dir, uav)
    if ULog is None or path is None:
        return [], []
    try:
        if path not in _PX4_CACHE:
            log = ULog(path)
            names = {item.name for item in log.data_list}
            topic = ("vehicle_local_position" if "vehicle_local_position" in names
                     else "estimator_local_position" if "estimator_local_position" in names
                     else None)
            if topic is None:
                _PX4_CACHE[path] = None
            else:
                data = log.get_dataset(topic).data
                _PX4_CACHE[path] = (
                    np.asarray(data["timestamp"], dtype=float) / 1.0e6,
                    {"x": np.asarray(data["y"], dtype=float),
                     "y": np.asarray(data["x"], dtype=float),
                     "z": -np.asarray(data["z"], dtype=float)},
                )
        cached = _PX4_CACHE.get(path)
        if cached is None:
            return [], []
        timestamp, position = cached
        t = timestamp - start_ros
        values = position[axis]
        mask = (t >= begin) & (t <= end) & np.isfinite(values)
        return t[mask].tolist(), values[mask].tolist()
    except Exception:
        return [], []


def load_run(path):
    manifest = read_yaml(os.path.join(path, "manifest.yaml"))
    timing = os.path.join(path, "timing")
    state_rows = read_csv(os.path.join(timing, "r11_state_resample_diagnostics.csv"))
    formation_rows = read_csv(os.path.join(timing, "formation_timing_diagnostics.csv"))
    timing_rows = read_csv(os.path.join(timing, "timing_diagnostics.csv"))
    return {
        "path": path,
        "id": manifest.get("run_id", os.path.basename(path)),
        "manifest": manifest,
        "start_ros": float(manifest.get("experiment_start_ros_time", 0.0)),
        "state": state_rows,
        "formation": formation_rows,
        "timing": timing_rows,
    }


def state_series(run, uav, field_prefix, axis, begin, end):
    key = "%s_position_%s" % (field_prefix, axis)
    times, values = [], []
    for row in run["state"]:
        if int(f(row, "uav_id", -1)) != uav:
            continue
        t = f(row, "experiment_time")
        value = f(row, key)
        if begin <= t <= end and math.isfinite(value):
            times.append(t); values.append(value)
    return times, values


def formation_series(run, uav, begin, end):
    times, values = [], []
    for row in run["formation"]:
        if int(f(row, "uav_id", -1)) != uav:
            continue
        t = f(row, "experiment_time")
        value = f(row, "formation_error_control")
        if begin <= t <= end and math.isfinite(value):
            times.append(t); values.append(value)
    return times, values


def relative_series(run, uav, axis, begin, end):
    by_time = {}
    for row in run["state"]:
        t = f(row, "experiment_time")
        if not (begin <= t <= end):
            continue
        uid = int(f(row, "uav_id", -1))
        value = f(row, "resampled_position_%s" % axis)
        if uid in UAVS and math.isfinite(value):
            by_time.setdefault(round(t, 6), {})[uid] = value
    times, values = [], []
    for t, values_by_uav in sorted(by_time.items()):
        if len(values_by_uav) != len(UAVS) or uav not in values_by_uav:
            continue
        centroid = np.mean([values_by_uav[i] for i in UAVS])
        times.append(t); values.append(values_by_uav[uav] - centroid)
    return times, values


def state_age_metrics(run, begin, end):
    raw, consumed, skew = [], [], []
    grouped = {}
    for row in run["state"]:
        t = f(row, "experiment_time")
        if not (begin <= t <= end):
            continue
        raw.append(f(row, "raw_state_age_ms"))
        consumed.append(f(row, "resampled_state_age_ms"))
        grouped.setdefault(round(t, 6), []).append(f(row, "resampled_source_stamp"))
    for stamps in grouped.values():
        stamps = finite(stamps)
        if len(stamps) == len(UAVS):
            skew.append(1000.0 * (np.max(stamps) - np.min(stamps)))
    return {
        "raw_age_p95_ms": pctl(raw, 95), "raw_age_p99_ms": pctl(raw, 99),
        "consumed_age_p95_ms": pctl(consumed, 95),
        "consumed_age_p99_ms": pctl(consumed, 99),
        "source_skew_p95_ms": pctl(skew, 95),
    }


def effective_rate(run, begin, end):
    by_uav = {}
    for row in run["timing"]:
        controller_time = f(row, "controller_time") - run["start_ros"]
        if not (begin <= controller_time <= end):
            continue
        uid = int(f(row, "uav_id", -1))
        by_uav.setdefault(uid, []).append(controller_time)
    rates = []
    for values in by_uav.values():
        values = np.unique(np.asarray(finite(values)))
        dt = np.diff(values)
        dt = dt[(dt > 1.0e-5) & np.isfinite(dt)]
        if len(dt):
            rates.append(1.0 / np.mean(dt))
    return float(np.min(rates)) if rates else np.nan


def alternating_corr(times, values, begin, end):
    _grid, signal = uniform(times, values, begin, end, FS)
    if len(signal) < 8 or np.std(signal) <= 1.0e-12:
        return np.nan
    signal = detrend(signal)
    alternating = np.where(np.arange(len(signal)) % 2 == 0, 1.0, -1.0)
    return float(np.corrcoef(signal, alternating)[0, 1])


def control_tracking_metrics(run, begin, end):
    path = os.path.join(run["path"], "timing", "control_execution_diagnostics.csv")
    rows = read_csv(path)
    heading, bank, pr, pitch, gamma = [], [], [], [], []
    for row in rows:
        t = f(row, "mission_time")
        if not (begin <= t <= end):
            continue
        heading.append(f(row, "heading_error_wrapped"))
        bank.append(f(row, "roll_tracking_error"))
        pr.append(np.hypot(f(row, "p_actual"), f(row, "r_actual")))
        pitch.append(f(row, "pitch_tracking_error"))
        gamma.append(f(row, "actual_gamma") - f(row, "desired_gamma"))
    return {
        "heading_rmse_rad": rms(heading),
        "bank_rmse_rad": rms(bank),
        "pr_rms_rad_s": rms(pr),
        "pitch_rmse_rad": rms(pitch),
        "gamma_rmse_rad": rms(gamma),
    }


def write_csv(path, header, rows):
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream); writer.writerow(header); writer.writerows(rows)


def plot_ab(runs, out_dir, begin, end, kind):
    fig, axes = plt.subplots(4, 3, figsize=(15, 11), sharex=True)
    for col, axis in enumerate(AXES):
        for row, uav in enumerate(UAVS):
            ax = axes[row, col]
            for label, run in runs:
                prefix = "raw" if kind == "raw" else "resampled"
                t, v = state_series(run, uav, prefix, axis, begin, end)
                freq, spec, _grid, _values = spectrum(t, v, begin, end)
                if len(freq):
                    ax.plot(freq, spec, lw=0.8, label=label)
            ax.axvspan(24, 26, color="#d55e00", alpha=0.13)
            ax.set_xlim(0, 50)
            ax.set_title("UAV%d %s" % (uav, axis)); ax.grid(alpha=0.25)
            if row == 3: ax.set_xlabel("frequency [Hz]")
            if col == 0: ax.set_ylabel("amplitude [m]")
    axes[0, 0].legend(fontsize=8)
    fig.suptitle("R11-B %s state position" % ("source" if kind == "raw" else "consumed"))
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, "ab_raw_state_spectrum.png"), dpi=150); plt.close(fig)


def plot_formation_time(runs, out_dir, begin, end):
    fig, axes = plt.subplots(4, 1, figsize=(13, 9), sharex=True)
    for label, run in runs:
        for row, uav in enumerate(UAVS):
            t, v = formation_series(run, uav, begin, end)
            if t:
                grid, values = uniform(t, v, begin, end)
                if len(grid): axes[row].plot(grid, values, lw=0.7, label=label)
            axes[row].set_ylabel("UAV%d [m]" % uav); axes[row].grid(alpha=0.25)
    axes[-1].set_xlabel("mission time [s]"); axes[0].legend(fontsize=8)
    fig.suptitle("R11-B formation error time series")
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, "ab_formation_time_series.png"), dpi=150); plt.close(fig)


def plot_spectrum(runs, out_dir, begin, end, kind, filename, ylabel):
    fig, axes = plt.subplots(4, 3, figsize=(15, 11), sharex=True)
    for col, axis in enumerate(AXES):
        for row, uav in enumerate(UAVS):
            ax = axes[row, col]
            for label, run in runs:
                if kind == "relative":
                    t, v = relative_series(run, uav, axis, begin, end)
                else:
                    t, v = formation_series(run, uav, begin, end)
                freq, spec, _grid, _sig = spectrum(t, v, begin, end)
                if len(freq): ax.plot(freq, spec, lw=0.8, label=label)
            ax.axvspan(24, 26, color="#d55e00", alpha=0.13)
            ax.set_xlim(0, 50); ax.set_title("UAV%d %s" % (uav, axis)); ax.grid(alpha=0.25)
            if row == 3: ax.set_xlabel("frequency [Hz]")
            if col == 0: ax.set_ylabel(ylabel)
    axes[0, 0].legend(fontsize=8)
    fig.suptitle("R11-B %s spectrum" % kind); fig.tight_layout()
    fig.savefig(os.path.join(out_dir, filename), dpi=150); plt.close(fig)


def plot_age(runs, out_dir, begin, end):
    fig, ax = plt.subplots(figsize=(12, 5))
    for label, run in runs:
        t, v = [], []
        for row in run["state"]:
            tt = f(row, "experiment_time")
            age = f(row, "resampled_state_age_ms")
            if begin <= tt <= end and math.isfinite(age): t.append(tt); v.append(age)
        if t: ax.plot(t, v, lw=0.7, label=label)
    ax.set_xlabel("mission time [s]"); ax.set_ylabel("consumed state age [ms]")
    ax.grid(alpha=0.25); ax.legend(); fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "ab_state_age.png"), dpi=150); plt.close(fig)


def plot_tracking(runs, out_dir, begin, end):
    fig, axes = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
    for label, run in runs:
        t, v = [], []
        for row in run["timing"]:
            tt = f(row, "controller_time") - run["start_ros"]
            dt = f(row, "controller_dt_ms")
            if begin <= tt <= end and math.isfinite(dt): t.append(tt); v.append(dt)
        if t: axes[0].plot(t, v, lw=0.7, label=label)
        # Heading/bank tracking is represented by the existing control
        # execution diagnostics when r9 diagnostics were enabled.
        path = os.path.join(run["path"], "timing", "control_execution_diagnostics.csv")
        rows = read_csv(path)
        t, h, b = [], [], []
        for row in rows:
            tt = f(row, "mission_time")
            if begin <= tt <= end:
                h.append(abs(f(row, "heading_error_wrapped")))
                b.append(abs(f(row, "roll_actual") - f(row, "roll_command")))
                t.append(tt)
        if t:
            axes[1].plot(t, h, lw=0.7, label=label + " |heading|")
            axes[1].plot(t, b, lw=0.7, ls="--", label=label + " |bank|")
    axes[0].set_ylabel("controller dt [ms]"); axes[1].set_ylabel("tracking error [rad]")
    axes[1].set_xlabel("mission time [s]")
    for ax in axes: ax.grid(alpha=0.25); ax.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, "ab_control_tracking.png"), dpi=150); plt.close(fig)


def analyze(args):
    os.makedirs(args.out_dir, exist_ok=True)
    pairs = [("Baseline_I", load_run(args.baseline_i)), ("Fixed_I", load_run(args.fixed_i)),
             ("Baseline_J", load_run(args.baseline_j)), ("Fixed_J", load_run(args.fixed_j))]
    begin, end = float(args.begin), float(args.end)
    spectrum_rows, summary_rows, timing_rows, tracking_rows = [], [], [], []
    for label, run in pairs:
        manifest = run["manifest"]
        valid = (manifest.get("scenario") == "nominal" and
                 manifest.get("success") is True and
                 manifest.get("approach_abort") is not True)
        for uav in UAVS:
            for axis in AXES:
                raw_t, raw_v = state_series(run, uav, "raw", axis, begin, end)
                con_t, con_v = state_series(run, uav, "resampled", axis, begin, end)
                px_t, px_v = px4_position(run["path"], uav, run["start_ros"], axis, begin, end)
                for layer, tt, vv in (("mavros_raw", raw_t, raw_v),
                                      ("controller_consumed", con_t, con_v),
                                      ("px4_internal", px_t, px_v)):
                    spectrum_rows.append([label, uav, axis, layer, band_amp(tt, vv, begin, end), len(tt)])
                relative_t, relative_v = relative_series(run, uav, axis, begin, end)
                spectrum_rows.append([label, uav, axis, "relative_centroid", band_amp(relative_t, relative_v, begin, end), len(relative_t)])
                for layer, tt, vv in (("mavros_raw", raw_t, raw_v), ("controller_consumed", con_t, con_v)):
                    grid, values = uniform(tt, vv, begin, end)
                    px_grid, px_values = uniform(px_t, px_v, begin, end)
                    n = min(len(values), len(px_values))
                    tracking_rows.append([label, uav, axis, layer + "_minus_px4_rms", rms(values[:n] - px_values[:n]) if n else np.nan])
                    if px_t and tt:
                        px_at_state = np.interp(np.asarray(tt), np.asarray(px_t), np.asarray(px_v))
                        tracking_rows.append([label, uav, axis,
                                              layer + "_minus_px4_alternating_corr",
                                              alternating_corr(tt,
                                                               np.asarray(vv) - px_at_state,
                                                               begin, end)])
            ft, fv = formation_series(run, uav, begin, end)
            summary_rows.append([label, uav, rms(fv), np.max(finite(fv)) if len(finite(fv)) else np.nan,
                                 band_amp(ft, fv, begin, end)])
        ages = state_age_metrics(run, begin, end)
        timing_rows.append([label, valid, effective_rate(run, begin, end), ages["raw_age_p95_ms"], ages["raw_age_p99_ms"], ages["consumed_age_p95_ms"], ages["consumed_age_p99_ms"], ages["source_skew_p95_ms"]])
        for metric, value in control_tracking_metrics(run, begin, end).items():
            tracking_rows.append([label, 0, "all", metric, value])

    write_csv(os.path.join(args.out_dir, "ab_spectrum_summary.csv"),
              ["run", "uav_id", "axis", "layer", "amp_24_26", "samples"], spectrum_rows)
    write_csv(os.path.join(args.out_dir, "ab_summary.csv"),
              ["run", "uav_id", "formation_rmse", "formation_max", "formation_amp_24_26"], summary_rows)
    write_csv(os.path.join(args.out_dir, "ab_timing_summary.csv"),
              ["run", "valid", "controller_rate_hz_min", "raw_age_p95_ms", "raw_age_p99_ms", "consumed_age_p95_ms", "consumed_age_p99_ms", "source_skew_p95_ms"], timing_rows)
    write_csv(os.path.join(args.out_dir, "ab_tracking_summary.csv"),
              ["run", "uav_id", "axis", "metric", "value"], tracking_rows)

    plot_spectrum(pairs, args.out_dir, begin, end, "relative", "ab_relative_position_spectrum.png", "amplitude [m]")
    plot_spectrum(pairs, args.out_dir, begin, end, "formation", "ab_formation_spectrum.png", "amplitude [m]")
    plot_ab(pairs, args.out_dir, begin, end, "raw")
    plot_formation_time(pairs, args.out_dir, begin, end)
    plot_age(pairs, args.out_dir, begin, end)
    plot_tracking(pairs, args.out_dir, begin, end)

    # Acceptance is deliberately conservative: every independent pair must
    # meet the amplitude and timing thresholds, while the report retains the
    # raw values for human review.
    rows = {r[0]: r for r in timing_rows}
    validations = []
    for base, fixed in (("Baseline_I", "Fixed_I"), ("Baseline_J", "Fixed_J")):
        base_amp = [r[4] for r in spectrum_rows if r[0] == base and r[3] == "controller_consumed"]
        fixed_amp = [r[4] for r in spectrum_rows if r[0] == fixed and r[3] == "controller_consumed"]
        base_form = [r[4] for r in spectrum_rows if r[0] == base and r[3] == "relative_centroid"]
        fixed_form = [r[4] for r in spectrum_rows if r[0] == fixed and r[3] == "relative_centroid"]
        base_amp = np.asarray([x for x in base_amp if math.isfinite(x)])
        fixed_amp = np.asarray([x for x in fixed_amp if math.isfinite(x)])
        base_form = np.asarray([x for x in base_form if math.isfinite(x)])
        fixed_form = np.asarray([x for x in fixed_form if math.isfinite(x)])
        controller_ratio = (float(np.median(fixed_amp) / np.median(base_amp))
                            if len(base_amp) and len(fixed_amp) else np.nan)
        formation_ratio = (float(np.median(fixed_form) / np.median(base_form))
                           if len(base_form) and len(fixed_form) else np.nan)
        validations.append({
            "pair": base + "_vs_" + fixed,
            "controller_amp_ratio": controller_ratio,
            "formation_amp_ratio": formation_ratio,
            "pass": bool(math.isfinite(controller_ratio)
                          and math.isfinite(formation_ratio)
                          and controller_ratio <= 0.20
                          and formation_ratio <= 0.30),
        })
    timing_pass = all(math.isfinite(float(rows[name][2])) and float(rows[name][2]) >= 49.0
                      for name in rows if name.startswith("Fixed"))
    alternating_values = [abs(float(r[4])) for r in tracking_rows
                          if "alternating_corr" in str(r[3])
                          and math.isfinite(float(r[4]))]
    alternating_pass = bool(alternating_values and max(alternating_values) < 0.20)
    formation_gate = True
    formation_lines = []
    for base, fixed in (("Baseline_I", "Fixed_I"), ("Baseline_J", "Fixed_J")):
        for uav in UAVS:
            base_values = [r[2] for r in summary_rows
                           if r[0] == base and r[1] == uav]
            fixed_values = [r[2] for r in summary_rows
                            if r[0] == fixed and r[1] == uav]
            if not base_values or not fixed_values:
                formation_gate = False
                continue
            ratio = fixed_values[0] / base_values[0] if abs(base_values[0]) > 1.0e-12 else np.nan
            passed = bool(math.isfinite(ratio) and ratio <= 1.05)
            formation_gate = formation_gate and passed
            formation_lines.append(
                "- %s UAV%d formation RMSE ratio %.4f — %s" %
                (base + " vs " + fixed, uav, ratio,
                 "PASS" if passed else "FAIL"))
    overall = bool(validations and all(item["pass"] for item in validations)
                   and timing_pass and alternating_pass and formation_gate)
    report = ["# R11-B MAVROS Nyquist artifact A/B audit", "", "- Window: %.3f to %.3f s" % (begin, end),
              "- PX4 estimator, controller gains, physics, Excel and scenario flags were not changed.",
              "- Option A high-rate PX4 ROS source: unavailable in this runtime; evaluated Option B timestamp-aware resampling.", ""]
    report.append("## Timing and validity\n")
    report.append("```csv\nrun,valid,controller_rate_hz_min,raw_age_p95_ms,raw_age_p99_ms,consumed_age_p95_ms,consumed_age_p99_ms,source_skew_p95_ms")
    report.extend(",".join(str(x) for x in row) for row in timing_rows)
    report.append("```\n")
    report.append("## Pair decisions\n")
    report.extend(
        "- %s: controller-consumed ratio %.4g (>=80%% reduction), relative-position ratio %.4g (>=70%% reduction) — %s" %
        (v["pair"], v["controller_amp_ratio"], v["formation_amp_ratio"],
         "PASS" if v["pass"] else "FAIL") for v in validations)
    report.append("- Controller effective-rate gate: %s" % ("PASS" if timing_pass else "FAIL"))
    report.append("- Alternating residual correlation gate (|rho| < 0.2): %s; max |rho|=%.4g" %
                  ("PASS" if alternating_pass else "FAIL",
                   max(alternating_values) if alternating_values else np.nan))
    report.append("- Formation RMSE no-regression gate (<= +5%%): %s" % ("PASS" if formation_gate else "FAIL"))
    report.extend(formation_lines)
    report.append("\n## Final classification\n")
    report.append("**%s**" % ("A/B PASS — timestamp-aware causal resampling" if overall else "E — acceptance not demonstrated; no further tuning performed"))
    with open(os.path.join(args.out_dir, "REPORT.md"), "w", encoding="utf-8") as stream:
        stream.write("\n".join(report) + "\n")
    with open(os.path.join(args.out_dir, "run_validity.yaml"), "w", encoding="utf-8") as stream:
        run_metadata = []
        for label, run in pairs:
            mode = sorted({str(row.get("mode", "")) for row in run["state"]
                           if row.get("mode")})
            run_metadata.append({"run": label, "path": run["path"],
                                "scenario": run["manifest"].get("scenario"),
                                "success": run["manifest"].get("success"),
                                "approach_abort": run["manifest"].get("approach_abort"),
                                "state_fix_modes": mode})
        yaml.safe_dump({"overall_pass": overall, "pairs": validations,
                        "timing_pass": timing_pass,
                        "alternating_corr_gate": alternating_pass,
                        "formation_rmse_gate": formation_gate,
                        "runs": run_metadata},
                       stream, sort_keys=False)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--baseline-i", required=True)
    parser.add_argument("--fixed-i", required=True)
    parser.add_argument("--baseline-j", required=True)
    parser.add_argument("--fixed-j", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--begin", type=float, default=8.0)
    parser.add_argument("--end", type=float, default=90.0)
    analyze(parser.parse_args())


if __name__ == "__main__":
    main()
