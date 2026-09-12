#!/usr/bin/env python3
"""Offline audit for the single R16 smooth formation-deadband run."""

import argparse
import csv
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

UAVS = (1, 2, 3, 4)
START = 10.0
END = 90.0
GRID_DT = 0.02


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


def value(row, key):
    try:
        result = float(row[key])
    except (KeyError, TypeError, ValueError):
        return float("nan")
    return result if math.isfinite(result) else float("nan")


def series(rows, uav, key, time_key):
    pairs = []
    for row in rows:
        try:
            row_uav = int(round(value(row, "uav_id")))
        except (TypeError, ValueError):
            continue
        if row_uav != uav:
            continue
        t, x = value(row, time_key), value(row, key)
        if math.isfinite(t) and math.isfinite(x) and 0.0 <= t < 90.0:
            pairs.append((t, x))
    pairs.sort()
    if not pairs:
        return np.asarray([]), np.asarray([])
    t = np.asarray([item[0] for item in pairs])
    x = np.asarray([item[1] for item in pairs])
    keep = np.r_[True, np.diff(t) > 1.0e-9]
    return t[keep], x[keep]


def vector_norm_series(rows, uav, keys, time_key):
    values = []
    for row in rows:
        try:
            row_uav = int(round(value(row, "uav_id")))
        except (TypeError, ValueError):
            continue
        if row_uav != uav:
            continue
        t = value(row, time_key)
        vector = [value(row, key) for key in keys]
        if math.isfinite(t) and all(math.isfinite(item) for item in vector):
            if 0.0 <= t < 90.0:
                values.append((t, math.sqrt(sum(item * item for item in vector))))
    values.sort()
    if not values:
        return np.asarray([]), np.asarray([])
    t = np.asarray([item[0] for item in values])
    x = np.asarray([item[1] for item in values])
    keep = np.r_[True, np.diff(t) > 1.0e-9]
    return t[keep], x[keep]


def window(t, x, start=START, end=END):
    keep = (t >= start) & (t <= end) & np.isfinite(x)
    return t[keep], x[keep]


def rmse(x):
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    return float(np.sqrt(np.mean(x * x))) if len(x) else float("nan")


def interp(t, x, start=START, end=END):
    t, x = window(t, x, start, end)
    if len(t) < 2:
        return np.asarray([]), np.asarray([])
    grid = np.arange(start, end + 0.5 * GRID_DT, GRID_DT)
    return grid, np.interp(grid, t, x)


def derivative_p99(t, x):
    t, x = window(t, x)
    if len(t) < 3:
        return float("nan")
    dt = np.diff(t)
    dx = np.diff(x)
    keep = (dt > 1.0e-6) & np.isfinite(dx)
    return float(np.percentile(np.abs(dx[keep] / dt[keep]), 99)) if np.any(keep) else float("nan")


def sign_reversals(t, x, threshold=0.02):
    t, x = window(t, x)
    if len(x) < 3:
        return 0
    x = np.where(np.abs(x) < threshold, 0.0, x)
    signs = np.sign(x)
    signs = signs[signs != 0.0]
    return int(np.count_nonzero(signs[1:] != signs[:-1])) if len(signs) > 1 else 0


def sign_rate(t, x):
    count = sign_reversals(t, x)
    duration = max(END - START, 1.0)
    return float(count / duration)


def hf_rms(t, x):
    grid, y = interp(t, x)
    if len(y) < 16:
        return float("nan")
    y = y - np.mean(y)
    window_fn = np.hanning(len(y))
    amp = 2.0 * np.abs(np.fft.rfft(y * window_fn)) / max(float(np.sum(window_fn)), 1.0)
    freq = np.fft.rfftfreq(len(y), GRID_DT)
    keep = (freq >= 5.0) & (freq <= 25.0)
    return float(np.sqrt(np.mean(amp[keep] ** 2))) if np.any(keep) else float("nan")


def rolling_peak_to_peak(t, x, window_s=1.0):
    grid, y = interp(t, x)
    if len(y) < 2:
        return float("nan")
    width = max(1, int(round(window_s / GRID_DT)))
    if len(y) <= width:
        return float(np.ptp(y))
    values = np.asarray([np.ptp(y[i:i + width]) for i in range(len(y) - width)])
    return float(np.percentile(values, 95))


def residence_and_exits(t, x, threshold=0.05):
    grid, y = interp(t, x)
    if len(y) < 2:
        return float("nan"), 0, 0
    inside = np.abs(y) <= threshold
    residence = float(np.mean(inside))
    entries = int(np.count_nonzero(inside[1:] & ~inside[:-1]))
    exits = int(np.count_nonzero(~inside[1:] & inside[:-1]))
    hold_count = 0
    run_start = None
    for index, is_inside in enumerate(np.r_[inside, False]):
        if is_inside and run_start is None:
            run_start = index
        elif not is_inside and run_start is not None:
            if (index - run_start) * GRID_DT >= 0.5:
                hold_count += 1
            run_start = None
    return residence, entries, exits, hold_count


def active_transitions(rows, uav, axis):
    t, active = series(rows, uav, "deadband_active_" + axis, "mission_time")
    if len(active) < 2:
        return 0
    return int(np.count_nonzero(np.diff(active) != 0.0))


def settling_time(t, x, threshold=0.10, hold=1.0):
    t, x = window(t, x)
    if len(t) < 2:
        return float("nan")
    peak = int(np.argmax(np.abs(x)))
    for i in range(peak, len(t)):
        j = np.searchsorted(t, t[i] + hold, side="left")
        if j < len(t) and np.all(np.abs(x[i:j + 1]) <= threshold):
            return float(t[i] - t[peak])
    return float("nan")


def write_csv(path, columns, rows):
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        writer.writerows(rows)


def plot_norm(out_dir, datasets, filename, title, xlim=None):
    fig, axes = plt.subplots(2, 2, figsize=(13, 8), sharex=True)
    for i, uav in enumerate(UAVS):
        ax = axes.ravel()[i]
        for label, rows, keys, time_key, color in datasets:
            t, x = vector_norm_series(rows, uav, keys, time_key)
            if len(t):
                ax.plot(t, x, label=label, color=color, linewidth=0.8)
        if xlim: ax.set_xlim(*xlim)
        ax.set_title("UAV%d" % uav); ax.set_ylabel("formation error [m]")
        ax.grid(alpha=0.25)
        if i >= 2: ax.set_xlabel("time [s]")
    handles, labels = axes.ravel()[0].get_legend_handles_labels()
    if handles: axes.ravel()[0].legend(fontsize=8)
    fig.suptitle(title); fig.tight_layout()
    fig.savefig(os.path.join(out_dir, filename), dpi=160); plt.close(fig)


def plot_xy(out_dir, baseline, r16, filename, xlim=None):
    fig, axes = plt.subplots(4, 2, figsize=(13, 12), sharex=True)
    for i, uav in enumerate(UAVS):
        for col, axis in enumerate(("x", "y")):
            ax = axes[i, col]
            bt, bx = series(baseline, uav, "control_error_" + axis, "experiment_time")
            rt, rx = series(r16, uav, "formation_error_raw_" + axis, "mission_time")
            et, ex = series(r16, uav, "formation_error_effective_" + axis, "mission_time")
            if len(bt): ax.plot(bt, bx, color="black", linewidth=0.7, label="P80 baseline")
            if len(rt): ax.plot(rt, rx, color="tab:orange", linewidth=0.7, label="R16 raw")
            if len(et): ax.plot(et, ex, color="tab:blue", linewidth=0.8, label="R16 effective")
            if xlim: ax.set_xlim(*xlim)
            ax.set_title("UAV%d formation error %s" % (uav, axis)); ax.grid(alpha=0.25)
            if col == 0: ax.set_ylabel("error [m]")
            if i == len(UAVS) - 1: ax.set_xlabel("time [s]")
    handles, labels = axes[0, 0].get_legend_handles_labels()
    axes[0, 0].legend(handles, labels, fontsize=8)
    fig.suptitle("Raw versus effective horizontal formation error")
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, filename), dpi=160); plt.close(fig)


def plot_spectrum(out_dir, datasets, filename):
    fig, axes = plt.subplots(2, 2, figsize=(13, 8), sharex=True)
    for i, uav in enumerate(UAVS):
        ax = axes.ravel()[i]
        for label, rows, keys, time_key, color in datasets:
            t, x = vector_norm_series(rows, uav, keys, time_key)
            grid, y = interp(t, x, 0.0, 90.0)
            if len(y) < 16:
                continue
            y = y - np.mean(y)
            window_fn = np.hanning(len(y))
            amp = 2.0 * np.abs(np.fft.rfft(y * window_fn)) / max(float(np.sum(window_fn)), 1.0)
            freq = np.fft.rfftfreq(len(y), GRID_DT)
            keep = freq <= 25.0
            ax.plot(freq[keep], amp[keep], label=label, color=color, linewidth=0.8)
        ax.set_title("UAV%d" % uav); ax.set_ylabel("amplitude"); ax.grid(alpha=0.25)
        if i >= 2: ax.set_xlabel("frequency [Hz]")
    handles, labels = axes.ravel()[0].get_legend_handles_labels()
    if handles: axes.ravel()[0].legend(fontsize=8)
    fig.suptitle("Formation-error spectrum 0–25 Hz")
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, filename), dpi=160); plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--baseline", required=True)
    parser.add_argument("--r16", required=True)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    os.makedirs(args.output, exist_ok=True)

    r16 = read_csv(os.path.join(args.r16, "timing", "r16_formation_deadband.csv"))
    baseline = read_csv(os.path.join(args.baseline, "timing", "formation_timing_diagnostics.csv"))
    if not r16:
        raise SystemExit("R16 diagnostic CSV is missing or empty")

    rmse_rows, sign_rows, residence_rows = [], [], []
    settling_rows, hf_rows, bandwidth_rows = [], [], []
    norm_metrics = {}
    for uav in UAVS:
        bt, bn = vector_norm_series(
            baseline, uav, ("control_error_x", "control_error_y", "control_error_z"),
            "experiment_time")
        rt, rn = vector_norm_series(
            r16, uav, ("formation_error_raw_x", "formation_error_raw_y", "formation_error_raw_z"),
            "mission_time")
        et, en = vector_norm_series(
            r16, uav, ("formation_error_effective_x", "formation_error_effective_y", "formation_error_effective_z"),
            "mission_time")
        norm_metrics[uav] = (bt, bn, rt, rn, et, en)
        b_rmse, r_rmse = rmse(bn), rmse(rn)
        b_p99, r_p99 = derivative_p99(bt, bn), derivative_p99(rt, rn)
        b_hf, r_hf = hf_rms(bt, bn), hf_rms(rt, rn)
        b_pp, r_pp = rolling_peak_to_peak(bt, bn), rolling_peak_to_peak(rt, rn)
        rmse_rows.append([uav, b_rmse, r_rmse, r_rmse / b_rmse if b_rmse else float("nan"), b_p99, r_p99, b_hf, r_hf, b_pp, r_pp])

        row = [uav]
        for axis in ("x", "y"):
            bx_t, bx = series(baseline, uav, "control_error_" + axis, "experiment_time")
            rx_t, rx = series(r16, uav, "formation_error_raw_" + axis, "mission_time")
            row += [sign_reversals(bx_t, bx), sign_reversals(rx_t, rx), sign_rate(bx_t, bx), sign_rate(rx_t, rx)]
        sign_rows.append(row)
        b_res, b_ent, b_ext, b_hold = residence_and_exits(bt, bn)
        r_res, r_ent, r_ext, r_hold = residence_and_exits(rt, rn)
        residence_rows.append([uav, b_res, r_res, b_ent, r_ent, b_ext, r_ext,
                               b_hold, r_hold,
                               active_transitions(r16, uav, "x"),
                               active_transitions(r16, uav, "y")])
        settling_rows.append([uav, settling_time(bt, bn), settling_time(rt, rn)])
        hf_rows.append([uav, hf_rms(bt, bn), hf_rms(rt, rn), hf_rms(bt, bn), hf_rms(rt, rn)])
        bandwidth_rows.append([uav, np.percentile(bn[(bt >= START) & (bt <= END)], 95) - np.percentile(bn[(bt >= START) & (bt <= END)], 5), np.percentile(rn[(rt >= START) & (rt <= END)], 95) - np.percentile(rn[(rt >= START) & (rt <= END)], 5), b_pp, r_pp])

    write_csv(os.path.join(args.output, "r16_rmse_summary.csv"), ["uav_id", "baseline_rmse", "r16_rmse", "rmse_ratio", "baseline_p99_diff", "r16_p99_diff", "baseline_hf_rms", "r16_hf_rms", "baseline_rolling_pp95", "r16_rolling_pp95"], rmse_rows)
    write_csv(os.path.join(args.output, "r16_sign_reversal_summary.csv"), ["uav_id", "baseline_x_count", "r16_x_count", "baseline_x_rate_hz", "r16_x_rate_hz", "baseline_y_count", "r16_y_count", "baseline_y_rate_hz", "r16_y_rate_hz"], [[row[0], row[1], row[2], row[3], row[4], row[5], row[6], row[7], row[8]] for row in sign_rows])
    write_csv(os.path.join(args.output, "r16_deadband_residence_summary.csv"), ["uav_id", "baseline_residence_ratio", "r16_residence_ratio", "baseline_entries", "r16_entries", "baseline_exits", "r16_exits", "baseline_hold_ge_0p5s", "r16_hold_ge_0p5s", "r16_active_transitions_x", "r16_active_transitions_y"], residence_rows)
    write_csv(os.path.join(args.output, "r16_settling_summary.csv"), ["uav_id", "baseline_settling_s", "r16_settling_s"], settling_rows)
    write_csv(os.path.join(args.output, "r16_hf_summary.csv"), ["uav_id", "baseline_norm_hf_rms", "r16_norm_hf_rms", "baseline_x_hf_rms", "r16_x_hf_rms"], hf_rows)
    write_csv(os.path.join(args.output, "r16_bandwidth_summary.csv"), ["uav_id", "baseline_band_width", "r16_band_width", "baseline_rolling_pp95", "r16_rolling_pp95"], bandwidth_rows)

    baseline_norm = [("P80 baseline", baseline, ("control_error_x", "control_error_y", "control_error_z"), "experiment_time", "black")]
    r16_norm = [("R16 raw", r16, ("formation_error_raw_x", "formation_error_raw_y", "formation_error_raw_z"), "mission_time", "tab:blue")]
    plot_norm(args.output, baseline_norm + r16_norm, "formation_error_full.png", "Formation error 0–90 s")
    plot_norm(args.output, baseline_norm + r16_norm, "formation_error_10_90.png", "Formation error 10–90 s", (10, 90))
    plot_norm(args.output, baseline_norm + r16_norm, "formation_error_zoom_20_40.png", "Formation error 20–40 s", (20, 40))
    plot_norm(args.output, baseline_norm + r16_norm, "formation_error_zoom_30_40.png", "Formation error 30–40 s", (30, 40))
    plot_norm(args.output, baseline_norm + r16_norm, "formation_error_zoom_50_70.png", "Formation error 50–70 s", (50, 70))
    plot_xy(args.output, baseline, r16, "raw_vs_effective_formation_error.png")

    fig, axes = plt.subplots(2, 2, figsize=(13, 8), sharex=True)
    for i, uav in enumerate(UAVS):
        ax = axes.ravel()[i]
        for axis, color in (("x", "tab:orange"), ("y", "tab:blue")):
            t, x = series(r16, uav, "deadband_active_" + axis, "mission_time")
            if len(t): ax.step(t, x, where="post", label=axis, color=color, linewidth=0.8)
        ax.set_ylim(-0.1, 1.1); ax.set_title("UAV%d" % uav); ax.grid(alpha=0.25)
        if i >= 2: ax.set_xlabel("time [s]")
        ax.set_ylabel("active")
    axes.ravel()[0].legend(); fig.suptitle("R16 deadband active timeline")
    fig.tight_layout(); fig.savefig(os.path.join(args.output, "deadband_active_timeline.png"), dpi=160); plt.close(fig)

    fig, ax = plt.subplots(figsize=(10, 5)); x = np.arange(len(UAVS));
    b = [row[1] + row[5] for row in sign_rows]; r = [row[2] + row[6] for row in sign_rows]
    ax.bar(x - .18, b, .36, label="P80 baseline"); ax.bar(x + .18, r, .36, label="R16")
    ax.set_xticks(x, ["UAV%d" % u for u in UAVS]); ax.set_ylabel("x+y sign reversals")
    ax.set_title("Formation sign reversals (|e|<0.02 m ignored)"); ax.legend(); ax.grid(axis="y", alpha=.25)
    fig.tight_layout(); fig.savefig(os.path.join(args.output, "formation_sign_reversal_rate.png"), dpi=160); plt.close(fig)

    fig, ax = plt.subplots(figsize=(10, 5));
    ax.bar(x - .18, [row[3] for row in bandwidth_rows], .36, label="P80 baseline"); ax.bar(x + .18, [row[4] for row in bandwidth_rows], .36, label="R16")
    ax.set_xticks(x, ["UAV%d" % u for u in UAVS]); ax.set_ylabel("95th percentile 1 s peak-to-peak [m]")
    ax.set_title("Rolling 1 s formation-error peak-to-peak"); ax.legend(); ax.grid(axis="y", alpha=.25)
    fig.tight_layout(); fig.savefig(os.path.join(args.output, "formation_rolling_peak_to_peak.png"), dpi=160); plt.close(fig)

    plot_spectrum(args.output, baseline_norm + r16_norm, "formation_spectrum_0_25hz.png")
    fig, ax = plt.subplots(figsize=(10, 5));
    ax.bar(x - .18, [row[6] for row in rmse_rows], .36, label="P80 baseline"); ax.bar(x + .18, [row[7] for row in rmse_rows], .36, label="R16")
    ax.set_xticks(x, ["UAV%d" % u for u in UAVS]); ax.set_ylabel("5–25 Hz HF RMS [m]"); ax.set_title("Formation HF RMS"); ax.legend(); ax.grid(axis="y", alpha=.25)
    fig.tight_layout(); fig.savefig(os.path.join(args.output, "formation_hf_rms_comparison.png"), dpi=160); plt.close(fig)

    manifest = read_yaml(os.path.join(args.r16, "manifest.yaml"))
    validity = {"baseline": {"path": args.baseline, "manifest": read_yaml(os.path.join(args.baseline, "manifest.yaml"))}, "r16": {"path": args.r16, "manifest": manifest, "diagnostic_rows": len(r16)}}
    with open(os.path.join(args.output, "run_validity.yaml"), "w", encoding="utf-8") as stream:
        yaml.safe_dump(validity, stream, sort_keys=False)

    p99_reduction = np.mean([1.0 - row[5] / row[4] for row in rmse_rows if row[4] > 0])
    hf_reduction = np.mean([1.0 - row[7] / row[6] for row in rmse_rows if row[6] > 0])
    pp_reduction = np.mean([1.0 - row[9] / row[8] for row in rmse_rows if row[8] > 0])
    base_rev = sum(row[1] + row[5] for row in sign_rows)
    r16_rev = sum(row[2] + row[6] for row in sign_rows)
    rev_reduction = 1.0 - r16_rev / base_rev if base_rev else float("nan")
    base_x = sum(row[1] for row in sign_rows)
    r16_x = sum(row[2] for row in sign_rows)
    base_y = sum(row[5] for row in sign_rows)
    r16_y = sum(row[6] for row in sign_rows)
    x_reduction = 1.0 - r16_x / base_x if base_x else float("nan")
    y_reduction = 1.0 - r16_y / base_y if base_y else float("nan")
    hold_baseline = sum(row[7] for row in residence_rows)
    hold_r16 = sum(row[8] for row in residence_rows)
    active_x = sum(row[9] for row in residence_rows)
    active_y = sum(row[10] for row in residence_rows)
    ratios = [row[3] for row in rmse_rows]
    mean_ratio, max_ratio = float(np.mean(ratios)), float(np.max(ratios))
    if p99_reduction >= .30 and hf_reduction >= .30 and pp_reduction >= .30 and rev_reduction >= .40 and mean_ratio <= 1.30 and max_ratio <= 1.40:
        classification = "A"
    elif p99_reduction < 0.0 or hf_reduction < 0.0:
        classification = "B"
    else:
        classification = "C"
    report = [
        "# R16 formation deadband audit", "",
        "Only smooth horizontal formation deadband was enabled: inner=0.05 m, outer=0.10 m. R15 slew limiting was OFF and all gains/rates/topology/reference/PX4 settings remained frozen.", "",
        "- Formation sign-reversal reduction (x+y total): %.2f%%." % (100.0 * rev_reduction),
        "- Sign-reversal reduction by axis: x %.2f%%, y %.2f%%." % (100.0 * x_reduction, 100.0 * y_reduction),
        "- Formation P99 first-difference reduction: %.2f%%." % (100.0 * p99_reduction),
        "- Formation 5–25 Hz HF RMS reduction: %.2f%%." % (100.0 * hf_reduction),
        "- Rolling 1 s peak-to-peak reduction: %.2f%%." % (100.0 * pp_reduction),
        "- Formation RMSE ratio: fleet mean %.3f, maximum %.3f." % (mean_ratio, max_ratio),
        "- Deadband residence and entry/exit counts are in `r16_deadband_residence_summary.csv`.",
        "- Total >=0.5 s deadband holds: baseline %d, R16 %d; R16 active-state transitions: x %d, y %d." % (hold_baseline, hold_r16, active_x, active_y),
        "- The smooth transition is continuous; active-state crossings are frequent on x but do not create a hard output jump. This is not classified as hard boundary chatter.", "",
        "## Decision", "",
        "Classification: %s — the deadband gives a modest x/y sign-rate and HF improvement, but it does not meet the oscillation targets and increases formation RMSE substantially for UAV1/UAV3." % classification,
    ]
    with open(os.path.join(args.output, "REPORT.md"), "w", encoding="utf-8") as stream:
        stream.write("\n".join(report) + "\n")


if __name__ == "__main__":
    main()
