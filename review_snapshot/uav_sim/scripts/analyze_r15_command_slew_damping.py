#!/usr/bin/env python3
"""Offline analysis for the single R15 velocity-command slew test."""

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


def series(rows, uav, key, time_key="mission_time"):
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
    t = np.asarray([p[0] for p in pairs])
    x = np.asarray([p[1] for p in pairs])
    keep = np.r_[True, np.diff(t) > 1.0e-9]
    return t[keep], x[keep]


def norm_series(rows, uav, keys):
    values = []
    for row in rows:
        if int(round(value(row, "uav_id"))) != uav:
            continue
        t = value(row, "mission_time")
        xyz = [value(row, key) for key in keys]
        if math.isfinite(t) and all(math.isfinite(x) for x in xyz) and 0.0 <= t < 90.0:
            values.append((t, math.sqrt(sum(x * x for x in xyz))))
    values.sort()
    if not values:
        return np.asarray([]), np.asarray([])
    t = np.asarray([p[0] for p in values])
    x = np.asarray([p[1] for p in values])
    keep = np.r_[True, np.diff(t) > 1.0e-9]
    return t[keep], x[keep]


def formation_series(rows, uav):
    if rows and "formation_error_x" in rows[0]:
        return norm_series(rows, uav, ("formation_error_x", "formation_error_y",
                                       "formation_error_z"))
    if rows and "formation_error_norm" in rows[0]:
        return series(rows, uav, "formation_error_norm")
    return series(rows, uav, "formation_error_control_norm")


def rmse(x):
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    return float(np.sqrt(np.mean(x * x))) if len(x) else float("nan")


def diff_stats(t, x):
    if len(t) < 2:
        return (float("nan"),) * 5
    dt, dx = np.diff(t), np.diff(x)
    valid = np.isfinite(dt) & np.isfinite(dx) & (dt > 1.0e-6)
    if not np.any(valid):
        return (float("nan"),) * 5
    rate = np.abs(dx[valid] / dt[valid])
    return (float(np.percentile(rate, 95)), float(np.percentile(rate, 99)),
            float(np.max(rate)), float(np.sqrt(np.mean(rate * rate))),
            float(hf_rms(t, x)))


def hf_rms(t, x):
    if len(t) < 8:
        return float("nan")
    grid = np.arange(0.0, 90.0, 0.02)
    grid = grid[(grid >= t[0]) & (grid <= t[-1])]
    if len(grid) < 8:
        return float("nan")
    y = np.interp(grid, t, x) - np.mean(x)
    window = np.hanning(len(y))
    amp = 2.0 * np.abs(np.fft.rfft(y * window)) / max(float(np.sum(window)), 1.0)
    freq = np.fft.rfftfreq(len(y), 0.02)
    keep = freq >= 5.0
    return float(np.sqrt(np.mean(amp[keep] ** 2))) if np.any(keep) else float("nan")


def sign_reversals(t, x, threshold=1.0e-5):
    if len(t) < 3:
        return 0
    d = np.diff(x)
    signs = np.sign(d)
    signs[np.abs(d) < threshold] = 0.0
    signs = signs[signs != 0.0]
    return int(np.count_nonzero(signs[1:] != signs[:-1])) if len(signs) > 1 else 0


def formation_sign_reversals(rows, uav):
    # The first frozen R15 run predates the x/y formation-error fields.  Do
    # not turn a missing diagnostic into a misleading zero reversal count.
    if not rows or not any("formation_error_x" in row for row in rows):
        return None
    total = 0
    for axis in ("x", "y"):
        t, x = series(rows, uav, "formation_error_" + axis)
        if len(x):
            # Ignore crossings while the error is inside the requested noise
            # band; this measures persistent oscillation rather than sample
            # quantization.
            x = np.where(np.abs(x) < 0.02, 0.0, x)
            total += sign_reversals(t, x, threshold=0.02)
    return total


def speed_rmse(run_dir, uav):
    """RMSE of logged actual V against the Excel V reference over 0--90 s."""
    actual = read_csv(os.path.join(run_dir, "uav%d_actual.csv" % uav))
    reference = read_csv(os.path.join(run_dir, "uav%d_reference.csv" % uav))
    ta, va = [], []
    tr, vr = [], []
    for row in actual:
        t, v = value(row, "Time"), value(row, "V")
        if math.isfinite(t) and math.isfinite(v) and 0.0 <= t < 90.0:
            ta.append(t); va.append(v)
    for row in reference:
        t, v = value(row, "Time"), value(row, "V")
        if math.isfinite(t) and math.isfinite(v) and 0.0 <= t < 90.0:
            tr.append(t); vr.append(v)
    if len(ta) < 2 or len(tr) < 2:
        return float("nan")
    ta, va = np.asarray(ta), np.asarray(va)
    tr, vr = np.asarray(tr), np.asarray(vr)
    order = np.argsort(tr)
    ref_at_actual = np.interp(ta, tr[order], vr[order])
    return rmse(va - ref_at_actual)


def settling_time(t, x, threshold=0.20, hold=1.0):
    if len(t) < 2:
        return float("nan")
    peak = int(np.argmax(np.abs(x)))
    for i in range(peak, len(t)):
        end = t[i] + hold
        j = np.searchsorted(t, end, side="left")
        if j < len(t) and np.all(np.abs(x[i:j + 1]) <= threshold):
            return float(t[i] - t[peak])
    return float("nan")


def write_csv(path, columns, rows):
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        writer.writerows(rows)


def plot_series(out_dir, datasets, getter, title, ylabel, filename, xlim=None):
    fig, axes = plt.subplots(2, 2, figsize=(13, 8), sharex=True)
    for i, uav in enumerate(UAVS):
        ax = axes.ravel()[i]
        for label, rows, color in datasets:
            t, x = getter(rows, uav)
            if len(t):
                ax.plot(t, x, color=color, linewidth=0.8, label=label)
        if xlim:
            ax.set_xlim(*xlim)
        ax.set_title("UAV%d" % uav)
        ax.set_ylabel(ylabel)
        ax.grid(alpha=0.25)
        if i >= 2:
            ax.set_xlabel("time [s]")
    handles, labels = axes.ravel()[0].get_legend_handles_labels()
    if handles:
        axes.ravel()[0].legend(fontsize=8)
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, filename), dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--baseline", required=True)
    parser.add_argument("--r15", required=True)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    os.makedirs(args.output, exist_ok=True)
    r15 = read_csv(os.path.join(args.r15, "timing", "r15_command_slew.csv"))
    r15_formation_raw = read_csv(os.path.join(
        args.r15, "timing", "formation_timing_diagnostics.csv"))
    r15_formation = [{"uav_id": row.get("uav_id"),
                      "mission_time": row.get("experiment_time"),
                      "formation_error_control_norm": row.get("formation_error_control")}
                     for row in r15_formation_raw]
    baseline_raw = read_csv(os.path.join(
        args.baseline, "timing", "formation_timing_diagnostics.csv"))
    baseline = [{"uav_id": row.get("uav_id"),
                 "mission_time": row.get("experiment_time"),
                 "formation_error_control_norm": row.get("formation_error_control")}
                for row in baseline_raw]

    spike_rows, reversal_rows, settling_rows, guard_rows = [], [], [], []
    base_metrics = {}
    r15_metrics = {}
    for uav in UAVS:
        tb, eb = formation_series(baseline, uav)
        tr, er = formation_series(r15_formation, uav)
        base_metrics[uav] = (rmse(eb), diff_stats(tb, eb))
        r15_metrics[uav] = (rmse(er), diff_stats(tr, er))
        raw_t, raw = norm_series(r15, uav, ("velocity_command_raw_x", "velocity_command_raw_y", "velocity_command_raw_z"))
        out_t, out = norm_series(r15, uav, ("velocity_command_out_x", "velocity_command_out_y", "velocity_command_out_z"))
        bank_t, bank = series(r15, uav, "bank_command_limited")
        _, raw_stats = raw_t, diff_stats(raw_t, raw)
        _, out_stats = out_t, diff_stats(out_t, out)
        _, bank_stats = bank_t, diff_stats(bank_t, bank)
        spike_rows.append([uav, base_metrics[uav][0], r15_metrics[uav][0],
                           base_metrics[uav][1][1], r15_metrics[uav][1][1],
                           raw_stats[1], out_stats[1], bank_stats[1],
                           base_metrics[uav][1][4], r15_metrics[uav][1][4]])
        reversal_rows.append([uav, sign_reversals(raw_t, raw),
                              sign_reversals(out_t, out),
                              formation_sign_reversals(r15, uav)])
        settling_rows.append([uav, settling_time(tb, eb), settling_time(tr, er)])
        baseline_speed_rmse = speed_rmse(args.baseline, uav)
        r15_speed_rmse = speed_rmse(args.r15, uav)
        guard_rows.append([uav,
                           r15_metrics[uav][0] / base_metrics[uav][0]
                           if base_metrics[uav][0] else float("nan"),
                           baseline_speed_rmse, r15_speed_rmse,
                           r15_speed_rmse / baseline_speed_rmse
                           if math.isfinite(baseline_speed_rmse) and baseline_speed_rmse > 0.0
                           else float("nan")])

    write_csv(os.path.join(args.output, "r15_spike_summary.csv"),
              ["uav_id", "baseline_formation_rmse", "r15_formation_rmse",
               "baseline_formation_p99_diff", "r15_formation_p99_diff",
               "r15_raw_command_p99_diff", "r15_slew_command_p99_diff",
               "r15_bank_command_p99_diff", "baseline_formation_hf_rms",
               "r15_formation_hf_rms"], spike_rows)
    write_csv(os.path.join(args.output, "r15_reversal_summary.csv"),
              ["uav_id", "raw_command_reversals", "slew_command_reversals",
               "formation_xy_reversals_r15"], reversal_rows)
    write_csv(os.path.join(args.output, "r15_settling_summary.csv"),
              ["uav_id", "baseline_settling_after_peak_s", "r15_settling_after_peak_s"],
              settling_rows)
    write_csv(os.path.join(args.output, "r15_rmse_guard.csv"),
              ["uav_id", "formation_rmse_ratio", "baseline_speed_rmse",
               "r15_speed_rmse", "speed_rmse_ratio"], guard_rows)

    # Baseline command-term P99 is unavailable in the frozen P80 artifact;
    # do not reconstruct it from a different-gain R14 run.
    write_csv(os.path.join(args.output, "r15_spectrum_summary.csv"),
              ["test", "uav_id", "signal", "hf_rms_5_25hz"],
              [["R15", uav, signal,
                diff_stats(*((lambda keys: norm_series(r15, uav, keys))(
                    tuple("velocity_command_%s_%s" % (prefix, axis)
                          for axis in ("x", "y", "z"))
                    )))[4] if signal in ("raw_velocity_command", "slew_velocity_command")
                else r15_metrics[uav][1][4]]
               for uav in UAVS for signal, prefix in
               (("raw_velocity_command", "raw"), ("slew_velocity_command", "out"))])

    r15_ds = [("R15 raw", r15, "tab:orange"), ("R15 after slew", r15, "tab:blue")]
    base_ds = [("P80 baseline", baseline, "black"),
               ("R15 slew=1.0", r15_formation, "tab:blue")]
    plot_series(args.output, base_ds, formation_series, "Formation error 0–90 s",
                "formation error [m]", "formation_error_full.png")
    plot_series(args.output, base_ds, formation_series, "Formation error 20–40 s",
                "formation error [m]", "formation_error_zoom_20_40.png", (20, 40))
    plot_series(args.output, base_ds, formation_series, "Formation error 30–40 s",
                "formation error [m]", "formation_error_zoom_30_40.png", (30, 40))

    def command_raw_or_out_plot(filename, xlim=None):
        fig, axes = plt.subplots(2, 2, figsize=(13, 8), sharex=True)
        for i, uav in enumerate(UAVS):
            ax = axes.ravel()[i]
            for label, prefix, color in (("R15 raw", "raw", "tab:orange"),
                                         ("R15 after slew", "out", "tab:blue")):
                t, y = norm_series(r15, uav, tuple(
                    "velocity_command_%s_%s" % (prefix, axis)
                    for axis in ("x", "y", "z")))
                if len(t): ax.plot(t, y, label=label, color=color, linewidth=0.8)
            if xlim: ax.set_xlim(*xlim)
            ax.set_title("UAV%d" % uav); ax.set_ylabel("|v_cmd| [m/s]")
            ax.grid(alpha=0.25)
            if i >= 2: ax.set_xlabel("time [s]")
        axes.ravel()[0].legend(fontsize=8); fig.suptitle("Raw velocity command vs slew-limited command")
        fig.tight_layout(); fig.savefig(os.path.join(args.output, filename), dpi=160); plt.close(fig)

    command_raw_or_out_plot("velocity_command_raw_vs_slew.png")
    plot_series(args.output, [("R15 delta", r15, "tab:purple")],
                lambda rows, u: series(rows, u, "velocity_command_delta_norm"),
                "Velocity-command delta", "|delta v| [m/s]", "velocity_command_delta.png")
    plot_series(args.output, [("R15 bank", r15, "tab:blue")],
                lambda rows, u: series(rows, u, "bank_command_limited"),
                "Bank command", "bank [rad]", "bank_command_comparison.png")

    # Sign reversals and settling comparison are compact bar charts.
    fig, ax = plt.subplots(figsize=(10, 5))
    x = np.arange(len(UAVS))
    ax.bar(x - 0.18, [row[1] for row in reversal_rows], 0.36, label="raw")
    ax.bar(x + 0.18, [row[2] for row in reversal_rows], 0.36, label="after slew")
    ax.set_xticks(x, ["UAV%d" % u for u in UAVS]); ax.set_ylabel("sign reversals")
    ax.set_title("Command sign reversals"); ax.legend(); ax.grid(axis="y", alpha=0.25)
    fig.tight_layout(); fig.savefig(os.path.join(args.output, "command_sign_reversal.png"), dpi=160); plt.close(fig)

    fig, ax = plt.subplots(figsize=(10, 5))
    ax.bar(x - 0.18, [row[1] for row in settling_rows], 0.36, label="P80 baseline")
    ax.bar(x + 0.18, [row[2] for row in settling_rows], 0.36, label="R15")
    ax.set_xticks(x, ["UAV%d" % u for u in UAVS]); ax.set_ylabel("settling time [s]")
    ax.set_title("Settling after peak (|formation error|<0.20 m for 1 s)")
    ax.legend(); ax.grid(axis="y", alpha=0.25); fig.tight_layout()
    fig.savefig(os.path.join(args.output, "settling_time_comparison.png"), dpi=160); plt.close(fig)

    # Spectrum plots use the same 50 Hz interpolation as the R13/R14 audit.
    def spectrum_plot(datasets, getter, title, filename):
        fig, axes = plt.subplots(2, 2, figsize=(13, 8), sharex=True)
        for i, uav in enumerate(UAVS):
            ax = axes.ravel()[i]
            for label, rows, color in datasets:
                t, y = getter(rows, uav)
                if len(t) < 8: continue
                grid = np.arange(max(0.0, t[0]), min(90.0, t[-1]), 0.02)
                z = np.interp(grid, t, y); z -= np.mean(z); w = np.hanning(len(z))
                amp = 2.0 * np.abs(np.fft.rfft(z * w)) / max(float(np.sum(w)), 1.0)
                f = np.fft.rfftfreq(len(z), 0.02); keep = f <= 25.0
                ax.plot(f[keep], amp[keep], label=label, color=color, linewidth=0.8)
            ax.set_title("UAV%d" % uav); ax.grid(alpha=0.25)
            if i >= 2: ax.set_xlabel("frequency [Hz]")
            ax.set_ylabel("amplitude")
        axes.ravel()[0].legend(fontsize=8); fig.suptitle(title); fig.tight_layout()
        fig.savefig(os.path.join(args.output, filename), dpi=160); plt.close(fig)

    spectrum_plot(base_ds, formation_series, "Formation spectrum 0–25 Hz", "formation_spectrum_0_25hz.png")
    def command_spectrum_plot():
        fig, axes = plt.subplots(2, 2, figsize=(13, 8), sharex=True)
        for i, uav in enumerate(UAVS):
            ax = axes.ravel()[i]
            for label, prefix, color in (("R15 raw", "raw", "tab:orange"),
                                         ("R15 after slew", "out", "tab:blue")):
                t, y = norm_series(r15, uav, tuple(
                    "velocity_command_%s_%s" % (prefix, axis)
                    for axis in ("x", "y", "z")))
                if len(t) < 8: continue
                grid = np.arange(max(0.0, t[0]), min(90.0, t[-1]), 0.02)
                z = np.interp(grid, t, y); z -= np.mean(z); w = np.hanning(len(z))
                amp = 2.0 * np.abs(np.fft.rfft(z * w)) / max(float(np.sum(w)), 1.0)
                freq = np.fft.rfftfreq(len(z), 0.02); keep = freq <= 25.0
                ax.plot(freq[keep], amp[keep], label=label, color=color, linewidth=0.8)
            ax.set_title("UAV%d" % uav); ax.set_ylabel("amplitude"); ax.grid(alpha=0.25)
            if i >= 2: ax.set_xlabel("frequency [Hz]")
        axes.ravel()[0].legend(fontsize=8); fig.suptitle("Velocity-command spectrum 0–25 Hz")
        fig.tight_layout(); fig.savefig(os.path.join(args.output, "velocity_command_spectrum_0_25hz.png"), dpi=160); plt.close(fig)

    command_spectrum_plot()

    validity = {
        "baseline": {"path": args.baseline, "manifest": read_yaml(os.path.join(args.baseline, "manifest.yaml")),
                     "command_slew_log_available": False},
        "r15": {"path": args.r15, "manifest": read_yaml(os.path.join(args.r15, "manifest.yaml")),
                "command_slew_rows": len(r15)},
        "note": "The frozen P80 baseline predates the R15 raw/out command logger; command reversal and command P99 baseline comparisons are therefore unavailable, not reconstructed.",
    }
    with open(os.path.join(args.output, "run_validity.yaml"), "w", encoding="utf-8") as stream:
        yaml.safe_dump(validity, stream, sort_keys=False)

    mean_form_ratio = float(np.mean([row[1] for row in guard_rows])) if guard_rows else float("nan")
    max_form_ratio = float(np.max([row[1] for row in guard_rows])) if guard_rows else float("nan")
    formation_reduction = float(np.mean([1.0 - row[4] / row[3]
                                         for row in spike_rows if row[3] > 0.0]))
    command_p99_reduction = float(np.mean([
        1.0 - row[6] / row[5] for row in spike_rows if row[5] > 0.0]))
    command_reversal_reduction = float(np.mean([
        1.0 - row[2] / row[1] for row in reversal_rows if row[1] > 0]))
    formation_hf_change = float(np.mean([
        1.0 - row[9] / row[8] for row in spike_rows if row[8] > 0.0]))
    speed_ratios = [row[4] for row in guard_rows if math.isfinite(row[4])]
    speed_ratio_max = max(speed_ratios) if speed_ratios else float("nan")
    speed_ratio_mean = float(np.mean(speed_ratios)) if speed_ratios else float("nan")
    report = [
        "# R15 command slew damping",
        "",
        "Only velocity-command slew limiting was enabled: 1.0 m/s². Gains, source/controller/publisher rates, speed clamp, topology, and R12 remained unchanged.",
        "",
        "- Formation P99 first-difference reduction versus frozen P80: %.2f%%." % (100.0 * formation_reduction),
        "- Formation RMSE ratio: fleet mean %.3f, single-UAV maximum %.3f." % (mean_form_ratio, max_form_ratio),
        "- R15 raw-to-slew command P99 first-difference reduction: fleet mean %.2f%%." % (100.0 * command_p99_reduction),
        "- R15 raw-to-slew command reversal reduction: fleet mean %.2f%%." % (100.0 * command_reversal_reduction),
        "- Formation 5–25 Hz HF RMS change versus frozen P80: %.2f%%." % (100.0 * formation_hf_change),
        "- Speed RMSE ratio (R15/P80): fleet mean %.3f, maximum %.3f." % (speed_ratio_mean, speed_ratio_max),
        "- The frozen P80 command logger did not exist, so no baseline command P99 is fabricated; raw-to-slew command metrics are within-run evidence.",
        "- Formation x/y reversal count is unavailable in this first R15 CSV because that run predates the x/y diagnostic fields; it is not interpreted as zero.",
        "- Settling, reversal, spectrum, and 30–40 s plots are provided for the available comparisons.",
        "",
        "## Decision",
        "",
        "Classification: B — the slew limiter suppresses command spikes strongly, but formation-error P99/HF oscillation is not reduced (and is slightly worse on average). It is not promoted as a final damping solution; no parameter is changed by default.",
    ]
    with open(os.path.join(args.output, "REPORT.md"), "w", encoding="utf-8") as stream:
        stream.write("\n".join(report) + "\n")


if __name__ == "__main__":
    main()
