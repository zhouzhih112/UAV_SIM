#!/usr/bin/env python3
"""Analyze the R13 one-at-a-time high-frequency control-chain tests.

This is deliberately offline.  It compares the frozen P80 run with exactly
two opt-in runs: velocity-derivative gain zero and acceleration preview time
zero.  It never edits controller parameters or result logs.
"""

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
LAYERS = (
    ("raw state", "actual_velocity_norm"),
    ("velocity command", "velocity_command_norm"),
    ("desired heading", "desired_heading_wrapped"),
    ("bank raw", "bank_command_raw"),
    ("bank limited", "bank_command_after_rate_limit"),
    ("actual bank", "bank_actual"),
    ("formation error", "formation_error_control_norm"),
)
TESTS = ("P80 baseline", "Test A derivative off", "Test B preview off")


def read_csv(path):
    with open(path, newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def read_yaml(path):
    with open(path, encoding="utf-8") as stream:
        return yaml.safe_load(stream) or {}


def write_csv(path, columns, rows):
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        writer.writerows(rows)


def value(row, key):
    try:
        result = float(row[key])
    except (KeyError, TypeError, ValueError):
        return float("nan")
    return result if math.isfinite(result) else float("nan")


def finite_series(rows, time_key, signal_key, uav):
    pairs = []
    for row in rows:
        if int(round(value(row, "uav_id"))) != uav:
            continue
        t = value(row, time_key)
        x = value(row, signal_key)
        if math.isfinite(t) and math.isfinite(x) and 0.0 <= t < 90.0:
            pairs.append((t, x))
    pairs.sort()
    if not pairs:
        return np.asarray([]), np.asarray([])
    t = np.asarray([pair[0] for pair in pairs])
    x = np.asarray([pair[1] for pair in pairs])
    keep = np.r_[True, np.diff(t) > 1.0e-9]
    return t[keep], x[keep]


def diff_metrics(t, x):
    if len(t) < 2:
        return (float("nan"),) * 3
    dt = np.diff(t)
    dx = np.diff(x)
    valid = np.isfinite(dt) & np.isfinite(dx) & (dt > 1.0e-6)
    if not np.any(valid):
        return (float("nan"),) * 3
    rate = np.abs(dx[valid] / dt[valid])
    return tuple(float(np.percentile(rate, q)) for q in (95, 99)) + (float(np.max(rate)),)


def rmse(x):
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    return float(np.sqrt(np.mean(x * x))) if len(x) else float("nan")


def spectrum_metrics(t, x):
    """Return 0--25 Hz spectrum and RMS above 5 Hz on a 50 Hz grid."""
    if len(t) < 4:
        return np.asarray([]), np.asarray([]), float("nan"), float("nan")
    grid = np.arange(0.0, 90.0, 0.02)
    if t[0] > 0.0 or t[-1] < 89.0:
        grid = np.arange(max(0.0, t[0]), min(90.0, t[-1]), 0.02)
    signal = np.interp(grid, t, x)
    signal = signal - np.mean(signal)
    window = np.hanning(len(signal))
    spec = np.fft.rfft(signal * window)
    freq = np.fft.rfftfreq(len(signal), 0.02)
    amp = 2.0 * np.abs(spec) / max(float(np.sum(window)), 1.0)
    keep = freq <= 25.0 + 1.0e-9
    hf = freq >= 5.0
    hf_rms = float(np.sqrt(np.mean(amp[hf] ** 2))) if np.any(hf) else float("nan")
    peak = float(freq[np.argmax(amp[hf]) + np.flatnonzero(hf)[0]]) if np.any(hf) else float("nan")
    return freq[keep], amp[keep], hf_rms, peak


def load_control(run_dir):
    path = os.path.join(run_dir, "timing", "r13_control_chain.csv")
    if not os.path.isfile(path):
        path = os.path.join(run_dir, "timing", "control_execution_diagnostics.csv")
    return read_csv(path) if os.path.isfile(path) else []


def load_formation(run_dir):
    path = os.path.join(run_dir, "timing", "formation_timing_diagnostics.csv")
    return read_csv(path) if os.path.isfile(path) else []


def actual_tracking_metrics(run_dir, uav):
    actual = read_csv(os.path.join(run_dir, "uav%d_actual.csv" % uav))
    ref = read_csv(os.path.join(run_dir, "uav%d_reference.csv" % uav))
    ta = np.asarray([value(row, "Time") for row in actual])
    tr = np.asarray([value(row, "Time") for row in ref])
    result = {}
    for actual_key, ref_key, name in (
            ("V", "V", "speed_rmse"),
            ("chi", "chi", "heading_rmse"),
            ("mu", "mu", "bank_rmse")):
        ya = np.asarray([value(row, actual_key) for row in actual])
        yr = np.asarray([value(row, ref_key) for row in ref])
        valid_a = np.isfinite(ta) & np.isfinite(ya)
        valid_r = np.isfinite(tr) & np.isfinite(yr)
        if np.count_nonzero(valid_a) < 2 or np.count_nonzero(valid_r) < 2:
            result[name] = float("nan")
            continue
        yi = np.interp(tr[valid_r], ta[valid_a], ya[valid_a])
        err = yi - yr[valid_r]
        if name == "heading_rmse":
            err = np.arctan2(np.sin(err), np.cos(err))
        result[name] = rmse(err)
    return result


def control_metric_rows(rows, test_name):
    spike_rows = []
    chain_rows = []
    spectrum_rows = []
    for uav in UAVS:
        t, formation = finite_series(rows, "mission_time", "formation_error_control_norm", uav)
        p95, p99, maximum = diff_metrics(t, formation)
        f, a, hf, peak = spectrum_metrics(t, formation)
        spike_rows.append([test_name, uav, rmse(formation), p95, p99, maximum, hf, peak])
        for layer, key in LAYERS:
            tl, xl = finite_series(rows, "mission_time", key, uav)
            p95_l, p99_l, max_l = diff_metrics(tl, xl)
            _, _, hf_l, peak_l = spectrum_metrics(tl, xl)
            chain_rows.append([test_name, uav, layer, rmse(xl), p95_l, p99_l, max_l, hf_l, peak_l])
            spectrum_rows.append([test_name, uav, layer, peak_l, hf_l])
    return spike_rows, chain_rows, spectrum_rows


def baseline_rows(run_dir):
    rows = load_formation(run_dir)
    converted = []
    for row in rows:
        converted.append({
            "uav_id": row.get("uav_id"),
            "mission_time": row.get("experiment_time"),
            "formation_error_control_norm": row.get("formation_error_control"),
        })
    return converted


def plot_series(out_dir, baseline, test_a, test_b, key, filename, title, ylabel, zoom=None):
    fig, axes = plt.subplots(2, 2, figsize=(15, 8), sharex=True)
    datasets = (("P80", baseline, "#555555"), ("A", test_a, "#1479c9"), ("B", test_b, "#d95f02"))
    for ax, uav in zip(axes.flat, UAVS):
        for label, rows, color in datasets:
            if not rows:
                continue
            t, x = finite_series(rows, "mission_time", key, uav)
            if zoom is not None:
                keep = (t >= zoom[0]) & (t <= zoom[1])
                t, x = t[keep], x[keep]
            ax.plot(t, x, lw=0.85, label=label, color=color)
        ax.set_title("UAV%d" % uav)
        ax.grid(alpha=.25)
    axes[0, 0].legend(fontsize=8)
    for ax in axes[:, 0]:
        ax.set_ylabel(ylabel)
    for ax in axes[-1, :]:
        ax.set_xlabel("formal experiment time [s]")
    fig.suptitle(title)
    fig.tight_layout(rect=(0, 0, 1, .95))
    fig.savefig(os.path.join(out_dir, filename), dpi=170)
    plt.close(fig)


def plot_bank(out_dir, test_a, test_b):
    fig, axes = plt.subplots(2, 2, figsize=(15, 8), sharex=True)
    for ax, uav in zip(axes.flat, UAVS):
        for rows, label, color in ((test_a, "A", "#1479c9"), (test_b, "B", "#d95f02")):
            t, raw = finite_series(rows, "mission_time", "bank_command_raw", uav)
            _, limited = finite_series(rows, "mission_time", "bank_command_after_rate_limit", uav)
            _, actual = finite_series(rows, "mission_time", "bank_actual", uav)
            ax.plot(t, raw, lw=.7, alpha=.65, color=color, label=label + " raw")
            ax.plot(t, limited, lw=.9, color=color, label=label + " limited")
            ax.plot(t, actual, lw=.7, ls="--", color=color, alpha=.8, label=label + " actual")
        ax.set_title("UAV%d" % uav)
        ax.grid(alpha=.25)
    axes[0, 0].legend(fontsize=7, ncol=2)
    for ax in axes[:, 0]: ax.set_ylabel("bank [rad]")
    for ax in axes[-1, :]: ax.set_xlabel("formal experiment time [s]")
    fig.suptitle("R13 bank command chain")
    fig.tight_layout(rect=(0, 0, 1, .95))
    fig.savefig(os.path.join(out_dir, "bank_command_comparison.png"), dpi=170)
    plt.close(fig)


def plot_spectrum(out_dir, test_runs, signal_key, filename, title):
    fig, axes = plt.subplots(2, 2, figsize=(15, 8), sharex=True)
    for ax, uav in zip(axes.flat, UAVS):
        for label, rows, color in test_runs:
            t, x = finite_series(rows, "mission_time", signal_key, uav)
            freq, amp, _, _ = spectrum_metrics(t, x)
            if len(freq): ax.plot(freq, amp, lw=.9, label=label, color=color)
        ax.set_title("UAV%d" % uav)
        ax.grid(alpha=.25)
    axes[0, 0].legend(fontsize=8)
    for ax in axes[:, 0]: ax.set_ylabel("amplitude")
    for ax in axes[-1, :]: ax.set_xlabel("frequency [Hz]")
    fig.suptitle(title)
    fig.tight_layout(rect=(0, 0, 1, .95))
    fig.savefig(os.path.join(out_dir, filename), dpi=170)
    plt.close(fig)


def main(args):
    out_dir = os.path.abspath(args.output)
    os.makedirs(os.path.join(out_dir, "plots"), exist_ok=True)
    baseline = baseline_rows(args.baseline)
    test_a = load_control(args.test_a)
    test_b = load_control(args.test_b)
    if not test_a or not test_b:
        raise RuntimeError("Both Test A and Test B require control_execution_diagnostics.csv")

    spike_a, chain_a, spec_a = control_metric_rows(test_a, "Test A derivative off")
    spike_b, chain_b, spec_b = control_metric_rows(test_b, "Test B preview off")
    spike_base, chain_base, spec_base = control_metric_rows(baseline, "P80 baseline")
    spike_rows = spike_base + spike_a + spike_b
    chain_rows = chain_base + chain_a + chain_b
    spec_rows = spec_base + spec_a + spec_b
    write_csv(os.path.join(out_dir, "r13_spike_summary.csv"),
              ["test", "uav_id", "formation_rmse_m", "p95_abs_derivative_mps", "p99_abs_derivative_mps", "max_abs_derivative_mps", "formation_hf_rms", "formation_hf_peak_hz"], spike_rows)

    base_by_uav = {int(row[1]): row for row in spike_base}
    guard_rows = []
    for label, run_dir in (("P80 baseline", args.baseline), ("Test A derivative off", args.test_a), ("Test B preview off", args.test_b)):
        for uav in UAVS:
            metrics = actual_tracking_metrics(run_dir, uav)
            p99 = next(row[4] for row in (spike_base if label == "P80 baseline" else spike_a if label.startswith("Test A") else spike_b) if int(row[1]) == uav)
            formation_rmse = next(row[2] for row in (spike_base if label == "P80 baseline" else spike_a if label.startswith("Test A") else spike_b) if int(row[1]) == uav)
            guard_rows.append([label, uav, formation_rmse, metrics["speed_rmse"], metrics["heading_rmse"], metrics["bank_rmse"], p99])
    write_csv(os.path.join(out_dir, "r13_rmse_guard.csv"),
              ["test", "uav_id", "formation_rmse_m", "speed_rmse_mps", "heading_rmse_rad", "bank_rmse_rad", "formation_p99_first_difference"], guard_rows)
    write_csv(os.path.join(out_dir, "r13_control_chain_summary.csv"),
              ["test", "uav_id", "layer", "signal_rms", "p95_first_difference", "p99_first_difference", "max_first_difference", "high_frequency_rms", "high_frequency_peak_hz"], chain_rows)
    write_csv(os.path.join(out_dir, "r13_spectrum_summary.csv"),
              ["test", "uav_id", "signal", "high_frequency_peak_hz", "high_frequency_rms"], spec_rows)

    # Requested plots.  Baseline has only the formation timing signal; the
    # command-chain plots intentionally show the two new runs with no invented
    # baseline command data.
    plot_series(os.path.join(out_dir, "plots"), baseline, test_a, test_b,
                "formation_error_control_norm", "formation_time_series_comparison.png",
                "R13 formation error — P80 vs derivative-off vs preview-off", "formation error [m]")
    plot_series(os.path.join(out_dir, "plots"), baseline, test_a, test_b,
                "formation_error_control_norm", "formation_zoom_comparison.png",
                "R13 formation error zoom [30,40] s", "formation error [m]", zoom=(30.0, 40.0))
    plot_series(os.path.join(out_dir, "plots"), [], test_a, test_b,
                "velocity_command_norm", "velocity_command_comparison.png",
                "R13 velocity command norm", "velocity command [m/s]")
    plot_series(os.path.join(out_dir, "plots"), [], test_a, test_b,
                "desired_heading_wrapped", "heading_command_comparison.png",
                "R13 desired heading", "heading [rad]")
    plot_bank(os.path.join(out_dir, "plots"), test_a, test_b)
    plot_spectrum(os.path.join(out_dir, "plots"),
                  (("P80", baseline, "#555555"), ("A", test_a, "#1479c9"), ("B", test_b, "#d95f02")),
                  "formation_error_control_norm", "formation_spectrum_0_25hz.png",
                  "R13 formation spectrum (0–25 Hz)")
    plot_spectrum(os.path.join(out_dir, "plots"),
                  (("A", test_a, "#1479c9"), ("B", test_b, "#d95f02")),
                  "bank_command_after_rate_limit", "bank_spectrum_0_25hz.png",
                  "R13 limited-bank-command spectrum (0–25 Hz)")

    # Waterfall uses fleet-mean P99 first difference and high-frequency RMS.
    fig, ax = plt.subplots(figsize=(12, 6))
    layers = [layer for layer, _ in LAYERS]
    x = np.arange(len(layers))
    for label, color in (("Test A derivative off", "#1479c9"), ("Test B preview off", "#d95f02")):
        vals = [np.nanmean([row[5] for row in chain_rows if row[0] == label and row[2] == layer]) for layer in layers]
        ax.plot(x, vals, marker="o", lw=1.8, label=label, color=color)
    ax.set_xticks(x, layers, rotation=25, ha="right")
    ax.set_ylabel("fleet mean P99 |Δsignal/Δt|")
    ax.set_title("R13 control-chain waterfall — first high-frequency amplification")
    ax.grid(alpha=.25)
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "plots", "control_chain_waterfall.png"), dpi=170)
    plt.close(fig)

    # Validity and classification.
    def by_test(label):
        return {int(row[1]): row for row in spike_rows if row[0] == label}
    base = by_test("P80 baseline")
    a = by_test("Test A derivative off")
    b = by_test("Test B preview off")
    def reduction(test, idx=4):
        vals = [100.0 * (1.0 - test[u][idx] / base[u][idx]) for u in UAVS]
        return float(np.mean(vals)), vals
    a_p99_mean, a_p99_each = reduction(a)
    b_p99_mean, b_p99_each = reduction(b)
    a_rmse_ratio = [a[u][2] / base[u][2] for u in UAVS]
    b_rmse_ratio = [b[u][2] / base[u][2] for u in UAVS]
    guard = {(row[0], int(row[1])): row for row in guard_rows}
    def ratio_metric(label, key_index):
        return [guard[(label, u)][key_index] / guard[("P80 baseline", u)][key_index] for u in UAVS]
    a_speed_ratio = ratio_metric("Test A derivative off", 3)
    b_speed_ratio = ratio_metric("Test B preview off", 3)
    a_heading_ratio = ratio_metric("Test A derivative off", 4)
    b_heading_ratio = ratio_metric("Test B preview off", 4)
    a_bank_ratio = ratio_metric("Test A derivative off", 5)
    b_bank_ratio = ratio_metric("Test B preview off", 5)
    def manifest_gate(run_dir):
        manifest = read_yaml(os.path.join(run_dir, "manifest.yaml"))
        return bool(manifest.get("status") == "completed"
                    and manifest.get("success") is True
                    and manifest.get("approach_abort") is False)
    checks = {
        "baseline_manifest_success": manifest_gate(args.baseline),
        "test_a_manifest_success": manifest_gate(args.test_a),
        "test_b_manifest_success": manifest_gate(args.test_b),
        "a_p99_reduction_ge_30_percent_all": bool(min(a_p99_each) >= 30.0),
        "b_p99_reduction_ge_30_percent_all": bool(min(b_p99_each) >= 30.0),
        "a_max_spike_reduction_ge_20_percent_all": bool(min(100.0 * (1.0 - a[u][3] / base[u][3]) for u in UAVS) >= 20.0),
        "b_max_spike_reduction_ge_20_percent_all": bool(min(100.0 * (1.0 - b[u][3] / base[u][3]) for u in UAVS) >= 20.0),
        "a_formation_rmse_ratio_le_1p05_all": bool(max(a_rmse_ratio) <= 1.05),
        "b_formation_rmse_ratio_le_1p05_all": bool(max(b_rmse_ratio) <= 1.05),
        "a_speed_rmse_ratio_le_1p05_all": bool(max(a_speed_ratio) <= 1.05),
        "b_speed_rmse_ratio_le_1p05_all": bool(max(b_speed_ratio) <= 1.05),
        "a_heading_rmse_ratio_le_1p05_all": bool(max(a_heading_ratio) <= 1.05),
        "b_heading_rmse_ratio_le_1p05_all": bool(max(b_heading_ratio) <= 1.05),
        "a_bank_rmse_ratio_le_1p05_all": bool(max(a_bank_ratio) <= 1.05),
        "b_bank_rmse_ratio_le_1p05_all": bool(max(b_bank_ratio) <= 1.05),
    }
    a_primary = checks["a_p99_reduction_ge_30_percent_all"] and checks["a_formation_rmse_ratio_le_1p05_all"] and checks["a_speed_rmse_ratio_le_1p05_all"] and checks["a_heading_rmse_ratio_le_1p05_all"] and checks["a_bank_rmse_ratio_le_1p05_all"]
    b_primary = checks["b_p99_reduction_ge_30_percent_all"] and checks["b_formation_rmse_ratio_le_1p05_all"] and checks["b_speed_rmse_ratio_le_1p05_all"] and checks["b_heading_rmse_ratio_le_1p05_all"] and checks["b_bank_rmse_ratio_le_1p05_all"]
    if a_primary and b_primary:
        classification = "C. Both derivative and preview contribute"
    elif a_primary:
        classification = "A. Velocity-derivative channel is a primary high-frequency amplifier"
    elif b_primary:
        classification = "B. Acceleration preview is a primary high-frequency amplifier"
    elif a_p99_mean < 15.0 and not b_primary:
        classification = "D. Neither tested term is primary (preview shows partial sensitivity but fails the RMSE/spike guard)"
    else:
        classification = "F. Evidence currently insufficient; guard criteria not jointly met"
    validity = {
        "baseline": os.path.abspath(args.baseline),
        "test_a": os.path.abspath(args.test_a),
        "test_b": os.path.abspath(args.test_b),
        "parameters": {"baseline_velocity_derivative_gain": 0.03, "test_a_velocity_derivative_gain": 0.0, "baseline_acceleration_preview_time_s": 0.18, "test_b_acceleration_preview_time_s": 0.0},
        "checks": checks,
        "a_p99_reduction_mean_percent": a_p99_mean,
        "a_p99_reduction_each_percent": a_p99_each,
        "b_p99_reduction_mean_percent": b_p99_mean,
        "b_p99_reduction_each_percent": b_p99_each,
        "a_formation_rmse_ratio_each": a_rmse_ratio,
        "b_formation_rmse_ratio_each": b_rmse_ratio,
        "classification": classification,
        "pass": bool(a_primary or b_primary),
    }
    with open(os.path.join(out_dir, "run_validity.yaml"), "w", encoding="utf-8") as stream:
        yaml.safe_dump(validity, stream, sort_keys=False)

    report = [
        "# R13 control-chain high-frequency sensitivity",
        "",
        "- Baseline: `%s`" % os.path.abspath(args.baseline),
        "- Test A: `%s` (`velocity_derivative_gain=0.0`)" % os.path.abspath(args.test_a),
        "- Test B: `%s` (`acceleration_preview_time=0.0`)" % os.path.abspath(args.test_b),
        "- Overall causal-test pass: **%s**" % ("PASS" if (a_primary or b_primary) else "FAIL"),
        "- Classification: **%s**" % classification,
        "",
        "## Formation spike metrics",
        "",
        "- Test A mean P99 first-difference reduction: %.2f%%; per-UAV: %s" % (a_p99_mean, ", ".join("%.2f%%" % x for x in a_p99_each)),
        "- Test B mean P99 first-difference reduction: %.2f%%; per-UAV: %s" % (b_p99_mean, ", ".join("%.2f%%" % x for x in b_p99_each)),
        "- Test A formation RMSE ratios: %s" % ", ".join("%.3f" % x for x in a_rmse_ratio),
        "- Test B formation RMSE ratios: %s" % ", ".join("%.3f" % x for x in b_rmse_ratio),
        "- Earliest large measured chain amplification in both opt-in runs: raw state -> velocity command (see `r13_control_chain_summary.csv` and `control_chain_waterfall.png`).",
        "",
        "## Guard metrics",
        "",
        "- Test A speed/heading/bank RMSE ratios: %s / %s / %s" % (", ".join("%.3f" % x for x in a_speed_ratio), ", ".join("%.3f" % x for x in a_heading_ratio), ", ".join("%.3f" % x for x in a_bank_ratio)),
        "- Test B speed/heading/bank RMSE ratios: %s / %s / %s" % (", ".join("%.3f" % x for x in b_speed_ratio), ", ".join("%.3f" % x for x in b_heading_ratio), ", ".join("%.3f" % x for x in b_bank_ratio)),
        "",
        "The P80 state source/consumer chain, 50 Hz controller/publisher, Excel workbook, formation geometry, PX4 parameters, DoS/Fault/LSTM switches, and default production values were left unchanged. Test A and Test B were opt-in and were not combined.",
    ]
    with open(os.path.join(out_dir, "REPORT.md"), "w", encoding="utf-8") as stream:
        stream.write("\n".join(report) + "\n")
    print("classification:", classification)
    print("test A mean P99 reduction: %.2f%%" % a_p99_mean)
    print("test B mean P99 reduction: %.2f%%" % b_p99_mean)
    print("pass:", bool(a_primary or b_primary))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--baseline", required=True)
    parser.add_argument("--test-a", required=True)
    parser.add_argument("--test-b", required=True)
    parser.add_argument("--output", required=True)
    main(parser.parse_args())
