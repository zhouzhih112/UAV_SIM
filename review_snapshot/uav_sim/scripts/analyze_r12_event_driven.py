#!/usr/bin/env python3
"""Compare the single R12 80 Hz/seed13 run with the frozen P80 baseline."""

import argparse
import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import yaml


UAVS = (1, 2, 3, 4)
COLORS = ("#0072B2", "#D55E00", "#009E73", "#CC79A7")


def percentile(values, q):
    values = np.asarray(values, dtype=float)
    values = values[np.isfinite(values)]
    return float(np.percentile(values, q)) if values.size else float("nan")


def uniform_formation(run_dir, uav, field="formation_error_control"):
    data = pd.read_csv(os.path.join(
        run_dir, "timing", "formation_timing_diagnostics.csv"))
    data = data[(data.uav_id == uav) & (data.experiment_time >= 0.0)
                & (data.experiment_time < 90.0)].copy()
    data = data.sort_values("experiment_time").drop_duplicates(
        "experiment_time", keep="last")
    grid = np.arange(0.0, 90.0, 0.02)
    return grid, np.interp(grid, data.experiment_time, data[field])


def spectrum(values, dt=0.02):
    signal = np.asarray(values, dtype=float) - np.mean(values)
    window = np.hanning(signal.size)
    amplitude = np.abs(np.fft.rfft(signal * window)) * 2.0 / np.sum(window)
    return np.fft.rfftfreq(signal.size, dt), amplitude


def band_peak(frequency, amplitude, low, high):
    mask = (frequency >= low) & (frequency <= high)
    return float(np.max(amplitude[mask])) if np.any(mask) else float("nan")


def write_csv(path, columns, rows):
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        writer.writerows(rows)


def main(args):
    output = os.path.abspath(args.output)
    plots = os.path.join(output, "plots")
    os.makedirs(plots, exist_ok=True)
    manifest = yaml.safe_load(open(os.path.join(args.r12, "manifest.yaml"),
                                   encoding="utf-8"))
    t0 = float(manifest["experiment_start_ros_time"])

    baseline = {}
    r12 = {}
    metrics = []
    spectra = []
    for uav in UAVS:
        tb, eb = uniform_formation(args.baseline, uav)
        tr, er = uniform_formation(args.r12, uav)
        baseline[uav] = (tb, eb)
        r12[uav] = (tr, er)
        db = np.diff(eb) / 0.02
        dr = np.diff(er) / 0.02
        row = {
            "uav": uav,
            "baseline_rmse": float(np.sqrt(np.mean(eb ** 2))),
            "r12_rmse": float(np.sqrt(np.mean(er ** 2))),
            "baseline_max": float(np.max(np.abs(eb))),
            "r12_max": float(np.max(np.abs(er))),
            "baseline_p95_d": percentile(np.abs(db), 95),
            "r12_p95_d": percentile(np.abs(dr), 95),
            "baseline_p99_d": percentile(np.abs(db), 99),
            "r12_p99_d": percentile(np.abs(dr), 99),
            "baseline_max_d": float(np.max(np.abs(db))),
            "r12_max_d": float(np.max(np.abs(dr))),
        }
        metrics.append(row)
        fb, ab = spectrum(eb)
        fr, ar = spectrum(er)
        spectra.append({
            "uav": uav,
            "baseline_9_11": band_peak(fb, ab, 9.0, 11.0),
            "r12_9_11": band_peak(fr, ar, 9.0, 11.0),
            "baseline_24_25": band_peak(fb, ab, 24.0, 25.0),
            "r12_24_25": band_peak(fr, ar, 24.0, 25.0),
            "baseline_global": band_peak(fb, ab, 0.5, 25.0),
            "r12_global": band_peak(fr, ar, 0.5, 25.0),
        })

    columns = ["uav_id", "baseline_rmse_m", "r12_rmse_m", "rmse_ratio",
               "baseline_max_abs_m", "r12_max_abs_m", "max_ratio",
               "baseline_p95_abs_derivative_mps",
               "r12_p95_abs_derivative_mps",
               "baseline_p99_abs_derivative_mps",
               "r12_p99_abs_derivative_mps", "p99_reduction_percent",
               "baseline_max_abs_derivative_mps",
               "r12_max_abs_derivative_mps", "max_spike_reduction_percent"]
    rows = []
    for value in metrics:
        rows.append([
            value["uav"], value["baseline_rmse"], value["r12_rmse"],
            value["r12_rmse"] / value["baseline_rmse"],
            value["baseline_max"], value["r12_max"],
            value["r12_max"] / value["baseline_max"],
            value["baseline_p95_d"], value["r12_p95_d"],
            value["baseline_p99_d"], value["r12_p99_d"],
            100.0 * (1.0 - value["r12_p99_d"] / value["baseline_p99_d"]),
            value["baseline_max_d"], value["r12_max_d"],
            100.0 * (1.0 - value["r12_max_d"] / value["baseline_max_d"]),
        ])
    write_csv(os.path.join(output, "formation_spike_summary.csv"), columns, rows)
    write_csv(os.path.join(output, "formation_spectrum_summary.csv"),
              ["uav_id", "baseline_peak_9_11", "r12_peak_9_11",
               "baseline_peak_24_25", "r12_peak_24_25",
               "baseline_peak_0p5_25", "r12_peak_0p5_25"],
              [[x["uav"], x["baseline_9_11"], x["r12_9_11"],
                x["baseline_24_25"], x["r12_24_25"],
                x["baseline_global"], x["r12_global"]] for x in spectra])

    sync = pd.read_csv(os.path.join(
        args.r12, "timing", "r12_coherent_snapshot.csv"))
    sync = sync[(sync.t_sync >= t0) & (sync.t_sync < t0 + 90.0)]
    compute = pd.read_csv(os.path.join(
        args.r12, "timing", "r12_compute_timing.csv"))
    compute = compute[(compute.t_sync >= t0) & (compute.t_sync < t0 + 90.0)]
    publish = pd.read_csv(os.path.join(
        args.r12, "timing", "r12_publish_timing.csv"))
    publish = publish[(publish.publish_time >= t0)
                      & (publish.publish_time < t0 + 90.0)]
    sync_summary = [
        ["group_count", len(sync)],
        ["pre_sync_skew_p95_ms", percentile(sync.pre_sync_skew_ms, 95)],
        ["post_sync_skew_max_ms", float(sync.post_sync_skew_ms.max())],
        ["sync_age_p95_ms", percentile(sync.sync_age_ms, 95)],
        ["sync_age_p99_ms", percentile(sync.sync_age_ms, 99)],
        ["sync_age_max_ms", float(sync.sync_age_ms.max())],
    ]
    compute_summary = [
        ["compute_count", len(compute)],
        ["compute_rate_hz", len(compute) / 90.0],
        ["compute_exec_p95_ms", percentile(compute.compute_exec_ms, 95)],
        ["compute_exec_p99_ms", percentile(compute.compute_exec_ms, 99)],
        ["pending_overwrite_count_final", int(compute.pending_overwrite_count.max())],
    ]
    valid_intervals = publish.publish_interval_ms[np.isfinite(
        publish.publish_interval_ms)]
    publish_rate = ((len(publish) - 1) /
                    (publish.publish_time.iloc[-1] - publish.publish_time.iloc[0]))
    publish_summary = [
        ["publish_count", len(publish)], ["publish_rate_hz", publish_rate],
        ["publish_interval_p95_ms", percentile(valid_intervals, 95)],
        ["publish_interval_p99_ms", percentile(valid_intervals, 99)],
        ["command_compute_age_p95_ms", percentile(
            publish.command_compute_age_ms, 95)],
        ["command_measurement_age_p95_ms", percentile(
            publish.command_measurement_age_ms, 95)],
        ["setpoint_reused_percent", 100.0 * publish.setpoint_reused.mean()],
    ]
    write_csv(os.path.join(output, "r12_sync_summary.csv"),
              ["metric", "value"], sync_summary)
    write_csv(os.path.join(output, "r12_compute_summary.csv"),
              ["metric", "value"], compute_summary)
    write_csv(os.path.join(output, "r12_publish_summary.csv"),
              ["metric", "value"], publish_summary)

    # Full and zoomed formation traces.
    for filename, limits in (("formation_time_series_full.png", (0, 90)),
                             ("formation_time_series_zoom.png", (60, 90))):
        fig, axes = plt.subplots(2, 2, figsize=(14, 8), sharex=True)
        for ax, uav, color in zip(axes.flat, UAVS, COLORS):
            ax.plot(*baseline[uav], color="0.65", lw=.8, label="P80 baseline")
            ax.plot(*r12[uav], color=color, lw=.9, label="R12 coherent")
            ax.set_xlim(*limits); ax.grid(alpha=.25)
            ax.set_title("UAV%d" % uav); ax.set_ylabel("formation error [m]")
        axes[0, 0].legend(fontsize=8)
        for ax in axes[-1]: ax.set_xlabel("formal time [s]")
        fig.suptitle("R12 coherent control — formation error")
        fig.tight_layout(rect=(0, 0, 1, .95))
        fig.savefig(os.path.join(plots, filename), dpi=180)
        plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(14, 8), sharex=True)
    for ax, uav, color in zip(axes.flat, UAVS, COLORS):
        t, e = baseline[uav]; derivative = np.diff(e) / .02
        ax.plot(t[1:], np.abs(derivative), color="0.7", lw=.55,
                label="P80 baseline")
        t, e = r12[uav]; derivative = np.diff(e) / .02
        ax.plot(t[1:], np.abs(derivative), color=color, lw=.65,
                label="R12 coherent")
        ax.set_title("UAV%d" % uav); ax.set_ylabel("|d(error)/dt| [m/s]")
        ax.grid(alpha=.25)
    axes[0, 0].legend(fontsize=8)
    for ax in axes[-1]: ax.set_xlabel("formal time [s]")
    fig.suptitle("Formation derivative spikes (uniform 50 Hz audit grid)")
    fig.tight_layout(rect=(0, 0, 1, .95))
    fig.savefig(os.path.join(plots, "formation_derivative_spikes.png"), dpi=180)
    plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(14, 8), sharex=True)
    for ax, uav, color in zip(axes.flat, UAVS, COLORS):
        fb, ab = spectrum(baseline[uav][1]); fr, ar = spectrum(r12[uav][1])
        ax.semilogy(fb, np.maximum(ab, 1e-8), color="0.65", lw=.8,
                    label="P80 baseline")
        ax.semilogy(fr, np.maximum(ar, 1e-8), color=color, lw=.8,
                    label="R12 coherent")
        ax.axvspan(9, 11, color="#E69F00", alpha=.1)
        ax.axvspan(24, 25, color="#56B4E9", alpha=.1)
        ax.set_xlim(0, 25); ax.grid(alpha=.25); ax.set_title("UAV%d" % uav)
        ax.set_ylabel("amplitude [m]")
    axes[0, 0].legend(fontsize=8)
    for ax in axes[-1]: ax.set_xlabel("frequency [Hz]")
    fig.suptitle("Formation spectrum — 0 to 25 Hz")
    fig.tight_layout(rect=(0, 0, 1, .95))
    fig.savefig(os.path.join(plots, "formation_spectrum_0_25hz.png"), dpi=180)
    plt.close(fig)

    formation_raw = pd.read_csv(os.path.join(
        args.r12, "timing", "formation_timing_diagnostics.csv"))
    formation_raw = formation_raw[(formation_raw.experiment_time >= 0)
                                  & (formation_raw.experiment_time < 90)]
    fig, axes = plt.subplots(2, 2, figsize=(14, 8), sharex=True)
    for ax, uav, color in zip(axes.flat, UAVS, COLORS):
        data = formation_raw[formation_raw.uav_id == uav]
        ax.plot(data.experiment_time, data.formation_error_atomic,
                color="#009E73", lw=.75, label="atomic")
        ax.plot(data.experiment_time, data.formation_error_control,
                color=color, lw=.75, alpha=.8, label="control")
        ax.grid(alpha=.25); ax.set_title("UAV%d" % uav)
        ax.set_ylabel("formation error [m]")
    axes[0, 0].legend(fontsize=8)
    for ax in axes[-1]: ax.set_xlabel("formal time [s]")
    fig.suptitle("R12 atomic vs control formation error")
    fig.tight_layout(rect=(0, 0, 1, .95))
    fig.savefig(os.path.join(plots, "atomic_vs_control_formation.png"), dpi=180)
    plt.close(fig)

    def single_plot(x, ys, labels, ylabel, title, filename):
        fig, ax = plt.subplots(figsize=(13, 4.5))
        for y, label in zip(ys, labels): ax.plot(x, y, lw=.75, label=label)
        ax.grid(alpha=.25); ax.set_xlabel("formal time [s]")
        ax.set_ylabel(ylabel); ax.set_title(title)
        if len(labels) > 1: ax.legend(fontsize=8)
        fig.tight_layout(); fig.savefig(os.path.join(plots, filename), dpi=180)
        plt.close(fig)

    single_plot(sync.t_sync - t0, [sync.sync_age_ms], ["sync age"], "ms",
                "Coherent snapshot age", "sync_age.png")
    single_plot(sync.t_sync - t0,
                [sync.pre_sync_skew_ms, sync.post_sync_skew_ms],
                ["pre-sync latest skew", "post-sync skew"], "ms",
                "Pre- versus post-synchronization skew",
                "pre_vs_post_sync_skew.png")
    single_plot(compute.t_sync - t0, [compute.sync_stamp_dt_ms],
                ["event interval"], "ms", "Control compute event intervals",
                "compute_event_intervals.png")
    single_plot(publish.publish_time - t0, [publish.publish_interval_ms],
                ["publish interval"], "ms", "Independent setpoint intervals",
                "publish_intervals.png")
    single_plot(publish.publish_time - t0,
                [publish.command_compute_age_ms,
                 publish.command_measurement_age_ms],
                ["compute age", "measurement age"], "ms",
                "Published command age", "command_age.png")

    # User-facing speed tracking plot from original Excel reference and PX4.
    fig, axes = plt.subplots(2, 2, figsize=(14, 8), sharex=True, sharey=True)
    speed_rows = []
    for ax, uav, color in zip(axes.flat, UAVS, COLORS):
        ref = pd.read_csv(os.path.join(args.r12, "uav%d_reference.csv" % uav))
        actual = pd.read_csv(os.path.join(args.r12, "uav%d_actual.csv" % uav))
        actual_speed = np.interp(ref.Time, actual.Time, actual.V)
        error = actual_speed - ref.V.to_numpy()
        rmse = float(np.sqrt(np.mean(error ** 2)))
        speed_rows.append([uav, rmse, float(np.mean(np.abs(error))),
                           float(np.max(np.abs(error)))])
        ax.plot(ref.Time, ref.V, color="black", lw=1.0, label="Excel Vref")
        ax.plot(ref.Time, actual_speed, color=color, lw=.8,
                label="PX4/Gazebo Vactual")
        ax.set_title("UAV%d RMSE %.3f m/s" % (uav, rmse)); ax.grid(alpha=.25)
        ax.set_ylabel("speed [m/s]")
    axes[0, 0].legend(fontsize=8)
    for ax in axes[-1]: ax.set_xlabel("formal time [s]")
    fig.suptitle("R12 nominal speed tracking — complete 90 s")
    fig.tight_layout(rect=(0, 0, 1, .95))
    fig.savefig(os.path.join(plots, "speed_tracking_90s.png"), dpi=180)
    plt.close(fig)
    write_csv(os.path.join(output, "speed_summary.csv"),
              ["uav_id", "rmse_mps", "mae_mps", "max_abs_mps"], speed_rows)

    rmse_ratios = [row[3] for row in rows]
    p99_reductions = [row[11] for row in rows]
    max_reductions = [row[14] for row in rows]
    no_new_peak = bool(all(
        x["r12_global"] <= x["baseline_global"] for x in spectra))
    fleet_rmse_ratio = float(
        np.mean([x["r12_rmse"] for x in metrics]) /
        np.mean([x["baseline_rmse"] for x in metrics]))
    fleet_max_ratio = float(
        max(x["r12_max"] for x in metrics) /
        max(x["baseline_max"] for x in metrics))
    checks = {
        "manifest_success": bool(manifest.get("success")),
        "approach_abort_false": manifest.get("approach_abort") is False,
        "post_sync_skew_near_zero": float(sync.post_sync_skew_ms.max()) < 1e-3,
        "sync_age_p95_le_20_ms": bool(
            percentile(sync.sync_age_ms, 95) <= 20.0),
        "sync_age_p99_le_25_ms": bool(
            percentile(sync.sync_age_ms, 99) <= 25.0),
        "publish_rate_ge_49p5_hz": bool(publish_rate >= 49.5),
        "publish_interval_p95_le_22_ms": bool(
            percentile(valid_intervals, 95) <= 22.0),
        "publish_interval_p99_le_25_ms": bool(
            percentile(valid_intervals, 99) <= 25.0),
        "command_compute_age_p95_le_25_ms": bool(
            percentile(publish.command_compute_age_ms, 95) <= 25.0),
        "command_measurement_age_p95_le_35_ms": bool(
            percentile(publish.command_measurement_age_ms, 95) <= 35.0),
        "p99_spike_reduction_ge_50_percent_all": bool(
            min(p99_reductions) >= 50.0),
        "max_spike_reduction_ge_30_percent_all": bool(
            min(max_reductions) >= 30.0),
        "per_uav_rmse_ratio_le_1p05": bool(max(rmse_ratios) <= 1.05),
        "fleet_mean_rmse_ratio_le_1p02": bool(fleet_rmse_ratio <= 1.02),
        "fleet_max_error_ratio_le_1p10": bool(fleet_max_ratio <= 1.10),
        "no_higher_new_narrowband_peak": no_new_peak,
    }
    validity = {
        "run": os.path.abspath(args.r12),
        "baseline": os.path.abspath(args.baseline),
        "scenario": manifest.get("scenario"),
        "dos_enabled": manifest.get("dos_enabled"),
        "faults_enabled": manifest.get("faults_enabled"),
        "lstm_enabled": manifest.get("lstm_enabled"),
        "checks": checks,
        "fleet_mean_rmse_ratio": fleet_rmse_ratio,
        "fleet_max_error_ratio": fleet_max_ratio,
        "fleet_mean_p99_spike_reduction_percent": float(np.mean(p99_reductions)),
        "fleet_mean_max_spike_reduction_percent": float(np.mean(max_reductions)),
        "pass": bool(all(checks.values())),
    }
    with open(os.path.join(output, "run_validity.yaml"), "w",
              encoding="utf-8") as stream:
        yaml.safe_dump(validity, stream, sort_keys=False)

    report = ["# R12 event-driven coherent control", "",
              "- Formal run: `%s`" % os.path.abspath(args.r12),
              "- Baseline: `%s`" % os.path.abspath(args.baseline),
              "- Overall: **%s**" % ("PASS" if validity["pass"] else "FAIL"),
              "", "## Result", "",
              "- Fleet mean formation RMSE ratio: `%.3f`." % fleet_rmse_ratio,
              "- Fleet maximum-error ratio: `%.3f`." % fleet_max_ratio,
              "- Mean P99 derivative-spike reduction: `%.1f%%`." % np.mean(p99_reductions),
              "- Mean maximum-spike reduction: `%.1f%%`." % np.mean(max_reductions),
              "- Sync-age P95/P99: `%.1f / %.1f ms`." % (
                  percentile(sync.sync_age_ms, 95), percentile(sync.sync_age_ms, 99)),
              "- Publish rate and P95/P99 interval: `%.2f Hz`, `%.1f / %.1f ms`." % (
                  publish_rate, percentile(valid_intervals, 95),
                  percentile(valid_intervals, 99)),
              "- Command compute/measurement age P95: `%.1f / %.1f ms`." % (
                  percentile(publish.command_compute_age_ms, 95),
                  percentile(publish.command_measurement_age_ms, 95)),
              "", "See the CSV summaries and `plots/` for measured results.",
              "No controller gain, filter, PX4 parameter, Excel workbook, "
              "formation geometry, or scenario schedule was changed."]
    with open(os.path.join(output, "REPORT.md"), "w", encoding="utf-8") as stream:
        stream.write("\n".join(report) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--baseline", required=True)
    parser.add_argument("--r12", required=True)
    parser.add_argument("--output", required=True)
    main(parser.parse_args())
