#!/usr/bin/env python3
"""R11-E.1 source-rate capacity sweep (read-only run audit).

The two runs analysed by this script differ only in the MAVROS/PX4 source
feedback rate.  The controller remains a 50 Hz fixed-time controller and all
signals are taken from the existing logs; no filtering or control replay is
performed here.
"""

import argparse
import csv
import json
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

UAVS = (1, 2, 3, 4)


def num(row, key, default=np.nan):
    try:
        value = float(row.get(key, default))
        return value if math.isfinite(value) else float(default)
    except (TypeError, ValueError):
        return float(default)


def csv_rows(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def write_csv(path, columns, rows):
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        writer.writerows(rows)


def finite(values):
    return np.asarray([float(v) for v in values if math.isfinite(float(v))],
                      dtype=float)


def rms(values):
    values = finite(values)
    return float(np.sqrt(np.mean(values ** 2))) if len(values) else np.nan


def pct(values, p):
    values = finite(values)
    return float(np.percentile(values, p)) if len(values) else np.nan


def corr(x, y):
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    mask = np.isfinite(x) & np.isfinite(y)
    if np.sum(mask) < 8 or np.std(x[mask]) < 1e-12 or np.std(y[mask]) < 1e-12:
        return np.nan
    return float(np.corrcoef(x[mask], y[mask])[0, 1])


def rate(times):
    times = finite(times)
    if len(times) < 2:
        return np.nan
    times = np.unique(np.sort(times))
    return float((len(times) - 1) / (times[-1] - times[0])) if times[-1] > times[0] else np.nan


def load_run(path, label=None):
    with open(os.path.join(path, "manifest.yaml"), encoding="utf-8") as stream:
        manifest = yaml.safe_load(stream) or {}
    start = manifest.get("experiment_start_ros_time", manifest.get("group_crossing_time"))
    if start is None:
        raise RuntimeError("missing experiment_start_ros_time in %s" % path)
    return {"path": os.path.abspath(path), "label": label or os.path.basename(path),
            "manifest": manifest, "start": float(start), "duration": 45.0}


def formal(rows, key, start, duration):
    end = start + duration
    return [r for r in rows if math.isfinite(num(r, key)) and start <= num(r, key) < end]


def consecutive_stats(values):
    values = np.asarray(values, dtype=bool)
    lengths = []
    current = 0
    for value in values:
        if value:
            current += 1
        elif current:
            lengths.append(current)
            current = 0
    if current:
        lengths.append(current)
    return (float(np.percentile(lengths, 99)) if lengths else 0.0,
            int(max(lengths)) if lengths else 0)


def run_metrics(run):
    timing_dir = os.path.join(run["path"], "timing")
    raw = csv_rows(os.path.join(timing_dir, "r11e_mavros_receive.csv"))
    trace = csv_rows(os.path.join(timing_dir, "r11e_controller_ingress.csv"))
    timing = csv_rows(os.path.join(timing_dir, "timing_diagnostics.csv"))
    per = {}
    for uav in UAVS:
        rr = formal([r for r in raw if int(num(r, "uav_id", -1)) == uav],
                    "mavros_receive_ros_time", run["start"], run["duration"])
        cr = formal([r for r in trace if int(num(r, "uav_id", -1)) == uav],
                    "callback_enter_time", run["start"], run["duration"])
        tr = formal([r for r in timing if int(num(r, "uav_id", -1)) == uav],
                    "controller_time", run["start"], run["duration"])
        fresh = [num(r, "seq_changed", 0.0) > .5 for r in tr]
        reuse = [num(r, "snapshot_reused_this_tick", 0.0) > .5 or not fresh[i]
                 for i, r in enumerate(tr)]
        source = rate([num(r, "mavros_source_stamp") for r in rr])
        callback = rate([num(r, "callback_enter_time") for r in cr])
        commit = rate([num(r, "snapshot_commit_time") for r in cr
                       if num(r, "snapshot_committed", 0) > .5])
        tick = rate([num(r, "controller_time") for r in tr])
        consume = rate([num(r, "controller_time") for r in tr if num(r, "seq_changed", 0) > .5])
        fresh_p99, fresh_max = consecutive_stats(fresh)
        reuse_p99, reuse_max = consecutive_stats(reuse)
        per[uav] = {
            "source_hz": source, "callback_hz": callback, "commit_hz": commit,
            "consume_new_hz": consume, "tick_hz": tick,
            "callback_retention_pct": 100.0 * callback / source if source > 0 else np.nan,
            "commit_retention_pct": 100.0 * commit / source if source > 0 else np.nan,
            "consume_new_retention_pct": 100.0 * consume / tick if tick > 0 else np.nan,
            "raw_count": len(rr), "callback_count": len(cr), "tick_count": len(tr),
            "fresh_count": int(np.sum(fresh)), "reuse_count": int(np.sum(reuse)),
            "fresh_fraction": float(np.mean(fresh)) if fresh else np.nan,
            "reuse_fraction": float(np.mean(reuse)) if reuse else np.nan,
            "fresh_consecutive_p99_ticks": fresh_p99,
            "fresh_consecutive_max_ticks": fresh_max,
            "reuse_consecutive_p99_ticks": reuse_p99,
            "reuse_consecutive_max_ticks": reuse_max,
            "measurement_age_p95_ms": pct([num(r, "measurement_age_ms") for r in tr], 95),
            "cache_age_p95_ms": pct([num(r, "cache_age_ms") for r in tr], 95),
            "source_skew_p95_ms": pct([num(r, "group_source_skew_ms") for r in tr], 95),
            "measurement_age_max_ms": np.nanmax(finite([num(r, "measurement_age_ms") for r in tr])) if tr else np.nan,
            "source_skew_max_ms": np.nanmax(finite([num(r, "group_source_skew_ms") for r in tr])) if tr else np.nan,
            "raw_rows": rr, "timing_rows": tr,
        }
    return per


def formation_stats(run):
    rows = formal(csv_rows(os.path.join(run["path"], "timing", "formation_timing_diagnostics.csv")),
                  "control_time", run["start"], run["duration"])
    return {uav: rms([num(r, "formation_error_control") for r in rows
                      if int(num(r, "uav_id", -1)) == uav]) for uav in UAVS}


def baseline_stats(path):
    run = load_run(path, "HEALTHY_50HZ")
    rows = csv_rows(os.path.join(path, "timing", "formation_timing_diagnostics.csv"))
    # Use the first 45 s of the same formal trajectory to match the sweep.
    values = formal(rows, "control_time", run["start"], 45.0)
    formation = {uav: rms([num(r, "formation_error_control") for r in values
                           if int(num(r, "uav_id", -1)) == uav]) for uav in UAVS}
    timing = csv_rows(os.path.join(path, "timing", "timing_diagnostics.csv"))
    ages = [num(r, "state_age_ms") for r in formal(timing, "controller_time", run["start"], 45.0)]
    return {"formation": formation, "age_p95_ms": pct(ages, 95)}


def spectrum(t, y, fs=100.0):
    t = np.asarray(t, dtype=float); y = np.asarray(y, dtype=float)
    mask = np.isfinite(t) & np.isfinite(y)
    if np.sum(mask) < 32:
        return np.array([]), np.array([]), np.array([])
    order = np.argsort(t[mask]); t = t[mask][order]; y = y[mask][order]
    t, unique = np.unique(t, return_index=True); y = y[unique]
    grid = np.arange(t[0], t[-1], 1.0 / fs)
    if len(grid) < 32:
        return np.array([]), np.array([]), np.array([])
    signal = np.interp(grid, t, y)
    signal = signal - np.polyval(np.polyfit(grid, signal, 1), grid)
    window = np.hanning(len(signal))
    values = np.fft.rfft(signal * window)
    freq = np.fft.rfftfreq(len(signal), 1.0 / fs)
    amp = 2.0 * np.abs(values) / np.sum(window)
    return freq, amp, signal


def band_amplitude(freq, amp, center=25.0, width=.75):
    if len(freq) == 0:
        return np.nan
    mask = np.abs(freq - center) <= width
    return float(np.max(amp[mask])) if np.any(mask) else np.nan


def band_component(freq, values, center=25.0, width=1.0):
    if len(freq) == 0:
        return np.zeros(0)
    # ``values`` is the real, uniformly sampled signal.  The frequency grid
    # is supplied so that the same helper can be used for different rates.
    full = np.fft.rfft(np.asarray(values, dtype=float))
    mask = (freq >= center - width) & (freq <= center + width)
    full[~mask] = 0.0
    return np.fft.irfft(full, n=len(values))


def source_and_consumed_spectra(run):
    timing_dir = os.path.join(run["path"], "timing")
    raw = formal(csv_rows(os.path.join(timing_dir, "r11e_mavros_receive.csv")),
                 "mavros_receive_ros_time", run["start"], run["duration"])
    consumed = formal(csv_rows(os.path.join(timing_dir, "r11_state_resample_diagnostics.csv")),
                      "ros_time", run["start"], run["duration"])
    source_amp = {}; consumed_amp = {}; rel_source_amp = {}; rel_consumed_amp = {}
    source_series = {}; consumed_series = {}
    for uav in UAVS:
        ur = [r for r in raw if int(num(r, "uav_id", -1)) == uav]
        uc = [r for r in consumed if int(num(r, "uav_id", -1)) == uav]
        ts = [num(r, "mavros_receive_ros_time") - run["start"] for r in ur]
        ys = [num(r, "mavros_x") for r in ur]
        tc = [num(r, "ros_time") - run["start"] for r in uc]
        yc = [num(r, "raw_position_x") for r in uc]
        fs, aa, ss = spectrum(ts, ys)
        fc, ac, sc = spectrum(tc, yc)
        source_amp[uav] = band_amplitude(fs, aa)
        consumed_amp[uav] = band_amplitude(fc, ac)
        source_series[uav] = (ts, ys)
        consumed_series[uav] = (tc, yc)
    grid = np.arange(0.0, run["duration"], .01)
    src_grid = {}; con_grid = {}
    for uav in UAVS:
        t, y = source_series[uav]; src_grid[uav] = np.interp(grid, t, y) if len(t) else np.full_like(grid, np.nan)
        t, y = consumed_series[uav]; con_grid[uav] = np.interp(grid, t, y) if len(t) else np.full_like(grid, np.nan)
    for uav in UAVS[1:]:
        fs, aa, _ = spectrum(grid, src_grid[uav] - src_grid[1])
        fc, ac, _ = spectrum(grid, con_grid[uav] - con_grid[1])
        rel_source_amp[uav] = band_amplitude(fs, aa)
        rel_consumed_amp[uav] = band_amplitude(fc, ac)
    formation_rows = formal(csv_rows(os.path.join(timing_dir, "formation_timing_diagnostics.csv")),
                            "control_time", run["start"], run["duration"])
    formation_amp = {}
    for uav in UAVS:
        rows = [r for r in formation_rows if int(num(r, "uav_id", -1)) == uav]
        tf = [num(r, "control_time") - run["start"] for r in rows]
        yf = [num(r, "formation_error_control") for r in rows]
        ff, af, _ = spectrum(tf, yf)
        formation_amp[uav] = band_amplitude(ff, af)
    rho = {}
    for uav in UAVS:
        fs, aa, ss = spectrum(*source_series[uav])
        fc, ac, sc = spectrum(*consumed_series[uav])
        # Correlate the 25 Hz components on a common grid, not the raw rate.
        _, _, sg = spectrum(grid, src_grid[uav]); _, _, cg = spectrum(grid, con_grid[uav])
        rho[uav] = corr(band_component(np.fft.rfftfreq(len(sg), .01), sg, 25.0),
                        band_component(np.fft.rfftfreq(len(cg), .01), cg, 25.0)) if len(sg) else np.nan
    return {"source_amp": source_amp, "consumed_amp": consumed_amp,
            "relative_source_amp": rel_source_amp, "relative_consumed_amp": rel_consumed_amp,
            "formation_amp": formation_amp, "rho_source_consumed": rho}


def make_plots(runs, metrics, baseline, spectra, out_dir):
    plot_dir = os.path.join(out_dir, "plots")
    os.makedirs(plot_dir, exist_ok=True)
    labels = [run["label"] for run in runs]
    x = np.arange(4); width = .18
    x_run = np.arange(len(runs))
    fig, ax = plt.subplots(figsize=(11, 5))
    for j, key in enumerate(("source_hz", "callback_hz", "commit_hz", "tick_hz")):
        ax.bar(x_run + (j - 1.5) * width, [np.nanmean([metrics[r["label"]][u][key] for u in UAVS]) for r in runs], width, label=key.replace("_hz", ""))
    ax.axhline(50, color="k", ls="--", lw=.8); ax.set_xticks(x_run); ax.set_xticklabels(labels); ax.set_ylabel("Hz"); ax.set_title("R11-E.1 source / callback / commit / tick rate"); ax.grid(axis="y", alpha=.25); ax.legend()
    fig.tight_layout(); fig.savefig(os.path.join(plot_dir, "source_vs_callback_rate.png"), dpi=160); plt.close(fig)

    def grouped(name, key, ylabel, ylim=None):
        fig, ax = plt.subplots(figsize=(10, 5))
        for j, run in enumerate(runs):
            ax.bar(x + (j - .5) * .34, [metrics[run["label"]][u][key] for u in UAVS], .32, label=run["label"])
        ax.set_xticks(x); ax.set_xticklabels(["UAV%d" % u for u in UAVS]); ax.set_ylabel(ylabel); ax.set_title(name); ax.grid(axis="y", alpha=.25); ax.legend()
        if ylim: ax.set_ylim(*ylim)
        fig.tight_layout(); fig.savefig(os.path.join(plot_dir, name.lower().replace(" ", "_") + ".png"), dpi=160); plt.close(fig)

    grouped("callback retention", "callback_retention_pct", "% of source")
    grouped("consume-new rate", "consume_new_hz", "Hz")
    os.rename(os.path.join(plot_dir, "consume-new_rate.png"), os.path.join(plot_dir, "consume_new_rate.png"))
    grouped("reuse fraction", "reuse_fraction", "fraction", (0, 1))
    grouped("state age comparison", "measurement_age_p95_ms", "P95 age [ms]")
    # Overlay cache/skew on the age chart with a compact line plot.
    fig, ax = plt.subplots(figsize=(10, 5))
    for j, run in enumerate(runs):
        vals = [metrics[run["label"]][u]["measurement_age_p95_ms"] for u in UAVS]
        ax.plot(x, vals, "o-", label=run["label"] + " measurement")
        ax.plot(x, [metrics[run["label"]][u]["cache_age_p95_ms"] for u in UAVS], "s--", label=run["label"] + " cache")
        ax.plot(x, [metrics[run["label"]][u]["source_skew_p95_ms"] for u in UAVS], "^:", label=run["label"] + " skew")
    ax.axhline(baseline["age_p95_ms"] + 1.0, color="k", ls="--", label="healthy 50 Hz P95 + 1 ms")
    ax.set_xticks(x); ax.set_xticklabels(["UAV%d" % u for u in UAVS]); ax.set_ylabel("P95 [ms]"); ax.set_title("State age / cache age / group skew"); ax.grid(alpha=.25); ax.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(plot_dir, "state_age_comparison.png"), dpi=160); plt.close(fig)

    # Source and consumed position spectra, one panel per run.
    fig, axes = plt.subplots(len(runs), 1, figsize=(10, 7), sharex=True)
    axes = np.atleast_1d(axes)
    for ax, run in zip(axes, runs):
        raw = formal(csv_rows(os.path.join(run["path"], "timing", "r11e_mavros_receive.csv")), "mavros_receive_ros_time", run["start"], run["duration"])
        con = formal(csv_rows(os.path.join(run["path"], "timing", "r11_state_resample_diagnostics.csv")), "ros_time", run["start"], run["duration"])
        for uav in UAVS:
            rr = [r for r in raw if int(num(r, "uav_id", -1)) == uav]; cc = [r for r in con if int(num(r, "uav_id", -1)) == uav]
            f1, a1, _ = spectrum([num(r, "mavros_receive_ros_time") - run["start"] for r in rr], [num(r, "mavros_x") for r in rr])
            f2, a2, _ = spectrum([num(r, "ros_time") - run["start"] for r in cc], [num(r, "raw_position_x") for r in cc])
            if len(f1): ax.plot(f1, a1, lw=.8, label="%s source UAV%d" % (run["label"], uav))
            if len(f2): ax.plot(f2, a2, lw=.8, ls="--", label="%s consumed UAV%d" % (run["label"], uav))
        ax.axvline(25, color="r", ls=":", lw=.8); ax.set_xlim(0, 40); ax.grid(alpha=.25); ax.set_ylabel("amp [m]"); ax.legend(fontsize=6, ncol=2)
    axes[-1].set_xlabel("frequency [Hz]"); fig.suptitle("25 Hz source / consumed position spectrum"); fig.tight_layout(); fig.savefig(os.path.join(plot_dir, "source_25hz_spectrum.png"), dpi=160); plt.close(fig)

    fig, axes = plt.subplots(len(runs), 1, figsize=(10, 6), sharex=True); axes = np.atleast_1d(axes)
    for ax, run in zip(axes, runs):
        rows = formal(csv_rows(os.path.join(run["path"], "timing", "formation_timing_diagnostics.csv")), "control_time", run["start"], run["duration"])
        for uav in UAVS:
            rr = [r for r in rows if int(num(r, "uav_id", -1)) == uav]
            ff, aa, _ = spectrum([num(r, "control_time") - run["start"] for r in rr], [num(r, "formation_error_control") for r in rr])
            if len(ff): ax.plot(ff, aa, lw=1, label="%s UAV%d" % (run["label"], uav))
        ax.axvline(25, color="r", ls=":", lw=.8); ax.set_xlim(0, 40); ax.grid(alpha=.25); ax.set_ylabel("amp [m]"); ax.legend(fontsize=7)
    axes[-1].set_xlabel("frequency [Hz]"); fig.suptitle("Formation-error spectrum around 25 Hz"); fig.tight_layout(); fig.savefig(os.path.join(plot_dir, "formation_25hz_spectrum.png"), dpi=160); plt.close(fig)

    fig, ax = plt.subplots(figsize=(10, 5));
    for j, run in enumerate(runs):
        vals = [formation_stats(run)[u] for u in UAVS]
        ax.bar(x + (j - .5) * .34, vals, .32, label=run["label"])
    ax.plot(x, [baseline["formation"][u] * 1.05 for u in UAVS], "k--", label="healthy 50 Hz +5%")
    ax.set_xticks(x); ax.set_xticklabels(["UAV%d" % u for u in UAVS]); ax.set_ylabel("formation RMSE [m]"); ax.set_title("Formation RMSE guard"); ax.grid(axis="y", alpha=.25); ax.legend()
    fig.tight_layout(); fig.savefig(os.path.join(plot_dir, "formation_rmse_guard.png"), dpi=160); plt.close(fig)


def main(args):
    runs = [load_run(args.p100, "P100"), load_run(args.p80, "P80")]
    metrics = {r["label"]: run_metrics(r) for r in runs}
    baseline = baseline_stats(args.healthy_50hz)
    spectra = {r["label"]: source_and_consumed_spectra(r) for r in runs}
    os.makedirs(args.out_dir, exist_ok=True)
    rate_cols = ["run", "uav_id", "source_hz", "callback_hz", "commit_hz", "consume_new_hz", "tick_hz", "callback_retention_pct", "commit_retention_pct", "consume_new_retention_pct", "raw_count", "callback_count", "tick_count"]
    rate_rows = []
    fresh_cols = ["run", "uav_id", "fresh_count", "reuse_count", "fresh_fraction", "reuse_fraction", "fresh_consecutive_p99_ticks", "fresh_consecutive_max_ticks", "reuse_consecutive_p99_ticks", "reuse_consecutive_max_ticks", "measurement_age_p95_ms", "cache_age_p95_ms", "source_skew_p95_ms", "measurement_age_max_ms", "source_skew_max_ms"]
    fresh_rows = []
    for run in runs:
        for uav in UAVS:
            m = metrics[run["label"]][uav]
            rate_rows.append([run["label"], uav] + [m[k] for k in rate_cols[2:]])
            fresh_rows.append([run["label"], uav] + [m[k] for k in fresh_cols[2:]])
    write_csv(os.path.join(args.out_dir, "ingress_rate_summary.csv"), rate_cols, rate_rows)
    write_csv(os.path.join(args.out_dir, "fresh_reuse_age_summary.csv"), fresh_cols, fresh_rows)
    form_cols = ["run"] + ["UAV%d" % u for u in UAVS]
    write_csv(os.path.join(args.out_dir, "formation_rmse_summary.csv"), form_cols,
              [[run["label"]] + [formation_stats(run)[u] for u in UAVS] for run in runs]
              + [["HEALTHY_50HZ"] + [baseline["formation"][u] for u in UAVS]])
    spec_cols = ["run", "source_amp25_median_m", "consumed_amp25_median_m", "relative_source_amp25_median_m", "relative_consumed_amp25_median_m", "formation_amp25_median_m", "rho_source_consumed_median"]
    spec_rows = []
    for run in runs:
        s = spectra[run["label"]]
        spec_rows.append([run["label"], np.nanmedian(list(s["source_amp"].values())), np.nanmedian(list(s["consumed_amp"].values())), np.nanmedian(list(s["relative_source_amp"].values())), np.nanmedian(list(s["relative_consumed_amp"].values())), np.nanmedian(list(s["formation_amp"].values())), np.nanmedian(list(s["rho_source_consumed"].values()))])
    write_csv(os.path.join(args.out_dir, "spectrum_25hz_summary.csv"), spec_cols, spec_rows)

    gate_rows = []
    for run in runs:
        label = run["label"]; mm = metrics[label]
        avg = {key: float(np.nanmean([mm[u][key] for u in UAVS])) for key in ("source_hz", "callback_hz", "commit_hz", "tick_hz", "consume_new_hz", "reuse_fraction")}
        minv = {key: float(np.nanmin([mm[u][key] for u in UAVS])) for key in ("source_hz", "callback_hz", "commit_hz", "tick_hz", "consume_new_hz")}
        requested = 100.0 if label == "P100" else 80.0
        source_ok = minv["source_hz"] >= (98.0 if label == "P100" else 78.0)
        callback_ok = minv["callback_hz"] >= (95.0 if label == "P100" else 76.0)
        commit_ok = minv["commit_hz"] >= (94.0 if label == "P100" else 75.0)
        tick_ok = minv["tick_hz"] >= 49.5
        consume_ok = minv["consume_new_hz"] >= 45.0
        reuse_ok = avg["reuse_fraction"] <= .10
        age_ok = float(np.nanmax([mm[u]["measurement_age_p95_ms"] for u in UAVS])) <= baseline["age_p95_ms"] + 1.0
        form = formation_stats(run)
        form_ok = all(form[u] <= 1.05 * baseline["formation"][u] for u in UAVS)
        amp25 = spec_rows[len(gate_rows)][5]
        no_peak = not math.isfinite(amp25) or amp25 < .05
        all_ok = all((source_ok, callback_ok, commit_ok, tick_ok, consume_ok, reuse_ok, age_ok, form_ok, no_peak))
        gate_rows.append([label, requested, source_ok, callback_ok, commit_ok, tick_ok, consume_ok, reuse_ok, age_ok, no_peak, form_ok, all_ok, avg["source_hz"], avg["callback_hz"], avg["commit_hz"], avg["consume_new_hz"], avg["tick_hz"], avg["reuse_fraction"], amp25])
    gate_cols = ["run", "requested_hz", "source_gate", "callback_gate", "commit_gate", "tick_gate", "consume_new_gate", "reuse_gate", "age_gate", "no_25hz_peak_gate", "formation_rmse_gate", "overall_pass", "source_avg_hz", "callback_avg_hz", "commit_avg_hz", "consume_new_avg_hz", "tick_avg_hz", "reuse_fraction_avg", "formation_amp25_median_m"]
    write_csv(os.path.join(args.out_dir, "gates_summary.csv"), gate_cols, gate_rows)
    make_plots(runs, metrics, baseline, spectra, args.out_dir)

    report = ["# R11-E.1 source-rate capacity sweep", "", "Nominal scenario; DoS/Fault/LSTM OFF; controller 50 Hz; LATEST_VALID_SNAPSHOT; R11 state fix OFF. Only the requested source feedback rate differs.", "", "## Healthy 50 Hz guard", "", "- Formation RMSE (first 45 s): " + ", ".join("UAV%d=%.4f m" % (u, baseline["formation"][u]) for u in UAVS), "- Healthy state-age P95 reference: %.3f ms (legacy `state_age_ms` field)." % baseline["age_p95_ms"], ""]
    for row in gate_rows:
        report += ["## %s" % row[0], "", "- Average source/callback/commit/consume-new/tick: %.2f / %.2f / %.2f / %.2f / %.2f Hz." % (row[12], row[13], row[14], row[15], row[16]), "- Average reuse fraction: %.2f%%; consumed 25 Hz formation amplitude: %.5f m." % (100 * row[17], row[18]), "- Gates: source=%s, callback=%s, commit=%s, tick=%s, consume-new=%s, reuse=%s, age=%s, no-25Hz=%s, formation=%s." % tuple("PASS" if v else "FAIL" for v in row[2:11]), "- Overall: **%s**." % ("PASS" if row[11] else "FAIL"), ""]
    p100 = next(r for r in gate_rows if r[0] == "P100"); p80 = next(r for r in gate_rows if r[0] == "P80")
    if p80[11] and not p100[11]:
        decision = "P80 is the validated source-rate sweet spot; P100 is above the measured capacity margin."
    elif p100[11] and p80[11]:
        decision = "Both rates pass; prefer P80 for margin unless source freshness headroom is required."
    elif not p100[11] and not p80[11]:
        decision = "Neither rate passes all gates; retain the 50 Hz healthy source until the ingress architecture is changed."
    else:
        decision = "P100 passes the listed gates; it is the highest tested passing source rate."
    report += ["## Decision", "", "- **%s**" % decision, "- No other source rates, gains, PX4 parameters, filters, or controller logic were tested in this round.", "- See `gates_summary.csv` and the eight plots under `plots/` for per-UAV evidence."]
    with open(os.path.join(args.out_dir, "REPORT.md"), "w", encoding="utf-8") as stream:
        stream.write("\n".join(report) + "\n")
    with open(os.path.join(args.out_dir, "summary.json"), "w", encoding="utf-8") as stream:
        json.dump({"baseline_healthy_50hz": baseline, "gates": [dict(zip(gate_cols, row)) for row in gate_rows], "spectrum_25hz": [dict(zip(spec_cols, row)) for row in spec_rows]}, stream, indent=2, default=lambda x: None)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--p100", required=True)
    parser.add_argument("--p80", required=True)
    parser.add_argument("--healthy-50hz", required=True)
    parser.add_argument("--out-dir", required=True)
    main(parser.parse_args())
