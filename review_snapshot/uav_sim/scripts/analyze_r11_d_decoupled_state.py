#!/usr/bin/env python3
"""Strict R11-D audit for decoupled high-rate ingest and 50 Hz consume.

The analyzer only reads completed runs.  It does not resample, filter, smooth,
or alter any signal.  ``Baseline_*`` and ``Fixed_*`` must both use the R11-C
125 Hz source; the only intended difference is the R11-D state-consumption
mode.
"""

import argparse
import csv
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

import analyze_r11_b_mavros_nyquist as common

UAVS = common.UAVS
AXES = common.AXES
BIT_LABELS = ("UAV1", "UAV2", "UAV3", "UAV4")


def finite(values):
    return np.asarray([float(value) for value in values
                       if math.isfinite(float(value))], dtype=float)


def ratio(new, old):
    return (float(new) / float(old)
            if math.isfinite(float(new)) and math.isfinite(float(old))
            and abs(float(old)) > 1.0e-15 else np.nan)


def reduction(new, old):
    value = ratio(new, old)
    return float(1.0 - value) if math.isfinite(value) else np.nan


def mask_bits(value):
    try:
        return int(round(float(value)))
    except (TypeError, ValueError):
        return 0


def mask_text(value):
    bits = mask_bits(value)
    return "".join("1" if bits & (1 << index) else "0"
                   for index in range(4))


def read_timing(run):
    path = os.path.join(run["path"], "timing", "timing_diagnostics.csv")
    return common.read_csv(path)


def update_rows(run, begin, end):
    rows = read_timing(run)
    return [row for row in rows
            if begin <= common.f(row, "controller_time") - run["start_ros"] <= end]


def per_uav_update_rows(run, uav, begin, end):
    return [row for row in update_rows(run, begin, end)
            if int(common.f(row, "uav_id", -1)) == uav]


def rate_from_rows(rows, run):
    times = common.finite([
        common.f(row, "controller_time") - run["start_ros"]
        for row in rows if common.f(row, "control_updated", 0.0) > 0.5
    ])
    times = np.unique(times)
    return (float((len(times) - 1) / (times[-1] - times[0]))
            if len(times) > 1 and times[-1] > times[0] else np.nan)


def timing_metrics(run, begin, end):
    rows = update_rows(run, begin, end)
    rates, holds, consumed_age = [], [], []
    cache_age, skew = [], []
    reuse_counts, updated_counts = [], []
    for uav in UAVS:
        selected = [row for row in rows
                    if int(common.f(row, "uav_id", -1)) == uav]
        rates.append(rate_from_rows(selected, run))
        updated = np.asarray([common.f(row, "control_updated", 0.0)
                              for row in selected], dtype=float)
        holds.append(1.0 - float(np.mean(updated)) if len(updated) else np.nan)
        active = [row for row in selected
                  if common.f(row, "control_updated", 0.0) > 0.5]
        consumed_age.extend(common.f(row, "measurement_age_ms") for row in active)
        cache_age.extend(common.f(row, "cache_age_ms") for row in active)
        skew.extend(common.f(row, "group_source_skew_ms") for row in active)
        reuse_counts.append(sum(common.f(row, "snapshot_reused_this_tick", 0.0) > .5
                                for row in selected))
        updated_counts.append(len(active))
    consumed_age = finite(consumed_age)
    cache_age = finite(cache_age)
    skew = finite(skew)
    return {
        "rates": rates,
        "rate_min_hz": float(np.nanmin(rates)) if rates else np.nan,
        "hold_fraction": float(np.nanmax(holds)) if holds else np.nan,
        "hold_fractions": holds,
        "age_mean_ms": float(np.mean(consumed_age)) if len(consumed_age) else np.nan,
        "age_p95_ms": common.pctl(consumed_age, 95),
        "age_p99_ms": common.pctl(consumed_age, 99),
        "cache_age_mean_ms": float(np.mean(cache_age)) if len(cache_age) else np.nan,
        "cache_age_p95_ms": common.pctl(cache_age, 95),
        "cache_age_p99_ms": common.pctl(cache_age, 99),
        "skew_mean_ms": float(np.mean(skew)) if len(skew) else np.nan,
        "skew_p95_ms": common.pctl(skew, 95),
        "skew_p99_ms": common.pctl(skew, 99),
        "reuse_counts": reuse_counts,
        "updated_counts": updated_counts,
    }


def consecutive_reuse(run, begin, end):
    rows = update_rows(run, begin, end)
    all_runs, by_uav = [], {}
    for uav in UAVS:
        selected = [row for row in rows
                    if int(common.f(row, "uav_id", -1)) == uav]
        runs, current = [], 0
        reuse_count = 0
        for row in selected:
            reused = common.f(row, "snapshot_reused_this_tick", 0.0) > .5
            if reused:
                reuse_count += 1
                current += 1
            elif current:
                runs.append(current); current = 0
        if current:
            runs.append(current)
        by_uav[uav] = {
            "reuse_count": reuse_count,
            "max_consecutive_reuse": max(runs) if runs else 0,
            "p99_consecutive_reuse": common.pctl(runs, 99),
        }
        all_runs.extend(runs)
    return by_uav, {
        "reuse_count": int(sum(item["reuse_count"] for item in by_uav.values())),
        "max_consecutive_reuse": max(all_runs) if all_runs else 0,
        "p99_consecutive_reuse": common.pctl(all_runs, 99),
    }


def low_band_energy(times, values, begin, end):
    freq, spec, _grid, _signal = common.spectrum(times, values, begin, end)
    band = (freq >= .05) & (freq <= 5.0)
    return float(np.sum(spec[band] ** 2)) if np.any(band) else np.nan


def source_series(run, uav, axis, begin, end):
    rows = common.read_csv(os.path.join(run["path"], "timing",
                                        "raw_state_chain_r11.csv"))
    by_seq = {}
    for row in rows:
        if int(common.f(row, "uav_id", -1)) != uav:
            continue
        stamp = common.f(row, "mavros_stamp")
        seq = int(common.f(row, "mavros_seq", -1))
        value = common.f(row, "mavros_" + axis)
        t = stamp - run["start_ros"]
        if seq >= 0 and begin <= t <= end and math.isfinite(value):
            by_seq[seq] = (t, value)
    values = sorted(by_seq.values())
    return [item[0] for item in values], [item[1] for item in values]


def source_residual(run, uav, axis, begin, end):
    st, sv = source_series(run, uav, axis, begin, end)
    pt, pv = common.px4_position(run["path"], uav, run["start_ros"], axis,
                                 begin, end)
    if len(st) < 8 or len(pt) < 8:
        return np.array([]), np.array([])
    residual = np.asarray(sv) - np.interp(np.asarray(st), np.asarray(pt),
                                          np.asarray(pv))
    return np.asarray(st), common.detrend(residual)


def signal_metrics(run, begin, end):
    spectra = {"raw": [], "relative": [], "formation": []}
    low = {"position": [], "relative": [], "formation": []}
    formation_rmse, formation_max = [], []
    rho, source_rates = [], []
    for uav in UAVS:
        ft, fv = common.formation_series(run, uav, begin, end)
        formation_rmse.append(common.rms(fv))
        finite_f = finite(fv)
        formation_max.append(float(np.max(np.abs(finite_f)))
                            if len(finite_f) else np.nan)
        spectra["formation"].append(common.band_amp(ft, fv, begin, end))
        low["formation"].append(low_band_energy(ft, fv, begin, end))
        for axis in AXES:
            rt, rv = common.state_series(run, uav, "raw", axis, begin, end)
            qt, qv = common.relative_series(run, uav, axis, begin, end)
            spectra["raw"].append(common.band_amp(rt, rv, begin, end))
            spectra["relative"].append(common.band_amp(qt, qv, begin, end))
            low["position"].append(low_band_energy(rt, rv, begin, end))
            low["relative"].append(low_band_energy(qt, qv, begin, end))
            # R11-A/C alternating metric is intentionally unchanged.
            _t, residual = source_residual(run, uav, axis, begin, end)
            if len(residual) >= 8 and np.std(residual) > 1.0e-12:
                alternating = np.where(np.arange(len(residual)) % 2 == 0, 1., -1.)
                rho.append(float(np.corrcoef(residual, alternating)[0, 1]))
        st, _sv = source_series(run, uav, "x", begin, end)
        dt = np.diff(finite(st))
        positive = dt[(dt > 1.0e-6) & np.isfinite(dt)]
        source_rates.append(1.0 / np.mean(positive) if len(positive) else np.nan)
    return {
        "spectra": {key: float(np.nanmedian(value)) for key, value in spectra.items()},
        "low": {key: float(np.nansum(value)) for key, value in low.items()},
        "formation_rmse": formation_rmse,
        "formation_max": formation_max,
        "alternating_rho": float(np.nanmax(np.abs(rho))) if rho else np.nan,
        "source_rate_hz": float(np.nanmin(source_rates)),
    }


def tracking_metrics(run, begin, end):
    rows = common.read_csv(os.path.join(run["path"], "timing",
                                        "control_execution_diagnostics.csv"))
    fields = {"heading_rmse": "heading_error_wrapped",
              "bank_rmse": "roll_tracking_error",
              "speed_rmse": "speed_error"}
    result = {}
    for uav in UAVS:
        selected = [row for row in rows
                    if int(common.f(row, "uav_id", -1)) == uav
                    and begin <= common.f(row, "mission_time") <= end
                    and common.f(row, "control_updated", 1.0) > .5]
        result[uav] = {name: common.rms([common.f(row, field) for row in selected])
                       for name, field in fields.items()}
    return result


def run_metrics(run, begin, end):
    return {
        "timing": timing_metrics(run, begin, end),
        "signal": signal_metrics(run, begin, end),
        "tracking": tracking_metrics(run, begin, end),
        "reuse": consecutive_reuse(run, begin, end),
    }


def write_csv(path, header, rows):
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(header); writer.writerows(rows)


def plot_diagnostics(runs, metrics, out_dir, begin, end):
    plot_dir = os.path.join(out_dir, "plots")
    os.makedirs(plot_dir, exist_ok=True)

    fig, axes = plt.subplots(2, 2, figsize=(14, 8), sharex=True)
    for ax, (label, run) in zip(axes.flat, runs):
        rows = update_rows(run, begin, end)
        for uav in UAVS:
            selected = [row for row in rows if int(common.f(row, "uav_id", -1)) == uav]
            t = [common.f(row, "controller_time") - run["start_ros"] for row in selected]
            y = [common.f(row, "control_updated") for row in selected]
            ax.step(t, np.asarray(y) + .05 * (uav - 1), where="post", lw=.55,
                    label="UAV%d" % uav)
        ax.set_title(label); ax.set_ylim(-.1, 1.3); ax.grid(alpha=.25)
    axes[0, 0].legend(fontsize=7, ncol=4); axes[-1, 0].set_xlabel("mission time [s]")
    axes[-1, 1].set_xlabel("mission time [s]")
    fig.suptitle("R11-D controller update timeline (1=control_updated)")
    fig.tight_layout(); fig.savefig(os.path.join(plot_dir, "controller_update_timeline.png"), dpi=150); plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(14, 8), sharex=True)
    for ax, (label, run) in zip(axes.flat, runs):
        rows = update_rows(run, begin, end)
        for uav in UAVS:
            selected = [row for row in rows if int(common.f(row, "uav_id", -1)) == uav]
            t = [common.f(row, "controller_time") - run["start_ros"] for row in selected]
            new = [mask_bits(common.f(row, "new_mask", 0)) for row in selected]
            reuse = [mask_bits(common.f(row, "reuse_mask", 0)) for row in selected]
            ax.step(t, np.asarray(new) + 16 * np.asarray(reuse), where="post", lw=.5,
                    label="new + 16*reuse")
        ax.set_title(label); ax.set_yticks([0, 1, 2, 4, 8, 16, 17, 18, 20, 24, 32, 48, 64]); ax.grid(alpha=.25)
    axes[0, 0].legend(fontsize=7); axes[-1, 0].set_xlabel("mission time [s]"); axes[-1, 1].set_xlabel("mission time [s]")
    fig.suptitle("R11-D new/reuse mask timeline (reuse mask encoded ×16)")
    fig.tight_layout(); fig.savefig(os.path.join(plot_dir, "new_vs_reuse_mask_timeline.png"), dpi=150); plt.close(fig)

    fig, ax = plt.subplots(figsize=(11, 5))
    for label, run in runs:
        values = []
        for row in update_rows(run, begin, end):
            if common.f(row, "control_updated", 0) > .5:
                values.append(common.f(row, "measurement_age_ms"))
        values = finite(values)
        if len(values): ax.hist(values, bins=50, histtype="step", density=True, label=label)
    ax.set_xlabel("consumed measurement age [ms]"); ax.set_ylabel("density"); ax.grid(alpha=.25); ax.legend()
    fig.tight_layout(); fig.savefig(os.path.join(plot_dir, "state_age_distribution.png"), dpi=150); plt.close(fig)

    fig, ax = plt.subplots(figsize=(11, 5))
    for label, run in runs:
        values = [common.f(row, "group_source_skew_ms") for row in update_rows(run, begin, end)
                  if common.f(row, "control_updated", 0) > .5]
        values = finite(values)
        if len(values): ax.hist(values, bins=50, histtype="step", density=True, label=label)
    ax.set_xlabel("group source skew [ms]"); ax.set_ylabel("density"); ax.grid(alpha=.25); ax.legend()
    fig.tight_layout(); fig.savefig(os.path.join(plot_dir, "source_skew_distribution.png"), dpi=150); plt.close(fig)

    def spectrum_grid(kind, filename, title):
        fig, axes = plt.subplots(4, 3 if kind != "formation" else 1,
                                 figsize=(15, 10) if kind != "formation" else (13, 9),
                                 sharex=True)
        # ``plt.subplots(4, 1)`` returns a 1-D array, while the multi-column
        # spectra return a 2-D array.  Normalize both to [UAV, signal] so the
        # common indexing below remains valid.
        axes = np.asarray(axes)
        if axes.ndim == 1:
            axes = axes[:, None]
        for label, run in runs:
            for i, uav in enumerate(UAVS):
                if kind == "formation":
                    t, v = common.formation_series(run, uav, begin, end)
                    freq, spec, _g, _s = common.spectrum(t, v, begin, end)
                    if len(freq): axes[i, 0].plot(freq, spec, lw=.7, label=label)
                    axes[i, 0].set_ylabel("UAV%d" % uav)
                else:
                    for j, axis in enumerate(AXES):
                        if kind == "raw": t, v = common.state_series(run, uav, "raw", axis, begin, end)
                        else: t, v = common.relative_series(run, uav, axis, begin, end)
                        freq, spec, _g, _s = common.spectrum(t, v, begin, end)
                        if len(freq): axes[i, j].plot(freq, spec, lw=.65, label=label)
                        axes[i, j].set_title("UAV%d %s" % (uav, axis)); axes[i, j].grid(alpha=.25)
        for row in axes.flat:
            row.axvspan(24, 26, color="#d55e00", alpha=.12); row.set_xlim(0, 50); row.grid(alpha=.25)
        axes[0, 0].legend(fontsize=7); axes[-1, 0].set_xlabel("frequency [Hz]")
        fig.suptitle(title); fig.tight_layout(); fig.savefig(os.path.join(plot_dir, filename), dpi=150); plt.close(fig)

    spectrum_grid("raw", "raw_state_spectrum.png", "R11-D raw source-state spectrum")
    spectrum_grid("relative", "relative_position_spectrum.png", "R11-D relative-position spectrum")
    spectrum_grid("formation", "formation_spectrum.png", "R11-D formation-error spectrum")

    fig, axes = plt.subplots(4, 1, figsize=(13, 9), sharex=True)
    for label, run in runs:
        for i, uav in enumerate(UAVS):
            t, v = common.formation_series(run, uav, begin, end)
            axes[i].plot(t, v, lw=.65, label=label); axes[i].set_ylabel("UAV%d [m]" % uav); axes[i].grid(alpha=.25)
    axes[0].legend(fontsize=7); axes[-1].set_xlabel("mission time [s]"); fig.suptitle("R11-D formation-error time series")
    fig.tight_layout(); fig.savefig(os.path.join(plot_dir, "formation_time_series.png"), dpi=150); plt.close(fig)

    names = ("heading_rmse", "bank_rmse", "speed_rmse")
    fig, ax = plt.subplots(figsize=(11, 5)); x = np.arange(len(names)); width = .18
    for idx, (label, _run) in enumerate(runs):
        values = [np.nanmean([metrics[label]["tracking"][u][name] for u in UAVS]) for name in names]
        ax.bar(x + (idx - 1.5) * width, values, width, label=label)
    ax.set_xticks(x); ax.set_xticklabels(names); ax.grid(axis="y", alpha=.25); ax.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(plot_dir, "tracking_metrics.png"), dpi=150); plt.close(fig)

    fig, ax = plt.subplots(figsize=(10, 5)); x = np.arange(4); width = .35
    legacy = [metrics["Baseline_M"]["timing"]["rates"][i] for i in range(4)]
    fixed = [metrics["Fixed_M"]["timing"]["rates"][i] for i in range(4)]
    ax.bar(x - width / 2, legacy, width, label="Legacy fresh-seq gate")
    ax.bar(x + width / 2, fixed, width, label="Decoupled latest-valid snapshot")
    ax.axhline(50, color="k", ls="--", lw=.8, label="50 Hz target")
    ax.set_xticks(x); ax.set_xticklabels(BIT_LABELS); ax.set_ylabel("effective control-update rate [Hz]")
    ax.set_ylim(0, 55); ax.grid(axis="y", alpha=.25); ax.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(plot_dir, "legacy_vs_decoupled_control_rate.png"), dpi=150); plt.close(fig)


def validity(run, expected_mode):
    manifest = run["manifest"]
    complete = manifest.get("formal_logging", {}).get("formal_written_samples", [])
    return bool(manifest.get("success") is True
                and manifest.get("approach_abort") is not True
                and manifest.get("scenario") == "nominal"
                and manifest.get("dos_enabled") is False
                and manifest.get("faults_enabled") is False
                and manifest.get("lstm_enabled") is False
                and manifest.get("r11c_state_source_mode") == "SOURCE_SIDE_FIXED"
                and manifest.get("r11d_state_consumption_mode") == expected_mode
                and len(complete) == 4 and min(complete) >= 4500)


def analyze(args):
    os.makedirs(args.out_dir, exist_ok=True)
    runs = [
        ("Baseline_M", common.load_run(args.baseline_m)),
        ("Fixed_M", common.load_run(args.fixed_m)),
        ("Baseline_N", common.load_run(args.baseline_n)),
        ("Fixed_N", common.load_run(args.fixed_n)),
    ]
    metrics = {label: run_metrics(run, args.begin, args.end) for label, run in runs}
    expected = {"Baseline_M": "LEGACY_FRESH_SEQ_GATE", "Fixed_M": "LATEST_VALID_SNAPSHOT",
                "Baseline_N": "LEGACY_FRESH_SEQ_GATE", "Fixed_N": "LATEST_VALID_SNAPSHOT"}
    valid = {label: validity(run, expected[label]) for label, run in runs}

    control_rows, age_rows, skew_rows, reuse_rows, tracking_rows, formation_rows, spectrum_rows = [], [], [], [], [], [], []
    for label, run in runs:
        tm, sig, tr, reuse = metrics[label]["timing"], metrics[label]["signal"], metrics[label]["tracking"], metrics[label]["reuse"]
        control_rows.append([label, valid[label], *tm["rates"], tm["rate_min_hz"], *tm["hold_fractions"], tm["hold_fraction"], *tm["updated_counts"]])
        age_rows.append([label, valid[label], tm["age_mean_ms"], tm["age_p95_ms"], tm["age_p99_ms"], tm["cache_age_mean_ms"], tm["cache_age_p95_ms"], tm["cache_age_p99_ms"]])
        skew_rows.append([label, valid[label], tm["skew_mean_ms"], tm["skew_p95_ms"], tm["skew_p99_ms"]])
        reuse_rows.append([label, valid[label], reuse[1]["reuse_count"], reuse[1]["p99_consecutive_reuse"], reuse[1]["max_consecutive_reuse"]] + [reuse[0][u]["reuse_count"] for u in UAVS])
        for uav in UAVS:
            tracking_rows.append([label, uav, tr[uav]["heading_rmse"], tr[uav]["bank_rmse"], tr[uav]["speed_rmse"]])
            formation_rows.append([label, uav, sig["formation_rmse"][uav - 1], sig["formation_max"][uav - 1]])
        spectrum_rows.append([label, sig["spectra"]["raw"], sig["spectra"]["relative"], sig["spectra"]["formation"], sig["low"]["position"], sig["low"]["relative"], sig["low"]["formation"], sig["alternating_rho"], sig["source_rate_hz"]])

    write_csv(os.path.join(args.out_dir, "control_update_summary.csv"),
              ["run", "valid", "uav1_rate_hz", "uav2_rate_hz", "uav3_rate_hz", "uav4_rate_hz", "rate_min_hz", "uav1_hold_fraction", "uav2_hold_fraction", "uav3_hold_fraction", "uav4_hold_fraction", "hold_fraction_max", "uav1_update_count", "uav2_update_count", "uav3_update_count", "uav4_update_count"], control_rows)
    write_csv(os.path.join(args.out_dir, "state_age_summary.csv"), ["run", "valid", "measurement_age_mean_ms", "measurement_age_p95_ms", "measurement_age_p99_ms", "cache_age_mean_ms", "cache_age_p95_ms", "cache_age_p99_ms"], age_rows)
    write_csv(os.path.join(args.out_dir, "source_skew_summary.csv"), ["run", "valid", "source_skew_mean_ms", "source_skew_p95_ms", "source_skew_p99_ms"], skew_rows)
    write_csv(os.path.join(args.out_dir, "reuse_pattern_summary.csv"), ["run", "valid", "reuse_count_total", "p99_consecutive_reuse", "max_consecutive_reuse", "uav1_reuse_count", "uav2_reuse_count", "uav3_reuse_count", "uav4_reuse_count"], reuse_rows)
    write_csv(os.path.join(args.out_dir, "tracking_summary.csv"), ["run", "uav_id", "heading_rmse", "bank_rmse", "speed_rmse"], tracking_rows)
    write_csv(os.path.join(args.out_dir, "formation_summary.csv"), ["run", "uav_id", "formation_rmse", "formation_max_abs"], formation_rows)
    write_csv(os.path.join(args.out_dir, "spectrum_summary.csv"), ["run", "raw_amp_24_26", "relative_amp_24_26", "formation_amp_24_26", "position_energy_0_5", "relative_energy_0_5", "formation_energy_0_5", "alternating_rho", "source_rate_hz_min"], spectrum_rows)

    gate_rows, pair_reports = [], []
    all_pass = True
    for baseline, fixed in (("Baseline_M", "Fixed_M"), ("Baseline_N", "Fixed_N")):
        b, f = metrics[baseline], metrics[fixed]
        bt, ft, bs, fs = b["timing"], f["timing"], b["signal"], f["signal"]
        age_delta = [ft[key] - bt[key] for key in ("age_mean_ms", "age_p95_ms", "age_p99_ms")]
        skew_delta = [ft[key] - bt[key] for key in ("skew_p95_ms", "skew_p99_ms")]
        raw_red = reduction(fs["spectra"]["raw"], bs["spectra"]["raw"])
        rel_red = reduction(fs["spectra"]["relative"], bs["spectra"]["relative"])
        form_red = reduction(fs["spectra"]["formation"], bs["spectra"]["formation"])
        rmse_ratios = [ratio(fs["formation_rmse"][i], bs["formation_rmse"][i]) for i in range(4)]
        fleet_ratio = ratio(np.mean(fs["formation_rmse"]), np.mean(bs["formation_rmse"]))
        max_ratio = float(np.nanmax([ratio(fs["formation_max"][i], bs["formation_max"][i]) for i in range(4)]))
        low_ratios = [ratio(fs["low"][key], bs["low"][key]) for key in ("position", "relative", "formation")]
        tracking_ratios = {key: [ratio(f["tracking"][u][key], b["tracking"][u][key]) for u in UAVS] for key in ("heading_rmse", "bank_rmse", "speed_rmse")}
        passed = bool(valid[baseline] and valid[fixed]
                      and min(ft["rates"]) >= 49.5 and ft["rate_min_hz"] >= 49.0
                      and ft["hold_fraction"] <= .01
                      and age_delta[0] <= .5 and age_delta[1] <= 1.0 and age_delta[2] <= 1.0
                      and skew_delta[0] <= 1.0 and skew_delta[1] <= 2.0
                      and raw_red >= .85 and rel_red >= .80 and form_red >= .70
                      and math.isfinite(fs["alternating_rho"]) and abs(fs["alternating_rho"]) < .10
                      and max(rmse_ratios) <= 1.05 and fleet_ratio <= 1.02 and max_ratio <= 1.05
                      and all(.97 <= value <= 1.03 for value in low_ratios)
                      and all(value <= 1.05 for values in tracking_ratios.values() for value in values))
        all_pass = all_pass and passed
        gate_rows.append([baseline + "_vs_" + fixed, *age_delta, *skew_delta, ft["rate_min_hz"], ft["hold_fraction"], raw_red, rel_red, form_red, fs["alternating_rho"], *rmse_ratios, fleet_ratio, max_ratio, *low_ratios, max(tracking_ratios["heading_rmse"]), max(tracking_ratios["bank_rmse"]), max(tracking_ratios["speed_rmse"]), passed])
        pair_reports.append((baseline, fixed, passed, age_delta, skew_delta, raw_red, rel_red, form_red, rmse_ratios, fleet_ratio, max_ratio, low_ratios, tracking_ratios))
    write_csv(os.path.join(args.out_dir, "r11d_gate_summary.csv"), ["pair", "age_mean_delta_ms", "age_p95_delta_ms", "age_p99_delta_ms", "skew_p95_delta_ms", "skew_p99_delta_ms", "fixed_rate_min_hz", "fixed_hold_fraction", "raw_25hz_reduction", "relative_25hz_reduction", "formation_25hz_reduction", "fixed_alternating_rho", "uav1_formation_rmse_ratio", "uav2_formation_rmse_ratio", "uav3_formation_rmse_ratio", "uav4_formation_rmse_ratio", "fleet_formation_rmse_ratio", "max_formation_error_ratio", "position_low_ratio", "relative_low_ratio", "formation_low_ratio", "heading_worst_ratio", "bank_worst_ratio", "speed_worst_ratio", "final_pass"], gate_rows)

    plot_diagnostics(runs, metrics, args.out_dir, args.begin, args.end)
    report = ["# R11-D decoupled state-ingest/control-consumption audit", "", "- Source fixed at R11-C validated ~125 Hz MAVROS/PX4 LOCAL_POSITION_NED.", "- Controller nominal rate remains 50 Hz.", "- Fixed arm changes only `r11d_state_consumption_mode` to `LATEST_VALID_SNAPSHOT`.", "- Freshness uses existing `state_alignment_max_age`; group source skew uses the same validated window. No filter, prediction, gain, PX4, Excel, topology, DoS, Fault, or LSTM change.", ""]
    for item in pair_reports:
        base, fixed, passed, age, skew, rr, rel, fr, rm, fleet, mx, low, tr = item
        report += ["## %s vs %s" % (base, fixed), "", "- Fixed effective controller rates [Hz]: " + ", ".join("%.4f" % value for value in metrics[fixed]["timing"]["rates"]), "- Fixed hold fraction: %.4f" % metrics[fixed]["timing"]["hold_fraction"], "- consumed age delta mean/P95/P99 [ms]: %.4f / %.4f / %.4f" % tuple(age), "- source skew delta P95/P99 [ms]: %.4f / %.4f" % tuple(skew), "- raw / relative / formation 24–26 Hz reduction: %.2f%% / %.2f%% / %.2f%%" % (100 * rr, 100 * rel, 100 * fr), "- alternating |rho| fixed: %.5f" % metrics[fixed]["signal"]["alternating_rho"], "- formation RMSE ratios: " + ", ".join("%.4f" % value for value in rm), "- fleet formation RMSE ratio: %.4f; max-error ratio: %.4f" % (fleet, mx), "- 0–5 Hz energy ratios: " + ", ".join("%.4f" % value for value in low), "- worst heading/bank/speed tracking ratios: %.4f / %.4f / %.4f" % (max(tr["heading_rmse"]), max(tr["bank_rmse"]), max(tr["speed_rmse"])), "- pair gate: **%s**" % ("PASS" if passed else "FAIL"), ""]
    report += ["## Final gate", "", "**%s**" % ("PASS — state ingestion/control consumption decoupling demonstrated" if all_pass else "FAIL — one or more R11-D gates were not satisfied")]
    with open(os.path.join(args.out_dir, "REPORT.md"), "w", encoding="utf-8") as stream:
        stream.write("\n".join(report) + "\n")
    details = {}
    for label, run in runs:
        details[label] = {"valid": valid[label], "path": run["path"], "success": run["manifest"].get("success"), "approach_abort": run["manifest"].get("approach_abort"), "source_mode": run["manifest"].get("r11c_state_source_mode"), "consumption_mode": run["manifest"].get("r11d_state_consumption_mode"), "formal_written_samples": run["manifest"].get("formal_logging", {}).get("formal_written_samples", [])}
    with open(os.path.join(args.out_dir, "run_validity.yaml"), "w", encoding="utf-8") as stream:
        yaml.safe_dump({"overall_pass": all_pass, "runs": details, "window_s": [args.begin, args.end]}, stream, sort_keys=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("baseline_m", "fixed_m", "baseline_n", "fixed_n"):
        parser.add_argument("--" + name.replace("_", "-"), required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--begin", type=float, default=8.0)
    parser.add_argument("--end", type=float, default=90.0)
    analyze(parser.parse_args())


if __name__ == "__main__":
    main()
