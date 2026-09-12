#!/usr/bin/env python3
"""Strict R11-C source-side LOCAL_POSITION_NED A/B acceptance audit.

This script only reads completed runs.  It intentionally applies every gate
from the R11-C handoff without threshold relaxation or signal smoothing.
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

import analyze_r11_b_mavros_nyquist as common

UAVS = common.UAVS
AXES = common.AXES


def ratio(new, old):
    return float(new / old) if math.isfinite(new) and math.isfinite(old) and abs(old) > 1e-15 else np.nan


def reduction(new, old):
    value = ratio(new, old)
    return float(1.0 - value) if math.isfinite(value) else np.nan


def low_band_energy(times, values, begin, end):
    freq, spec, _grid, _signal = common.spectrum(times, values, begin, end)
    mask = (freq >= 0.05) & (freq <= 5.0)
    return float(np.sum(spec[mask] ** 2)) if np.any(mask) else np.nan


def source_series(run, uav, axis, begin, end):
    path = os.path.join(run["path"], "timing", "raw_state_chain_r11.csv")
    rows = common.read_csv(path)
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
    points = sorted(by_seq.values())
    return [p[0] for p in points], [p[1] for p in points]


def source_residual(run, uav, axis, begin, end):
    st, sv = source_series(run, uav, axis, begin, end)
    pt, pv = common.px4_position(run["path"], uav, run["start_ros"], axis, begin, end)
    if len(st) < 8 or len(pt) < 8:
        return np.array([]), np.array([])
    residual = np.asarray(sv) - np.interp(np.asarray(st), np.asarray(pt), np.asarray(pv))
    return np.asarray(st), common.detrend(residual)


def alternating_rho(run, uav, axis, begin, end):
    _t, residual = source_residual(run, uav, axis, begin, end)
    if len(residual) < 8 or np.std(residual) <= 1e-12:
        return np.nan
    alternating = np.where(np.arange(len(residual)) % 2 == 0, 1.0, -1.0)
    return float(np.corrcoef(residual, alternating)[0, 1])


def controller_timing(run, begin, end):
    path = os.path.join(run["path"], "timing", "timing_diagnostics.csv")
    rows = common.read_csv(path)
    rates, holds, ages = [], [], []
    for uav in UAVS:
        selected = [r for r in rows if int(common.f(r, "uav_id", -1)) == uav
                    and begin <= common.f(r, "controller_time") - run["start_ros"] <= end]
        # Gate 2 is the effective control-law update rate, not the ROS timer
        # callback rate.  A held command is therefore excluded here and is
        # accounted for separately by hold_fraction.
        times = np.unique(common.finite([
            common.f(r, "controller_time") for r in selected
            if common.f(r, "control_updated", 0) > 0.5
        ]))
        rate = ((len(times) - 1) / (times[-1] - times[0])) if len(times) > 1 else np.nan
        updated = common.finite([common.f(r, "control_updated") for r in selected])
        age = common.finite([common.f(r, "state_age_ms") for r in selected
                             if common.f(r, "control_updated", 0) > 0.5])
        rates.append(rate)
        holds.append(1.0 - float(np.mean(updated)) if len(updated) else np.nan)
        ages.extend(age.tolist())
    ages = common.finite(ages)
    return {
        "rate_min_hz": float(np.nanmin(rates)),
        "rates": rates,
        "hold_fraction": float(np.nanmax(holds)),
        "age_mean_ms": float(np.mean(ages)),
        "age_p95_ms": common.pctl(ages, 95),
        "age_p99_ms": common.pctl(ages, 99),
    }


def tracking(run, begin, end):
    path = os.path.join(run["path"], "timing", "control_execution_diagnostics.csv")
    rows = common.read_csv(path)
    fields = {
        "heading_rmse": "heading_error_wrapped",
        "bank_rmse": "roll_tracking_error",
        "speed_rmse": "speed_error",
    }
    result = {}
    for uav in UAVS:
        selected = [r for r in rows
                    if int(common.f(r, "uav_id", -1)) == uav
                    and begin <= common.f(r, "mission_time") <= end]
        result[uav] = {
            name: common.rms([common.f(r, field) for r in selected])
            for name, field in fields.items()
        }
    return result


def run_metrics(run, begin, end):
    spectra = {"raw": [], "relative": [], "formation": []}
    low = {"position": [], "relative": [], "formation": []}
    formation_rmse, formation_max = [], []
    rho, source_rates = [], []
    for uav in UAVS:
        ft, fv = common.formation_series(run, uav, begin, end)
        formation_rmse.append(common.rms(fv))
        finite_f = common.finite(fv)
        formation_max.append(float(np.max(finite_f)) if len(finite_f) else np.nan)
        spectra["formation"].append(common.band_amp(ft, fv, begin, end))
        low["formation"].append(low_band_energy(ft, fv, begin, end))
        for axis in AXES:
            rt, rv = common.state_series(run, uav, "raw", axis, begin, end)
            qt, qv = common.relative_series(run, uav, axis, begin, end)
            spectra["raw"].append(common.band_amp(rt, rv, begin, end))
            spectra["relative"].append(common.band_amp(qt, qv, begin, end))
            low["position"].append(low_band_energy(rt, rv, begin, end))
            low["relative"].append(low_band_energy(qt, qv, begin, end))
            rho.append(alternating_rho(run, uav, axis, begin, end))
        source_t, _source_x = source_series(run, uav, "x", begin, end)
        source_dt = np.diff(common.finite(source_t))
        source_rates.append((1.0 / np.mean(source_dt[source_dt > 1e-6]))
                            if np.any(source_dt > 1e-6) else np.nan)
    return {
        "spectra": {k: float(np.nanmedian(v)) for k, v in spectra.items()},
        "low": {k: float(np.nansum(v)) for k, v in low.items()},
        "formation_rmse": formation_rmse,
        "formation_max": formation_max,
        "alternating_rho": float(np.nanmax(np.abs(rho))),
        "source_rate_hz": float(np.nanmin(source_rates)),
        "timing": controller_timing(run, begin, end),
        "tracking": tracking(run, begin, end),
    }


def write_csv(path, header, rows):
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(header)
        writer.writerows(rows)


def plot_source(runs, out_dir, begin, end):
    fig, axes = plt.subplots(4, 1, figsize=(13, 9), sharex=True)
    for label, run in runs:
        for i, uav in enumerate(UAVS):
            t, v = source_series(run, uav, "x", begin, end)
            if t:
                axes[i].plot(t, v, lw=0.65, label=label)
            axes[i].set_ylabel("UAV%d x [m]" % uav)
            axes[i].grid(alpha=.25)
    axes[0].legend()
    axes[-1].set_xlabel("mission time [s]")
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "ab_source_state_time_series.png"), dpi=150)
    plt.close(fig)

    fig, axes = plt.subplots(4, 3, figsize=(15, 11), sharex=True)
    for label, run in runs:
        for i, uav in enumerate(UAVS):
            for j, axis in enumerate(AXES):
                t, v = source_series(run, uav, axis, begin, end)
                freq, spec, _g, _s = common.spectrum(t, v, begin, end)
                if len(freq):
                    axes[i, j].plot(freq, spec, lw=.7, label=label)
                axes[i, j].axvspan(24, 26, color="#d55e00", alpha=.12)
                axes[i, j].set_xlim(0, 50)
                axes[i, j].grid(alpha=.25)
                axes[i, j].set_title("UAV%d %s" % (uav, axis))
    axes[0, 0].legend()
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "ab_source_state_spectrum.png"), dpi=150)
    plt.close(fig)


def plot_alternation(runs, out_dir, begin, end):
    fig, axes = plt.subplots(2, 2, figsize=(14, 8), sharex=False)
    for ax, (label, run) in zip(axes.flat, runs):
        t, residual = source_residual(run, 1, "x", begin, end)
        if len(t):
            mask = (t >= begin + 20.0) & (t <= begin + 22.0)
            window = residual[mask]
            pair_count = len(window) // 2
            pair_index = np.arange(pair_count)
            even = window[:2 * pair_count:2]
            odd = window[1:2 * pair_count:2]
            ax.plot(pair_index, even, "o-", ms=2, lw=.7, label="sample k (even)")
            ax.plot(pair_index, odd, "o-", ms=2, lw=.7, label="sample k+1 (odd)")
            ax.plot(pair_index, 0.5 * (even - odd), lw=.9,
                    label="alternating half-difference")
        ax.set_title(label + " UAV1 x")
        ax.set_xlabel("source sample index")
        ax.set_ylabel("MAVROS - PX4 [m]")
        ax.grid(alpha=.25)
        ax.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "source_output_alternation.png"), dpi=150)
    plt.close(fig)


def plot_formation(runs, out_dir, begin, end):
    fig, axes = plt.subplots(4, 1, figsize=(13, 9), sharex=True)
    for label, run in runs:
        for i, uav in enumerate(UAVS):
            t, v = common.formation_series(run, uav, begin, end)
            axes[i].plot(t, v, lw=.65, label=label)
            axes[i].set_ylabel("UAV%d [m]" % uav)
            axes[i].grid(alpha=.25)
    axes[0].legend(fontsize=8); axes[-1].set_xlabel("mission time [s]")
    fig.suptitle("R11-C formation-error time series")
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, "ab_formation_time_series.png"), dpi=150); plt.close(fig)

    fig, axes = plt.subplots(4, 3, figsize=(15, 11), sharex=True)
    for label, run in runs:
        for i, uav in enumerate(UAVS):
            for j, axis in enumerate(AXES):
                t, v = common.relative_series(run, uav, axis, begin, end)
                freq, spec, _g, _s = common.spectrum(t, v, begin, end)
                axes[i, j].plot(freq, spec, lw=.7, label=label)
                axes[i, j].axvspan(24, 26, color="#d55e00", alpha=.12)
                axes[i, j].set_xlim(0, 50); axes[i, j].grid(alpha=.25)
                axes[i, j].set_title("UAV%d %s" % (uav, axis))
    axes[0, 0].legend(fontsize=8); fig.suptitle("R11-C relative-position spectrum")
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, "ab_relative_position_spectrum.png"), dpi=150); plt.close(fig)

    fig, axes = plt.subplots(4, 1, figsize=(13, 9), sharex=True)
    for label, run in runs:
        for i, uav in enumerate(UAVS):
            t, v = common.formation_series(run, uav, begin, end)
            freq, spec, _g, _s = common.spectrum(t, v, begin, end)
            axes[i].plot(freq, spec, lw=.75, label=label)
            axes[i].axvspan(24, 26, color="#d55e00", alpha=.12)
            axes[i].set_xlim(0, 50); axes[i].grid(alpha=.25)
            axes[i].set_ylabel("UAV%d [m]" % uav)
    axes[0].legend(fontsize=8); axes[-1].set_xlabel("frequency [Hz]")
    fig.suptitle("R11-C formation-error spectrum")
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, "ab_formation_spectrum.png"), dpi=150); plt.close(fig)


def plot_timing_tracking(runs, metrics, out_dir, begin, end):
    fig, axes = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
    for label, run in runs:
        rows = common.read_csv(os.path.join(run["path"], "timing", "timing_diagnostics.csv"))
        t = [common.f(r, "controller_time") - run["start_ros"] for r in rows
             if int(common.f(r, "uav_id", -1)) == 1
             and common.f(r, "control_updated", 0) > 0.5]
        dt = np.diff(common.finite(t)) * 1000.0
        axes[0].plot(t[1:1 + len(dt)], dt, lw=.6, label=label)
        age = [common.f(r, "state_age_ms") for r in rows
               if int(common.f(r, "uav_id", -1)) == 1
               and common.f(r, "control_updated", 0) > 0.5]
        axes[1].plot(t[:len(age)], age, lw=.6, label=label)
    axes[0].set_ylabel("controller period [ms]")
    axes[1].set_ylabel("state age [ms]")
    axes[1].set_xlabel("mission time [s]")
    for ax in axes: ax.grid(alpha=.25); ax.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "ab_controller_rate.png"), dpi=150)
    axes[0].remove()
    axes[1].set_position([.1, .15, .85, .75])
    fig.savefig(os.path.join(out_dir, "ab_state_age.png"), dpi=150)
    plt.close(fig)

    names = ["heading_rmse", "bank_rmse", "speed_rmse"]
    x = np.arange(len(names)); width = .18
    fig, ax = plt.subplots(figsize=(11, 5))
    for i, (label, _run) in enumerate(runs):
        values = [np.mean([metrics[label]["tracking"][u][n] for u in UAVS])
                  for n in names]
        ax.bar(x + (i - 1.5) * width, values, width, label=label)
    ax.set_xticks(x); ax.set_xticklabels(names); ax.grid(axis="y", alpha=.25); ax.legend()
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, "ab_tracking_metrics.png"), dpi=150); plt.close(fig)


def analyze(args):
    os.makedirs(args.out_dir, exist_ok=True)
    runs = [("Baseline_K", common.load_run(args.baseline_k)),
            ("Fixed_K", common.load_run(args.fixed_k)),
            ("Baseline_L", common.load_run(args.baseline_l)),
            ("Fixed_L", common.load_run(args.fixed_l))]
    metrics = {label: run_metrics(run, args.begin, args.end) for label, run in runs}
    validity, validity_detail = {}, {}
    for label, run in runs:
        manifest = run["manifest"]
        expected_mode = "SOURCE_SIDE_FIXED" if label.startswith("Fixed") else "OFF"
        complete = manifest.get("formal_logging", {}).get("formal_written_samples", [])
        validity[label] = bool(manifest.get("success") is True
                               and manifest.get("approach_abort") is not True
                               and manifest.get("scenario") == "nominal"
                               and manifest.get("dos_enabled") is False
                               and manifest.get("faults_enabled") is False
                               and manifest.get("lstm_enabled") is False
                               and manifest.get("r11c_state_source_mode") == expected_mode
                               and len(complete) == 4 and min(complete) >= 4500)
        validity_detail[label] = {
            "valid": validity[label],
            "path": run["path"],
            "scenario": manifest.get("scenario"),
            "seed": manifest.get("gazebo_seed"),
            "success": manifest.get("success"),
            "approach_abort": manifest.get("approach_abort"),
            "dos_enabled": manifest.get("dos_enabled"),
            "faults_enabled": manifest.get("faults_enabled"),
            "lstm_enabled": manifest.get("lstm_enabled"),
            "source_mode": manifest.get("r11c_state_source_mode"),
            "formal_written_samples": complete,
        }

    spectrum_rows, timing_rows, tracking_rows, gate_rows = [], [], [], []
    for label, _run in runs:
        m = metrics[label]
        spectrum_rows.append([label, m["spectra"]["raw"], m["spectra"]["relative"],
                              m["spectra"]["formation"], m["low"]["position"],
                              m["low"]["relative"], m["low"]["formation"],
                              m["alternating_rho"], m["source_rate_hz"]])
        t = m["timing"]
        timing_rows.append([label, validity[label], t["rate_min_hz"], t["hold_fraction"],
                            t["age_mean_ms"], t["age_p95_ms"], t["age_p99_ms"]])
        for uav in UAVS:
            tracking_rows.append(
                [label, uav] + [m["tracking"][uav][k] for k in
                                ("heading_rmse", "bank_rmse", "speed_rmse")]
            )

    all_pass = True
    pair_reports = []
    for base, fixed in (("Baseline_K", "Fixed_K"), ("Baseline_L", "Fixed_L")):
        b, q = metrics[base], metrics[fixed]
        age_delta = [q["timing"][k] - b["timing"][k] for k in ("age_mean_ms", "age_p95_ms", "age_p99_ms")]
        raw_red = reduction(q["spectra"]["raw"], b["spectra"]["raw"])
        rel_red = reduction(q["spectra"]["relative"], b["spectra"]["relative"])
        form_red = reduction(q["spectra"]["formation"], b["spectra"]["formation"])
        rmse_ratio = [ratio(q["formation_rmse"][i], b["formation_rmse"][i]) for i in range(4)]
        fleet_ratio = ratio(np.mean(q["formation_rmse"]), np.mean(b["formation_rmse"]))
        max_ratios = [ratio(q["formation_max"][i], b["formation_max"][i]) for i in range(4)]
        max_ratio = float(np.nanmax(max_ratios))
        low_ratios = [ratio(q["low"][k], b["low"][k]) for k in ("position", "relative", "formation")]
        tracking_ratios = {
            key: [ratio(q["tracking"][uav][key], b["tracking"][uav][key])
                  for uav in UAVS]
            for key in ("heading_rmse", "bank_rmse", "speed_rmse")
        }
        hold_delta_pp = 100.0 * (q["timing"]["hold_fraction"] - b["timing"]["hold_fraction"])
        passed = bool(validity[base] and validity[fixed]
                      and age_delta[0] <= .5 and age_delta[1] <= 1.0 and age_delta[2] <= 1.0
                      and q["timing"]["rate_min_hz"] >= 49.5 and hold_delta_pp <= .5
                      and raw_red >= .90 and rel_red >= .80 and form_red >= .70
                      and q["alternating_rho"] < .10
                      and max(rmse_ratio) <= 1.05 and fleet_ratio <= 1.02 and max_ratio <= 1.05
                      and all(.97 <= v <= 1.03 for v in low_ratios)
                      and all(v <= 1.05 for values in tracking_ratios.values()
                              for v in values))
        all_pass = all_pass and passed
        gate_rows.append([base + "_vs_" + fixed] + age_delta + [q["timing"]["rate_min_hz"],
                         raw_red, rel_red, form_red, q["alternating_rho"]] + rmse_ratio
                         + [fleet_ratio, max_ratio, passed])
        pair_reports.append((base, fixed, raw_red, rel_red, form_red, rmse_ratio,
                             fleet_ratio, max_ratio, low_ratios, tracking_ratios,
                             hold_delta_pp, passed))

    write_csv(os.path.join(args.out_dir, "ab_spectrum_summary.csv"),
              ["run", "raw_amp_24_26", "relative_amp_24_26", "formation_amp_24_26",
               "position_energy_0_5", "relative_energy_0_5", "formation_energy_0_5",
               "alternating_rho", "source_rate_hz_min"], spectrum_rows)
    write_csv(os.path.join(args.out_dir, "ab_timing_summary.csv"),
              ["run", "valid", "controller_rate_min_hz", "hold_fraction", "age_mean_ms", "age_p95_ms", "age_p99_ms"], timing_rows)
    write_csv(os.path.join(args.out_dir, "ab_tracking_summary.csv"),
              ["run", "uav_id", "heading_rmse", "bank_rmse", "speed_rmse"], tracking_rows)
    write_csv(os.path.join(args.out_dir, "r11c_gate_summary.csv"),
              ["pair", "age_mean_delta_ms", "age_p95_delta_ms", "age_p99_delta_ms",
               "controller_rate_min_hz", "raw_25hz_reduction", "relative_25hz_reduction",
               "formation_25hz_reduction", "alternating_rho", "uav1_rmse_ratio",
               "uav2_rmse_ratio", "uav3_rmse_ratio", "uav4_rmse_ratio",
               "fleet_mean_rmse_ratio", "max_error_ratio", "final_pass"], gate_rows)

    plot_source(runs, args.out_dir, args.begin, args.end)
    plot_alternation(runs, args.out_dir, args.begin, args.end)
    plot_formation(runs, args.out_dir, args.begin, args.end)
    plot_timing_tracking(runs, metrics, args.out_dir, args.begin, args.end)

    report = ["# R11-C source-side MAVROS fix A/B audit", "",
              "- Fix: request PX4 LOCAL_POSITION_NED at the native 125 Hz uORB cadence; controller remains latest-fresh atomic 50 Hz.",
              "- Modified stage: PX4 -> MAVLink LOCAL_POSITION_NED -> MAVROS local_position/odom source cadence.",
              "- No controller gains, PX4 EKF/PID, Excel, topology, scenario, alignment gate, filter, or predictor changed.", ""]
    for item in pair_reports:
        base, fixed, raw_red, rel_red, form_red, rr, fleet, mx, low_r, track_r, hold_pp, passed = item
        tm_b, tm_f = metrics[base]["timing"], metrics[fixed]["timing"]
        report += ["## %s vs %s" % (base, fixed), "",
                   "- consumed age mean/P95/P99 delta: %.3f / %.3f / %.3f ms" %
                   (tm_f["age_mean_ms"] - tm_b["age_mean_ms"], tm_f["age_p95_ms"] - tm_b["age_p95_ms"], tm_f["age_p99_ms"] - tm_b["age_p99_ms"]),
                   "- controller min rate: %.4f Hz; hold degradation: %.3f pp" % (tm_f["rate_min_hz"], hold_pp),
                   "- raw / relative / formation 24-26 Hz reduction: %.2f%% / %.2f%% / %.2f%%" % (100*raw_red, 100*rel_red, 100*form_red),
                   "- alternating |rho|: baseline %.5f -> fixed %.5f" % (metrics[base]["alternating_rho"], metrics[fixed]["alternating_rho"]),
                   "- measured MAVROS source rate min: %.3f -> %.3f Hz" %
                   (metrics[base]["source_rate_hz"], metrics[fixed]["source_rate_hz"]),
                   "- per-UAV formation RMSE ratios: " + ", ".join("%.4f" % v for v in rr),
                   "- fleet mean RMSE ratio: %.4f; max-error ratio: %.4f" % (fleet, mx),
                   "- 0-5 Hz position/relative/formation energy ratios: " + ", ".join("%.4f" % v for v in low_r),
                   "- heading/bank/speed worst per-UAV RMSE ratios: " + ", ".join(
                       "%.4f" % max(track_r[k]) for k in
                       ("heading_rmse", "bank_rmse", "speed_rmse")),
                   "- pair gate: **%s**" % ("PASS" if passed else "FAIL"), ""]
    report += ["## Final gate", "", "**%s**" %
               ("PASS — source-side fix demonstrated" if all_pass else "FAIL — source-side fix not demonstrated")]
    with open(os.path.join(args.out_dir, "REPORT.md"), "w", encoding="utf-8") as stream:
        stream.write("\n".join(report) + "\n")
    with open(os.path.join(args.out_dir, "run_validity.yaml"), "w", encoding="utf-8") as stream:
        yaml.safe_dump({"overall_pass": all_pass, "runs": validity_detail,
                        "window_s": [args.begin, args.end]}, stream, sort_keys=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline-k", required=True)
    parser.add_argument("--fixed-k", required=True)
    parser.add_argument("--baseline-l", required=True)
    parser.add_argument("--fixed-l", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--begin", type=float, default=8.0)
    parser.add_argument("--end", type=float, default=90.0)
    analyze(parser.parse_args())


if __name__ == "__main__":
    main()
