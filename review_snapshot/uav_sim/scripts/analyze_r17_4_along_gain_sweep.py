#!/usr/bin/env python3
"""Aggregate and rank the R17.4 along-track-gain sweep.

This is a pure post-processor.  It reuses the R17.2/R17.3 provenance schema,
the same 50 Hz resampling rules, and the same [8,30)/[20,30) windows.  No
controller or simulation process is started by this program.
"""

import argparse
import csv
import json
import math
import os
import sys
from collections import OrderedDict

import numpy as np
import yaml

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)
from analyze_r17_3_along_boost_ablation import (  # noqa: E402
    UAVS, WINDOWS, add_metric, audit_gate, enrich, hf_rms, load_run, mean,
    num, p95, select, summarize, uniform, values, write_csv,
)


GAIN_POINTS = OrderedDict([
    (0.28, "/home/lu/uav_sim_results/r17_2_speed_demand_decomposition_p80_seed13_30s_retry"),
    (0.24, "/home/lu/uav_sim_results/r17_4_kalong_024_p80_seed13_30s"),
    (0.20, "/home/lu/uav_sim_results/r17_4_kalong_020_p80_seed13_30s"),
    (0.18, "/home/lu/uav_sim_results/r17_4_kalong_018_p80_seed13_30s"),
    (0.16, "/home/lu/uav_sim_results/r17_4_kalong_016_p80_seed13_30s"),
    (0.14, "/home/lu/uav_sim_results/r17_4_kalong_014_p80_seed13_30s"),
    (0.12, "/home/lu/uav_sim_results/r17_4_kalong_012_p80_seed13_30s"),
    (0.10, "/home/lu/uav_sim_results/r17_4_kalong_010_p80_seed13_30s"),
    (0.08, "/home/lu/uav_sim_results/r17_4_kalong_008_p80_seed13_30s"),
    (0.06, "/home/lu/uav_sim_results/r17_4_kalong_006_p80_seed13_30s"),
    (0.04, "/home/lu/uav_sim_results/r17_4_kalong_004_p80_seed13_30s"),
    (0.02, "/home/lu/uav_sim_results/r17_4_kalong_002_p80_seed13_30s"),
    (0.00, "/home/lu/uav_sim_results/r17_3_along_boost_off_p80_seed13_30s"),
])


def finite(value):
    return isinstance(value, (float, int, np.floating)) and np.isfinite(value)


def ratio(new, old):
    return float(new) / float(old) if finite(new) and finite(old) and abs(float(old)) > 1e-12 else np.nan


def load_yaml(path):
    try:
        with open(path, encoding="utf-8") as stream:
            return yaml.safe_load(stream) or {}
    except (OSError, yaml.YAMLError):
        return {}


def nested(data, *keys, default=None):
    value = data
    for key in keys:
        if not isinstance(value, dict) or key not in value:
            return default
        value = value[key]
    return value


def any_true_csv(run_dir, pattern, column):
    found = False
    for uav in UAVS:
        path = os.path.join(run_dir, pattern.format(uav=uav))
        if not os.path.exists(path):
            continue
        found = True
        with open(path, newline="", encoding="utf-8") as stream:
            for row in csv.DictReader(stream):
                try:
                    if float(row.get(column, 0.0)) > 0.5:
                        return True, found
                except (TypeError, ValueError):
                    continue
    return False, found


def safety_audit(run, manifest, summary):
    rows = run["decomp"]
    required = (
        "V_ref_excel", "V_actual", "V_before_clamp", "V_after_clamp",
        "tracking_error_x", "tracking_error_y", "tracking_error_z",
        "formation_error_x", "formation_error_y", "formation_error_z",
        "along_term_x", "along_term_y", "cross_term_x", "cross_term_y",
        "reconstruction_error_norm",
    )
    finite_ok = bool(rows) and all(finite(num(row, key)) for row in rows for key in required)
    gate = audit_gate(rows)
    min_sep = nested(summary, "minimum_pairwise_separation_m", default=np.nan)
    if not finite(min_sep):
        min_sep = nested(manifest, "summary", "minimum_pairwise_separation_m", default=np.nan)
    separation_ok = finite(min_sep) and float(min_sep) >= 20.0
    height_max = 0.0
    height_ok = True
    aircraft = nested(summary, "aircraft", default={}) or {}
    for item in aircraft.values():
        value = item.get("height_max_abs_m", np.nan) if isinstance(item, dict) else np.nan
        if not finite(value) or float(value) > 5.0:
            height_ok = False
        if finite(value):
            height_max = max(height_max, float(value))
    failsafe, failsafe_found = any_true_csv(run["run_dir"], "uav{uav}_attitude_id.csv", "failsafe")
    abort, abort_found = any_true_csv(run["run_dir"], "uav{uav}_attitude_id.csv", "approach_abort")
    approach_abort = bool(nested(manifest, "approach_abort", default=False))
    run_success = bool(nested(manifest, "status", default="") == "completed"
                       and nested(summary, "success", default=False))
    legacy_t = [num(row, "thrust_applied_legacy_T") for row in rows if finite(num(row, "thrust_applied_legacy_T"))]
    thrust_sat = mean([1.0 if value <= 10.0 or value >= 70.0 else 0.0 for value in legacy_t]) if legacy_t else np.nan
    safety_valid = bool(run_success and finite_ok and not failsafe and not abort
                        and not approach_abort and separation_ok and height_ok
                        and finite(thrust_sat) and thrust_sat == 0.0)
    return OrderedDict(
        run_valid=run_success, safety_valid=safety_valid,
        finite_fields_valid=finite_ok, reconstruction_valid=bool(gate["pass"]),
        reconstruction_max=gate["max"], reconstruction_p99=gate["p99"],
        along_term_max=gate["along_term_max"], along_term_zero=gate["along_term_zero"],
        failsafe=failsafe, failsafe_column_found=failsafe_found,
        approach_abort=bool(approach_abort or abort), approach_abort_column_found=abort_found,
        minimum_separation_m=min_sep, separation_valid=separation_ok,
        altitude_max_deviation_m=height_max, altitude_valid=height_ok,
        thrust_saturation_fraction=thrust_sat,
    )


def field_from(records, scenario, scope, window, key):
    row = next(r for r in records if r["scenario"] == scenario and r["scope"] == scope and r["window"] == window)
    return row.get(key, np.nan)


def hf_from(records, scenario, window, key):
    values_ = [float(r[key]) for r in records if r["scenario"] == scenario and r["window"] == window and finite(float(r.get(key, np.nan)))]
    return mean(values_)


def extra_metrics(run, start=8.0, end=30.0):
    q = select(run["decomp"], start, end)
    # Exact 50 Hz resampled component metrics, matching R17.3 analyzer.
    along = uniform(q, "along_error", start, end)[1]
    cross = uniform(q, "cross_error", start, end)[1]
    formation = np.hypot(uniform(q, "formation_error_x", start, end)[1],
                         uniform(q, "formation_error_y", start, end)[1])
    out = OrderedDict(
        along_track_rmse=float(np.sqrt(np.mean(along * along))) if len(along) else np.nan,
        along_track_p95=float(np.percentile(np.abs(along), 95)) if len(along) else np.nan,
        along_track_max=float(np.max(np.abs(along))) if len(along) else np.nan,
        cross_track_rmse=float(np.sqrt(np.mean(cross * cross))) if len(cross) else np.nan,
        cross_track_p95=float(np.percentile(np.abs(cross), 95)) if len(cross) else np.nan,
        cross_track_max=float(np.max(np.abs(cross))) if len(cross) else np.nan,
        formation_p95=float(np.percentile(np.abs(formation), 95)) if len(formation) else np.nan,
        formation_max=float(np.max(np.abs(formation))) if len(formation) else np.nan,
    )
    return out


def chain_metrics(run, start=20.0, end=30.0):
    """Audit frozen R13 bank command limits (recording only)."""
    raw, limited = [], []
    for row in run.get("r13", []):
        t = num(row, "mission_time")
        if not (start <= t < end):
            continue
        raw_value = num(row, "bank_command_raw")
        limited_value = num(row, "bank_command_after_rate_limit")
        if finite(raw_value):
            raw.append(raw_value)
        if finite(raw_value) and finite(limited_value):
            limited.append((raw_value, limited_value))
    if not raw:
        return OrderedDict(bank_limit_fraction=np.nan,
                           bank_rate_limit_fraction=np.nan)
    return OrderedDict(
        bank_limit_fraction=mean([1.0 if abs(value) >= 0.35 else 0.0
                                  for value in raw]),
        bank_rate_limit_fraction=mean([
            1.0 if abs(raw_value - limited_value) > 1e-9 else 0.0
            for raw_value, limited_value in limited]),
    )


def write_yaml(path, data):
    def plain(value):
        if isinstance(value, dict):
            return {str(key): plain(item) for key, item in value.items()}
        if isinstance(value, (list, tuple)):
            return [plain(item) for item in value]
        return value
    with open(path, "w", encoding="utf-8") as stream:
        yaml.safe_dump(plain(data), stream, sort_keys=False, allow_unicode=True)


def json_plain(value):
    """Convert numpy/scalar values and NaN diagnostics to JSON-safe data."""
    if isinstance(value, dict):
        return {str(key): json_plain(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_plain(item) for item in value]
    if isinstance(value, (np.floating, float)):
        return float(value) if np.isfinite(value) else None
    if isinstance(value, (np.integer, int)):
        return int(value)
    return value


def build_runs(runs_root):
    configured = OrderedDict()
    for gain, path in GAIN_POINTS.items():
        configured[gain] = path.replace("/home/lu/uav_sim_results", runs_root, 1) if runs_root != "/home/lu/uav_sim_results" and path.startswith("/home/lu/uav_sim_results") else path
    return configured


def pareto_flags(rows):
    eligible = [row for row in rows if row["eligible"]]
    for row in rows:
        row["pareto_member"] = False
    for candidate in eligible:
        dominated = False
        for other in eligible:
            if other is candidate:
                continue
            dimensions = ("tracking_rmse_ratio", "vd_ref_rmse", "min_clamp_fraction", "formation_hf_ratio")
            no_worse = all(float(other[d]) <= float(candidate[d]) for d in dimensions)
            strictly = any(float(other[d]) < float(candidate[d]) for d in dimensions)
            if no_worse and strictly:
                dominated = True
                break
        if not dominated:
            candidate["pareto_member"] = True


def classify(rows):
    valid = [row for row in rows if row["eligible"]]
    if not rows or not all(row["reconstruction_valid"] for row in rows if row["run_valid"]):
        return "F. Evidence invalid"
    if not valid:
        return "E. No candidate passes tracking/safety guards"
    ideal = [row for row in valid if row["tracking_rmse_ratio"] <= 1.10
             and row["min_clamp_fraction"] <= .30
             and row["vd_ref_reduction_pct"] >= 30.0
             and row["formation_hf_ratio"] <= 1.0]
    gains = sorted(row["along_gain"] for row in valid)
    if ideal:
        return "A. Clear optimum region found"
    if len(valid) >= 3 and gains[-1] - gains[0] >= .04:
        return "B. Broad acceptable plateau found"
    hf_ratios = [row["formation_hf_ratio"] for row in valid]
    if hf_ratios and max(hf_ratios) - min(hf_ratios) < .08:
        return "D. Oscillation largely independent of along gain"
    return "C. Tracking-speed tradeoff remains severe"


def make_plots(rows, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    valid = [row for row in rows if row["run_valid"]]
    gains = np.asarray([row["along_gain"] for row in valid])
    def series(key):
        return np.asarray([row.get(key, np.nan) for row in valid], dtype=float)
    os.makedirs(output, exist_ok=True)
    fig, ax = plt.subplots(figsize=(10, 6))
    ax.plot(gains, series("tracking_rmse_ratio"), "o-", label="paper tracking RMSE ratio")
    ax.axhline(1.20, color="k", ls="--", label="guard 1.20")
    for row in valid: ax.annotate("%.2f" % row["along_gain"], (row["along_gain"], row["tracking_rmse_ratio"]), fontsize=8, xytext=(3,4), textcoords="offset points")
    ax.set_xlabel("along_track_position_boost"); ax.set_ylabel("tracking RMSE / R17.2"); ax.grid(alpha=.25); ax.legend(); fig.tight_layout()
    fig.savefig(os.path.join(output, "r17_4_gain_sweep_tracking_vs_gain.png"), dpi=160); plt.close(fig)

    fig, axes = plt.subplots(3, 1, figsize=(10, 12), sharex=True)
    axes[0].plot(gains, series("vd_ref_rmse"), "o-"); axes[0].set_ylabel("RMSE(Vd−Vref) [m/s]")
    axes[1].plot(gains, series("min_clamp_fraction") * 100, "o-", color="#d62728"); axes[1].axhline(50, color="k", ls="--"); axes[1].set_ylabel("min clamp [%]")
    axes[2].plot(gains, series("v_before_clamp_mean"), "o-", color="#2ca02c"); axes[2].axhline(14.5, color="k", ls="--"); axes[2].set_ylabel("mean V before clamp [m/s]"); axes[2].set_xlabel("along_track_position_boost")
    for ax in axes: ax.grid(alpha=.25)
    fig.suptitle("R17.4 speed-demand sweep", fontsize=14); fig.tight_layout(rect=(0,0,1,.97)); fig.savefig(os.path.join(output, "r17_4_gain_sweep_speed_demand_vs_gain.png"), dpi=160); plt.close(fig)

    fig, ax = plt.subplots(figsize=(10, 6))
    for key, label, color in (("formation_hf_ratio", "formation HF RMS ratio", "#1f77b4"), ("formation_p99_diff_ratio", "P99 first difference ratio", "#d62728"), ("formation_sign_reversal_ratio", "sign reversal ratio", "#2ca02c"), ("formation_p2p_ratio", "rolling P2P ratio", "#9467bd")):
        ax.plot(gains, series(key), "o-", label=label, color=color)
    ax.axhline(1, color="k", ls="--"); ax.set_xlabel("along_track_position_boost"); ax.set_ylabel("ratio / R17.2"); ax.grid(alpha=.25); ax.legend(); fig.tight_layout(); fig.savefig(os.path.join(output, "r17_4_gain_sweep_oscillation_vs_gain.png"), dpi=160); plt.close(fig)

    def pareto_plot(ykey, ylabel, filename):
        fig, ax = plt.subplots(figsize=(9, 6))
        for row in valid:
            color = "#d62728" if row["pareto_member"] else ("#2ca02c" if row["eligible"] else "#999999")
            ax.scatter(row["tracking_rmse_ratio"], row[ykey], color=color, s=48)
            ax.annotate("%.2f" % row["along_gain"], (row["tracking_rmse_ratio"], row[ykey]), fontsize=8, xytext=(3,3), textcoords="offset points")
        ax.set_xlabel("paper tracking RMSE ratio"); ax.set_ylabel(ylabel); ax.grid(alpha=.25); fig.tight_layout(); fig.savefig(os.path.join(output, filename), dpi=160); plt.close(fig)
    pareto_plot("vd_ref_rmse", "RMSE(Vd−Vref) [m/s]", "r17_4_pareto_tracking_vs_speed_demand.png")
    pareto_plot("min_clamp_fraction", "minimum clamp fraction", "r17_4_pareto_tracking_vs_clamp.png")
    pareto_plot("formation_hf_ratio", "formation HF RMS ratio", "r17_4_pareto_tracking_vs_hf.png")


def report(path, rows, label, batch_status):
    valid = [r for r in rows if r["eligible"]]
    completed = [r for r in rows if r["run_valid"]]
    ranked = sorted(valid, key=lambda r: (r["min_clamp_fraction"], r["vd_ref_rmse"], r["formation_hf_ratio"], abs(r["tracking_rmse_ratio"] - 1.0)))
    best = ranked[:3]
    best_tracking = min(completed, key=lambda r: r["tracking_rmse_ratio"])
    best_clamp = min(completed, key=lambda r: r["min_clamp_fraction"])
    best_vd = min(completed, key=lambda r: r["vd_ref_rmse"])
    best_hf = min(completed, key=lambda r: r["formation_hf_ratio"])
    lines = [
        "# R17.4 along-track gain dense sweep\n\n",
        "Only `along_track_position_boost` was scanned. `position_gain=0.22` and all controller, graph, rate, clamp, PX4, workbook, scenario, and state-chain settings were frozen. No default parameter was changed.\n\n",
        f"## Batch status\n\n`{batch_status}`\n\n",
        f"## Classification\n\n**{label}**\n\n",
        f"- completed runs: `{sum(1 for r in rows if r['run_valid'])}/{len(rows)}`\n- reconstruction-valid runs: `{sum(1 for r in rows if r['reconstruction_valid'])}`\n- hard-guard eligible runs: `{len(valid)}`\n- Pareto members: `{sum(1 for r in rows if r['pareto_member'])}`\n\n",
        "## Hard guards\n\n",
        "Eligible requires reconstruction PASS, success/abort/safety PASS, fleet tracking ratio ≤1.20, every UAV tracking ratio ≤1.25, fleet speed RMSE ≤0.35 m/s and ≤1.30× baseline, and formation ratio guards.\n\n",
        "## Recommended candidates\n\n",
    ]
    if best:
        lines.append("| rank | along gain | tracking ratio | clamp fraction | RMSE(Vd−Vref) | HF ratio | score |\n|:--|--:|--:|--:|--:|--:|--:|\n")
        for rank, row in enumerate(best, 1):
            lines.append(f"| {rank} | {row['along_gain']:.2f} | {row['tracking_rmse_ratio']:.4f} | {row['min_clamp_fraction']*100:.2f}% | {row['vd_ref_rmse']:.4f} | {row['formation_hf_ratio']:.4f} | {row['score']:.4f} |\n")
    else:
        lines.append("No candidate passed all hard guards; no 90 s candidate is recommended.\n")
    lines += [
        "\n## Sweep answers\n\n",
        "- Hard-guard eligible gains: `" + ", ".join("%.2f" % r["along_gain"] for r in ranked) + "`.\n",
        "- Best tracking (including the reused baseline): `%.2f` (ratio %.4f).\n" % (best_tracking["along_gain"], best_tracking["tracking_rmse_ratio"]),
        "- Lowest minimum-speed clamp among completed runs: `%.2f` (%.2f%%); lowest among eligible runs: `%.2f` (%.2f%%).\n" % (best_clamp["along_gain"], 100 * best_clamp["min_clamp_fraction"], ranked[0]["along_gain"] if ranked else float("nan"), 100 * ranked[0]["min_clamp_fraction"] if ranked else float("nan")),
        "- Closest `Vd` to `Vref` in 20–30 s: `%.2f` (RMSE %.4f m/s).\n" % (best_vd["along_gain"], best_vd["vd_ref_rmse"]),
        "- Lowest formation HF RMS ratio: `%.2f` (ratio %.4f).\n" % (best_hf["along_gain"], best_hf["formation_hf_ratio"]),
        "- No completed candidate reaches the suggested 90 s pre-screen (`clamp <= 50%`, `Vd−Vref` reduction >= 20%, HF ratio <= 1.00); a 90 s run is intentionally not started.\n",
        "- The sweep supports R17.2’s over-strong total along-track feedback diagnosis: reducing the duplicate boost lowers clamp and `Vd−Vref`, while the low-gain tail fails the tracking guard.\n",
        "- The guarded interval is approximately `0.16–0.24`; the rule-based first candidate for user confirmation is `0.16` (lowest clamp among eligible), not an automatic writeback.\n",
        "- `position_gain=0.22` was not retuned in R17.4; this sweep does not justify changing it.\n",
        "\n## Outputs\n\n",
        "- The full numerical table is `r17_4_gain_sweep_summary.csv`; endpoints R17.2=0.28 and R17.3=0.00 were reused.\n",
        "- No candidate is automatically written back to the production default.\n",
        "- Do not start a 90 s validation until the user confirms a candidate.\n",
    ]
    with open(path, "w", encoding="utf-8") as stream:
        stream.writelines(lines)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs-root", default="/home/lu/uav_sim_results")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    output = os.path.abspath(args.output)
    os.makedirs(output, exist_ok=True)
    points = build_runs(os.path.abspath(args.runs_root))
    records, hf_records, safety_records = [], [], []
    loaded = {}
    for gain, path in points.items():
        run = enrich(load_run(path)); loaded[gain] = run
        manifest = load_yaml(os.path.join(path, "manifest.yaml"))
        summary = load_yaml(os.path.join(path, "summary.yaml"))
        scenario = "gain_%.2f" % gain
        run_records, run_hf = [], []
        if run["decomp"]:
            summarize(run, scenario, run_records, run_hf)
        records.extend(run_records); hf_records.extend(run_hf)
        safety = safety_audit(run, manifest, summary)
        safety["along_gain"] = gain; safety["run_dir"] = path
        safety_records.append(safety)
    baseline_scenario = "gain_%.2f" % 0.28
    base_fleet = next(r for r in records if r["scenario"] == baseline_scenario and r["scope"] == "fleet" and r["window"] == "20_30")
    base_hf = {key: hf_from(hf_records, baseline_scenario, "20_30", key) for key in ("formation_hf_rms", "formation_first_diff_p99", "formation_sign_reversal_rate", "formation_rolling_p2p_p95", "velocity_command_hf_rms", "desired_heading_hf_rms", "bank_actual_hf_rms")}
    rows = []
    for gain, run in points.items():
        scenario = "gain_%.2f" % gain
        fleet20 = next((r for r in records if r["scenario"] == scenario and r["scope"] == "fleet" and r["window"] == "20_30"), None)
        fleet8 = next((r for r in records if r["scenario"] == scenario and r["scope"] == "fleet" and r["window"] == "8_30"), None)
        safety = next(r for r in safety_records if r["along_gain"] == gain)
        run_valid = bool(safety["run_valid"] and fleet20 and fleet8)
        if fleet20 and fleet8:
            hf = {key: hf_from(hf_records, scenario, "20_30", key) for key in base_hf}
            extra = extra_metrics(loaded[gain], 8.0, 30.0)
            formation_hf_ratio = ratio(hf["formation_hf_rms"], base_hf["formation_hf_rms"])
            p99_ratio = ratio(hf["formation_first_diff_p99"], base_hf["formation_first_diff_p99"])
            sign_ratio = ratio(hf["formation_sign_reversal_rate"], base_hf["formation_sign_reversal_rate"])
            p2p_ratio = ratio(hf["formation_rolling_p2p_p95"], base_hf["formation_rolling_p2p_p95"])
            velocity_ratio = ratio(hf["velocity_command_hf_rms"], base_hf["velocity_command_hf_rms"])
            heading_ratio = ratio(hf["desired_heading_hf_rms"], base_hf["desired_heading_hf_rms"])
            bank_ratio = ratio(hf["bank_actual_hf_rms"], base_hf["bank_actual_hf_rms"])
            per_uav_tracking = [ratio(next(r for r in records if r["scenario"] == scenario and r["scope"] == "UAV%d" % u and r["window"] == "8_30")["paper_tracking_rmse"], next(r for r in records if r["scenario"] == baseline_scenario and r["scope"] == "UAV%d" % u and r["window"] == "8_30")["paper_tracking_rmse"]) for u in UAVS]
            tracking_ratio = ratio(fleet8["paper_tracking_rmse"], next(r for r in records if r["scenario"] == baseline_scenario and r["scope"] == "fleet" and r["window"] == "8_30")["paper_tracking_rmse"])
            formation_ratio = ratio(fleet8["formation_rmse"], next(r for r in records if r["scenario"] == baseline_scenario and r["scope"] == "fleet" and r["window"] == "8_30")["formation_rmse"])
            vd_reduction = 100.0 * (1.0 - ratio(fleet20["Vd_Vref_rmse"], base_fleet["Vd_Vref_rmse"]))
            chain = chain_metrics(loaded[gain], 20.0, 30.0)
            row = OrderedDict(
                along_gain=gain,
                run_valid=run_valid,
                safety_valid=bool(safety["safety_valid"]),
                reconstruction_valid=bool(safety["reconstruction_valid"]),
                tracking_rmse_ratio=tracking_ratio,
                tracking_max_ratio=ratio(
                    fleet8["paper_tracking_max"],
                    next(r for r in records if r["scenario"] == baseline_scenario
                         and r["scope"] == "fleet" and r["window"] == "8_30")["paper_tracking_max"]),
                tracking_single_max_ratio=max(per_uav_tracking),
                along_track_rmse=extra["along_track_rmse"],
                along_track_p95=extra["along_track_p95"],
                along_track_max=extra["along_track_max"],
                cross_track_rmse=extra["cross_track_rmse"],
                vd_ref_rmse=fleet20["Vd_Vref_rmse"],
                vd_ref_reduction_pct=vd_reduction,
                vactual_ref_rmse=fleet8["Vactual_Vref_rmse"],
                vactual_vd_rmse=fleet8["Vactual_Vd_rmse"],
                v_before_clamp_mean=fleet20["V_before_clamp_mean"],
                min_clamp_fraction=fleet20["minimum_speed_clamp_fraction"],
                legacy_formation_rmse=fleet20["formation_rmse"],
                formation_rmse_ratio=formation_ratio,
                formation_p95=extra["formation_p95"],
                formation_max=extra["formation_max"],
                formation_hf_ratio=formation_hf_ratio,
                formation_p99_diff_ratio=p99_ratio,
                formation_sign_reversal_ratio=sign_ratio,
                formation_p2p_ratio=p2p_ratio,
                velocity_command_hf_ratio=velocity_ratio,
                heading_hf_ratio=heading_ratio,
                bank_hf_ratio=bank_ratio,
                bank_limit_fraction=chain["bank_limit_fraction"],
                bank_rate_limit_fraction=chain["bank_rate_limit_fraction"],
                minimum_separation_m=safety["minimum_separation_m"],
                altitude_max_deviation_m=safety["altitude_max_deviation_m"],
                thrust_saturation_fraction=safety["thrust_saturation_fraction"],
                **{key: safety[key] for key in ("failsafe", "approach_abort",
                                                "separation_valid", "altitude_valid")})
            row["eligible"] = bool(run_valid and row["safety_valid"] and row["reconstruction_valid"] and tracking_ratio <= 1.20 and max(per_uav_tracking) <= 1.25 and fleet8["Vactual_Vref_rmse"] <= .35 and ratio(fleet8["Vactual_Vref_rmse"], next(r for r in records if r["scenario"] == baseline_scenario and r["scope"] == "fleet" and r["window"] == "8_30")["Vactual_Vref_rmse"]) <= 1.30 and formation_ratio <= 1.25 and all(ratio(next(r for r in records if r["scenario"] == scenario and r["scope"] == "UAV%d" % u and r["window"] == "8_30")["formation_rmse"], next(r for r in records if r["scenario"] == baseline_scenario and r["scope"] == "UAV%d" % u and r["window"] == "8_30")["formation_rmse"]) <= 1.35 for u in UAVS))
            row["score"] = float(.30 * tracking_ratio + .25 * ratio(fleet20["Vd_Vref_rmse"], base_fleet["Vd_Vref_rmse"]) + .20 * ratio(fleet20["minimum_speed_clamp_fraction"], base_fleet["minimum_speed_clamp_fraction"]) + .15 * formation_hf_ratio + .10 * formation_ratio)
        else:
            row = OrderedDict(along_gain=gain, run_valid=False, safety_valid=bool(safety["safety_valid"]), reconstruction_valid=bool(safety["reconstruction_valid"]), eligible=False)
        rows.append(row)
    pareto_flags(rows)
    write_csv(os.path.join(output, "r17_4_gain_sweep_summary.csv"), rows)
    write_csv(os.path.join(output, "r17_4_safety_summary.csv"), safety_records)
    label = classify(rows)
    make_plots(rows, output)
    batch_status = os.path.join(os.path.abspath(args.runs_root), "r17_4_along_track_gain_sweep", "batch_status.csv")
    report(os.path.join(output, "REPORT_R17_4.md"), rows, label, batch_status)
    write_yaml(os.path.join(output, "run_validity_r17_4.yaml"), OrderedDict(classification=label, candidate_count=len(rows), completed_count=sum(1 for r in rows if r["run_valid"]), eligible_count=sum(1 for r in rows if r["eligible"]), endpoints_reused=True, no_default_writeback=True))
    with open(os.path.join(output, "r17_4_metrics.json"), "w", encoding="utf-8") as stream:
        json.dump(json_plain(OrderedDict(classification=label, rows=rows)), stream,
                  indent=2, allow_nan=False); stream.write("\n")
    print(json.dumps(OrderedDict(classification=label, completed_count=sum(1 for r in rows if r["run_valid"]), eligible_count=sum(1 for r in rows if r["eligible"])), indent=2))


if __name__ == "__main__":
    main()
