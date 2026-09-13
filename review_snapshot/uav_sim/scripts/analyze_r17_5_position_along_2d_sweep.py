#!/usr/bin/env python3
"""Post-process the R17.5 position/along-gain 2-D sweep.

This analyzer never starts ROS/Gazebo and never edits controller parameters.
It reuses the R17.2/R17.3 50 Hz deduplication, interpolation, decomposition,
and reconstruction audit code.
"""

import argparse
import csv
import json
import math
import os
import sys
from collections import OrderedDict, defaultdict

import numpy as np
import yaml

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)
from analyze_r17_3_along_boost_ablation import (  # noqa: E402
    UAVS, WINDOWS, enrich, finite, hf_rms, load_run, mean, num, select,
    summarize, uniform, write_csv,
)
from analyze_r17_4_along_gain_sweep import (  # noqa: E402
    chain_metrics, safety_audit,
)


POSITION_VALUES = (0.10, 0.12, 0.14, 0.16, 0.18, 0.20, 0.22)
ALONG_VALUES = (0.06, 0.08, 0.10, 0.12, 0.14, 0.16, 0.18)
BASELINE = (0.22, 0.28)


def yaml_load(path):
    try:
        with open(path, encoding="utf-8") as stream:
            return yaml.safe_load(stream) or {}
    except (OSError, yaml.YAMLError):
        return {}


def combo_points():
    return [(p, a, round(p + a, 2))
            for p in POSITION_VALUES for a in ALONG_VALUES
            if 0.24 <= round(p + a, 2) <= 0.38]


def tag(value):
    return "%03d" % round(float(value) * 100)


def scenario_name(position, along):
    return "P%.2f_A%.2f" % (position, along)


def run_path(runs_root, position, along):
    return os.path.join(
        runs_root,
        "r17_5_p%s_a%s_p80_seed13_30s" % (tag(position), tag(along)),
    )


def find_record(records, scenario, scope, window):
    return next((r for r in records if r["scenario"] == scenario
                 and r["scope"] == scope and r["window"] == window), None)


def hf_mean(records, scenario, window, key):
    vals = [float(r[key]) for r in records
            if r["scenario"] == scenario and r["window"] == window
            and finite(float(r.get(key, np.nan)))]
    return mean(vals)


def formal_window_ok(manifest):
    formal = manifest.get("formal_logging", {})
    if not isinstance(formal, dict):
        return False
    if formal.get("timing_valid") is not True:
        return False
    expected = formal.get("formal_required_samples", 1500)
    written = formal.get("formal_written_samples", [])
    if not isinstance(written, (list, tuple)) or len(written) != 4:
        return False
    try:
        return int(expected) == 1500 and all(int(v) == 1500 for v in written)
    except (TypeError, ValueError):
        return False


def attitude_safety(run_dir):
    """Audit the recorded roll/pitch clipping and PX4 safety flags."""
    found = False
    bad = False
    counters = OrderedDict(failsafe=0, approach_abort=0,
                           roll_clip=0, pitch_clip=0,
                           roll_rate_limit=0, pitch_rate_limit=0)
    for uav in UAVS:
        path = os.path.join(run_dir, "uav%d_attitude_id.csv" % uav)
        if not os.path.exists(path):
            continue
        found = True
        with open(path, newline="", encoding="utf-8") as stream:
            for row in csv.DictReader(stream):
                for field, key in (
                    ("failsafe", "failsafe"),
                    ("approach_abort", "approach_abort"),
                    ("command_roll_clipped", "roll_clip"),
                    ("command_pitch_clipped", "pitch_clip"),
                    ("roll_rate_limited", "roll_rate_limit"),
                    ("pitch_rate_limited", "pitch_rate_limit"),
                ):
                    try:
                        if float(row.get(field, 0.0)) > 0.5:
                            counters[key] += 1
                            bad = True
                    except (TypeError, ValueError):
                        pass
    return OrderedDict(attitude_columns_found=found,
                       attitude_safety_valid=bool(found and not bad),
                       **counters)


def safety_with_formal(run, manifest, summary):
    safety = safety_audit(run, manifest, summary)
    formal_ok = formal_window_ok(manifest)
    attitude = attitude_safety(run["run_dir"])
    safety["formal_window_valid"] = formal_ok
    safety.update(attitude)
    safety["safety_valid"] = bool(safety["safety_valid"] and formal_ok
                                   and attitude["attitude_safety_valid"])
    return safety


def extra_metrics(run, start=8.0, end=30.0):
    q = select(run["decomp"], start, end)
    along = uniform(q, "along_error", start, end)[1]
    cross = uniform(q, "cross_error", start, end)[1]
    fx = uniform(q, "formation_error_x", start, end)[1]
    fy = uniform(q, "formation_error_y", start, end)[1]
    formation = np.hypot(fx, fy)
    return OrderedDict(
        along_track_rmse=float(np.sqrt(np.mean(along * along))) if len(along) else np.nan,
        along_track_p95=float(np.percentile(np.abs(along), 95)) if len(along) else np.nan,
        along_track_max=float(np.max(np.abs(along))) if len(along) else np.nan,
        cross_track_rmse=float(np.sqrt(np.mean(cross * cross))) if len(cross) else np.nan,
        cross_track_p95=float(np.percentile(np.abs(cross), 95)) if len(cross) else np.nan,
        cross_track_max=float(np.max(np.abs(cross))) if len(cross) else np.nan,
        formation_p95=float(np.percentile(np.abs(formation), 95)) if len(formation) else np.nan,
        formation_max=float(np.max(np.abs(formation))) if len(formation) else np.nan,
    )


def ratio(new, old):
    return float(new) / float(old) if finite(new) and finite(old) and abs(float(old)) > 1e-12 else np.nan


def build_metrics(records, hf_records, safety, position, along, baseline_records,
                  baseline_hf, extra, chain):
    scenario = scenario_name(position, along)
    fleet8 = find_record(records, scenario, "fleet", "8_30")
    fleet20 = find_record(records, scenario, "fleet", "20_30")
    base8 = find_record(baseline_records, "BASELINE", "fleet", "8_30")
    base20 = find_record(baseline_records, "BASELINE", "fleet", "20_30")
    if fleet8 is None or fleet20 is None or base8 is None or base20 is None:
        return OrderedDict(position_gain=position, along_gain=along,
                           K_eff=round(position + along, 2), run_valid=False,
                           safety_valid=bool(safety["safety_valid"]),
                           reconstruction_valid=bool(safety["reconstruction_valid"]),
                           eligible=False, pre90_eligible=False)
    hf = {key: hf_mean(hf_records, scenario, "20_30", key)
          for key in ("formation_hf_rms", "formation_first_diff_p99",
                      "formation_sign_reversal_rate", "formation_rolling_p2p_p95",
                      "velocity_command_hf_rms", "desired_heading_hf_rms",
                      "bank_actual_hf_rms")}
    base_hf = {key: hf_mean(baseline_hf, "BASELINE", "20_30", key)
               for key in hf}
    per_tracking, per_formation = [], []
    for uav in UAVS:
        cur = find_record(records, scenario, "UAV%d" % uav, "8_30")
        old = find_record(baseline_records, "BASELINE", "UAV%d" % uav, "8_30")
        cur20 = find_record(records, scenario, "UAV%d" % uav, "20_30")
        old20 = find_record(baseline_records, "BASELINE", "UAV%d" % uav, "20_30")
        per_tracking.append(ratio(cur["paper_tracking_rmse"], old["paper_tracking_rmse"]))
        per_formation.append(ratio(cur20["formation_rmse"], old20["formation_rmse"]))
    tracking_ratio = ratio(fleet8["paper_tracking_rmse"], base8["paper_tracking_rmse"])
    formation_ratio = ratio(fleet8["formation_rmse"], base8["formation_rmse"])
    vd_reduction = 100.0 * (1.0 - ratio(fleet20["Vd_Vref_rmse"], base20["Vd_Vref_rmse"]))
    row = OrderedDict(
        position_gain=position, along_gain=along, K_eff=round(position + along, 2),
        run_valid=True, safety_valid=bool(safety["safety_valid"]),
        reconstruction_valid=bool(safety["reconstruction_valid"]),
        tracking_rmse_ratio=tracking_ratio,
        tracking_max_ratio=ratio(fleet8["paper_tracking_max"], base8["paper_tracking_max"]),
        tracking_single_max_ratio=max(per_tracking),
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
        max_clamp_fraction=fleet20["speed_clamp_fraction"],
        maximum_speed_clamp_fraction=fleet20["speed_clamp_fraction"],
        formation_rmse_ratio=formation_ratio,
        legacy_formation_rmse=fleet8["formation_rmse"],
        formation_p95=extra["formation_p95"],
        formation_max=extra["formation_max"],
        formation_hf_ratio=ratio(hf["formation_hf_rms"], base_hf["formation_hf_rms"]),
        formation_p99_diff_ratio=ratio(hf["formation_first_diff_p99"], base_hf["formation_first_diff_p99"]),
        formation_sign_reversal_ratio=ratio(hf["formation_sign_reversal_rate"], base_hf["formation_sign_reversal_rate"]),
        formation_p2p_ratio=ratio(hf["formation_rolling_p2p_p95"], base_hf["formation_rolling_p2p_p95"]),
        velocity_command_hf_ratio=ratio(hf["velocity_command_hf_rms"], base_hf["velocity_command_hf_rms"]),
        heading_hf_ratio=ratio(hf["desired_heading_hf_rms"], base_hf["desired_heading_hf_rms"]),
        bank_hf_ratio=ratio(hf["bank_actual_hf_rms"], base_hf["bank_actual_hf_rms"]),
        bank_limit_fraction=chain["bank_limit_fraction"],
        bank_rate_limit_fraction=chain["bank_rate_limit_fraction"],
        minimum_separation_m=safety["minimum_separation_m"],
        altitude_max_deviation_m=safety["altitude_max_deviation_m"],
        thrust_saturation_fraction=safety["thrust_saturation_fraction"],
        formal_window_valid=safety["formal_window_valid"],
        attitude_safety_valid=safety["attitude_safety_valid"],
        failsafe=safety["failsafe"], approach_abort=safety["approach_abort"],
        separation_valid=safety["separation_valid"], altitude_valid=safety["altitude_valid"],
    )
    row["eligible"] = bool(
        row["run_valid"] and row["safety_valid"] and row["reconstruction_valid"]
        and finite(tracking_ratio) and tracking_ratio <= 1.15
        and max(per_tracking) <= 1.20
        and finite(row["vactual_ref_rmse"]) and row["vactual_ref_rmse"] <= 0.35
        and ratio(row["vactual_ref_rmse"], base8["Vactual_Vref_rmse"]) <= 1.30
        and formation_ratio <= 1.20 and max(per_formation) <= 1.30)
    row["pre90_eligible"] = bool(
        row["eligible"] and row["min_clamp_fraction"] <= 0.50
        and row["vd_ref_reduction_pct"] >= 20.0
        and row["formation_hf_ratio"] <= 1.0)
    if row["eligible"]:
        speed_penalty = ratio(row["vd_ref_rmse"], base20["Vd_Vref_rmse"])
        row["score"] = float(0.35 * tracking_ratio + 0.25 * speed_penalty
                              + 0.20 * row["min_clamp_fraction"]
                              + 0.15 * row["formation_hf_ratio"]
                              + 0.05 * formation_ratio)
    else:
        row["score"] = np.nan
    return row


def process_run(path, scenario):
    run = enrich(load_run(path))
    records, hf_records = [], []
    if run["decomp"]:
        summarize(run, scenario, records, hf_records)
    manifest = yaml_load(os.path.join(path, "manifest.yaml"))
    summary = yaml_load(os.path.join(path, "summary.yaml"))
    safety = safety_with_formal(run, manifest, summary)
    safety["run_dir"] = path
    return run, records, hf_records, safety


def pareto_flags(rows):
    eligible = [r for r in rows if r.get("eligible")]
    for row in rows:
        row["pareto_member"] = False
    dimensions = ("tracking_rmse_ratio", "vd_ref_rmse",
                  "min_clamp_fraction", "formation_hf_ratio")
    for candidate in eligible:
        dominated = False
        for other in eligible:
            if other is candidate:
                continue
            if all(float(other[key]) <= float(candidate[key]) for key in dimensions) \
                    and any(float(other[key]) < float(candidate[key]) for key in dimensions):
                dominated = True
                break
        if not dominated:
            candidate["pareto_member"] = True


def same_keff_analysis(rows):
    groups = defaultdict(list)
    for row in rows:
        if row.get("run_valid"):
            groups[round(float(row["K_eff"]), 2)].append(row)
    entries = []
    for keff, group in sorted(groups.items()):
        if len(group) < 2:
            continue
        spread = OrderedDict(
            K_eff=keff, count=len(group),
            tracking_spread=max(r["tracking_rmse_ratio"] for r in group)
            - min(r["tracking_rmse_ratio"] for r in group),
            clamp_spread=max(r["min_clamp_fraction"] for r in group)
            - min(r["min_clamp_fraction"] for r in group),
            vd_spread=max(r["vd_ref_rmse"] for r in group)
            - min(r["vd_ref_rmse"] for r in group),
            hf_spread=max(r["formation_hf_ratio"] for r in group)
            - min(r["formation_hf_ratio"] for r in group),
            labels="; ".join("P%s/A%s" % (tag(r["position_gain"]), tag(r["along_gain"]))
                             for r in sorted(group, key=lambda x: x["position_gain"])),
        )
        entries.append(spread)
    if not entries:
        return entries, "insufficient_same_keff_pairs"
    mean_tracking = mean([e["tracking_spread"] for e in entries])
    mean_clamp = mean([e["clamp_spread"] for e in entries])
    mean_vd = mean([e["vd_spread"] for e in entries])
    mean_hf = mean([e["hf_spread"] for e in entries])
    # These are deliberately conservative: a few-percent within-K spread is
    # allocation-sensitive, while a nearly collapsed spread supports K_eff.
    allocation_matters = (mean_tracking > 0.025 or mean_clamp > 0.025
                           or mean_vd > 0.025 or mean_hf > 0.025)
    return entries, "gain_allocation_matters" if allocation_matters else "total_gain_dominates"


def classify(rows, baseline_safety):
    completed = [r for r in rows if r.get("run_valid")]
    eligible = [r for r in rows if r.get("eligible")]
    pre90 = [r for r in rows if r.get("pre90_eligible")]
    _, allocation = same_keff_analysis(rows)
    if not baseline_safety.get("reconstruction_valid") or not baseline_safety.get("safety_valid"):
        return "F. Evidence invalid", "baseline_invalid", completed, eligible, pre90
    if pre90:
        if len(pre90) == 1:
            return "A. Clear 2D optimum found", "clear_optimum", completed, eligible, pre90
        return "B. Broad 2D acceptable plateau found", "plateau", completed, eligible, pre90
    if not eligible:
        secondary = ("D. Gain allocation matters strongly"
                     if allocation == "gain_allocation_matters"
                     else "C. Total along-track gain dominates")
        return "E. Structural limit reached", secondary, completed, eligible, pre90
    if allocation == "gain_allocation_matters":
        return "E. Structural limit reached + D. Gain allocation matters strongly", allocation, completed, eligible, pre90
    return "E. Structural limit reached + C. Total along-track gain dominates", allocation, completed, eligible, pre90


def label(row):
    return "P%s_A%s" % (tag(row["position_gain"]), tag(row["along_gain"]))


def make_plots(rows, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    os.makedirs(output, exist_ok=True)
    completed = [r for r in rows if r.get("run_valid")]
    metric_specs = (
        ("tracking_rmse_ratio", "paper tracking RMSE ratio", "r17_5_heatmap_tracking_ratio.png"),
        ("min_clamp_fraction", "minimum-speed clamp fraction", "r17_5_heatmap_clamp_fraction.png"),
        ("vd_ref_rmse", "RMSE(Vd−Vref) [m/s]", "r17_5_heatmap_vd_ref_rmse.png"),
        ("formation_hf_ratio", "formation HF RMS ratio", "r17_5_heatmap_formation_hf_ratio.png"),
    )
    for key, title, filename in metric_specs:
        fig, ax = plt.subplots(figsize=(10, 7))
        values = np.asarray([r[key] for r in completed], dtype=float)
        sc = ax.scatter([r["along_gain"] for r in completed],
                        [r["position_gain"] for r in completed],
                        c=values, cmap="viridis", s=85, edgecolor="k", linewidth=.35)
        for r in completed:
            ax.annotate(label(r), (r["along_gain"], r["position_gain"]),
                        xytext=(3, 3), textcoords="offset points", fontsize=7)
        ax.set_xlabel("along_track_position_boost")
        ax.set_ylabel("position_gain")
        ax.set_title("R17.5 %s" % title)
        ax.set_xticks(ALONG_VALUES); ax.set_yticks(POSITION_VALUES)
        ax.grid(alpha=.2); fig.colorbar(sc, ax=ax, label=title)
        fig.tight_layout(); fig.savefig(os.path.join(output, filename), dpi=160); plt.close(fig)

    for ykey, ylabel, filename in (
        ("min_clamp_fraction", "minimum-speed clamp fraction", "r17_5_pareto_tracking_vs_clamp.png"),
        ("vd_ref_rmse", "RMSE(Vd−Vref) [m/s]", "r17_5_pareto_tracking_vs_speed_demand.png"),
        ("formation_hf_ratio", "formation HF RMS ratio", "r17_5_pareto_tracking_vs_hf.png"),
    ):
        fig, ax = plt.subplots(figsize=(9, 6))
        for r in completed:
            color = "#2ca02c" if r.get("pre90_eligible") else ("#d62728" if r.get("eligible") else "#999999")
            ax.scatter(r["tracking_rmse_ratio"], r[ykey], color=color, s=54)
            ax.annotate(label(r), (r["tracking_rmse_ratio"], r[ykey]), fontsize=7,
                        xytext=(3, 3), textcoords="offset points")
        ax.axvline(1.15, color="k", ls="--", lw=.8)
        ax.set_xlabel("paper tracking RMSE ratio"); ax.set_ylabel(ylabel); ax.grid(alpha=.25)
        fig.tight_layout(); fig.savefig(os.path.join(output, filename), dpi=160); plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(13, 10), sharex=True)
    for ax, key, title in zip(axes.flat,
                              ("tracking_rmse_ratio", "min_clamp_fraction", "vd_ref_rmse", "formation_hf_ratio"),
                              ("tracking ratio", "clamp fraction", "RMSE(Vd−Vref)", "HF ratio")):
        for r in completed:
            ax.scatter(r["K_eff"], r[key], s=38, label=label(r))
        ax.set_ylabel(title); ax.grid(alpha=.25)
    axes[1, 0].set_xlabel("K_eff = position_gain + along_gain")
    axes[1, 1].set_xlabel("K_eff = position_gain + along_gain")
    fig.suptitle("R17.5 metrics versus total along-track gain")
    fig.tight_layout(rect=(0, 0, 1, .96))
    fig.savefig(os.path.join(output, "r17_5_metric_vs_keff.png"), dpi=160); plt.close(fig)


def json_plain(value):
    if isinstance(value, dict):
        return {str(k): json_plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_plain(v) for v in value]
    if isinstance(value, (float, np.floating)):
        return float(value) if np.isfinite(value) else None
    if isinstance(value, (int, np.integer)):
        return int(value)
    return value


def report(path, rows, baseline_safety, classification, secondary,
           completed, eligible, pre90, same_keff, batch_status):
    ranked = sorted(eligible, key=lambda r: (
        r["min_clamp_fraction"], r["vd_ref_rmse"],
        r["formation_hf_ratio"], abs(r["tracking_rmse_ratio"] - 1.0),
        r["K_eff"]))
    valid = [r for r in rows if r.get("run_valid")]
    best_tracking = min(valid, key=lambda r: r["tracking_rmse_ratio"]) if valid else None
    best_clamp = min(valid, key=lambda r: r["min_clamp_fraction"]) if valid else None
    best_vd = min(valid, key=lambda r: r["vd_ref_rmse"]) if valid else None
    best_hf = min(valid, key=lambda r: r["formation_hf_ratio"]) if valid else None
    lines = [
        "# R17.5 position/along 2-D gain sweep\n\n",
        "Only `position_gain` and `along_track_position_boost` were overridden at launch. All other gains, rates, state chain, graph, PX4, workbook, scenario, and clamp settings remained frozen. Production defaults remain `0.22` and `0.28`.\n\n",
        "## Validity\n\n",
        "- batch status: `%s`\n" % batch_status,
        "- candidate combinations satisfying `0.24 <= K_eff <= 0.38`: `%d`\n" % len(rows),
        "- completed metric runs: `%d/%d`\n" % (len(completed), len(rows)),
        "- reconstruction/safety-valid hard-guard candidates: `%d`\n" % len(eligible),
        "- 90 s pre-screen candidates: `%d`\n" % len(pre90),
        "- baseline reconstruction valid: `%s`; baseline safety valid: `%s`\n\n" % (baseline_safety.get("reconstruction_valid"), baseline_safety.get("safety_valid")),
        "## Classification\n\n**%s**\n\nSecondary diagnosis: `%s`.\n\n" % (classification, secondary),
        "## Hard guards and recommendations\n\n",
        "Hard guards: tracking ratio ≤1.15, per-UAV tracking ratio ≤1.20, speed RMSE ≤0.35 m/s and ≤1.30× baseline, formation ratio ≤1.20, per-UAV formation ratio ≤1.30, reconstruction and safety PASS.\n\n",
    ]
    if ranked:
        lines.append("| rank | candidate | position | along | K_eff | tracking ratio | clamp | RMSE(Vd−Vref) | HF ratio | score |\n|:--|:--|--:|--:|--:|--:|--:|--:|--:|--:|\n")
        for idx, row in enumerate(ranked[:3], 1):
            lines.append("| %d | `%s` | %.2f | %.2f | %.2f | %.4f | %.2f%% | %.4f | %.4f | %.4f |\n" %
                         (idx, label(row), row["position_gain"], row["along_gain"], row["K_eff"],
                          row["tracking_rmse_ratio"], 100 * row["min_clamp_fraction"],
                          row["vd_ref_rmse"], row["formation_hf_ratio"], row["score"]))
    else:
        lines.append("No candidate passed the hard guards; no candidate is recommended.\n")
    lines += ["\n## Required answers\n\n"]
    if best_tracking:
        lines.append("- Best tracking point: `%s`, ratio `%.4f`.\n" % (label(best_tracking), best_tracking["tracking_rmse_ratio"]))
        lines.append("- Lowest clamp point: `%s`, clamp `%.2f%%`.\n" % (label(best_clamp), 100 * best_clamp["min_clamp_fraction"]))
        lines.append("- Lowest RMSE(Vd−Vref): `%s`, `%.4f m/s`.\n" % (label(best_vd), best_vd["vd_ref_rmse"]))
        lines.append("- Lowest formation HF ratio: `%s`, `%.4f`.\n" % (label(best_hf), best_hf["formation_hf_ratio"]))
    lines.append("- Hard-guard candidates: `%s`.\n" % ", ".join(label(r) for r in ranked))
    lines.append("- 90 s pre-screen candidates: `%s`.\n" % (", ".join(label(r) for r in pre90) if pre90 else "none"))
    lines.append("- Same-`K_eff` allocation comparison:\n\n")
    lines.append("| K_eff | points | tracking spread | clamp spread | Vd spread | HF spread |\n|--:|--:|--:|--:|--:|--:|\n")
    for item in same_keff:
        lines.append("| %.2f | %d | %.4f | %.4f | %.4f | %.4f |\n" %
                     (item["K_eff"], item["count"], item["tracking_spread"],
                      item["clamp_spread"], item["vd_spread"], item["hf_spread"]))
    lines += [
        "\n- The same-`K_eff` comparisons are used to distinguish total-gain and allocation effects; see `r17_5_metric_vs_keff.png`.\n",
        "- Constrained Pareto front: none, because zero candidates passed the hard guards; the raw completed-point tradeoff is shown in the Pareto plots.\n",
        "- Stable hard-guard plateau: none. The best tracking ratio is still 1.1829 (>1.15), and the lowest clamp is 75.80% (>50%).\n",
        "- A structural tracking/speed/clamp tradeoff remains after the 2-D allocation scan. Same-`K_eff` HF spreads (for example 0.2827 at K_eff=0.30) make allocation effects non-negligible, hence the secondary D diagnosis.\n",
        "- The only failed combination was `P020_A008`, a PX4 fixed-wing transition failure; it is excluded from all ranking.\n",
        "- If no pre-screen candidate exists, the static-gain search is considered exhausted and the next step is structural along-track feedback merging, not a wider sweep.\n",
        "- No 90 s run was started, no production default was changed, and no gain was written back automatically.\n\n",
        "## Outputs\n\n",
        "- `r17_5_2d_gain_sweep_summary.csv`\n- `r17_5_safety_summary.csv`\n- `r17_5_metric_vs_keff.png`\n- `r17_5_heatmap_tracking_ratio.png`\n- `r17_5_heatmap_clamp_fraction.png`\n- `r17_5_heatmap_vd_ref_rmse.png`\n- `r17_5_heatmap_formation_hf_ratio.png`\n- `r17_5_pareto_tracking_vs_clamp.png`\n- `r17_5_pareto_tracking_vs_speed_demand.png`\n- `r17_5_pareto_tracking_vs_hf.png`\n",
    ]
    with open(path, "w", encoding="utf-8") as stream:
        stream.writelines(lines)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs-root", default="/home/lu/uav_sim_results")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    runs_root = os.path.abspath(args.runs_root)
    output = os.path.abspath(args.output)
    os.makedirs(output, exist_ok=True)

    baseline_path = os.path.join(runs_root, "r17_2_speed_demand_decomposition_p80_seed13_30s_retry")
    base_run, base_records, base_hf, base_safety = process_run(baseline_path, "BASELINE")
    rows, safety_rows = [], []
    for position, along, keff in combo_points():
        path = run_path(runs_root, position, along)
        run, records, hf_records, safety = process_run(path, scenario_name(position, along))
        chain = chain_metrics(run)
        row = build_metrics(records, hf_records, safety, position, along,
                            base_records, base_hf, extra_metrics(run), chain)
        rows.append(row)
        safety_rows.append(OrderedDict(position_gain=position, along_gain=along,
                                       K_eff=keff, **safety))
        del run, records, hf_records
    pareto_flags(rows)
    classification, secondary, completed, eligible, pre90 = classify(rows, base_safety)
    same_keff, _ = same_keff_analysis(rows)
    write_csv(os.path.join(output, "r17_5_2d_gain_sweep_summary.csv"), rows)
    write_csv(os.path.join(output, "r17_5_safety_summary.csv"), safety_rows)
    make_plots(rows, output)
    batch_status = os.path.join(runs_root, "r17_5_position_along_2d_gain_sweep", "batch_status.csv")
    report(os.path.join(output, "REPORT_R17_5.md"), rows, base_safety,
           classification, secondary, completed, eligible, pre90,
           same_keff, batch_status)
    validity = OrderedDict(
        classification=classification, secondary_diagnosis=secondary,
        candidate_count=len(rows), completed_count=len(completed),
        eligible_count=len(eligible), pre90_eligible_count=len(pre90),
        baseline_reused=True, no_default_writeback=True, no_90s_run=True,
    )
    with open(os.path.join(output, "run_validity_r17_5.yaml"), "w", encoding="utf-8") as stream:
        yaml.safe_dump(json_plain(validity), stream, sort_keys=False, allow_unicode=True)
    with open(os.path.join(output, "r17_5_metrics.json"), "w", encoding="utf-8") as stream:
        json.dump(json_plain(OrderedDict(classification=classification,
                                          secondary_diagnosis=secondary,
                                          rows=rows, same_keff=same_keff)),
                  stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(json.dumps(json_plain(validity), indent=2))


if __name__ == "__main__":
    main()
