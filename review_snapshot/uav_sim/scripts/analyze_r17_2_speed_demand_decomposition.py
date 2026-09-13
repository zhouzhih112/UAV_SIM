#!/usr/bin/env python3
"""R17.2 post-process audit of every legacy speed-command stage.

The input is the opt-in provenance CSV written by the controller.  This
program only analyzes that CSV; it does not run ROS or change controller
parameters.  ``V`` values are horizontal command-speed magnitudes, matching
the fixed-wing clamp in the legacy controller.
"""

import argparse
import csv
import json
import math
import os
from collections import OrderedDict


UAVS = (1, 2, 3, 4)
WINDOWS = (("8_30", 8.0, 30.0), ("20_30", 20.0, 30.0))
TERMS = ("tracking", "formation", "velocity", "derivative", "along", "cross", "clamp")
DELTA_COLUMNS = {term: "delta_V_" + term for term in TERMS}
STAGE_COLUMNS = (
    "V_ref", "V_after_tracking", "V_after_formation",
    "V_after_velocity_feedback", "V_after_derivative", "V_after_along_boost",
    "V_after_cross_boost", "V_after_clamp", "V_actual",
)


def number(row, key, default=float("nan")):
    try:
        value = float(row.get(key, default))
    except (TypeError, ValueError):
        return default
    return value if math.isfinite(value) else default


def finite(value):
    return isinstance(value, (float, int)) and math.isfinite(value)


def mean(values):
    return sum(values) / len(values) if values else float("nan")


def rms(values):
    return math.sqrt(sum(value * value for value in values) / len(values)) if values else float("nan")


def p95_abs(values):
    ordered = sorted(abs(value) for value in values)
    if not ordered:
        return float("nan")
    location = (len(ordered) - 1) * 0.95
    low = int(location)
    high = min(low + 1, len(ordered) - 1)
    return ordered[low] + (ordered[high] - ordered[low]) * (location - low)


def correlation(left, right):
    pairs = [(a, b) for a, b in zip(left, right) if finite(a) and finite(b)]
    if len(pairs) < 2:
        return float("nan")
    left_values = [pair[0] for pair in pairs]
    right_values = [pair[1] for pair in pairs]
    left_mean = mean(left_values)
    right_mean = mean(right_values)
    dl = [value - left_mean for value in left_values]
    dr = [value - right_mean for value in right_values]
    denominator = math.sqrt(sum(value * value for value in dl) * sum(value * value for value in dr))
    return sum(a * b for a, b in zip(dl, dr)) / denominator if denominator > 1.0e-12 else float("nan")


def load_rows(run_dir):
    path = os.path.join(run_dir, "timing", "r17_2_speed_demand_decomposition.csv")
    with open(path, newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    for row in rows:
        row["uav_id"] = int(float(row["uav_id"]))
        row["mission_time"] = number(row, "mission_time")
    return path, rows


def deduplicate(rows):
    result = {}
    for row in rows:
        result[(row["uav_id"], round(row["mission_time"], 6))] = row
    return sorted(result.values(), key=lambda row: (row["uav_id"], row["mission_time"]))


def select(rows, start, end):
    return [row for row in rows if start <= row["mission_time"] < end]


def column_values(rows, key):
    return [number(row, key) for row in rows if finite(number(row, key))]


def stats(values):
    return OrderedDict(
        n=len(values), mean_delta_V=mean(values), rms_delta_V=rms(values),
        p95_abs_delta_V=p95_abs(values),
        max_abs_delta_V=max((abs(value) for value in values), default=float("nan")),
        negative_fraction=mean([1.0 if value < 0.0 else 0.0 for value in values]),
    )


def flag_fraction(rows, key):
    return mean([1.0 if number(row, key, 0.0) > 0.5 else 0.0 for row in rows])


def write_csv(path, records):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    if not records:
        return
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(records[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)


def yaml_scalar(value):
    if isinstance(value, bool):
        return "true" if value else "false"
    if value is None or (isinstance(value, float) and not math.isfinite(value)):
        return "null"
    if isinstance(value, str):
        return json.dumps(value) if any(ch in value for ch in ":#{}[],'\"") else value
    return repr(value)


def write_yaml(path, mapping):
    with open(path, "w", encoding="utf-8") as stream:
        def emit(value, level):
            prefix = " " * level
            if isinstance(value, dict):
                for key, item in value.items():
                    if isinstance(item, (dict, list)):
                        stream.write(f"{prefix}{key}:\n")
                        emit(item, level + 2)
                    else:
                        stream.write(f"{prefix}{key}: {yaml_scalar(item)}\n")
            elif isinstance(value, list):
                for item in value:
                    stream.write(f"{prefix}- {yaml_scalar(item)}\n")
        emit(mapping, 0)


def make_summaries(rows):
    stage_records = []
    term_records = []
    rank_records = []
    clamp_records = []
    duplicate_records = []
    summary = OrderedDict()
    for uav in UAVS:
        urows = [row for row in rows if row["uav_id"] == uav]
        summary[str(uav)] = OrderedDict()
        for window, start, end in WINDOWS:
            q = select(urows, start, end)
            summary[str(uav)][window] = OrderedDict()
            for stage in STAGE_COLUMNS:
                vals = column_values(q, stage)
                summary[str(uav)][window][stage] = OrderedDict(
                    n=len(vals), mean=mean(vals), rms=rms(vals),
                    min=min(vals, default=float("nan")), max=max(vals, default=float("nan")),
                )
            for term in TERMS:
                values = column_values(q, DELTA_COLUMNS[term])
                record = OrderedDict(uav_id=uav, window=window, term=term, **stats(values))
                term_records.append(record)
                summary[str(uav)][window]["delta_" + term] = stats(values)
            speed_ref = column_values(q, "V_ref")
            before = column_values(q, "V_before_clamp")
            after = column_values(q, "V_after_clamp")
            actual = column_values(q, "V_actual")
            clamp_records.append(OrderedDict(
                uav_id=uav, window=window, samples=len(q),
                V_ref_mean=mean(speed_ref), V_before_clamp_mean=mean(before),
                V_before_clamp_rms=rms(before), V_before_clamp_min=min(before, default=float("nan")),
                V_before_clamp_max=max(before, default=float("nan")), V_after_clamp_mean=mean(after),
                V_actual_mean=mean(actual), minimum_speed=mean(column_values(q, "minimum_speed")),
                maximum_speed=mean(column_values(q, "maximum_speed")),
                before_below_min_fraction=mean([
                    1.0 if before_value < min_value else 0.0
                    for before_value, min_value in zip(before, column_values(q, "minimum_speed"))
                ]),
                final_clamp_fraction=flag_fraction(q, "final_clamp_active"),
                any_clamp_fraction=flag_fraction(q, "speed_clamp_active"),
            ))
            track_along = column_values(q, "tracking_error_along")
            along_error = column_values(q, "along_error")
            track_term = column_values(q, "tracking_term_along")
            along_term = column_values(q, "along_term_along")
            duplicate_records.append(OrderedDict(
                uav_id=uav, window=window, samples=len(q),
                corr_tracking_term_along_vs_along_term=correlation(track_term, along_term),
                corr_tracking_error_along_vs_along_error=correlation(track_along, along_error),
                tracking_term_along_mean=mean(track_term), along_term_along_mean=mean(along_term),
                same_sign_fraction=mean([1.0 if a * b > 0.0 else 0.0 for a, b in zip(track_term, along_term)]),
                tracking_along_negative_fraction=mean([1.0 if value < 0.0 else 0.0 for value in track_term]),
                along_negative_fraction=mean([1.0 if value < 0.0 else 0.0 for value in along_term]),
            ))
        # Fleet and per-UAV ranks are generated below from the same term rows.
    for window, start, end in WINDOWS:
        q = select(rows, start, end)
        fleet_rows = []
        for term in TERMS:
            values = column_values(q, DELTA_COLUMNS[term])
            fleet_rows.append((term, stats(values)))
        for uav in (0,) + UAVS:
            source = q if uav == 0 else [row for row in q if row["uav_id"] == uav]
            entries = [(term, stats(column_values(source, DELTA_COLUMNS[term]))) for term in TERMS]
            ordered = sorted(entries, key=lambda item: abs(item[1]["mean_delta_V"]), reverse=True)
            for rank, (term, item) in enumerate(ordered, 1):
                rank_records.append(OrderedDict(
                    scope="fleet" if uav == 0 else "UAV%d" % uav, uav_id=uav,
                    window=window, rank=rank, term=term, **item,
                ))
    return summary, stage_records, term_records, rank_records, clamp_records, duplicate_records


def classify(term_records, duplicate_records, clamp_records, rows):
    q = select(rows, 20.0, 30.0)
    pooled = {term: stats(column_values(q, DELTA_COLUMNS[term])) for term in TERMS}
    total_negative = sum(
        max(0.0, -pooled[term]["mean_delta_V"]) for term in TERMS
    )
    duplicate = [item for item in duplicate_records if item["window"] == "20_30"]
    corr_track = mean([item["corr_tracking_term_along_vs_along_term"] for item in duplicate])
    corr_error = mean([item["corr_tracking_error_along_vs_along_error"] for item in duplicate])
    track_negative = max(0.0, -pooled["tracking"]["mean_delta_V"])
    along_negative = max(0.0, -pooled["along"]["mean_delta_V"])
    duplicate_share = ((track_negative + along_negative) / total_negative
                       if total_negative > 1.0e-12 else 0.0)
    if (finite(corr_track) and abs(corr_track) > 0.9
            and finite(corr_error) and abs(corr_error) > 0.9
            and track_negative > 0.0 and along_negative > 0.0
            and duplicate_share > 0.5):
        classification = "C. Tracking + along-track duplicate correction dominates"
    else:
        clamp = next(item for item in clamp_records if item["uav_id"] == 0 and item["window"] == "20_30")
        if (clamp["before_below_min_fraction"] < 0.2
                and pooled["clamp"]["mean_delta_V"] < -0.2):
            classification = "G. Speed clamp is primary distortion"
        else:
            dominant = max(TERMS, key=lambda term: abs(pooled[term]["mean_delta_V"]))
            dominant_share = (max(0.0, -pooled[dominant]["mean_delta_V"]) / total_negative
                              if total_negative > 1.0e-12 else 0.0)
            if dominant_share < 0.35:
                classification = "H. Mixed causes"
            else:
                classification = {
                    "tracking": "A. Tracking term dominates speed-demand reduction",
                    "along": "B. Along-track boost dominates speed-demand reduction",
                    "formation": "D. Formation term dominates",
                    "velocity": "E. Velocity feedback dominates",
                    "derivative": "F. Derivative term dominates",
                    "cross": "H. Mixed causes",
                    "clamp": "G. Speed clamp is primary distortion",
                }[dominant]
    return classification, pooled, OrderedDict(
        corr_tracking_term_along_vs_along_term=corr_track,
        corr_tracking_error_along_vs_along_error=corr_error,
        duplicate_share=duplicate_share,
        total_negative_reduction=total_negative,
    )


def plot_results(rows, output_dir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    colors = {1: "#1f77b4", 2: "#d62728", 3: "#2ca02c", 4: "#9467bd"}
    labels = {1: "UAV1", 2: "UAV2", 3: "UAV3", 4: "UAV4"}
    by_uav = {uav: sorted([row for row in rows if row["uav_id"] == uav], key=lambda row: row["mission_time"]) for uav in UAVS}
    os.makedirs(output_dir, exist_ok=True)

    fig, axes = plt.subplots(2, 2, figsize=(16, 10), sharex=True, sharey=True)
    stage_labels = {
        "V_ref": "Vref", "V_after_tracking": "after tracking", "V_after_formation": "after formation",
        "V_after_velocity_feedback": "after velocity", "V_after_derivative": "after derivative",
        "V_after_along_boost": "after along", "V_after_cross_boost": "after cross",
        "V_after_clamp": "after clamp", "V_actual": "Vactual",
    }
    stage_colors = ["k", "#1f77b4", "#ff7f0e", "#2ca02c", "#9467bd", "#d62728", "#8c564b", "#e377c2", "#17becf"]
    for ax, uav in zip(axes.flat, UAVS):
        q = by_uav[uav]; time = [row["mission_time"] for row in q]
        for stage, color in zip(STAGE_COLUMNS, stage_colors):
            ax.plot(time, [number(row, stage) for row in q], color=color, lw=0.9, label=stage_labels[stage])
        ax.axvline(8.0, color="0.5", ls=":", lw=0.8); ax.set_title(labels[uav]); ax.set_ylabel("horizontal speed [m/s]"); ax.grid(alpha=0.25)
    axes[1, 0].set_xlabel("mission time [s]"); axes[1, 1].set_xlabel("mission time [s]"); axes[0, 0].legend(fontsize=7, loc="best")
    fig.suptitle("R17.2 speed-demand stage waterfall", fontsize=15); fig.tight_layout(rect=(0, 0, 1, 0.96)); fig.savefig(os.path.join(output_dir, "speed_demand_stage_waterfall_0_30.png"), dpi=160); plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(16, 10), sharex=True, sharey=True)
    term_colors = {"tracking": "#1f77b4", "formation": "#ff7f0e", "velocity": "#2ca02c", "derivative": "#9467bd", "along": "#d62728", "cross": "#8c564b", "clamp": "#e377c2"}
    for ax, uav in zip(axes.flat, UAVS):
        q = [row for row in by_uav[uav] if 20.0 <= row["mission_time"] < 30.0]
        time = [row["mission_time"] for row in q]
        for term in TERMS:
            ax.plot(time, [number(row, DELTA_COLUMNS[term]) for row in q], color=term_colors[term], lw=0.8, label="ΔV " + term)
        ax.axhline(0, color="k", lw=0.7); ax.set_title(labels[uav]); ax.set_ylabel("ΔV [m/s]"); ax.grid(alpha=0.25)
    axes[1, 0].set_xlabel("mission time [s]"); axes[1, 1].set_xlabel("mission time [s]"); axes[0, 0].legend(fontsize=7, loc="best")
    fig.suptitle("R17.2 speed-demand contribution by term (20–30 s)", fontsize=15); fig.tight_layout(rect=(0, 0, 1, 0.96)); fig.savefig(os.path.join(output_dir, "speed_delta_by_term_20_30.png"), dpi=160); plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(16, 10), sharex=True)
    for ax, uav in zip(axes.flat, UAVS):
        q = by_uav[uav]; time = [row["mission_time"] for row in q]
        ax.plot(time, [number(row, "along_error") for row in q], "k--", lw=1.0, label="along_error")
        ax.plot(time, [number(row, "tracking_error_along") for row in q], color="#1f77b4", lw=1.0, label="tracking_error_along")
        ax.plot(time, [number(row, "tracking_term_along") for row in q], color="#d62728", lw=0.9, label="tracking_term_along")
        ax.plot(time, [number(row, "along_term_along") for row in q], color="#2ca02c", lw=0.9, label="along_term_along")
        ax.axhline(0, color="0.2", lw=0.6); ax.axvline(8.0, color="0.5", ls=":", lw=0.8); ax.set_title(labels[uav]); ax.set_ylabel("projection / error"); ax.grid(alpha=0.25)
    axes[1, 0].set_xlabel("mission time [s]"); axes[1, 1].set_xlabel("mission time [s]"); axes[0, 0].legend(fontsize=8, loc="best")
    fig.suptitle("R17.2 along-track duplicate-correction audit", fontsize=15); fig.tight_layout(rect=(0, 0, 1, 0.96)); fig.savefig(os.path.join(output_dir, "along_track_duplicate_correction.png"), dpi=160); plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(16, 10), sharex=True, sharey=True)
    for ax, uav in zip(axes.flat, UAVS):
        q = by_uav[uav]; time = [row["mission_time"] for row in q]
        ax.plot(time, [number(row, "V_before_clamp") for row in q], color="#d62728", lw=1.0, label="Vbefore clamp")
        ax.plot(time, [number(row, "V_after_clamp") for row in q], color="#1f77b4", lw=1.0, label="Vafter clamp")
        ax.axhline(14.0, color="k", ls="--", lw=0.9, label="minimum_speed=14")
        active = [number(row, "speed_clamp_active") > 0.5 for row in q]
        ax.fill_between(time, 13.5, 18.5, where=active, color="#f5b7b1", alpha=0.22, step="mid", label="clamp active")
        ax.axvline(8.0, color="0.5", ls=":", lw=0.8); ax.set_title(labels[uav]); ax.set_ylabel("horizontal speed [m/s]"); ax.grid(alpha=0.25); ax.set_ylim(13.5, 18.5)
    axes[1, 0].set_xlabel("mission time [s]"); axes[1, 1].set_xlabel("mission time [s]"); axes[0, 0].legend(fontsize=8, loc="best")
    fig.suptitle("R17.2 clamp-entry provenance", fontsize=15); fig.tight_layout(rect=(0, 0, 1, 0.96)); fig.savefig(os.path.join(output_dir, "speed_clamp_entry_provenance.png"), dpi=160); plt.close(fig)


def build_report(run_dir, csv_path, raw_rows, rows, output_dir, classification, pooled, duplicate, clamp_records, gate):
    clamp = next(item for item in clamp_records if item["uav_id"] == 0 and item["window"] == "20_30")
    lines = [
        "# R17.2 speed-demand decomposition\n\n",
        "This is one nominal 30 s provenance run. No control law, gain, rate, clamp, graph, PX4 parameter, Excel workbook, DoS/Fault/LSTM path, or Eq34 parameter was changed.\n\n",
        "## Reconstruction gate\n\n",
        f"- Source CSV: `{csv_path}`\n- Raw rows: {len(raw_rows)}; unique UAV/tick rows used: {len(rows)}.\n",
        f"- `max(reconstruction_error_norm)` = {gate['max']:.12g}; `P99` = {gate['p99']:.12g}; threshold = 1e-5.\n",
        f"- **{'PASS_DECOMPOSITION_VALIDITY' if gate['pass'] else 'FAIL_DECOMPOSITION_VALIDITY'}**.\n",
        "- The reconstruction includes the controller's internal base horizontal clamp, derivative-stage clamp, final along/cross clamp, altitude-integral z term, and optional slew output.\n\n",
        "## 20–30 s fleet pooled contribution\n\n",
        "| term | mean ΔV | RMS ΔV | P95 | negative fraction |\n|:--|--:|--:|--:|--:|\n",
    ]
    for term in TERMS:
        item = pooled[term]
        lines.append(f"| {term} | {item['mean_delta_V']:.6f} | {item['rms_delta_V']:.6f} | {item['p95_abs_delta_V']:.6f} | {item['negative_fraction']:.3f} |\n")
    lines += [
        "\n## Classification\n\n",
        f"**{classification}**\n\n",
        f"- Tracking-term-along vs along-term correlation: `{duplicate['corr_tracking_term_along_vs_along_term']:.6f}`.\n",
        f"- Tracking-error-along vs along-error correlation: `{duplicate['corr_tracking_error_along_vs_along_error']:.6f}`.\n",
        f"- Tracking + along negative contribution share: `{duplicate['duplicate_share']:.3f}`.\n",
        f"- In the same 20–30 s window, `V_before_clamp` mean = `{clamp['V_before_clamp_mean']:.4f} m/s`, min = `{clamp['V_before_clamp_min']:.4f} m/s`, and it is below the 14 m/s floor for `{clamp['before_below_min_fraction']:.3f}` of samples.\n",
        "- Therefore the 14 m/s clamp is a downstream safety symptom whenever `V_before_clamp < 14`, not the upstream root cause.\n",
        "- `cross_term_along` is included in the raw provenance CSV and is expected to be near zero; the exact term projection is in the correlation/CSV outputs.\n",
        "\n## Interpretation\n\n",
        "The first stage at which the command-speed magnitude falls is identified by the signed ΔV rows and the waterfall plot. `Vactual` is the horizontal MAVROS ground-speed norm; it is not an airspeed measurement. If it stays closer to Excel Vref than to Vd, that describes plant inertia/low-level behavior after the demand has already been altered; it does not justify tuning PX4 before resolving the dominant outer-loop correction.\n\n",
        "Eq34 remains `BLOCKED_EQ34_MODEL_PARAMETERS`. Stop here for user review; do not automatically disable a correction or run the 90 s/complex scenario.\n\n",
        "## Outputs\n\n",
        "- `speed_demand_stage_waterfall_0_30.png`\n- `speed_delta_by_term_20_30.png`\n- `along_track_duplicate_correction.png`\n- `speed_clamp_entry_provenance.png`\n- `r17_2_stage_summary.csv`\n- `r17_2_term_delta_summary.csv`\n- `r17_2_speed_demand_contribution_rank.csv`\n- `r17_2_duplicate_correction_correlation.csv`\n- `r17_2_clamp_provenance.csv`\n",
    ]
    with open(os.path.join(output_dir, "REPORT_R17_2.md"), "w", encoding="utf-8") as stream:
        stream.writelines(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    run_dir = os.path.abspath(args.run_dir)
    output_dir = os.path.abspath(args.output)
    csv_path, raw_rows = load_rows(run_dir)
    rows = deduplicate(raw_rows)
    summary, _stage_unused, term_records, rank_records, clamp_records, duplicate_records = make_summaries(rows)
    os.makedirs(output_dir, exist_ok=True)
    stage_records = []
    for uav in UAVS:
        for window, start, end in WINDOWS:
            q = select([row for row in rows if row["uav_id"] == uav], start, end)
            record = OrderedDict(uav_id=uav, window=window, samples=len(q))
            for stage in STAGE_COLUMNS:
                vals = column_values(q, stage)
                record[stage + "_mean"] = mean(vals)
                record[stage + "_rms"] = rms(vals)
            stage_records.append(record)
    write_csv(os.path.join(output_dir, "r17_2_stage_summary.csv"), stage_records)
    write_csv(os.path.join(output_dir, "r17_2_term_delta_summary.csv"), term_records)
    write_csv(os.path.join(output_dir, "r17_2_speed_demand_contribution_rank.csv"), rank_records)
    write_csv(os.path.join(output_dir, "r17_2_duplicate_correction_correlation.csv"), duplicate_records)
    # Add the pooled clamp rows needed by the report/rank interpretation.
    pooled_clamp = []
    for window, start, end in WINDOWS:
        q = select(rows, start, end)
        pooled_clamp.append(OrderedDict(
            uav_id=0, window=window, samples=len(q),
            V_ref_mean=mean(column_values(q, "V_ref")),
            V_before_clamp_mean=mean(column_values(q, "V_before_clamp")),
            V_before_clamp_rms=rms(column_values(q, "V_before_clamp")),
            V_before_clamp_min=min(column_values(q, "V_before_clamp"), default=float("nan")),
            V_before_clamp_max=max(column_values(q, "V_before_clamp"), default=float("nan")),
            V_after_clamp_mean=mean(column_values(q, "V_after_clamp")),
            V_actual_mean=mean(column_values(q, "V_actual")),
            minimum_speed=mean(column_values(q, "minimum_speed")),
            maximum_speed=mean(column_values(q, "maximum_speed")),
            before_below_min_fraction=mean([
                1.0 if number(row, "V_before_clamp") < number(row, "minimum_speed") else 0.0 for row in q
            ]),
            final_clamp_fraction=flag_fraction(q, "final_clamp_active"),
            any_clamp_fraction=flag_fraction(q, "speed_clamp_active"),
        ))
    write_csv(os.path.join(output_dir, "r17_2_clamp_provenance.csv"), pooled_clamp + clamp_records)
    classification, pooled, duplicate = classify(term_records, duplicate_records, pooled_clamp + clamp_records, rows)
    errors = [number(row, "reconstruction_error_norm") for row in rows if finite(number(row, "reconstruction_error_norm"))]
    ordered = sorted(errors)
    location = (len(ordered) - 1) * 0.99 if ordered else 0
    low = int(location) if ordered else 0
    high = min(low + 1, len(ordered) - 1) if ordered else 0
    p99 = ordered[low] + (ordered[high] - ordered[low]) * (location - low) if ordered else float("nan")
    gate = OrderedDict((
        ("max", max(errors, default=float("nan"))), ("p99", p99),
        ("threshold", 1.0e-5), ("pass", bool(errors and max(errors) < 1.0e-5)),
    ))
    plot_results(rows, output_dir)
    build_report(run_dir, csv_path, raw_rows, rows, output_dir, classification, pooled, duplicate, pooled_clamp + clamp_records, gate)
    validity = OrderedDict(
        run_id="r17_2_speed_demand_decomposition_p80_seed13_30s", success=True,
        raw_rows=len(raw_rows), unique_rows=len(rows), source_rate_hz=80.0,
        controller_rate_hz=50.0, publisher_rate_hz=50.0, scenario="nominal",
        paper_graph_only=True, dos=False, fault=False, lstm=False,
        reconstruction_gate=gate, classification=classification,
        eq34_gate="BLOCKED_EQ34_MODEL_PARAMETERS",
    )
    write_yaml(os.path.join(output_dir, "run_validity_r17_2.yaml"), validity)
    with open(os.path.join(output_dir, "r17_2_metrics.json"), "w", encoding="utf-8") as stream:
        json.dump(OrderedDict(classification=classification, pooled=pooled, duplicate=duplicate, reconstruction_gate=gate), stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(json.dumps(OrderedDict(run_dir=run_dir, output_dir=output_dir, raw_rows=len(raw_rows), unique_rows=len(rows), classification=classification, reconstruction_gate=gate), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
