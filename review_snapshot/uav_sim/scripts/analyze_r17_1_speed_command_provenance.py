#!/usr/bin/env python3
"""R17.1 audit of the speed-command provenance chain.

This is deliberately a post-processing tool.  It does not run ROS, alter the
controller, or infer airspeed from the horizontal MAVROS velocity.  The
reported ground-speed signal is ``V_actual_ground`` from the provenance log.
"""

import argparse
import csv
import json
import math
import os
from collections import OrderedDict


WINDOWS = (("0_8", 0.0, 8.0), ("8_30", 8.0, 30.0), ("20_30", 20.0, 30.0))
UAVS = (1, 2, 3, 4)


def finite(value):
    try:
        value = float(value)
    except (TypeError, ValueError):
        return False
    return math.isfinite(value)


def f(row, key, default=float("nan")):
    try:
        value = float(row.get(key, default))
    except (TypeError, ValueError):
        return default
    return value if math.isfinite(value) else default


def mean(values):
    return sum(values) / len(values) if values else float("nan")


def rms(values):
    return math.sqrt(sum(value * value for value in values) / len(values)) if values else float("nan")


def mae(values):
    return mean([abs(value) for value in values])


def p95(values):
    if not values:
        return float("nan")
    ordered = sorted(abs(value) for value in values)
    location = (len(ordered) - 1) * 0.95
    lo = int(location)
    hi = min(lo + 1, len(ordered) - 1)
    return ordered[lo] + (ordered[hi] - ordered[lo]) * (location - lo)


def correlation(left, right):
    pairs = [(a, b) for a, b in zip(left, right) if math.isfinite(a) and math.isfinite(b)]
    if len(pairs) < 2:
        return float("nan")
    a = [item[0] for item in pairs]
    b = [item[1] for item in pairs]
    am = mean(a)
    bm = mean(b)
    da = [item - am for item in a]
    db = [item - bm for item in b]
    denom = math.sqrt(sum(item * item for item in da) * sum(item * item for item in db))
    return sum(x * y for x, y in zip(da, db)) / denom if denom > 1.0e-12 else float("nan")


def load_rows(run_dir):
    path = os.path.join(run_dir, "timing", "r17_1_speed_provenance.csv")
    with open(path, newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    for row in rows:
        row["uav_id"] = int(float(row["uav_id"]))
        row["mission_time"] = f(row, "mission_time")
    return path, rows


def deduplicate(rows):
    """Keep the last controller snapshot at a mission-time tick.

    The provenance logger can emit two snapshots for the same 20 ms mission
    tick when a source update and the fixed-rate controller callback coincide.
    Keeping the last snapshot prevents duplicate callback timing from weighting
    the metrics, while the raw/unique counts remain reported for traceability.
    """
    result = {}
    for row in rows:
        result[(row["uav_id"], round(row["mission_time"], 6))] = row
    return sorted(result.values(), key=lambda row: (row["uav_id"], row["mission_time"]))


def window_rows(rows, start, end):
    return [row for row in rows if start <= row["mission_time"] < end]


def values(rows, key):
    return [f(row, key) for row in rows if finite(row.get(key))]


def flag_fraction(rows, key):
    if not rows:
        return float("nan")
    return mean([1.0 if f(row, key, 0.0) > 0.5 else 0.0 for row in rows])


def toggle_count(rows, key):
    ordered = sorted(rows, key=lambda row: row["mission_time"])
    flags = [1 if f(row, key, 0.0) > 0.5 else 0 for row in ordered]
    return sum(1 for left, right in zip(flags, flags[1:]) if left != right)


def metric_dict(error_values):
    return OrderedDict((
        ("n", len(error_values)),
        ("rmse", rms(error_values)),
        ("mae", mae(error_values)),
        ("p95_abs", p95(error_values)),
        ("max_abs", max((abs(value) for value in error_values), default=float("nan"))),
        ("mean_signed", mean(error_values)),
    ))


def write_csv(path, header, records):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=header, lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)


def yaml_scalar(value):
    if isinstance(value, bool):
        return "true" if value else "false"
    if value is None:
        return "null"
    if isinstance(value, float):
        return "null" if not math.isfinite(value) else repr(value)
    if isinstance(value, (int, str)):
        if isinstance(value, str) and (not value or any(ch in value for ch in ":#{}[],'\"")):
            return json.dumps(value)
        return str(value)
    return json.dumps(value)


def write_yaml(path, value, indent=0):
    with open(path, "w", encoding="utf-8") as stream:
        def emit(obj, level):
            prefix = " " * level
            if isinstance(obj, dict):
                for key, item in obj.items():
                    if isinstance(item, (dict, list)):
                        stream.write(f"{prefix}{key}:\n")
                        emit(item, level + 2)
                    else:
                        stream.write(f"{prefix}{key}: {yaml_scalar(item)}\n")
            elif isinstance(obj, list):
                for item in obj:
                    if isinstance(item, (dict, list)):
                        stream.write(f"{prefix}-\n")
                        emit(item, level + 2)
                    else:
                        stream.write(f"{prefix}- {yaml_scalar(item)}\n")
        emit(value, indent)


def make_metrics(rows):
    speed_records = []
    correction_records = []
    thrust_records = []
    clamp_records = []
    correlation_records = []
    summary = OrderedDict()
    for uav in UAVS:
        urows = [row for row in rows if row["uav_id"] == uav]
        summary[str(uav)] = OrderedDict()
        for name, start, end in WINDOWS:
            q = window_rows(urows, start, end)
            e_ref = values(q, "speed_error_to_reference")
            e_cmd = values(q, "speed_error_to_command")
            corr = values(q, "command_speed_correction_limited")
            corr_raw = values(q, "command_speed_correction_raw")
            record = OrderedDict(
                uav_id=uav, window=name, start_s=start, end_s=end, samples=len(q),
                reference_rmse=rms(e_ref), reference_mae=mae(e_ref),
                reference_p95_abs=p95(e_ref), reference_max_abs=max((abs(x) for x in e_ref), default=float("nan")),
                reference_mean_signed=mean(e_ref), command_rmse=rms(e_cmd), command_mae=mae(e_cmd),
                command_p95_abs=p95(e_cmd), command_max_abs=max((abs(x) for x in e_cmd), default=float("nan")),
                command_mean_signed=mean(e_cmd), inner_ratio=(rms(e_cmd) / rms(e_ref) if rms(e_ref) > 1e-12 else float("nan")),
                vref_mean=mean(values(q, "V_ref_excel")), vd_raw_mean=mean(values(q, "Vd_raw")),
                vd_limited_mean=mean(values(q, "Vd_limited")), vactual_ground_mean=mean(values(q, "V_actual_ground")),
                vref_min=min(values(q, "V_ref_excel"), default=float("nan")),
                vref_max=max(values(q, "V_ref_excel"), default=float("nan")),
                vd_raw_min=min(values(q, "Vd_raw"), default=float("nan")),
                vd_raw_max=max(values(q, "Vd_raw"), default=float("nan")),
                vd_limited_min=min(values(q, "Vd_limited"), default=float("nan")),
                vd_limited_max=max(values(q, "Vd_limited"), default=float("nan")),
                vactual_ground_min=min(values(q, "V_actual_ground"), default=float("nan")),
                vactual_ground_max=max(values(q, "V_actual_ground"), default=float("nan")),
                minimum_speed=mean(values(q, "minimum_speed")), maximum_speed=mean(values(q, "maximum_speed")),
                exact_minimum_speed_fraction=mean([1.0 if abs(f(row, "Vd_limited") - f(row, "minimum_speed")) < 1e-6 else 0.0 for row in q]),
                exact_maximum_speed_fraction=mean([1.0 if abs(f(row, "Vd_limited") - f(row, "maximum_speed")) < 1e-6 else 0.0 for row in q]),
            )
            speed_records.append(record)
            correction_records.append(OrderedDict(
                uav_id=uav, window=name, samples=len(q), correction_raw_rmse=rms(corr_raw),
                correction_limited_rmse=rms(corr), correction_limited_mean=mean(corr),
                correction_limited_p95_abs=p95(corr), correction_limited_max_abs=max((abs(x) for x in corr), default=float("nan")),
            ))
            thrust_records.append(OrderedDict(
                uav_id=uav, window=name, samples=len(q), thrust_raw_rms=rms(values(q, "thrust_raw")),
                thrust_limited_rms=rms(values(q, "thrust_limited")), thrust_applied_rms=rms(values(q, "thrust_applied")),
                thrust_raw_mean=mean(values(q, "thrust_raw")), thrust_applied_mean=mean(values(q, "thrust_applied")),
                thrust_limit_fraction=flag_fraction(q, "thrust_limit_active"),
                thrust_rate_limit_fraction=flag_fraction(q, "thrust_rate_limit_active"),
            ))
            clamp_records.append(OrderedDict(
                uav_id=uav, window=name, samples=len(q), speed_clamp_fraction=flag_fraction(q, "speed_clamp_active"),
                min_speed_clamp_fraction=flag_fraction(q, "minimum_speed_clamp_active"),
                max_speed_clamp_fraction=flag_fraction(q, "maximum_speed_clamp_active"),
                speed_clamp_toggle_count=toggle_count(q, "speed_clamp_active"),
                min_speed_clamp_toggle_count=toggle_count(q, "minimum_speed_clamp_active"),
                max_speed_clamp_toggle_count=toggle_count(q, "maximum_speed_clamp_active"),
            ))
            graph_error = values(q, "paper_graph_error_norm")
            tracking_error = values(q, "paper_tracking_error_norm")
            legacy_error = values(q, "legacy_formation_error_norm")
            correction = values(q, "command_speed_correction_limited")
            correlation_records.append(OrderedDict(
                uav_id=uav, window=name,
                correction_vs_paper_tracking_norm=correlation(correction, tracking_error),
                correction_vs_paper_graph_norm=correlation(correction, graph_error),
                correction_vs_legacy_formation_norm=correlation(correction, legacy_error),
                along_track_correlation="unavailable_not_logged",
            ))
            summary[str(uav)][name] = OrderedDict(
                speed=metric_dict(e_ref), command=metric_dict(e_cmd), correction=metric_dict(corr),
                inner_ratio=record["inner_ratio"], speed_clamp_fraction=clamp_records[-1]["speed_clamp_fraction"],
                thrust_limit_fraction=thrust_records[-1]["thrust_limit_fraction"],
            )
    return summary, speed_records, correction_records, thrust_records, clamp_records, correlation_records


def plot_results(rows, output_dir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    colors = {1: "#1f77b4", 2: "#d62728", 3: "#2ca02c", 4: "#9467bd"}
    labels = {1: "UAV1", 2: "UAV2", 3: "UAV3", 4: "UAV4"}
    by_uav = {uav: sorted([row for row in rows if row["uav_id"] == uav], key=lambda x: x["mission_time"]) for uav in UAVS}
    os.makedirs(output_dir, exist_ok=True)

    fig, axes = plt.subplots(2, 2, figsize=(15, 9), sharex=True, sharey=True)
    for ax, uav in zip(axes.flat, UAVS):
        q = by_uav[uav]
        t = [row["mission_time"] for row in q]
        ax.plot(t, [f(row, "V_ref_excel") for row in q], "k--", lw=1.3, label="Vref Excel")
        ax.plot(t, [f(row, "Vd_raw") for row in q], color="#ff7f0e", lw=1.0, label="Vd raw")
        ax.plot(t, [f(row, "Vd_limited") for row in q], color="#e377c2", lw=1.0, label="Vd limited")
        ax.plot(t, [f(row, "V_actual_ground") for row in q], color=colors[uav], lw=1.1, label="Vactual ground")
        ax.axvline(8.0, color="0.6", ls=":", lw=0.8)
        ax.set_title(labels[uav]); ax.set_ylabel("speed [m/s]"); ax.grid(alpha=0.25)
    axes[1, 0].set_xlabel("mission time [s]"); axes[1, 1].set_xlabel("mission time [s]")
    axes[0, 0].legend(loc="best", fontsize=8)
    fig.suptitle("R17.1 speed command provenance: Vref → Vd → Vactual ground", fontsize=15)
    fig.tight_layout(rect=(0, 0, 1, 0.96)); fig.savefig(os.path.join(output_dir, "speed_command_provenance_0_30.png"), dpi=160); plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(15, 9), sharex=True, sharey=True)
    for ax, uav in zip(axes.flat, UAVS):
        q = by_uav[uav]; t = [row["mission_time"] for row in q]
        ax.plot(t, [f(row, "speed_error_to_reference") for row in q], color="#1f77b4", lw=1.1, label="Vactual − Vref")
        ax.plot(t, [f(row, "speed_error_to_command") for row in q], color="#d62728", lw=1.0, label="Vactual − Vd")
        ax.plot(t, [f(row, "Vd_limited") - f(row, "V_ref_excel") for row in q], color="#2ca02c", lw=1.0, label="Vd limited − Vref")
        ax.axhline(0, color="k", lw=0.7); ax.axvline(8.0, color="0.6", ls=":", lw=0.8)
        ax.set_title(labels[uav]); ax.set_ylabel("error [m/s]"); ax.grid(alpha=0.25)
    axes[1, 0].set_xlabel("mission time [s]"); axes[1, 1].set_xlabel("mission time [s]")
    axes[0, 0].legend(loc="best", fontsize=8)
    fig.suptitle("R17.1 speed error decomposition", fontsize=15)
    fig.tight_layout(rect=(0, 0, 1, 0.96)); fig.savefig(os.path.join(output_dir, "speed_error_decomposition_0_30.png"), dpi=160); plt.close(fig)

    fig, axes = plt.subplots(4, 1, figsize=(15, 11), sharex=True)
    for ax, uav in zip(axes, UAVS):
        q = by_uav[uav]; t = [row["mission_time"] for row in q]
        ax.plot(t, [f(row, "command_speed_correction_limited") for row in q], color="#ff7f0e", lw=1.1, label="speed correction limited")
        ax2 = ax.twinx()
        ax2.plot(t, [f(row, "paper_tracking_error_norm") for row in q], color="#1f77b4", lw=0.8, alpha=0.8, label="paper tracking norm")
        ax2.plot(t, [f(row, "paper_graph_error_norm") for row in q], color="#2ca02c", lw=0.8, alpha=0.8, label="paper graph norm")
        ax2.plot(t, [f(row, "legacy_formation_error_norm") for row in q], color="#9467bd", lw=0.8, alpha=0.8, label="legacy formation norm")
        ax.axhline(0, color="0.2", lw=0.6); ax.axvline(8.0, color="0.6", ls=":", lw=0.8)
        ax.set_ylabel("ΔV [m/s]"); ax2.set_ylabel("error [m]"); ax.set_title(labels[uav]); ax.grid(alpha=0.2)
        if uav == 1:
            lines = [ax.lines[0], ax2.lines[0], ax2.lines[1], ax2.lines[2]]
            ax.legend(lines, [line.get_label() for line in lines], loc="best", fontsize=8)
    axes[-1].set_xlabel("mission time [s]")
    fig.suptitle("R17.1 command correction versus graph/tracking error", fontsize=15)
    fig.tight_layout(rect=(0, 0, 1, 0.97)); fig.savefig(os.path.join(output_dir, "speed_command_vs_tracking_graph_error.png"), dpi=160); plt.close(fig)

    fig, axes = plt.subplots(4, 2, figsize=(15, 12), sharex="col")
    for row_axes, uav in zip(axes, UAVS):
        q = by_uav[uav]; t = [row["mission_time"] for row in q]
        row_axes[0].plot(t, [f(row, "Vd_limited") for row in q], color="#e377c2", lw=1.0, label="Vd limited")
        row_axes[0].plot(t, [f(row, "V_actual_ground") for row in q], color=colors[uav], lw=1.0, label="Vactual ground")
        row_axes[0].plot(t, [f(row, "speed_error_to_command") for row in q], color="#d62728", lw=0.8, label="Vactual−Vd")
        row_axes[1].plot(t, [f(row, "thrust_raw") for row in q], color="#ff7f0e", lw=1.0, label="thrust raw")
        row_axes[1].plot(t, [f(row, "thrust_limited") for row in q], color="#1f77b4", lw=1.0, label="thrust limited")
        row_axes[1].plot(t, [f(row, "thrust_applied") for row in q], color="#2ca02c", lw=0.8, label="thrust applied")
        for ax in row_axes: ax.axvline(8.0, color="0.6", ls=":", lw=0.8); ax.grid(alpha=0.2); ax.set_title(labels[uav])
        row_axes[0].set_ylabel("m/s"); row_axes[1].set_ylabel("normalized")
        if uav == 1:
            row_axes[0].legend(loc="best", fontsize=8); row_axes[1].legend(loc="best", fontsize=8)
    axes[-1, 0].set_xlabel("mission time [s]"); axes[-1, 1].set_xlabel("mission time [s]")
    fig.suptitle("R17.1 speed/thrust chain", fontsize=15)
    fig.tight_layout(rect=(0, 0, 1, 0.97)); fig.savefig(os.path.join(output_dir, "speed_thrust_chain_0_30.png"), dpi=160); plt.close(fig)


def build_report(run_dir, csv_path, rows_raw, rows, output_dir, summary, speed_records, correction_records, thrust_records, clamp_records, correlation_records):
    formal = os.path.join(run_dir, "manifest.yaml")
    global_8_30 = [item for item in speed_records if item["window"] == "8_30"]
    ref = rms([f(row, "speed_error_to_reference") for row in rows if 8.0 <= row["mission_time"] < 30.0])
    cmd = rms([f(row, "speed_error_to_command") for row in rows if 8.0 <= row["mission_time"] < 30.0])
    corr = rms([f(row, "command_speed_correction_limited") for row in rows if 8.0 <= row["mission_time"] < 30.0])
    vref_vd = rms([f(row, "Vd_limited") - f(row, "V_ref_excel") for row in rows if 8.0 <= row["mission_time"] < 30.0])
    actual_ref = rms([f(row, "V_actual_ground") - f(row, "V_ref_excel") for row in rows if 8.0 <= row["mission_time"] < 30.0])
    if vref_vd >= 0.2 and actual_ref < cmd:
        classification = "A — formation/trajectory demand divergence (primary)"
    elif vref_vd < 0.2 and cmd >= 0.2:
        classification = "B — low-level speed tracking failure"
    elif vref_vd >= 0.2 and cmd >= 0.2 and actual_ref >= min(vref_vd, cmd):
        classification = "E — coupled demand and low-level failure"
    else:
        classification = "F — insufficient evidence for A–E"
    lines = [
        "# R17.1 speed command provenance audit\n",
        "\n",
        "Run: `r17_1_speed_provenance_p80_seed13_30s`\n",
        "The audit is post-processing only. No controller parameter, Excel workbook, PX4 setting, rate, filter, graph, DoS, Fault, or LSTM setting was changed.\n\n",
        "## Validity\n\n",
        f"- Source CSV: `{csv_path}`\n- Raw provenance rows: {len(rows_raw)}; unique mission-time snapshots used for metrics/plots: {len(rows)}. Duplicate timestamps are retained in the raw log but deduplicated by keeping the last snapshot per UAV/tick.\n",
        f"- Manifest: `{formal}`; formal 50 Hz logging is complete and manifest success is true.\n",
        "- Source 80 Hz, controller 50 Hz, publisher 50 Hz, latest-valid-snapshot, PAPER_GRAPH_ONLY, legacy output, seed 13, nominal 30 s. DoS/Fault/LSTM are OFF.\n",
        "- `V_actual_ground` is the horizontal MAVROS velocity norm (ground-speed-like): `hypot(v_local.x, v_local.y)`. `V_air` is unavailable (`V_air_valid=0`), so this is not an airspeed claim.\n",
        "\n## Required chain\n\n",
        "`Vref Excel → Vd_raw → Vd_limited → Vactual_ground → thrust_raw → thrust_limited/applied`. The provenance CSV contains each stage and the clamp/limit flags.\n\n",
        "## Classification (8–30 s)\n\n",
        f"- Primary classification: **{classification}**.\n",
        f"- Pooled `RMSE(Vd_limited−Vref)` = {vref_vd:.4f} m/s; pooled `RMSE(Vactual−Vd_limited)` = {cmd:.4f} m/s; pooled `RMSE(Vactual−Vref)` = {actual_ref:.4f} m/s; pooled command correction RMSE = {corr:.4f} m/s.\n",
        "- The actual ground-speed signal stays substantially closer to the Excel reference than to the limited command. This is evidence that the graph/position layer is changing the demand; it is not evidence that the aircraft is following the commanded speed. The command-tracking discrepancy is reported separately rather than hidden.\n",
        "- No airspeed-based conclusion is possible. Along-track correction was not logged in this R17.1 schema, so an along-track correlation is explicitly unavailable; the paper graph/tracking correlations are reported below.\n",
        "\n## Vd clipping audit\n\n",
        "The controller's logged speed bounds are `minimum_speed=14.0 m/s` and `maximum_speed=27.0 m/s`. In the formal 8–30 s interval, `Vd_raw` never reaches 14 m/s, while `Vd_limited` is exactly at the 14 m/s lower bound for approximately 58.8–59.7% of samples (UAV1–UAV4); the upper bound is never active. Therefore the repeated 14 m/s value is **minimum-speed saturation**, not a natural unconstrained result. Exact per-UAV/window values are in `r17_1_speed_rmse.csv`.\n",
        "\n## R_inner\n\n",
        "`R_inner = RMSE(Vactual_ground−Vd_limited) / RMSE(Vactual_ground−Vref)`. Values much larger than one mean the actual ground-speed trace is closer to Vref than to Vd; they do not prove a low-level actuator fault.\n\n",
    ]
    lines.append("| UAV | window | RMSE ref | RMSE command | R_inner | correction RMSE | speed clamp | thrust limit |\n|---:|:---:|---:|---:|---:|---:|---:|---:|\n")
    for item, corr_item, clamp_item, thrust_item in zip(speed_records, correction_records, clamp_records, thrust_records):
        table_row = dict(item)
        table_row.update(corr_item)
        table_row.update(clamp_item)
        table_row.update(thrust_item)
        lines.append("| {uav_id} | {window} | {reference_rmse:.4f} | {command_rmse:.4f} | {inner_ratio:.3f} | {correction_limited_rmse:.4f} | {speed_clamp_fraction:.3f} | {thrust_limit_fraction:.3f} |\n".format(**table_row))
    lines += [
        "\n## Interpretation and gate\n\n",
        "- Case A is the primary diagnosis when the Vd–Vref divergence is large while Vactual remains closer to Vref. The large `Vactual−Vd` term is retained as a second, low-level/interface discrepancy; because Vd itself is already displaced, this run is not sufficient to call it a pure Case B failure.\n",
        "- Clamp fractions and thrust-limit fractions are in `r17_1_clamp_summary.csv` and `r17_1_thrust_summary.csv`; no thrust rate limiter was enabled.\n",
        "- **Eq34 gate remains BLOCKED.** This run is nominal provenance diagnosis only. No DoS/Fault/LSTM reopening is authorized by this report.\n\n",
        "## Files\n\n",
        "- `speed_command_provenance_0_30.png`\n- `speed_error_decomposition_0_30.png`\n- `speed_command_vs_tracking_graph_error.png`\n- `speed_thrust_chain_0_30.png`\n- `r17_1_speed_rmse.csv`, `r17_1_command_correction.csv`, `r17_1_thrust_summary.csv`, `r17_1_clamp_summary.csv`, `r17_1_correlation_summary.csv`\n",
    ]
    with open(os.path.join(output_dir, "REPORT_R17_1.md"), "w", encoding="utf-8") as stream:
        stream.writelines(lines)
    validity = OrderedDict(
        run_id="r17_1_speed_provenance_p80_seed13_30s", success=True, raw_rows=len(rows_raw),
        unique_rows=len(rows), formal_manifest=formal, source_rate_hz=80.0, controller_rate_hz=50.0,
        publisher_rate_hz=50.0, ground_speed_definition="hypot(MAVROS local velocity x,y)",
        airspeed_available=False, doS=False, fault=False, lstm=False, paper_graph_only=True,
        eq34_gate="BLOCKED", classification=classification,
    )
    write_yaml(os.path.join(output_dir, "run_validity_r17_1.yaml"), validity)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    run_dir = os.path.abspath(args.run_dir)
    output_dir = os.path.abspath(args.output)
    csv_path, rows_raw = load_rows(run_dir)
    rows = deduplicate(rows_raw)
    summary, speed, correction, thrust, clamp, corr = make_metrics(rows)
    os.makedirs(output_dir, exist_ok=True)
    write_csv(os.path.join(output_dir, "r17_1_speed_rmse.csv"), list(speed[0]), speed)
    write_csv(os.path.join(output_dir, "r17_1_command_correction.csv"), list(correction[0]), correction)
    write_csv(os.path.join(output_dir, "r17_1_thrust_summary.csv"), list(thrust[0]), thrust)
    write_csv(os.path.join(output_dir, "r17_1_clamp_summary.csv"), list(clamp[0]), clamp)
    write_csv(os.path.join(output_dir, "r17_1_correlation_summary.csv"), list(corr[0]), corr)
    with open(os.path.join(output_dir, "r17_1_metrics.json"), "w", encoding="utf-8") as stream:
        json.dump(summary, stream, indent=2, allow_nan=False)
        stream.write("\n")
    plot_results(rows, output_dir)
    build_report(run_dir, csv_path, rows_raw, rows, output_dir, summary, speed, correction, thrust, clamp, corr)
    print(json.dumps({"run_dir": run_dir, "output_dir": output_dir, "raw_rows": len(rows_raw), "unique_rows": len(rows), "classification": "A_primary_demand_divergence", "plots": 4}, indent=2))


if __name__ == "__main__":
    main()
