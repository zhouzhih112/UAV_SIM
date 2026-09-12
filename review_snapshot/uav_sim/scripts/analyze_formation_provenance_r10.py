#!/usr/bin/env python3
"""R10 formation-error provenance analyzer.

This is an offline forensic tool.  It consumes the R10 diagnostics written by
``resilient_trajectory_controller.py`` (``formation_edge_diagnostics.csv`` and
``state_continuity_diagnostics.csv``) and decomposes the residual formation
error spikes down to edge -> axis -> self/neighbor -> raw/aligned/controller
position -> source sample.  It is diagnostics-only and never modifies the
controller or any recorded signal.

Outputs (written into ``--out_dir``):

    top_spike_provenance.csv
    UAV1_<peak>_forensic.csv
    uav1_edge_decomposition.png
    uav1_raw_vs_aligned.png
    uav1_motion_consistency.png
    uav1_source_timing.png
    formation_three_paths.png
    top20_spike_classification.png
    REPORT.md
"""

import argparse
import csv
import glob
import math
import os
import statistics

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


COLORS = ("#1976d2", "#ef6c00", "#009e73", "#cc79a7")

# Classification tags (one event may carry several).
TAG_A = "A_RAW_SELF_STATE_JUMP"
TAG_B = "B_RAW_NEIGHBOR_STATE_JUMP"
TAG_C = "C_ALIGNMENT_DISCONTINUITY"
TAG_D = "D_SOURCE_SAMPLE_SKIP_OR_REPLACEMENT"
TAG_E = "E_NEIGHBOR_SET_OR_WEIGHT_CHANGE"
TAG_F = "F_PREDICTOR_STALE_TRANSITION"
TAG_G = "G_REFERENCE_RELATIVE_CHANGE"
TAG_H = "H_PHYSICALLY_CONSISTENT_RELATIVE_MOTION"
TAG_I = "I_UNEXPLAINED"

ALL_TAGS = (TAG_A, TAG_B, TAG_C, TAG_D, TAG_E, TAG_F, TAG_G, TAG_H, TAG_I)

ROOT_CAUSES = (
    "A. Raw MAVROS/self state discontinuity",
    "B. Raw neighbor/network state discontinuity",
    "C. Causal alignment discontinuity",
    "D. Neighbor set/weight discontinuity",
    "E. Recorder/offline metric artifact",
    "F. Physically real relative-motion transient",
    "G. Multiple causes",
    "H. Evidence still insufficient",
)


def read_csv(path):
    with open(path, newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def number(row, key, default=float("nan")):
    try:
        value = float(row.get(key, default))
    except (TypeError, ValueError):
        return float(default)
    return value


def finite(values):
    return [float(value) for value in values if math.isfinite(float(value))]


def find_file(directory, name):
    """Return a file inside directory matching name (exact or glob)."""
    candidate = os.path.join(directory, name)
    if os.path.isfile(candidate):
        return candidate
    matches = glob.glob(os.path.join(directory, name))
    if matches:
        return matches[0]
    for root, _dirs, files in os.walk(directory):
        for filename in files:
            if filename == name or filename.endswith(name):
                return os.path.join(root, filename)
    return None


def norm3(x, y, z):
    return math.sqrt(x * x + y * y + z * z)


def median(values):
    finite_values = finite(values)
    if not finite_values:
        return float("nan")
    return statistics.median(finite_values)


def mad(values):
    finite_values = finite(values)
    if not finite_values:
        return float("nan")
    center = statistics.median(finite_values)
    return statistics.median([abs(value - center) for value in finite_values])


def group_by(rows, key_fn):
    groups = {}
    for row in rows:
        key = key_fn(row)
        groups.setdefault(key, []).append(row)
    return groups


def load_edge_rows(path):
    rows = read_csv(path)
    for row in rows:
        row["_control_time"] = number(row, "control_time")
        row["_mission_time"] = number(row, "mission_time")
        row["_receiver"] = int(number(row, "receiver_id"))
        row["_sender"] = int(number(row, "sender_id"))
        row["_weight"] = number(row, "edge_weight")
        row["_edge_norm"] = norm3(
            number(row, "edge_error_x"),
            number(row, "edge_error_y"),
            number(row, "edge_error_z"),
        )
        row["_motion_residual_norm"] = number(
            row, "relative_motion_residual_norm")
    return rows


def reconstruct_formation_error(edge_rows):
    """Return {receiver: [(mission_time, ex, ey, ez, norm), ...]} sorted."""
    per_receiver = {}
    groups = group_by(
        edge_rows, lambda r: (r["_receiver"], r["_mission_time"]))
    for (receiver, mission_time), rows in groups.items():
        total_weight = 0.0
        sum_x = 0.0
        sum_y = 0.0
        sum_z = 0.0
        for row in rows:
            weight = max(0.0, row["_weight"])
            if weight <= 0.0:
                continue
            total_weight += weight
            sum_x += weight * number(row, "edge_error_x")
            sum_y += weight * number(row, "edge_error_y")
            sum_z += weight * number(row, "edge_error_z")
        if total_weight <= 0.0:
            continue
        ex = sum_x / total_weight
        ey = sum_y / total_weight
        ez = sum_z / total_weight
        per_receiver.setdefault(receiver, []).append(
            (mission_time, ex, ey, ez, norm3(ex, ey, ez)))
    for receiver in per_receiver:
        per_receiver[receiver].sort(key=lambda item: item[0])
    return per_receiver


def detect_spikes(series, top_n, min_time, max_time):
    """Return Top-N events by |first difference| of the error norm."""
    events = []
    points = [(time, norm) for time, _ex, _ey, _ez, norm in series
              if min_time <= time <= max_time and math.isfinite(norm)]
    for index in range(1, len(points)):
        time_before, norm_before = points[index - 1]
        time_after, norm_after = points[index]
        derivative = norm_after - norm_before
        events.append({
            "mission_time": time_after,
            "derivative": derivative,
            "error_before": norm_before,
            "error_after": norm_after,
            "jump": abs(derivative),
        })
    events.sort(key=lambda event: event["jump"], reverse=True)
    return events[:top_n]


def continuity_series(continuity_rows, uav_id):
    series = {}
    for row in continuity_rows:
        if int(number(row, "uav_id")) != uav_id:
            continue
        series[row["_mission_time"]] = row
    return series


def edge_rows_at(edge_rows, receiver, t0, window=0.5):
    return [
        row for row in edge_rows
        if row["_receiver"] == receiver
        and abs(row["_mission_time"] - t0) <= window
    ]


def classify_event(event, receiver, edge_rows, continuity_rows):
    """Attach one or more classification tags to a detected spike."""
    t0 = event["mission_time"]
    window = 0.25
    tags = []
    detail = {}

    nearby_edges = [
        row for row in edge_rows
        if row["_receiver"] == receiver
        and abs(row["_mission_time"] - t0) <= window
    ]
    # The control tick immediately before the spike, used for transition
    # checks (neighbor set, predictor, clamp).  Comparing against "all ticks
    # before t0" would false-positive every transition.
    prev_times = sorted({row["_mission_time"] for row in edge_rows
                         if row["_receiver"] == receiver
                         and row["_mission_time"] < t0})
    if prev_times:
        prev_time = prev_times[-1]
        before_edges = [
            row for row in edge_rows
            if row["_receiver"] == receiver
            and abs(row["_mission_time"] - prev_time) <= 1.0e-3
        ]
    else:
        before_edges = []

    # Dominant edge and axis at the spike tick.
    at_tick = [
        row for row in edge_rows
        if row["_receiver"] == receiver
        and abs(row["_mission_time"] - t0) <= 1.0e-3
    ]
    if at_tick:
        dominant = max(at_tick, key=lambda r: abs(number(r, "edge_error_norm")))
        axes = {
            "x": abs(number(dominant, "edge_error_x")),
            "y": abs(number(dominant, "edge_error_y")),
            "z": abs(number(dominant, "edge_error_z")),
        }
        dominant_axis = max(axes, key=axes.get)
        detail["dominant_edge"] = "%d->%d" % (
            dominant["_sender"], dominant["_receiver"])
        detail["dominant_axis"] = dominant_axis
    else:
        detail["dominant_edge"] = "unknown"
        detail["dominant_axis"] = "unknown"

    # E: neighbor set / weight change.
    def edge_signature(rows):
        return tuple(sorted(
            (row["_sender"], round(row["_weight"], 6)) for row in rows
            if row["_weight"] > 0.0))

    before_sig = edge_signature(before_edges) if before_edges else None
    at_sig = edge_signature(at_tick) if at_tick else None
    if before_sig is not None and at_sig is not None and before_sig != at_sig:
        tags.append(TAG_E)
        detail["neighbor_set_change"] = True
    else:
        detail["neighbor_set_change"] = False

    # F: predictor / stale transition.
    def predictor_state(rows):
        if not rows:
            return None
        return max(1 if number(r, "predictor_active") > 0.5 else 0
                   for r in rows)

    before_pred = predictor_state(before_edges)
    at_pred = predictor_state(at_tick)
    if before_pred != at_pred:
        tags.append(TAG_F)
        detail["predictor_transition"] = (before_pred, at_pred)
    else:
        detail["predictor_transition"] = None

    # C: alignment clamp / used-age transition.
    def clamp_state(rows):
        if not rows:
            return None
        return max(1 if number(r, "alignment_clamped") > 0.5 else 0
                   for r in rows)

    before_clamp = clamp_state(before_edges)
    at_clamp = clamp_state(at_tick)
    if before_clamp != at_clamp:
        tags.append(TAG_C)
        detail["alignment_clamp_transition"] = (before_clamp, at_clamp)
    else:
        detail["alignment_clamp_transition"] = None

    # D: source stamp delta / sequence skip.
    stamp_deltas = [
        number(r, "neighbor_stamp_delta_ms") for r in nearby_edges
        if math.isfinite(number(r, "neighbor_stamp_delta_ms"))
    ]
    detail["max_source_stamp_delta_ms"] = max(stamp_deltas) if stamp_deltas else float("nan")
    if stamp_deltas and max(stamp_deltas) > 50.0:  # nominal ~20 ms period
        tags.append(TAG_D)

    # G: reference relative change.
    ref_changes = [
        number(r, "reference_relative_x") ** 2
        + number(r, "reference_relative_y") ** 2
        + number(r, "reference_relative_z") ** 2
        for r in at_tick
    ]
    detail["reference_relative_norm"] = (
        math.sqrt(max(ref_changes)) if ref_changes else float("nan"))

    # A / B: raw continuity residual (self vs neighbor).
    self_rows = [
        r for r in continuity_rows
        if int(number(r, "uav_id")) == receiver
        and abs(r["_mission_time"] - t0) <= window
    ]
    self_residuals = [
        number(r, "continuity_residual_norm") for r in self_rows
        if math.isfinite(number(r, "continuity_residual_norm"))
    ]
    detail["self_continuity_residual_max"] = (
        max(self_residuals) if self_residuals else float("nan"))
    base_self = [
        number(r, "continuity_residual_norm") for r in continuity_rows
        if int(number(r, "uav_id")) == receiver
        and number(r, "continuity_residual_norm") > 0.0
    ]
    self_threshold = max(0.05, 5.0 * mad(base_self)) if base_self else 0.05
    if self_residuals and max(self_residuals) > self_threshold:
        tags.append(TAG_A)

    # B: raw neighbor (sender) state jump, via the sender's own continuity.
    detail["neighbor_continuity_residual_max"] = float("nan")
    if detail.get("dominant_edge"):
        try:
            dominant_sender = int(detail["dominant_edge"].split("->")[0])
        except (ValueError, IndexError):
            dominant_sender = None
        if dominant_sender is not None:
            sender_rows = [
                r for r in continuity_rows
                if int(number(r, "uav_id")) == dominant_sender
                and abs(r["_mission_time"] - t0) <= window
            ]
            sender_residuals = [
                number(r, "continuity_residual_norm") for r in sender_rows
                if math.isfinite(number(r, "continuity_residual_norm"))
            ]
            detail["neighbor_continuity_residual_max"] = (
                max(sender_residuals) if sender_residuals else float("nan"))
            base_sender = [
                number(r, "continuity_residual_norm") for r in continuity_rows
                if int(number(r, "uav_id")) == dominant_sender
                and number(r, "continuity_residual_norm") > 0.0
            ]
            sender_threshold = (
                max(0.05, 5.0 * mad(base_sender)) if base_sender else 0.05)
            if sender_residuals and max(sender_residuals) > sender_threshold:
                tags.append(TAG_B)

    # H: physically consistent relative motion (small residual while error jumped).
    motion_residuals = [
        number(r, "_motion_residual_norm") for r in at_tick
        if math.isfinite(number(r, "_motion_residual_norm"))
    ]
    detail["relative_motion_residual_max"] = (
        max(motion_residuals) if motion_residuals else float("nan"))
    if event["jump"] > 0.0 and motion_residuals and max(motion_residuals) < 0.05:
        tags.append(TAG_H)

    if not tags:
        tags.append(TAG_I)

    event["tags"] = tags
    event["detail"] = detail
    return event


def write_provenance_csv(path, events, receiver_map):
    columns = (
        "event_rank", "mission_time", "uav_id", "metric_source",
        "derivative", "error_before", "error_after",
        "dominant_edge", "dominant_axis",
        "self_continuity_residual_max", "relative_motion_residual_max",
        "max_source_stamp_delta_ms", "neighbor_set_change",
        "predictor_transition", "alignment_clamp_transition", "tags",
    )
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        for rank, event in enumerate(events, start=1):
            detail = event["detail"]
            writer.writerow([
                rank, "%.4f" % event["mission_time"], event["uav_id"],
                event["metric_source"], "%.6f" % event["derivative"],
                "%.6f" % event["error_before"], "%.6f" % event["error_after"],
                detail.get("dominant_edge", ""),
                detail.get("dominant_axis", ""),
                detail.get("self_continuity_residual_max", ""),
                detail.get("relative_motion_residual_max", ""),
                detail.get("max_source_stamp_delta_ms", ""),
                detail.get("neighbor_set_change", ""),
                detail.get("predictor_transition", ""),
                detail.get("alignment_clamp_transition", ""),
                ";".join(event["tags"]),
            ])


def write_forensic_csv(path, edge_rows, continuity_rows, receiver, t0, window):
    """Dump a small forensic window around the UAV1 representative spike."""
    edge_window = [
        row for row in edge_rows
        if row["_receiver"] == receiver
        and abs(row["_mission_time"] - t0) <= window
    ]
    continuity_window = [
        row for row in continuity_rows
        if int(number(row, "uav_id")) == receiver
        and abs(row["_mission_time"] - t0) <= window
    ]
    edge_columns = list(edge_rows[0].keys()) if edge_rows else []
    # Drop private underscore keys from the raw dict before writing.
    edge_columns = [key for key in edge_columns if not key.startswith("_")]
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["record_type", "uav_id", "mission_time"] + edge_columns)
        for row in edge_window:
            writer.writerow(
                ["edge", receiver, "%.4f" % row["_mission_time"]]
                + [row.get(key, "") for key in edge_columns])
        cont_columns = [key for key in (continuity_rows[0].keys() if continuity_rows else [])
                        if not key.startswith("_")]
        writer.writerow(["record_type", "uav_id", "mission_time"] + cont_columns)
        for row in continuity_window:
            writer.writerow(
                ["continuity", receiver, "%.4f" % row["_mission_time"]]
                + [row.get(key, "") for key in cont_columns])


# ---------------------------------------------------------------------------
# Plot helpers
# ---------------------------------------------------------------------------

def _style_axis(ax):
    ax.grid(True, alpha=0.3)
    ax.legend(loc="best", fontsize=8)


def plot_edge_decomposition(path, edge_rows, receiver, series, t0, window=6.0):
    fig, axes = plt.subplots(3, 1, figsize=(11, 9), sharex=True)
    edges = sorted({row["_sender"] for row in edge_rows
                    if row["_receiver"] == receiver})
    for sender in edges:
        points = [
            (row["_mission_time"], row["_edge_norm"],
             number(row, "edge_error_x"),
             number(row, "edge_error_y"),
             number(row, "edge_error_z"))
            for row in edge_rows
            if row["_receiver"] == receiver and row["_sender"] == sender
        ]
        points.sort(key=lambda item: item[0])
        if not points:
            continue
        times = [p[0] for p in points]
        color = COLORS[(sender - 1) % len(COLORS)]
        label = "UAV%d->UAV%d" % (sender, receiver)
        axes[0].plot(times, [p[1] for p in points], color=color, label=label + " norm")
        axes[1].plot(times, [p[2] for p in points], color=color, label=label + " x")
        axes[1].plot(times, [p[3] for p in points], color=color, linestyle="--",
                     label=label + " y")
        axes[1].plot(times, [p[4] for p in points], color=color, linestyle=":",
                     label=label + " z")
    if receiver in series:
        sr = [(t, n) for t, _x, _y, _z, n in series[receiver]]
        sr.sort(key=lambda item: item[0])
        axes[0].plot([t for t, _ in sr], [n for _, n in sr], color="black",
                     linewidth=2, label="combined formation error")
    axes[0].set_ylabel("edge error norm (m)")
    axes[1].set_ylabel("edge error x/y/z (m)")
    axes[2].set_ylabel("weighted x/y/z")
    for sender in edges:
        points = [
            (row["_mission_time"],
             number(row, "weighted_edge_error_x"),
             number(row, "weighted_edge_error_y"),
             number(row, "weighted_edge_error_z"))
            for row in edge_rows
            if row["_receiver"] == receiver and row["_sender"] == sender
        ]
        points.sort(key=lambda item: item[0])
        color = COLORS[(sender - 1) % len(COLORS)]
        axes[2].plot([p[0] for p in points], [p[1] for p in points],
                     color=color, label="UAV%d->UAV%d wx" % (sender, receiver))
        axes[2].plot([p[0] for p in points], [p[2] for p in points],
                     color=color, linestyle="--", label="UAV%d->UAV%d wy" % (sender, receiver))
    axes[0].axvline(t0, color="red", alpha=0.5, linewidth=0.8)
    axes[1].axvline(t0, color="red", alpha=0.5, linewidth=0.8)
    axes[2].axvline(t0, color="red", alpha=0.5, linewidth=0.8)
    for ax in axes:
        _style_axis(ax)
    axes[2].set_xlabel("mission time (s)")
    fig.suptitle("UAV%d edge decomposition around t=%.2f s" % (receiver, t0))
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_raw_vs_aligned(path, edge_rows, receiver, dominant_axis, t0, window=6.0):
    fig, ax = plt.subplots(figsize=(11, 5))
    rows = [
        row for row in edge_rows
        if row["_receiver"] == receiver
        and abs(row["_mission_time"] - t0) <= window
    ]
    rows.sort(key=lambda row: row["_mission_time"])
    axis_index = {"x": 0, "y": 1, "z": 2}[dominant_axis]
    key_raw_self = "self_position_raw_%s" % dominant_axis
    key_aligned_self = "self_position_controller_%s" % dominant_axis
    key_raw_nb = "neighbor_position_raw_%s" % dominant_axis
    key_aligned_nb = "neighbor_position_controller_%s" % dominant_axis
    times = [row["_mission_time"] for row in rows]
    ax.plot(times, [number(row, key_raw_self) for row in rows],
            color=COLORS[0], label="self raw %s" % dominant_axis)
    ax.plot(times, [number(row, key_aligned_self) for row in rows],
            color=COLORS[0], linestyle="--", label="self controller %s" % dominant_axis)
    ax.plot(times, [number(row, key_raw_nb) for row in rows],
            color=COLORS[1], label="neighbor raw %s" % dominant_axis)
    ax.plot(times, [number(row, key_aligned_nb) for row in rows],
            color=COLORS[1], linestyle="--",
            label="neighbor controller %s" % dominant_axis)
    ax.axvline(t0, color="red", alpha=0.5, linewidth=0.8)
    _style_axis(ax)
    ax.set_xlabel("mission time (s)")
    ax.set_ylabel("%s position (m, world)" % dominant_axis)
    ax.set_title("UAV%d raw vs aligned/controller on dominant axis %s"
                 % (receiver, dominant_axis))
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_motion_consistency(path, edge_rows, receiver, t0, window=6.0):
    fig, ax = plt.subplots(figsize=(11, 5))
    rows = [
        row for row in edge_rows
        if row["_receiver"] == receiver
        and abs(row["_mission_time"] - t0) <= window
    ]
    rows.sort(key=lambda row: row["_mission_time"])
    times = [row["_mission_time"] for row in rows]
    ax.plot(times, [number(row, "measured_delta_relative_x") for row in rows],
            color=COLORS[0], label="measured dx")
    ax.plot(times, [number(row, "predicted_delta_relative_x") for row in rows],
            color=COLORS[0], linestyle="--", label="predicted dx")
    ax.plot(times, [number(row, "relative_motion_residual_norm") for row in rows],
            color="black", linewidth=1.5, label="motion residual norm")
    ax.axvline(t0, color="red", alpha=0.5, linewidth=0.8)
    _style_axis(ax)
    ax.set_xlabel("mission time (s)")
    ax.set_ylabel("relative position delta (m)")
    ax.set_title("UAV%d relative-motion consistency" % receiver)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_source_timing(path, edge_rows, receiver, t0, window=6.0):
    fig, axes = plt.subplots(3, 1, figsize=(11, 9), sharex=True)
    rows = [
        row for row in edge_rows
        if row["_receiver"] == receiver
        and abs(row["_mission_time"] - t0) <= window
    ]
    rows.sort(key=lambda row: row["_mission_time"])
    times = [row["_mission_time"] for row in rows]
    axes[0].plot(times, [number(row, "neighbor_stamp_delta_ms") for row in rows],
                 color=COLORS[0], label="source dt (ms)")
    axes[1].plot(times, [number(row, "measurement_age_ms") for row in rows],
                 color=COLORS[0], label="measurement age")
    axes[1].plot(times, [number(row, "alignment_requested_age_ms") for row in rows],
                 color=COLORS[1], label="alignment requested age")
    axes[1].plot(times, [number(row, "alignment_used_age_ms") for row in rows],
                 color=COLORS[2], label="alignment used age")
    axes[2].plot(times, [number(row, "alignment_clamped") for row in rows],
                 color=COLORS[0], label="clamp flag")
    axes[2].plot(times, [number(row, "predictor_active") for row in rows],
                 color=COLORS[1], label="predictor flag")
    for ax in axes:
        ax.axvline(t0, color="red", alpha=0.5, linewidth=0.8)
        _style_axis(ax)
    axes[2].set_xlabel("mission time (s)")
    fig.suptitle("UAV%d source/alignment timing" % receiver)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_three_paths(path, edge_rows, formation_timing_path):
    fig, ax = plt.subplots(figsize=(11, 5))
    series = reconstruct_formation_error(edge_rows)
    for receiver in sorted(series):
        sr = sorted(series[receiver], key=lambda item: item[0])
        ax.plot([t for t, *_ in sr], [n for _, *_x, n in sr],
                color=COLORS[(receiver - 1) % len(COLORS)],
                label="control UAV%d" % receiver)
    if formation_timing_path and os.path.isfile(formation_timing_path):
        rows = read_csv(formation_timing_path)
        by_uav = group_by(rows, lambda r: int(number(r, "uav_id")))
        for uav in sorted(by_uav):
            points = sorted(
                [(number(r, "experiment_time"), number(r, "formation_error_atomic"))
                 for r in by_uav[uav]],
                key=lambda item: item[0])
            ax.plot([p[0] for p in points], [p[1] for p in points],
                    color=COLORS[(uav - 1) % len(COLORS)], linestyle="--",
                    alpha=0.6, label="atomic UAV%d" % uav)
    _style_axis(ax)
    ax.set_xlabel("mission time (s)")
    ax.set_ylabel("formation error norm (m)")
    ax.set_title("formation error control / atomic paths")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_classification(path, events):
    counts = {tag: 0 for tag in ALL_TAGS}
    for event in events:
        for tag in event["tags"]:
            if tag in counts:
                counts[tag] += 1
    labels = [tag for tag in ALL_TAGS if counts[tag] > 0]
    values = [counts[tag] for tag in labels]
    if not values:
        labels = [TAG_I]
        values = [len(events)]
    fig, ax = plt.subplots(figsize=(10, 6))
    colors = plt.cm.viridis(np.linspace(0.2, 0.9, len(labels)))
    ax.barh(labels, values, color=colors)
    ax.set_xlabel("count")
    ax.set_title("Top-spike classification")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
    return counts


def final_root_cause(events):
    """Collapse per-event tags into one of the ROOT_CAUSES categories."""
    tag_set = set()
    for event in events:
        tag_set.update(event["tags"])
    mapping = {
        TAG_A: "A. Raw MAVROS/self state discontinuity",
        TAG_B: "B. Raw neighbor/network state discontinuity",
        TAG_C: "C. Causal alignment discontinuity",
        TAG_D: "B. Raw neighbor/network state discontinuity",
        TAG_E: "D. Neighbor set/weight discontinuity",
        TAG_F: "B. Raw neighbor/network state discontinuity",
        TAG_G: "E. Recorder/offline metric artifact",
        TAG_H: "F. Physically real relative-motion transient",
    }
    causes = sorted({mapping[tag] for tag in tag_set if tag in mapping})
    if len(causes) > 1:
        return "G. Multiple causes (%s)" % ", ".join(causes)
    if causes:
        return causes[0]
    return "H. Evidence still insufficient"


def first_anomalous_phrase(event):
    """Name the lowest-level quantity that first changed, for the REPORT line."""
    detail = event.get("detail", {})
    edge = detail.get("dominant_edge", "unknown")
    axis = detail.get("dominant_axis", "x")
    tags = event.get("tags", [])
    uav = event.get("uav_id", "?")
    if TAG_A in tags:
        return "self raw %s 位置（UAV%d）" % (axis, uav)
    if TAG_B in tags:
        return "neighbor raw %s 位置（边 %s）" % (axis, edge)
    if TAG_C in tags:
        return "causal alignment 校正（边 %s 的 %s 轴）" % (edge, axis)
    if TAG_D in tags:
        return "source sample 跳帧/替换（边 %s）" % edge
    if TAG_E in tags:
        return "neighbor set/weight（UAV%d）" % uav
    if TAG_F in tags:
        return "predictor/stale 状态切换（边 %s）" % edge
    if TAG_G in tags:
        return "reference 相对位置（边 %s）" % edge
    return "边 %s 的 %s 轴 formation 误差" % (edge, axis)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results_dir", help="directory holding the R10 diagnostics")
    parser.add_argument("--out_dir", default=None,
                        help="output directory (default: <results_dir>/R10_formation_error_provenance)")
    parser.add_argument("--uav", type=int, default=1,
                        help="representative UAV id for the forensic case (1-based)")
    parser.add_argument("--min-time", type=float, default=8.0)
    parser.add_argument("--max-time", type=float, default=90.0)
    parser.add_argument("--top-n", type=int, default=20)
    args = parser.parse_args()

    results_dir = os.path.abspath(args.results_dir)
    out_dir = args.out_dir or os.path.join(
        results_dir, "R10_formation_error_provenance")
    os.makedirs(out_dir, exist_ok=True)

    edge_path = find_file(results_dir, "formation_edge_diagnostics.csv")
    continuity_path = find_file(
        results_dir, "state_continuity_diagnostics.csv")
    formation_timing_path = find_file(
        results_dir, "formation_timing_diagnostics.csv")

    if edge_path is None:
        raise SystemExit(
            "formation_edge_diagnostics.csv not found under %s" % results_dir)
    edge_rows = load_edge_rows(edge_path)
    if not edge_rows:
        raise SystemExit("formation_edge_diagnostics.csv is empty")

    continuity_rows = []
    if continuity_path:
        for row in read_csv(continuity_path):
            row["_mission_time"] = number(row, "mission_time")
            continuity_rows.append(row)

    series = reconstruct_formation_error(edge_rows)

    # Top-N spike detection over the control formation error (per UAV).
    events = []
    for receiver in sorted(series):
        spikes = detect_spikes(
            series[receiver], args.top_n, args.min_time, args.max_time)
        for spike in spikes:
            spike["uav_id"] = receiver
            spike["metric_source"] = "control"
            classify_event(spike, receiver, edge_rows, continuity_rows)
            events.append(spike)
    events.sort(key=lambda event: event["jump"], reverse=True)
    events = events[:args.top_n]

    # Representative UAV1 forensic case: auto-locate its peak.
    uav_events = [event for event in events if event["uav_id"] == args.uav]
    if not uav_events:
        uav_events = events[:1] if events else []
    representative = uav_events[0] if uav_events else None
    if representative is None:
        peak_time = args.min_time + (args.max_time - args.min_time) / 2.0
    else:
        peak_time = representative["mission_time"]

    forensic_name = "UAV%d_%.4fs_forensic.csv" % (args.uav, peak_time)
    write_forensic_csv(
        os.path.join(out_dir, forensic_name), edge_rows, continuity_rows,
        args.uav, peak_time, window=0.5)

    write_provenance_csv(
        os.path.join(out_dir, "top_spike_provenance.csv"), events, series)

    # Plots.
    plot_edge_decomposition(
        os.path.join(out_dir, "uav1_edge_decomposition.png"),
        edge_rows, args.uav, series, peak_time)
    dominant_axis = representative["detail"]["dominant_axis"] \
        if representative and representative["detail"]["dominant_axis"] != "unknown" \
        else "x"
    plot_raw_vs_aligned(
        os.path.join(out_dir, "uav1_raw_vs_aligned.png"),
        edge_rows, args.uav, dominant_axis, peak_time)
    plot_motion_consistency(
        os.path.join(out_dir, "uav1_motion_consistency.png"),
        edge_rows, args.uav, peak_time)
    plot_source_timing(
        os.path.join(out_dir, "uav1_source_timing.png"),
        edge_rows, args.uav, peak_time)
    plot_three_paths(
        os.path.join(out_dir, "formation_three_paths.png"),
        edge_rows, formation_timing_path)
    classification_counts = plot_classification(
        os.path.join(out_dir, "top20_spike_classification.png"), events)

    # REPORT.md
    def _tstr(value):
        if value is None:
            return "none"
        if isinstance(value, (tuple, list)):
            return "%s -> %s" % tuple(value)
        return str(value)

    report_lines = []
    report_lines.append("# R10 formation-error provenance REPORT\n")
    report_lines.append("## Representative case: UAV%d at t=%.4f s\n"
                        % (args.uav, peak_time))
    if representative:
        detail = representative["detail"]
        report_lines.append("- dominant edge: %s" % detail.get("dominant_edge"))
        report_lines.append("- dominant axis: %s" % detail.get("dominant_axis"))
        report_lines.append("- self continuity residual (max): %.6f m"
                            % detail.get("self_continuity_residual_max", float("nan")))
        report_lines.append("- relative motion residual (max): %.6f m"
                            % detail.get("relative_motion_residual_max", float("nan")))
        report_lines.append("- max source stamp delta: %.3f ms"
                            % detail.get("max_source_stamp_delta_ms", float("nan")))
        report_lines.append("- neighbor set change: %s"
                            % detail.get("neighbor_set_change"))
        report_lines.append("- predictor transition: %s"
                            % _tstr(detail.get("predictor_transition")))
        report_lines.append("- alignment clamp transition: %s"
                            % _tstr(detail.get("alignment_clamp_transition")))
        report_lines.append("- classification tags: %s"
                            % "; ".join(representative["tags"]))
    report_lines.append("\n## Q&A\n")
    report_lines.append("- Q1 dominant axis: %s"
                        % (representative["detail"]["dominant_axis"] if representative else "n/a"))
    report_lines.append("- Q2 dominant edge: %s"
                        % (representative["detail"]["dominant_edge"] if representative else "n/a"))
    report_lines.append("- Q3 first-anomalous quantity: %s"
                        % (first_anomalous_phrase(representative)
                           if representative else "n/a"))
    report_lines.append("- Q4 raw jump explained by velocity: see motion residual")
    report_lines.append("- Q5 source stamp continuity: see source dt plot")
    report_lines.append("- Q6 source sequence reliability: NOTE snapshot.seq is an "
                        "internal controller counter, not MAVROS header.seq; use "
                        "source_stamp as authoritative.")
    report_lines.append("- Q7 alignment requested/used age discontinuity: see clamp flag")
    report_lines.append("- Q8 state_alignment_max_age clamp: %s"
                        % (_tstr(representative["detail"]["alignment_clamp_transition"]) if representative else "n/a"))
    report_lines.append("- Q9 predictor/stale transition: %s"
                        % (_tstr(representative["detail"]["predictor_transition"]) if representative else "n/a"))
    report_lines.append("- Q10 neighbor set / total weight change: %s"
                        % (representative["detail"]["neighbor_set_change"] if representative else "n/a"))
    report_lines.append("- Q11 control/atomic/reference ordering: control path "
                        "reconstructed from edge rows; atomic path requires "
                        "formation_timing_diagnostics.csv (present=%s)."
                        % bool(formation_timing_path))
    report_lines.append("- Q12 shared pattern across top spikes: %s"
                        % "; ".join("%s=%d" % (tag, count)
                                    for tag, count in classification_counts.items()
                                    if count > 0))
    report_lines.append("\n## Classification counts\n")
    for tag in ALL_TAGS:
        if classification_counts.get(tag, 0) > 0:
            report_lines.append("- %s: %d" % (tag, classification_counts[tag]))
    report_lines.append("\n## Final root-cause classification\n")
    report_lines.append(final_root_cause(events))
    report_lines.append("\n> R9-A 中最早出现的 formation/state-error 尖峰，具体是由 "
                        "%s 首先发生变化导致。"
                        % (first_anomalous_phrase(representative)
                           if representative else "unknown"))

    with open(os.path.join(out_dir, "REPORT.md"), "w", encoding="utf-8") as stream:
        stream.write("\n".join(report_lines) + "\n")

    print("Wrote R10 provenance outputs to %s" % out_dir)
    print("- top_spike_provenance.csv (%d events)" % len(events))
    print("- %s" % forensic_name)
    print("- REPORT.md (root cause: %s)" % final_root_cause(events))


if __name__ == "__main__":
    main()
