#!/usr/bin/env python3
"""R10.1 nominal-spike forensic analyzer.

Offline forensic tool for the R10 formation-error provenance diagnostics.
It consumes ``formation_edge_diagnostics.csv``, ``state_continuity_diagnostics.csv``
and (optionally) ``formation_timing_diagnostics.csv`` written by
``resilient_trajectory_controller.py``, and answers *which* lowest-level quantity
changed *first* before a residual formation-error spike.

R10.1 changes versus the original R10 analyzer (commit 9ef0a78):

* source-gap / predictor / clamp / weight attribution is now computed on the
  dominant edge only (receiver + dominant sender), never aggregated across
  every edge of the receiver;
* ``neighbor_set_change`` is split into ``neighbor_membership_change``,
  ``dominant_edge_weight_change`` and ``total_weight_change``;
* the tag-priority "first anomalous quantity" logic is replaced by a genuine
  tick-ordered detector ``determine_first_anomaly`` (per-signal |delta| vs a
  median+6*MAD baseline with a physical floor);
* ``--target-time`` forensic mode pins the analysis to a requested mission time
  (e.g. the historical R9-A UAV1 ~30.24 s spike) instead of auto-picking the
  top global spike;
* a ``## Run validity`` section verifies the run is strictly nominal before any
  nominal root cause is written.

This tool is diagnostics-only and never modifies the controller or any recorded
signal.
"""

import argparse
import csv
import glob
import math
import os
import statistics

import yaml

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


COLORS = ("#1976d2", "#ef6c00", "#009e73", "#cc79a7")

# R10.1 final classification categories (spec section 43).
CAT_A = "A. Raw self-state discontinuity"
CAT_B = "B. Raw neighbor-state discontinuity"
CAT_C = "C. Network sample replacement / stale-state transition"
CAT_D = "D. Causal alignment boundary"
CAT_E = "E. Predictor/weight transition"
CAT_F = "F. Offline/reference metric artifact"
CAT_G = "G. Physically real relative-motion transient"
CAT_H = "H. Mixed"
CAT_I = "I. Evidence insufficient"

# First-anomaly layers (spec section 15).
LAYER_SELF_RAW = "self_raw"
LAYER_NEIGHBOR_RAW = "neighbor_raw"
LAYER_SOURCE = "source"
LAYER_ALIGNMENT = "alignment"
LAYER_PREDICTOR = "predictor"
LAYER_EDGE_ERROR = "edge_error"
LAYER_COMBINED = "combined"

LAYER_CATEGORY = {
    LAYER_SELF_RAW: CAT_A,
    LAYER_NEIGHBOR_RAW: CAT_B,
    LAYER_SOURCE: CAT_C,
    LAYER_ALIGNMENT: CAT_D,
    LAYER_PREDICTOR: CAT_E,
    LAYER_EDGE_ERROR: None,
    LAYER_COMBINED: None,
}

SIGNAL_ZH = {
    "self_position_raw_x": "self raw x",
    "self_position_raw_y": "self raw y",
    "self_position_raw_z": "self raw z",
    "self_continuity_residual": "self 连续性残差",
    "neighbor_position_raw_x": "neighbor raw x",
    "neighbor_position_raw_y": "neighbor raw y",
    "neighbor_position_raw_z": "neighbor raw z",
    "neighbor_continuity_residual": "neighbor 连续性残差",
    "neighbor_source_stamp_delta": "neighbor 源戳间隔",
    "neighbor_alignment_delta": "neighbor 对齐校正",
    "self_alignment_delta": "self 对齐校正",
    "neighbor_position_controller_x": "neighbor controller x",
    "edge_weight": "edge weight",
    "edge_error_norm": "edge error norm",
    "formation_error_control_norm": "组合 formation error",
}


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
        row["_edge_norm"] = number(row, "edge_error_norm")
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


# ---------------------------------------------------------------------------
# Run validity
# ---------------------------------------------------------------------------

def _find_up(start_dir, filename, levels=4):
    directory = os.path.abspath(start_dir)
    for _ in range(levels):
        candidate = os.path.join(directory, filename)
        if os.path.isfile(candidate):
            return candidate
        parent = os.path.dirname(directory)
        if parent == directory:
            break
        directory = parent
    return None


def load_run_validity(results_dir):
    """Read scenario / effective switches from the run manifest."""
    validity = {
        "scenario": None,
        "dos_enabled": None,
        "faults_enabled": None,
        "lstm_enabled": None,
        "manifest_path": None,
        "valid": False,
    }
    manifest_path = _find_up(results_dir, "manifest.yaml")
    resolved_path = _find_up(results_dir, "scenario_resolved.yaml")
    if manifest_path:
        validity["manifest_path"] = manifest_path
        try:
            with open(manifest_path, encoding="utf-8") as stream:
                manifest = yaml.safe_load(stream) or {}
        except Exception:
            manifest = {}
        validity["scenario"] = (
            str(manifest.get("scenario") or "").strip().lower() or None)
        validity["dos_enabled"] = manifest.get("dos_enabled")
        validity["faults_enabled"] = manifest.get("faults_enabled")
        validity["lstm_enabled"] = manifest.get("lstm_enabled", False)
    # Pre-R10.1 manifests only recorded the scenario name; recover the
    # effective switches from the resolved scenario config.
    if resolved_path and validity["scenario"]:
        try:
            with open(resolved_path, encoding="utf-8") as stream:
                cfg = yaml.safe_load(stream) or {}
            sc = (cfg.get("scenarios") or {}).get(validity["scenario"]) or {}
            if validity["dos_enabled"] is None:
                validity["dos_enabled"] = sc.get("dos_enabled")
            if validity["faults_enabled"] is None:
                validity["faults_enabled"] = sc.get("faults_enabled")
        except Exception:
            pass
    validity["valid"] = (
        validity["scenario"] == "nominal"
        and validity["dos_enabled"] is False
        and validity["faults_enabled"] is False
        and validity["lstm_enabled"] in (False, None)
    )
    return validity


# ---------------------------------------------------------------------------
# Tick-ordered first-anomaly detection (spec section 14-19)
# ---------------------------------------------------------------------------

def _delta_series(times, values):
    pairs = sorted(
        [(t, v) for t, v in zip(times, values) if math.isfinite(v)],
        key=lambda p: p[0],
    )
    out = []
    for k in range(1, len(pairs)):
        t_prev, v_prev = pairs[k - 1]
        t_k, v_k = pairs[k]
        out.append((t_k, abs(v_k - v_prev)))
    return out


def _direct_series(times, values):
    return sorted(
        [(t, v) for t, v in zip(times, values) if math.isfinite(v)],
        key=lambda p: p[0],
    )


def _mad(values):
    finite_values = [v for v in values if math.isfinite(v)]
    if not finite_values:
        return 0.0
    center = statistics.median(finite_values)
    return statistics.median([abs(v - center) for v in finite_values])


def _first_exceed(deviations, t0, floor, bl_start, bl_end, det_start, det_end):
    base = [d for t, d in deviations if bl_start <= t <= bl_end and d > 0.0]
    if base:
        threshold = max(floor, statistics.median(base) + 6.0 * _mad(base))
    else:
        threshold = floor
    for t, d in sorted(deviations):
        if det_start <= t <= det_end and d > threshold:
            return t, threshold, d
    return None, threshold, None


def _edge_signal(edge_rows, receiver, sender, field, kind):
    rows = sorted(
        [r for r in edge_rows
         if r["_receiver"] == receiver and r["_sender"] == sender],
        key=lambda r: r["_mission_time"],
    )
    times = [r["_mission_time"] for r in rows]
    values = [number(r, field) for r in rows]
    if kind == "delta":
        return _delta_series(times, values)
    return _direct_series(times, values)


def _continuity_signal(cont_by_time, field, kind):
    times = sorted(cont_by_time)
    values = [number(cont_by_time[t], field) for t in times]
    if kind == "delta":
        return _delta_series(times, values)
    return _direct_series(times, values)


def determine_first_anomaly(receiver, dominant_sender, t0, edge_rows,
                            continuity_rows, series,
                            window_before=0.20, window_after=0.10,
                            baseline_before=2.0, baseline_after=0.5):
    """Detect, per signal, the earliest tick whose |delta| (or raw deviation)
    exceeds a median+6*MAD baseline; the first anomaly is the earliest tick
    across all signals, resolved to the lowest layer."""
    det_start = t0 - window_before
    det_end = t0 + window_after
    bl_start = t0 - baseline_before
    bl_end = t0 - baseline_after

    self_cont = continuity_series(continuity_rows, receiver)
    sender_cont = continuity_series(continuity_rows, dominant_sender)

    signal_specs = []
    for axis in ("x", "y", "z"):
        signal_specs.append((
            LAYER_SELF_RAW, "self_position_raw_%s" % axis, CAT_A,
            _continuity_signal(self_cont, "raw_position_%s" % axis, "delta")))
    signal_specs.append((
        LAYER_SELF_RAW, "self_continuity_residual", CAT_A,
        _continuity_signal(self_cont, "continuity_residual_norm", "direct")))
    for axis in ("x", "y", "z"):
        signal_specs.append((
            LAYER_NEIGHBOR_RAW, "neighbor_position_raw_%s" % axis, CAT_B,
            _edge_signal(edge_rows, receiver, dominant_sender,
                         "neighbor_position_raw_%s" % axis, "delta")))
    signal_specs.append((
        LAYER_NEIGHBOR_RAW, "neighbor_continuity_residual", CAT_B,
        _continuity_signal(sender_cont, "continuity_residual_norm", "direct")))
    signal_specs.append((
        LAYER_SOURCE, "neighbor_source_stamp_delta", CAT_C,
        _edge_signal(edge_rows, receiver, dominant_sender,
                     "neighbor_stamp_delta_ms", "direct")))
    signal_specs.append((
        LAYER_ALIGNMENT, "neighbor_alignment_delta", CAT_D,
        _edge_signal(edge_rows, receiver, dominant_sender,
                     "neighbor_alignment_delta_norm", "direct")))
    signal_specs.append((
        LAYER_ALIGNMENT, "self_alignment_delta", CAT_D,
        _edge_signal(edge_rows, receiver, dominant_sender,
                     "self_alignment_delta_norm", "direct")))
    signal_specs.append((
        LAYER_PREDICTOR, "neighbor_position_controller_x", CAT_E,
        _edge_signal(edge_rows, receiver, dominant_sender,
                     "neighbor_position_controller_x", "delta")))
    signal_specs.append((
        LAYER_PREDICTOR, "edge_weight", CAT_E,
        _edge_signal(edge_rows, receiver, dominant_sender,
                     "edge_weight", "delta")))
    signal_specs.append((
        LAYER_EDGE_ERROR, "edge_error_norm", None,
        _edge_signal(edge_rows, receiver, dominant_sender,
                     "edge_error_norm", "delta")))
    sr = series.get(receiver, [])
    signal_specs.append((
        LAYER_COMBINED, "formation_error_control_norm", None,
        _delta_series([item[0] for item in sr], [item[4] for item in sr])))

    floors = {
        LAYER_SELF_RAW: 0.02,
        LAYER_NEIGHBOR_RAW: 0.02,
        LAYER_SOURCE: 50.0,
        LAYER_ALIGNMENT: 0.02,
        LAYER_PREDICTOR: 0.02,
        LAYER_EDGE_ERROR: 0.02,
        LAYER_COMBINED: 0.02,
    }

    signal_times = {}
    signal_thresholds = {}
    signal_layer = {}
    layer_times = {}
    for layer, signal, _category, deviations in signal_specs:
        t, threshold, _value = _first_exceed(
            deviations, t0, floors[layer], bl_start, bl_end, det_start, det_end)
        signal_times[signal] = t
        signal_thresholds[signal] = threshold
        signal_layer[signal] = layer
        if t is not None:
            if layer not in layer_times or t < layer_times[layer]:
                layer_times[layer] = t

    ordered = sorted(
        [(t, signal_layer[signal], signal)
         for signal, t in signal_times.items() if t is not None],
        key=lambda item: item[0],
    )
    if not ordered:
        return {
            "signal_times": signal_times,
            "signal_thresholds": signal_thresholds,
            "layer_times": layer_times,
            "first_time": None,
            "first_layer": None,
            "first_signal": None,
            "ordered": [],
        }
    first_time, first_layer, first_signal = ordered[0]
    return {
        "signal_times": signal_times,
        "signal_thresholds": signal_thresholds,
        "layer_times": layer_times,
        "first_time": first_time,
        "first_layer": first_layer,
        "first_signal": first_signal,
        "ordered": ordered,
    }


# ---------------------------------------------------------------------------
# Classification (edge-specific, spec section 9-12)
# ---------------------------------------------------------------------------

def classify_event(event, receiver, edge_rows, continuity_rows, series):
    t0 = event["mission_time"]
    window = 0.25
    detail = {}

    at_tick = [
        r for r in edge_rows
        if r["_receiver"] == receiver and abs(r["_mission_time"] - t0) <= 1.0e-3
    ]
    prev_times = sorted({r["_mission_time"] for r in edge_rows
                         if r["_receiver"] == receiver
                         and r["_mission_time"] < t0})
    before_edges = []
    if prev_times:
        prev_time = prev_times[-1]
        before_edges = [
            r for r in edge_rows
            if r["_receiver"] == receiver
            and abs(r["_mission_time"] - prev_time) <= 1.0e-3
        ]

    if not at_tick:
        detail["dominant_edge"] = "unknown"
        detail["dominant_axis"] = "unknown"
        detail["dominant_sender"] = None
        event["detail"] = detail
        event["first_anomaly"] = None
        event["tags"] = [CAT_I]
        return event

    dominant = max(at_tick, key=lambda r: abs(number(r, "edge_error_norm")))
    dominant_sender = dominant["_sender"]
    axes = {
        "x": abs(number(dominant, "edge_error_x")),
        "y": abs(number(dominant, "edge_error_y")),
        "z": abs(number(dominant, "edge_error_z")),
    }
    dominant_axis = max(axes, key=axes.get)
    detail["dominant_edge"] = "%d->%d" % (dominant_sender, receiver)
    detail["dominant_axis"] = dominant_axis
    detail["dominant_sender"] = dominant_sender

    dominant_edge_rows = [
        r for r in edge_rows
        if r["_receiver"] == receiver and r["_sender"] == dominant_sender
    ]
    dominant_at = [
        r for r in dominant_edge_rows if abs(r["_mission_time"] - t0) <= 1.0e-3
    ]
    dominant_before = [
        r for r in before_edges if r["_sender"] == dominant_sender
    ]

    # Membership vs weight change (separated, spec section 12).
    def senders(rows):
        return tuple(sorted(r["_sender"] for r in rows if r["_weight"] > 0.0))

    before_senders = senders(before_edges) if before_edges else None
    at_senders = senders(at_tick)
    detail["neighbor_membership_change"] = (
        before_senders is not None and before_senders != at_senders)

    detail["total_weight_before"] = (
        sum(number(r, "total_weight") for r in before_edges)
        if before_edges else float("nan"))
    detail["total_weight_after"] = (
        sum(number(r, "total_weight") for r in at_tick))

    def edge_weight(rows):
        return number(rows[0], "edge_weight") if rows else float("nan")

    w_before = edge_weight(dominant_before)
    w_after = edge_weight(dominant_at)
    detail["dominant_edge_weight_before"] = w_before
    detail["dominant_edge_weight_after"] = w_after
    detail["dominant_edge_weight_delta"] = w_after - w_before
    detail["dominant_edge_weight_change"] = (
        math.isfinite(w_before) and math.isfinite(w_after)
        and abs(w_after - w_before) > 1.0e-6)

    # Edge-specific predictor / clamp transitions.
    def flag_state(rows, field):
        if not rows:
            return None
        return max(1 if number(r, field) > 0.5 else 0 for r in rows)

    before_pred = flag_state(dominant_before, "predictor_active")
    at_pred = flag_state(dominant_at, "predictor_active")
    detail["predictor_transition"] = (
        (before_pred, at_pred) if before_pred != at_pred else None)
    detail["predictor_active"] = at_pred

    before_clamp = flag_state(dominant_before, "alignment_clamped")
    at_clamp = flag_state(dominant_at, "alignment_clamped")
    detail["alignment_clamp_transition"] = (
        (before_clamp, at_clamp) if before_clamp != at_clamp else None)
    detail["alignment_clamped"] = at_clamp

    # Edge-specific source stamp delta.
    stamp_deltas = [
        number(r, "neighbor_stamp_delta_ms") for r in dominant_edge_rows
        if math.isfinite(number(r, "neighbor_stamp_delta_ms"))
    ]
    detail["max_source_stamp_delta_ms"] = (
        max(stamp_deltas) if stamp_deltas else float("nan"))

    # Edge-specific ages.
    detail["measurement_age_ms"] = (
        number(dominant_at[0], "measurement_age_ms")
        if dominant_at else float("nan"))
    detail["alignment_requested_age_ms"] = (
        number(dominant_at[0], "alignment_requested_age_ms")
        if dominant_at else float("nan"))
    detail["alignment_used_age_ms"] = (
        number(dominant_at[0], "alignment_used_age_ms")
        if dominant_at else float("nan"))

    # Edge-specific relative motion residual.
    motion_residuals = [
        number(r, "relative_motion_residual_norm") for r in dominant_at
        if math.isfinite(number(r, "relative_motion_residual_norm"))
    ]
    detail["relative_motion_residual_max"] = (
        max(motion_residuals) if motion_residuals else float("nan"))

    ref_changes = [
        number(r, "reference_relative_x") ** 2
        + number(r, "reference_relative_y") ** 2
        + number(r, "reference_relative_z") ** 2
        for r in dominant_at
    ]
    detail["reference_relative_norm"] = (
        math.sqrt(max(ref_changes)) if ref_changes else float("nan"))

    # Raw continuity residual (self + dominant sender).
    def cont_max(uav):
        rows = [
            r for r in continuity_rows
            if int(number(r, "uav_id")) == uav
            and abs(r["_mission_time"] - t0) <= window
        ]
        vals = [
            number(r, "continuity_residual_norm") for r in rows
            if math.isfinite(number(r, "continuity_residual_norm"))
        ]
        return max(vals) if vals else float("nan")

    detail["self_continuity_residual_max"] = cont_max(receiver)
    detail["neighbor_continuity_residual_max"] = cont_max(dominant_sender)

    first_anomaly = determine_first_anomaly(
        receiver, dominant_sender, t0, edge_rows, continuity_rows, series)
    detail["first_anomaly"] = first_anomaly

    event["detail"] = detail
    event["first_anomaly"] = first_anomaly
    event["tags"] = _event_tags(detail, first_anomaly)
    return event


def _event_tags(detail, first_anomaly):
    tags = []
    layer = (first_anomaly or {}).get("first_layer")
    if LAYER_CATEGORY.get(layer):
        tags.append(LAYER_CATEGORY[layer])
    if detail.get("neighbor_membership_change"):
        tags.append("membership_change")
    if detail.get("dominant_edge_weight_change"):
        tags.append("weight_change")
    if detail.get("predictor_transition") is not None:
        tags.append("predictor_transition")
    if detail.get("alignment_clamp_transition") is not None:
        tags.append("alignment_clamp_transition")
    if detail.get("max_source_stamp_delta_ms", float("nan")) > 50.0:
        tags.append("source_gap_gt_50ms")
    if not tags:
        tags.append(CAT_I)
    return tags


def final_classification(event):
    """Map the tick-ordered first anomaly to one of CAT_A..CAT_I."""
    detail = event.get("detail", {})
    fa = event.get("first_anomaly") or {}
    ordered = fa.get("ordered", [])
    if not ordered:
        return CAT_I, []

    first_time, first_layer, first_signal = ordered[0]
    primary = LAYER_CATEGORY.get(first_layer, CAT_I)

    mixed_window = 0.04
    near = [
        (t, layer, signal) for t, layer, signal in ordered[1:]
        if layer != first_layer and t - first_time <= mixed_window
    ]
    ordering = [(first_layer, first_signal, first_time)]
    ordering += [(layer, signal, t) for t, layer, signal in near]

    # Derived-layer-only detection (edge error / combined jumped with no
    # lower-layer anomaly): classify by physical consistency or artifact.
    if primary is None:
        mr = detail.get("relative_motion_residual_max", float("nan"))
        if math.isfinite(mr) and mr < 0.05 and event.get("jump", 0.0) > 0.0:
            return CAT_G, ordering
        ref = detail.get("reference_relative_norm", float("nan"))
        if math.isfinite(ref) and ref > 0.5:
            return CAT_F, ordering
        return CAT_I, ordering

    if near:
        return CAT_H, ordering
    return primary, ordering


# ---------------------------------------------------------------------------
# CSV writers
# ---------------------------------------------------------------------------

def write_provenance_csv(path, events):
    columns = (
        "event_rank", "mission_time", "uav_id", "metric_source",
        "derivative", "error_before", "error_after",
        "dominant_edge", "dominant_axis",
        "self_continuity_residual_max", "neighbor_continuity_residual_max",
        "relative_motion_residual_max", "max_source_stamp_delta_ms",
        "neighbor_membership_change", "dominant_edge_weight_change",
        "predictor_transition", "alignment_clamp_transition",
        "first_anomaly_time", "first_anomaly_layer", "first_anomaly_signal",
        "final_classification", "tags",
    )
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        for rank, event in enumerate(events, start=1):
            detail = event["detail"]
            fa = event.get("first_anomaly") or {}
            classification, _ordering = final_classification(event)
            writer.writerow([
                rank, "%.4f" % event["mission_time"], event["uav_id"],
                event["metric_source"], "%.6f" % event["derivative"],
                "%.6f" % event["error_before"], "%.6f" % event["error_after"],
                detail.get("dominant_edge", ""),
                detail.get("dominant_axis", ""),
                detail.get("self_continuity_residual_max", ""),
                detail.get("neighbor_continuity_residual_max", ""),
                detail.get("relative_motion_residual_max", ""),
                detail.get("max_source_stamp_delta_ms", ""),
                detail.get("neighbor_membership_change", ""),
                detail.get("dominant_edge_weight_change", ""),
                detail.get("predictor_transition", ""),
                detail.get("alignment_clamp_transition", ""),
                "%.4f" % fa.get("first_time") if fa.get("first_time") else "",
                fa.get("first_layer", ""),
                fa.get("first_signal", ""),
                classification,
                ";".join(event["tags"]),
            ])


def write_edge_forensic_csv(path, edge_rows, receiver, sender, t0, window):
    rows = sorted(
        [r for r in edge_rows
         if r["_receiver"] == receiver and r["_sender"] == sender
         and abs(r["_mission_time"] - t0) <= window],
        key=lambda r: r["_mission_time"],
    )
    columns = [key for key in (edge_rows[0].keys() if edge_rows else [])
               if not key.startswith("_")]
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        for row in rows:
            writer.writerow([row.get(key, "") for key in columns])


CURATED_COLUMNS = (
    "mission_time", "sender_id",
    "self_position_raw_x", "self_position_raw_y", "self_position_raw_z",
    "neighbor_position_raw_x", "neighbor_position_raw_y", "neighbor_position_raw_z",
    "self_position_aligned_x", "self_position_aligned_y", "self_position_aligned_z",
    "neighbor_position_aligned_x", "neighbor_position_aligned_y", "neighbor_position_aligned_z",
    "self_position_controller_x", "self_position_controller_y", "self_position_controller_z",
    "neighbor_position_controller_x", "neighbor_position_controller_y", "neighbor_position_controller_z",
    "self_velocity_x", "self_velocity_y", "self_velocity_z",
    "neighbor_velocity_x", "neighbor_velocity_y", "neighbor_velocity_z",
    "self_source_stamp", "neighbor_source_stamp", "neighbor_stamp_delta_ms",
    "measurement_age_ms", "alignment_requested_age_ms", "alignment_used_age_ms",
    "alignment_clamped", "predictor_active", "prediction_horizon_ms",
    "edge_weight", "total_weight",
    "actual_relative_x", "actual_relative_y", "actual_relative_z",
    "reference_relative_x", "reference_relative_y", "reference_relative_z",
    "edge_error_x", "edge_error_y", "edge_error_z", "edge_error_norm",
    "self_continuity_residual_norm", "neighbor_continuity_residual_norm",
    "relative_motion_residual_norm",
)


def write_nominal_forensic_csv(path, edge_rows, continuity_rows, receiver,
                               sender, t0, window):
    rows = sorted(
        [r for r in edge_rows
         if r["_receiver"] == receiver and r["_sender"] == sender
         and abs(r["_mission_time"] - t0) <= window],
        key=lambda r: r["_mission_time"],
    )
    self_cont = continuity_series(continuity_rows, receiver)
    sender_cont = continuity_series(continuity_rows, sender)
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(list(CURATED_COLUMNS))
        for row in rows:
            t = row["_mission_time"]
            self_row = self_cont.get(t)
            sender_row = sender_cont.get(t)
            values = []
            for key in CURATED_COLUMNS:
                if key == "mission_time":
                    values.append("%.4f" % t)
                elif key == "self_continuity_residual_norm":
                    values.append(number(self_row, "continuity_residual_norm")
                                  if self_row else "")
                elif key == "neighbor_continuity_residual_norm":
                    values.append(number(sender_row, "continuity_residual_norm")
                                  if sender_row else "")
                else:
                    values.append(row.get(key, ""))
            writer.writerow(values)


def write_run_validity_yaml(path, validity):
    with open(path, "w", encoding="utf-8") as stream:
        yaml.safe_dump(validity, stream, allow_unicode=True, sort_keys=False)


# ---------------------------------------------------------------------------
# Plot helpers
# ---------------------------------------------------------------------------

def _style_axis(ax):
    ax.grid(True, alpha=0.3)
    ax.legend(loc="best", fontsize=8)


def _edge_rows_window(edge_rows, receiver, sender, t0, window=6.0):
    rows = [
        r for r in edge_rows
        if r["_receiver"] == receiver and r["_sender"] == sender
        and abs(r["_mission_time"] - t0) <= window
    ]
    rows.sort(key=lambda r: r["_mission_time"])
    return rows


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
                     color=color, linestyle="--",
                     label="UAV%d->UAV%d wy" % (sender, receiver))
    for ax in axes:
        ax.axvline(t0, color="red", alpha=0.5, linewidth=0.8)
        _style_axis(ax)
    axes[2].set_xlabel("mission time (s)")
    fig.suptitle("UAV%d edge decomposition around t=%.2f s" % (receiver, t0))
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_raw_aligned_controller(path, edge_rows, receiver, sender, axis, t0,
                                window=6.0):
    fig, ax = plt.subplots(figsize=(11, 5))
    rows = _edge_rows_window(edge_rows, receiver, sender, t0, window)
    times = [r["_mission_time"] for r in rows]
    ax.plot(times, [number(r, "self_position_raw_%s" % axis) for r in rows],
            color=COLORS[0], label="self raw %s" % axis)
    ax.plot(times, [number(r, "self_position_aligned_%s" % axis) for r in rows],
            color=COLORS[0], linestyle="--", label="self aligned %s" % axis)
    ax.plot(times, [number(r, "self_position_controller_%s" % axis) for r in rows],
            color=COLORS[0], linestyle=":", label="self controller %s" % axis)
    ax.plot(times, [number(r, "neighbor_position_raw_%s" % axis) for r in rows],
            color=COLORS[1], label="neighbor raw %s" % axis)
    ax.plot(times, [number(r, "neighbor_position_aligned_%s" % axis) for r in rows],
            color=COLORS[1], linestyle="--", label="neighbor aligned %s" % axis)
    ax.plot(times, [number(r, "neighbor_position_controller_%s" % axis) for r in rows],
            color=COLORS[1], linestyle=":", label="neighbor controller %s" % axis)
    ax.axvline(t0, color="red", alpha=0.5, linewidth=0.8)
    _style_axis(ax)
    ax.set_xlabel("mission time (s)")
    ax.set_ylabel("%s position (m, world)" % axis)
    ax.set_title("UAV%d raw / aligned / controller on %s (edge %d->%d)"
                 % (receiver, axis, sender, receiver))
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_motion_consistency(path, edge_rows, receiver, sender, t0, window=6.0):
    fig, ax = plt.subplots(figsize=(11, 5))
    rows = _edge_rows_window(edge_rows, receiver, sender, t0, window)
    times = [r["_mission_time"] for r in rows]
    ax.plot(times, [number(r, "measured_delta_relative_x") for r in rows],
            color=COLORS[0], label="measured dx")
    ax.plot(times, [number(r, "predicted_delta_relative_x") for r in rows],
            color=COLORS[0], linestyle="--", label="predicted dx")
    ax.plot(times, [number(r, "relative_motion_residual_norm") for r in rows],
            color="black", linewidth=1.5, label="motion residual norm")
    ax.axvline(t0, color="red", alpha=0.5, linewidth=0.8)
    _style_axis(ax)
    ax.set_xlabel("mission time (s)")
    ax.set_ylabel("relative position delta (m)")
    ax.set_title("UAV%d relative-motion consistency (edge %d->%d)"
                 % (receiver, sender, receiver))
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_source_timing(path, edge_rows, receiver, sender, t0, window=6.0):
    fig, axes = plt.subplots(3, 1, figsize=(11, 9), sharex=True)
    rows = _edge_rows_window(edge_rows, receiver, sender, t0, window)
    times = [r["_mission_time"] for r in rows]
    axes[0].plot(times, [number(r, "neighbor_stamp_delta_ms") for r in rows],
                 color=COLORS[0], label="source dt (ms)")
    axes[1].plot(times, [number(r, "measurement_age_ms") for r in rows],
                 color=COLORS[0], label="measurement age")
    axes[1].plot(times, [number(r, "alignment_requested_age_ms") for r in rows],
                 color=COLORS[1], label="alignment requested age")
    axes[1].plot(times, [number(r, "alignment_used_age_ms") for r in rows],
                 color=COLORS[2], label="alignment used age")
    axes[2].plot(times, [number(r, "alignment_clamped") for r in rows],
                 color=COLORS[0], label="clamp flag")
    axes[2].plot(times, [number(r, "predictor_active") for r in rows],
                 color=COLORS[1], label="predictor flag")
    for ax in axes:
        ax.axvline(t0, color="red", alpha=0.5, linewidth=0.8)
        _style_axis(ax)
    axes[2].set_xlabel("mission time (s)")
    fig.suptitle("UAV%d source/alignment timing (edge %d->%d)"
                 % (receiver, sender, receiver))
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_three_paths(path, edge_rows, formation_timing_path, t0=None,
                     window=None):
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
    if t0 is not None and window is not None:
        ax.set_xlim(t0 - window, t0 + window)
    elif t0 is not None:
        ax.axvline(t0, color="red", alpha=0.5, linewidth=0.8)
    _style_axis(ax)
    ax.set_xlabel("mission time (s)")
    ax.set_ylabel("formation error norm (m)")
    ax.set_title("formation error control / atomic paths "
                 "(reference requires paper offline output)")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_first_anomaly_timeline(path, event, edge_rows, continuity_rows,
                                series, t0):
    """Layer-by-layer |delta| with the first detected anomaly per layer."""
    detail = event.get("detail", {})
    sender = detail.get("dominant_sender")
    fa = event.get("first_anomaly") or {}
    layer_times = fa.get("layer_times", {})

    fig, axes = plt.subplots(6, 1, figsize=(11, 14), sharex=True)
    x0, x1 = t0 - 0.20, t0 + 0.10

    def plot_series(ax, deviations, label, color):
        if not deviations:
            return
        ts = [t for t, _ in deviations]
        ds = [d for _, d in deviations]
        ax.plot(ts, ds, color=color, label=label)

    self_cont = continuity_series(continuity_rows, event["uav_id"])
    sender_cont = continuity_series(continuity_rows, sender)

    layers = []
    layers.append((
        LAYER_SELF_RAW, axes[0],
        [_continuity_signal(self_cont, "raw_position_%s" % a, "delta")
         for a in ("x", "y", "z")]
        + [_continuity_signal(self_cont, "continuity_residual_norm", "direct")]))
    layers.append((
        LAYER_NEIGHBOR_RAW, axes[1],
        [_edge_signal(edge_rows, event["uav_id"], sender,
                      "neighbor_position_raw_%s" % a, "delta") for a in ("x", "y", "z")]
        + [_continuity_signal(sender_cont, "continuity_residual_norm", "direct")]))
    layers.append((
        LAYER_SOURCE, axes[2],
        [_edge_signal(edge_rows, event["uav_id"], sender,
                      "neighbor_stamp_delta_ms", "direct")]))
    layers.append((
        LAYER_ALIGNMENT, axes[3],
        [_edge_signal(edge_rows, event["uav_id"], sender,
                      "neighbor_alignment_delta_norm", "direct"),
         _edge_signal(edge_rows, event["uav_id"], sender,
                      "self_alignment_delta_norm", "direct")]))
    layers.append((
        LAYER_PREDICTOR, axes[4],
        [_edge_signal(edge_rows, event["uav_id"], sender,
                      "neighbor_position_controller_x", "delta"),
         _edge_signal(edge_rows, event["uav_id"], sender, "edge_weight", "delta")]))
    layers.append((
        LAYER_EDGE_ERROR, axes[5],
        [_edge_signal(edge_rows, event["uav_id"], sender,
                      "edge_error_norm", "delta")]))

    for layer, ax, sigs in layers:
        for k, sig in enumerate(sigs):
            plot_series(ax, sig, layer, COLORS[k % len(COLORS)])
        ax.set_xlim(x0, x1)
        ax.set_ylabel(layer)
        ax.grid(True, alpha=0.3)
        anomaly_t = layer_times.get(layer)
        if anomaly_t is not None:
            ax.axvline(anomaly_t, color="red", linestyle="--", linewidth=1.2)
        if layer == LAYER_SELF_RAW:
            ax.set_title("first-anomaly timeline (red = first detected anomaly)")
    axes[-1].set_xlabel("mission time (s)")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Report
# ---------------------------------------------------------------------------

def _tstr(value):
    if value is None:
        return "none"
    if isinstance(value, (tuple, list)):
        return "%s -> %s" % tuple(value)
    return str(value)


def _fmt_anomaly_phrase(event):
    fa = event.get("first_anomaly") or {}
    signal = fa.get("first_signal")
    layer = fa.get("first_layer")
    time = fa.get("first_time")
    if signal is None:
        return "未检测到低层异常（证据不足）", None, None
    return SIGNAL_ZH.get(signal, signal), layer, time


def _source_gap_class(delta_ms):
    if not math.isfinite(delta_ms):
        return "n/a"
    if delta_ms > 1000.0:
        return ">1 s"
    if delta_ms > 100.0:
        return ">100 ms"
    if delta_ms > 50.0:
        return ">50 ms"
    return "<=50 ms (nominal)"


def _final_one_liner(event, valid):
    if not valid:
        return ("INVALID RUN FOR R10.1 NOMINAL FORENSIC — 不生成 nominal root cause。")
    fa = event.get("first_anomaly") or {}
    if fa.get("first_time") is None:
        return ("在严格 nominal 条件下未检测到明确的低层异常，证据不足（I）。")
    signal_zh, layer, time = _fmt_anomaly_phrase(event)
    classification, ordering = final_classification(event)
    later = []
    for l, s, t in ordering[1:3]:
        later.append("%s(%.3fs)" % (SIGNAL_ZH.get(s, s), t))
    later_str = "，随后 " + "、".join(later) if later else ""
    return ("在严格 nominal 条件下，UAV%d 约 %.2f s 残余 formation spike 的最早异常量是 "
            "%s（%s 层），发生于 %.3f s%s，因此当前最可能根因是 %s。"
            % (event.get("uav_id", 1), event.get("mission_time", 0.0),
               signal_zh, layer, time, later_str, classification))


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def nearest_tick(series, receiver, target, window):
    pts = [(t, n) for t, *_x, n in series.get(receiver, [])
           if abs(t - target) <= window]
    if not pts:
        return None
    return min(pts, key=lambda p: abs(p[0] - target))[0]


def local_peak(series, receiver, target, window):
    pts = sorted([(t, n) for t, *_x, n in series.get(receiver, [])
                  if abs(t - target) <= window], key=lambda p: p[0])
    if not pts:
        return None, None
    best_time, best_delta = None, -1.0
    for k in range(1, len(pts)):
        delta = abs(pts[k][1] - pts[k - 1][1])
        if delta > best_delta:
            best_delta = delta
            best_time = pts[k][0]
    return best_time, best_delta


def oscillation_note(series, receiver, center, half_width=2.0):
    """Summarize whether the residual is an isolated spike or a persistent
    limit-cycle oscillation (diagnostic only, no controller change)."""
    pts = sorted([(t, n) for t, *_x, n in series.get(receiver, [])
                  if abs(t - center) <= half_width and math.isfinite(n)],
                 key=lambda p: p[0])
    if len(pts) < 4:
        return None
    norms = [n for _t, n in pts]
    peaks = []
    for k in range(1, len(pts) - 1):
        if norms[k] >= norms[k - 1] and norms[k] >= norms[k + 1] \
                and norms[k] > 0.05:
            peaks.append(pts[k][0])
    if len(peaks) < 2:
        return {
            "oscillatory": False,
            "peak_count": len(peaks),
            "min": min(norms),
            "max": max(norms),
            "period_s": None,
        }
    periods = [peaks[k] - peaks[k - 1] for k in range(1, len(peaks))]
    period = statistics.median(periods) if periods else None
    return {
        "oscillatory": True,
        "peak_count": len(peaks),
        "min": min(norms),
        "max": max(norms),
        "period_s": period,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results_dir", help="directory holding the R10 diagnostics")
    parser.add_argument("--out_dir", default=None,
                        help="output directory (default: <results_dir>/R10_1_nominal_spike_forensic)")
    parser.add_argument("--uav", type=int, default=1,
                        help="representative UAV id for the forensic case (1-based)")
    parser.add_argument("--min-time", type=float, default=8.0)
    parser.add_argument("--max-time", type=float, default=90.0)
    parser.add_argument("--top-n", type=int, default=20)
    parser.add_argument("--target-time", type=float, default=None,
                        help="pin the forensic case to a mission time (e.g. 30.24)")
    parser.add_argument("--window", type=float, default=0.75,
                        help="search window (s) around --target-time")
    args = parser.parse_args()

    results_dir = os.path.abspath(args.results_dir)
    out_dir = args.out_dir or os.path.join(
        results_dir, "R10_1_nominal_spike_forensic")
    os.makedirs(out_dir, exist_ok=True)

    validity = load_run_validity(results_dir)
    valid = validity["valid"]
    write_run_validity_yaml(os.path.join(out_dir, "run_validity.yaml"), validity)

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
            classify_event(spike, receiver, edge_rows, continuity_rows, series)
            events.append(spike)
    events.sort(key=lambda event: event["jump"], reverse=True)
    events = events[:args.top_n]

    # Representative case: target-time mode pins it, otherwise auto-pick.
    tick_time = None
    if args.target_time is not None:
        requested = args.target_time
        tick_time = nearest_tick(series, args.uav, requested, args.window)
        local_peak_time, local_peak_delta = local_peak(
            series, args.uav, requested, args.window)
        # Classify at the actual local peak (the real spike); fall back to the
        # nearest control tick, then to the raw requested time.
        if local_peak_time is not None:
            peak_time = local_peak_time
        elif tick_time is not None:
            peak_time = tick_time
        else:
            peak_time = requested
    else:
        requested = None
        uav_events = [e for e in events if e["uav_id"] == args.uav]
        representative_auto = uav_events[0] if uav_events else (events[0] if events else None)
        peak_time = representative_auto["mission_time"] if representative_auto \
            else args.min_time + (args.max_time - args.min_time) / 2.0
        local_peak_time, local_peak_delta = peak_time, None

    # The forensic case is always (re)classified at peak_time for args.uav so
    # the dominant edge / axis / first anomaly are consistent with the tick
    # being reported -- never inherited from an unrelated top-N spike event.
    representative = {
        "uav_id": args.uav,
        "mission_time": peak_time,
        "derivative": local_peak_delta if local_peak_delta is not None else 0.0,
        "error_before": 0.0,
        "error_after": 0.0,
        "jump": local_peak_delta if local_peak_delta is not None else 0.0,
        "metric_source": "control",
    }
    classify_event(representative, args.uav, edge_rows, continuity_rows, series)

    detail = representative.get("detail", {})
    dominant_sender = detail.get("dominant_sender")
    dominant_axis = detail.get("dominant_axis", "x")
    if dominant_axis not in ("x", "y", "z"):
        dominant_axis = "x"
    if dominant_sender is None:
        # fall back: the sender with the largest |edge error| near peak_time
        candidates = [
            r for r in edge_rows
            if r["_receiver"] == args.uav
            and abs(r["_mission_time"] - peak_time) <= args.window
        ]
        if candidates:
            dominant_sender = max(
                candidates, key=lambda r: abs(number(r, "edge_error_norm")))[
                "_sender"]
        else:
            dominant_sender = 3

    # Outputs (spec section 40).
    write_provenance_csv(
        os.path.join(out_dir, "top_spike_provenance.csv"), events)

    # Canonical name anchored to the requested historical target when a
    # --target-time is given (spec section 40); otherwise fall back to the
    # actual classified tick.
    if args.target_time is not None:
        target_tag = ("%.2f" % args.target_time).replace(".", "p")
        nominal_forensic = "UAV%d_nominal_%s_forensic.csv" % (args.uav, target_tag)
    else:
        nominal_forensic = "UAV%d_%.4fs_forensic.csv" % (args.uav, peak_time)
    write_nominal_forensic_csv(
        os.path.join(out_dir, nominal_forensic),
        edge_rows, continuity_rows, args.uav, dominant_sender, peak_time,
        window=0.5)

    incoming_senders = sorted({r["_sender"] for r in edge_rows
                               if r["_receiver"] == args.uav})
    for sender in incoming_senders:
        write_edge_forensic_csv(
            os.path.join(out_dir, "edge_%dto%d_forensic.csv"
                         % (sender, args.uav)),
            edge_rows, args.uav, sender, peak_time, window=0.5)

    plot_edge_decomposition(
        os.path.join(out_dir, "nominal_edge_decomposition.png"),
        edge_rows, args.uav, series, peak_time, window=6.0)
    plot_raw_aligned_controller(
        os.path.join(out_dir, "nominal_raw_aligned_controller.png"),
        edge_rows, args.uav, dominant_sender, dominant_axis, peak_time)
    plot_motion_consistency(
        os.path.join(out_dir, "nominal_motion_consistency.png"),
        edge_rows, args.uav, dominant_sender, peak_time)
    plot_source_timing(
        os.path.join(out_dir, "nominal_source_timing.png"),
        edge_rows, args.uav, dominant_sender, peak_time)
    plot_three_paths(
        os.path.join(out_dir, "nominal_three_paths.png"),
        edge_rows, formation_timing_path, peak_time, window=1.5)
    plot_first_anomaly_timeline(
        os.path.join(out_dir, "nominal_first_anomaly_timeline.png"),
        representative, edge_rows, continuity_rows, series, peak_time)

    if valid:
        classification, ordering = final_classification(representative)
    else:
        classification, ordering = None, []

    # REPORT.md
    lines = []
    lines.append("# R10.1 nominal spike forensic REPORT\n")

    lines.append("## Run validity\n")
    lines.append("- scenario: %s" % _tstr(validity["scenario"]))
    lines.append("- dos_enabled: %s" % _tstr(validity["dos_enabled"]))
    lines.append("- faults_enabled: %s" % _tstr(validity["faults_enabled"]))
    lines.append("- lstm_enabled: %s" % _tstr(validity["lstm_enabled"]))
    lines.append("- valid_for_nominal_forensic: %s" % str(valid).lower())
    if not valid:
        lines.append("\n> INVALID RUN FOR R10.1 NOMINAL FORENSIC — "
                     "本次运行不是严格 nominal，不生成 nominal root cause。\n")

    lines.append("## Historical vs current local peak\n")
    if requested is not None:
        lines.append("- requested target (R9-A historical): %.2f s" % requested)
        lines.append("- nearest control tick to target: %s"
                     % ("%.4f s" % tick_time if tick_time is not None else "n/a"))
        lines.append("- actual local peak (max |delta| in +-%.2f s): %s"
                     % (args.window,
                        "%.4f s" % local_peak_time if local_peak_time is not None else "n/a"))
        lines.append("- classified tick: %.4f s" % peak_time)
    else:
        lines.append("- auto-selected representative: UAV%d at t=%.4f s"
                     % (args.uav, peak_time))

    lines.append("\n## Dominant edge / axis\n")
    lines.append("- dominant edge: %s" % detail.get("dominant_edge", "unknown"))
    lines.append("- dominant axis: %s" % detail.get("dominant_axis", "unknown"))
    if dominant_sender is not None:
        contrib = {}
        for r in [x for x in edge_rows
                  if x["_receiver"] == args.uav
                  and abs(x["_mission_time"] - peak_time) <= 1.0e-3]:
            contrib[r["_sender"]] = abs(number(r, "weighted_edge_error_x")) + \
                abs(number(r, "weighted_edge_error_y")) + \
                abs(number(r, "weighted_edge_error_z"))
        if contrib:
            ordered_contrib = sorted(contrib.items(), key=lambda kv: kv[1],
                                     reverse=True)
            lines.append("- edge contribution (|weighted error|): %s"
                         % ", ".join("%d->%d=%.4f" % (s, args.uav, v)
                                     for s, v in ordered_contrib))

    lines.append("\n## First anomaly (tick-ordered)\n")
    fa = representative.get("first_anomaly") or {}
    if fa.get("first_time") is not None:
        lines.append("- first anomaly: %s (%s) at %.4f s"
                     % (SIGNAL_ZH.get(fa["first_signal"], fa["first_signal"]),
                        fa["first_layer"], fa["first_time"]))
        lines.append("- tick-ordered (time, layer, signal):")
        for t, layer, signal in fa["ordered"]:
            lines.append("    - %.4f s  %s  %s"
                         % (t, layer, SIGNAL_ZH.get(signal, signal)))
    else:
        lines.append("- first anomaly: none detected in [t-0.20, t+0.10] s")

    lines.append("\n## Oscillatory context\n")
    osc = oscillation_note(series, args.uav, peak_time, half_width=2.0)
    if osc and osc["oscillatory"]:
        lines.append("- residual is a persistent limit-cycle oscillation, NOT an "
                     "isolated spike: %d peaks in +-2 s, norm range %.4f..%.4f m, "
                     "median peak period %.3f s (%.1f Hz)"
                     % (osc["peak_count"], osc["min"], osc["max"],
                        osc["period_s"], 1.0 / osc["period_s"] if osc["period_s"] else float("nan")))
    elif osc:
        lines.append("- residual looks like an isolated excursion: %d peak(s), "
                     "norm range %.4f..%.4f m" % (osc["peak_count"], osc["min"], osc["max"]))
    else:
        lines.append("- residual oscillation: not enough samples to assess")

    lines.append("\n## Q&A\n")
    lines.append("- Q1 run strictly nominal (DoS/Fault/LSTM off): %s"
                 % ("yes" if valid else "no"))
    lines.append("- Q2 historical R9 ~30.24 s local spike in this run: %s s"
                 % ("%.4f" % local_peak_time
                    if local_peak_time else ("%.4f (auto)" % peak_time)))
    lines.append("- Q3 dominant edge: %s" % detail.get("dominant_edge", "unknown"))
    lines.append("- Q4 dominant axis: %s" % detail.get("dominant_axis", "unknown"))
    lines.append("- Q5 first anomalous layer: %s" % fa.get("first_layer", "none"))
    lines.append("- Q6 tick-ordered (not tag-priority): yes")
    lines.append("- Q7 source stamp delta: %.3f ms"
                 % detail.get("max_source_stamp_delta_ms", float("nan")))
    lines.append("- Q8 source gap class: %s"
                 % _source_gap_class(detail.get("max_source_stamp_delta_ms", float("nan"))))
    lines.append("- Q9 predictor active: %s"
                 % _tstr(detail.get("predictor_active")))
    lines.append("- Q10 alignment clamp transition: %s"
                 % _tstr(detail.get("alignment_clamp_transition")))
    lines.append("- Q11 edge weight change: %s"
                 % _tstr(detail.get("dominant_edge_weight_change")))
    lines.append("- Q12 raw jump explained by velocity: see motion residual "
                 "(max %.6f m)" % detail.get("relative_motion_residual_max", float("nan")))
    lines.append("- Q13 control/atomic/reference ordering: control and atomic "
                 "are plotted; reference requires paper offline output "
                 "(present=%s)." % bool(formation_timing_path))
    lines.append("- Q14 supports R10 'neighbor raw first' or overturns: %s"
                 % ((SIGNAL_ZH.get(fa.get("first_signal"), "n/a")
                     if fa.get("first_signal") else "n/a")
                    if valid else "n/a (invalid run)"))

    lines.append("\n## Final classification\n")
    if valid:
        lines.append(classification)
        if ordering:
            lines.append("- ordering (primary/secondary/tertiary): %s"
                         % " / ".join("%s(%s)" % (SIGNAL_ZH.get(s, s), l)
                                      for l, s, _t in ordering[:3]))
        lines.append("\n> " + _final_one_liner(representative, valid))
    else:
        lines.append("> Final classification suppressed: run is not strictly "
                     "nominal. No nominal root cause is asserted.\n")
        lines.append("\n> INVALID RUN FOR R10.1 NOMINAL FORENSIC")
    lines.append("")
    lines.append("> R10 prior result (DoS combined run): provenance diagnostics "
                 "were validated against known DoS recovery transitions; "
                 "those results are NOT valid as nominal residual root-cause "
                 "evidence.")

    with open(os.path.join(out_dir, "REPORT.md"), "w", encoding="utf-8") as stream:
        stream.write("\n".join(lines) + "\n")

    print("Wrote R10.1 provenance outputs to %s" % out_dir)
    print("- run validity: %s" % ("VALID (nominal)" if valid else "INVALID"))
    print("- top_spike_provenance.csv (%d events)" % len(events))
    print("- %s" % nominal_forensic)
    print("- edge_*to%d_forensic.csv (%d edges)"
          % (args.uav, len(incoming_senders)))
    print("- REPORT.md (classification: %s)"
          % (classification if valid else "SUPPRESSED (invalid run)"))
    if not valid:
        print("- INVALID RUN FOR R10.1 NOMINAL FORENSIC")


if __name__ == "__main__":
    main()
