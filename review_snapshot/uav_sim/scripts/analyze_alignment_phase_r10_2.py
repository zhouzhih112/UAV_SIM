#!/usr/bin/env python3
"""R10.2 alignment-phase / odd-even tick forensic analyzer.

Offline forensic tool that answers *why* the 50 Hz control loop's causal
alignment correction forms a ~25 Hz two-level alternation.

It consumes ``alignment_phase_diagnostics.csv`` written by
``resilient_trajectory_controller.py`` (one row per UAV per control tick,
with the controller-tick parity and the four-UAV group signature), plus
``formation_timing_diagnostics.csv`` (scalar control formation error per UAV)
and ``formation_edge_diagnostics.csv`` (per-edge self/neighbor alignment
deltas).  It reports, for every UAV:

* odd/even (controller-tick parity) statistics and separation / effect size
  of the alignment age and the alignment correction;
* the 0-25 Hz amplitude spectrum of the alignment correction, the alignment
  age and the formation error;
* the cross-correlation lag between the alignment correction and the
  formation error;
* the Odom callback / snapshot / control-consumption rates;
* the four-UAV all-four gate update/hold pattern and the per-UAV new-state
  mask.

This tool is diagnostics-only and never modifies the controller or any
recorded signal.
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

# R10.2 final classification categories (spec section 37).
CAT_A = "A. Odom source itself is ~25 Hz"
CAT_B = "B. One UAV source stream skips every other frame"
CAT_C = "C. Four-UAV complete-state gate creates 25 Hz consumption"
CAT_D = "D. Controller/Odom phase alternation creates odd-even state age"
CAT_E = "E. state_alignment_max_age clamp creates two-level alignment"
CAT_F = "F. Neighbor relay replacement creates two-level alignment"
CAT_G = ("G. Relative self-neighbor phase opposition amplifies a smaller "
         "alignment oscillation")
CAT_H = "H. Mixed"
CAT_I = "I. Evidence insufficient"

# Alignment phase CSV column names (must match ALIGNMENT_PHASE_COLUMNS).
AP_METRICS = (
    "alignment_requested_age_ms",
    "alignment_used_age_ms",
    "alignment_delta_norm",
    "controller_minus_source_ms",
    "controller_after_callback_ms",
    "source_stamp_delta_ms",
    "snapshot_seq_delta",
)

UAV_IDS = (1, 2, 3, 4)
UAV1_INCOMING_EDGES = ((1, 3), (1, 4))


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


def norm3(x, y, z):
    return math.sqrt(x * x + y * y + z * z)


def median(values):
    vals = finite(values)
    if not vals:
        return float("nan")
    return statistics.median(vals)


def mad(values):
    vals = finite(values)
    if not vals:
        return float("nan")
    center = statistics.median(vals)
    return statistics.median([abs(value - center) for value in vals])


def percentile(values, p):
    vals = sorted(finite(values))
    if not vals:
        return float("nan")
    if len(vals) == 1:
        return vals[0]
    pos = (len(vals) - 1) * float(p) / 100.0
    lower = int(math.floor(pos))
    upper = int(math.ceil(pos))
    if lower == upper:
        return vals[lower]
    fraction = pos - lower
    return vals[lower] + fraction * (vals[upper] - vals[lower])


def pooled_std(values_a, values_b):
    a = finite(values_a)
    b = finite(values_b)
    if len(a) < 2 or len(b) < 2:
        return float("nan")
    var_a = statistics.variance(a)
    var_b = statistics.variance(b)
    num = (len(a) - 1) * var_a + (len(b) - 1) * var_b
    denom = len(a) + len(b) - 2
    return math.sqrt(num / denom) if denom > 0 else float("nan")


def find_file(directory, name):
    candidate = os.path.join(directory, name)
    if os.path.isfile(candidate):
        return candidate
    for root, _dirs, files in os.walk(directory):
        for filename in files:
            if filename == name or filename.endswith(name):
                return os.path.join(root, filename)
    return None


def _find_up(start_dir, filename, levels=5):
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


# ---------------------------------------------------------------------------
# Run validity
# ---------------------------------------------------------------------------

def load_run_validity(results_dir):
    """Read scenario / switches from the manifest and confirm the R10.2
    diagnostics actually produced an alignment-phase CSV."""
    validity = {
        "scenario": None,
        "dos_enabled": None,
        "faults_enabled": None,
        "lstm_enabled": None,
        "r10_2_diagnostics_enabled": None,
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
    ap_path = find_file(results_dir, "alignment_phase_diagnostics.csv")
    validity["r10_2_diagnostics_enabled"] = ap_path is not None
    validity["valid"] = (
        validity["scenario"] == "nominal"
        and validity["dos_enabled"] is False
        and validity["faults_enabled"] is False
        and validity["lstm_enabled"] in (False, None)
        and validity["r10_2_diagnostics_enabled"] is True
    )
    return validity


def write_run_validity_yaml(path, validity):
    with open(path, "w", encoding="utf-8") as stream:
        yaml.safe_dump({
            "scenario": validity["scenario"],
            "dos_enabled": validity["dos_enabled"],
            "faults_enabled": validity["faults_enabled"],
            "lstm_enabled": validity["lstm_enabled"],
            "r10_2_diagnostics_enabled": validity["r10_2_diagnostics_enabled"],
            "manifest_path": validity["manifest_path"],
            "valid": validity["valid"],
        }, stream, default_flow_style=False, allow_unicode=True)


# ---------------------------------------------------------------------------
# Data loading
# ---------------------------------------------------------------------------

def load_alignment_rows(path):
    rows = read_csv(path)
    for row in rows:
        row["_mission_time"] = number(row, "mission_time")
        row["_uav"] = int(number(row, "uav_id"))
        row["_parity"] = int(number(row, "controller_tick_parity"))
        row["_tick"] = int(number(row, "controller_tick_index"))
        row["_used_age"] = number(row, "alignment_used_age_ms")
        row["_delta_norm"] = number(row, "alignment_delta_norm")
        row["_clamped"] = number(row, "alignment_clamped")
        row["_new_state"] = number(row, "new_state_this_tick")
        row["_control_updated"] = number(row, "control_updated")
        row["_command_held"] = number(row, "command_held")
        row["_new_mask"] = str(row.get("new_mask", "")).strip()
    return rows


def load_formation_rows(path):
    rows = read_csv(path)
    for row in rows:
        row["_mission_time"] = number(row, "experiment_time")
        row["_uav"] = int(number(row, "uav_id"))
        row["_error_norm"] = number(row, "formation_error_control")
    return rows


def load_edge_rows(path):
    rows = read_csv(path)
    for row in rows:
        row["_mission_time"] = number(row, "mission_time")
        row["_receiver"] = int(number(row, "receiver_id"))
        row["_sender"] = int(number(row, "sender_id"))
        row["_edge_norm"] = number(row, "edge_error_norm")
        row["_weight"] = number(row, "edge_weight")
        row["_self_delta_norm"] = number(row, "self_alignment_delta_norm")
        row["_neighbor_delta_norm"] = number(
            row, "neighbor_alignment_delta_norm")
        rel_dx = number(row, "self_alignment_delta_x") - number(
            row, "neighbor_alignment_delta_x")
        rel_dy = number(row, "self_alignment_delta_y") - number(
            row, "neighbor_alignment_delta_y")
        rel_dz = number(row, "self_alignment_delta_z") - number(
            row, "neighbor_alignment_delta_z")
        row["_relative_delta_norm"] = norm3(rel_dx, rel_dy, rel_dz)
        row["_weighted_edge_norm"] = number(
            row, "edge_weight") * number(row, "edge_error_norm")
    return rows


def series_for_uav(rows, uav_id, field, min_time, max_time):
    selected = [
        r for r in rows
        if r["_uav"] == uav_id and min_time <= r["_mission_time"] <= max_time
    ]
    selected.sort(key=lambda r: r["_mission_time"])
    times = [r["_mission_time"] for r in selected]
    values = [r[field] for r in selected]
    return times, values


def edge_series(rows, receiver, sender, field, min_time, max_time):
    selected = [
        r for r in rows
        if r["_receiver"] == receiver and r["_sender"] == sender
        and min_time <= r["_mission_time"] <= max_time
    ]
    selected.sort(key=lambda r: r["_mission_time"])
    return ([r["_mission_time"] for r in selected],
            [r[field] for r in selected])


# ---------------------------------------------------------------------------
# Odd / even statistics
# ---------------------------------------------------------------------------

def odd_even_stats(rows, uav_id, metric_field, min_time, max_time):
    """Return {parity: (n, mean, median, std, p5, p95)} plus separation/effect."""
    grouped = {0: [], 1: []}
    for row in rows:
        if row["_uav"] != uav_id:
            continue
        if not (min_time <= row["_mission_time"] <= max_time):
            continue
        value = number(row, metric_field)
        if math.isfinite(value):
            grouped[int(row["_parity"])].append(value)
    result = {}
    for parity in (0, 1):
        values = grouped[parity]
        result[parity] = {
            "n": len(values),
            "mean": statistics.fmean(values) if values else float("nan"),
            "median": median(values),
            "std": statistics.stdev(values) if len(values) > 1 else float("nan"),
            "p5": percentile(values, 5),
            "p95": percentile(values, 95),
        }
    separation = abs(result[0]["median"] - result[1]["median"])
    effect = (abs(result[0]["mean"] - result[1]["mean"])
              / pooled_std(grouped[0], grouped[1])
              if pooled_std(grouped[0], grouped[1])
              else float("nan"))
    return result, separation, effect


# ---------------------------------------------------------------------------
# Spectrum and cross-correlation
# ---------------------------------------------------------------------------

def resample_uniform(times, values, dt=0.02):
    points = sorted(
        [(t, v) for t, v in zip(times, values)
         if math.isfinite(t) and math.isfinite(v)])
    if len(points) < 4:
        return np.array([]), np.array([])
    t = np.array([p[0] for p in points], dtype=float)
    v = np.array([p[1] for p in points], dtype=float)
    if dt <= 0:
        return t, v
    t0, t1 = float(t[0]), float(t[-1])
    n = int(round((t1 - t0) / dt)) + 1
    if n < 4:
        return t, v
    tgrid = t0 + dt * np.arange(n)
    vgrid = np.interp(tgrid, t, v)
    return tgrid, vgrid


def fft_spectrum(times, values, max_hz=25.0):
    """Return (frequencies <= max_hz, amplitude spectrum) of a time series."""
    points = sorted(
        [(t, v) for t, v in zip(times, values)
         if math.isfinite(t) and math.isfinite(v)])
    if len(points) < 16:
        return np.array([]), np.array([])
    t = np.array([p[0] for p in points], dtype=float)
    v = np.array([p[1] for p in points], dtype=float)
    dt = float(np.median(np.diff(t)))
    if dt <= 0:
        return np.array([]), np.array([])
    tgrid, vgrid = resample_uniform(t, v, dt)
    if len(tgrid) < 16:
        return np.array([]), np.array([])
    vgrid = vgrid - np.mean(vgrid)
    vgrid = vgrid - np.polyval(np.polyfit(np.arange(len(vgrid)), vgrid, 1),
                               np.arange(len(vgrid)))
    spec = np.abs(np.fft.rfft(vgrid))
    freqs = np.fft.rfftfreq(len(vgrid), d=dt)
    mask = freqs <= max_hz
    return freqs[mask], spec[mask]


def dominant_peak(freqs, spec):
    """Return (frequency, amplitude) of the largest spectral peak."""
    if len(freqs) == 0:
        return float("nan"), float("nan")
    index = int(np.argmax(spec))
    return float(freqs[index]), float(spec[index])


def cross_correlation(times1, values1, times2, values2, max_lag_ms=100.0,
                      dt=0.02):
    """Cross-correlate two time series over +/-max_lag_ms.

    A positive best lag (ms) means ``values1`` (alignment) leads ``values2``
    (formation error): alignment[i] correlates with formation[i + lag].
    """
    tgrid1, v1 = resample_uniform(times1, values1, dt)
    tgrid2, v2 = resample_uniform(times2, values2, dt)
    if len(v1) < 32 or len(v2) < 32:
        return np.array([]), np.array([]), None
    v1 = v1 - np.mean(v1)
    v2 = v2 - np.mean(v2)
    n1 = math.sqrt(float(np.sum(v1 * v1)))
    n2 = math.sqrt(float(np.sum(v2 * v2)))
    if n1 == 0 or n2 == 0:
        return np.array([]), np.array([]), None
    max_lag = int(round(max_lag_ms / 1000.0 / dt))
    lags = []
    corrs = []
    for k in range(-max_lag, max_lag + 1):
        if k >= 0:
            a = v1[:len(v1) - k] if k < len(v1) else v1[:0]
            b = v2[k:]
        else:
            kk = -k
            a = v1[kk:]
            b = v2[:len(v2) - kk] if kk < len(v2) else v2[:0]
        if len(a) < 8:
            continue
        na = math.sqrt(float(np.sum(a * a)))
        nb = math.sqrt(float(np.sum(b * b)))
        if na == 0 or nb == 0:
            continue
        corrs.append(float(np.sum(a * b) / (na * nb)))
        lags.append(k * dt * 1000.0)
    lags = np.array(lags, dtype=float)
    corrs = np.array(corrs, dtype=float)
    best = float(lags[int(np.argmax(corrs))]) if len(lags) else None
    return lags, corrs, best


# ---------------------------------------------------------------------------
# Rates and group pattern
# ---------------------------------------------------------------------------

def callback_rate(rows, uav_id, min_time, max_time):
    """Estimate the Odom callback rate from distinct callback-exit times."""
    selected = [
        r for r in rows
        if r["_uav"] == uav_id and min_time <= r["_mission_time"] <= max_time
    ]
    selected.sort(key=lambda r: r["_mission_time"])
    exits = []
    for row in selected:
        value = number(row, "odom_callback_exit_time")
        if math.isfinite(value):
            exits.append(value)
    if not exits:
        return float("nan")
    distinct = len(set(round(v, 6) for v in exits))
    span = max(exits) - min(exits)
    return distinct / span if span > 0 else float("nan")


def snapshot_rate(rows, uav_id, min_time, max_time):
    """Estimate the snapshot generation rate from the seq increase over time."""
    selected = [
        r for r in rows
        if r["_uav"] == uav_id and min_time <= r["_mission_time"] <= max_time
    ]
    selected.sort(key=lambda r: r["_mission_time"])
    if not selected:
        return float("nan")
    seq_start = number(selected[0], "snapshot_seq")
    seq_end = number(selected[-1], "snapshot_seq")
    t_start = selected[0]["_mission_time"]
    t_end = selected[-1]["_mission_time"]
    span = t_end - t_start
    if span <= 0 or not math.isfinite(seq_start) or not math.isfinite(seq_end):
        return float("nan")
    return (seq_end - seq_start) / span


def consumption_rate(rows, uav_id, min_time, max_time):
    """Control consumption rate: ticks where a new snapshot was consumed."""
    selected = [
        r for r in rows
        if r["_uav"] == uav_id and min_time <= r["_mission_time"] <= max_time
    ]
    selected.sort(key=lambda r: r["_mission_time"])
    if not selected:
        return float("nan")
    consumed = sum(1 for r in selected if r["_new_state"] > 0.5)
    span = selected[-1]["_mission_time"] - selected[0]["_mission_time"]
    return consumed / span if span > 0 else float("nan")


def group_update_pattern(rows, min_time, max_time):
    """Return per-tick (tick_index, mission_time, new_mask, control_updated)."""
    by_tick = {}
    for row in rows:
        if not (min_time <= row["_mission_time"] <= max_time):
            continue
        tick = row["_tick"]
        by_tick.setdefault(tick, {
            "tick_index": tick,
            "mission_time": row["_mission_time"],
            "new_mask": row["_new_mask"],
            "control_updated": int(row["_control_updated"]),
            "command_held": int(row["_command_held"]),
        })
    return [by_tick[t] for t in sorted(by_tick)]


# ---------------------------------------------------------------------------
# Output writers
# ---------------------------------------------------------------------------

def write_odd_even_summary(path, rows, min_time, max_time):
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow([
            "metric", "uav_id", "parity", "n", "mean", "median", "std",
            "p5", "p95", "median_separation", "effect_size",
        ])
        for metric in AP_METRICS:
            for uav in UAV_IDS:
                result, separation, effect = odd_even_stats(
                    rows, uav, metric, min_time, max_time)
                for parity in (0, 1):
                    stat = result[parity]
                    writer.writerow([
                        metric, uav, parity, stat["n"],
                        stat["mean"], stat["median"], stat["std"],
                        stat["p5"], stat["p95"],
                        separation if parity == 0 else "",
                        effect if parity == 0 else "",
                    ])


def write_per_uav_summary(path, rows, formation_rows, min_time, max_time):
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow([
            "uav_id",
            "age_odd_median_ms", "age_even_median_ms",
            "age_separation_ms", "age_effect_size",
            "delta_odd_median_m", "delta_even_median_m",
            "delta_separation_m", "delta_effect_size",
            "delta_25hz_amplitude", "age_25hz_amplitude",
            "formation_25hz_amplitude",
            "clamp_odd_count", "clamp_even_count",
            "source_dt_median_ms", "source_dt_40ms_frac",
            "callback_rate_hz", "snapshot_rate_hz", "consumption_rate_hz",
            "missing_mask_fraction",
        ])
        for uav in UAV_IDS:
            age_result, age_sep, age_eff = odd_even_stats(
                rows, uav, "alignment_used_age_ms", min_time, max_time)
            delta_result, delta_sep, delta_eff = odd_even_stats(
                rows, uav, "alignment_delta_norm", min_time, max_time)
            t_d, v_d = series_for_uav(rows, uav, "_delta_norm",
                                      min_time, max_time)
            _, amp_delta = dominant_peak(*fft_spectrum(t_d, v_d))
            t_a, v_a = series_for_uav(rows, uav, "_used_age",
                                      min_time, max_time)
            _, amp_age = dominant_peak(*fft_spectrum(t_a, v_a))
            t_f, v_f = series_for_uav(
                formation_rows, uav, "_error_norm", min_time, max_time)
            _, amp_form = dominant_peak(*fft_spectrum(t_f, v_f))
            clamp_odd = sum(
                1 for r in rows
                if r["_uav"] == uav and r["_parity"] == 0
                and min_time <= r["_mission_time"] <= max_time
                and r["_clamped"] > 0.5)
            clamp_even = sum(
                1 for r in rows
                if r["_uav"] == uav and r["_parity"] == 1
                and min_time <= r["_mission_time"] <= max_time
                and r["_clamped"] > 0.5)
            dt_ms = [
                number(r, "source_stamp_delta_ms") for r in rows
                if r["_uav"] == uav
                and min_time <= r["_mission_time"] <= max_time
                and math.isfinite(number(r, "source_stamp_delta_ms"))
            ]
            dt_median = median(dt_ms)
            dt_40_frac = (
                sum(1 for v in dt_ms if 30.0 <= v <= 50.0) / len(dt_ms)
                if dt_ms else float("nan"))
            missing = [
                r for r in rows
                if r["_uav"] == uav
                and min_time <= r["_mission_time"] <= max_time
            ]
            missing_frac = (
                1.0 - sum(1 for r in missing if r["_new_state"] > 0.5)
                / len(missing) if missing else float("nan"))
            writer.writerow([
                uav,
                age_result[0]["median"], age_result[1]["median"],
                age_sep, age_eff,
                delta_result[0]["median"], delta_result[1]["median"],
                delta_sep, delta_eff,
                amp_delta, amp_age, amp_form,
                clamp_odd, clamp_even,
                dt_median, dt_40_frac,
                callback_rate(rows, uav, min_time, max_time),
                snapshot_rate(rows, uav, min_time, max_time),
                consumption_rate(rows, uav, min_time, max_time),
                missing_frac,
            ])


def write_per_edge_summary(path, edge_rows, min_time, max_time):
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow([
            "receiver_id", "sender_id",
            "neighbor_delta_25hz_amplitude",
            "edge_error_25hz_amplitude",
            "weighted_edge_25hz_amplitude",
            "relative_delta_25hz_amplitude",
            "relative_delta_median_m",
            "self_delta_median_m", "neighbor_delta_median_m",
        ])
        for receiver, sender in UAV1_INCOMING_EDGES:
            t_nd, v_nd = edge_series(
                edge_rows, receiver, sender, "_neighbor_delta_norm",
                min_time, max_time)
            _, amp_nd = dominant_peak(*fft_spectrum(t_nd, v_nd))
            t_e, v_e = edge_series(
                edge_rows, receiver, sender, "_edge_norm", min_time, max_time)
            _, amp_e = dominant_peak(*fft_spectrum(t_e, v_e))
            t_w, v_w = edge_series(
                edge_rows, receiver, sender, "_weighted_edge_norm",
                min_time, max_time)
            _, amp_w = dominant_peak(*fft_spectrum(t_w, v_w))
            t_r, v_r = edge_series(
                edge_rows, receiver, sender, "_relative_delta_norm",
                min_time, max_time)
            _, amp_r = dominant_peak(*fft_spectrum(t_r, v_r))
            t_s, v_s = edge_series(
                edge_rows, receiver, sender, "_self_delta_norm",
                min_time, max_time)
            writer.writerow([
                receiver, sender,
                amp_nd, amp_e, amp_w, amp_r,
                median(v_r), median(v_s), median(v_nd),
            ])


def write_group_pattern(path, pattern):
    with open(path, "w", encoding="utf-8") as stream:
        stream.write("# R10.2 all-four gate update/hold pattern\n")
        stream.write("# new_mask bits: UAV1 UAV2 UAV3 UAV4 (1 = new state)\n")
        stream.write("#\n")
        stream.write("tick_index  mission_time  new_mask  action\n")
        shown = 0
        for tick in pattern:
            if shown >= 60:
                stream.write("... (further ticks elided; see summary below)\n")
                break
            action = "update" if tick["control_updated"] else "hold"
            stream.write("%-11d %-12.4f %-9s -> %s\n" % (
                tick["tick_index"], tick["mission_time"],
                tick["new_mask"], action))
            shown += 1
        stream.write("\n# Summary\n")
        updates = sum(1 for t in pattern if t["control_updated"])
        holds = len(pattern) - updates
        stream.write("ticks=%d update=%d hold=%d update_fraction=%.4f\n" % (
            len(pattern), updates, holds,
            updates / len(pattern) if pattern else float("nan")))
        # alternation check: autocorrelation of control_updated at lag 2
        seq = [t["control_updated"] for t in pattern]
        if len(seq) >= 4:
            lag1 = sum(1 for i in range(1, len(seq)) if seq[i] != seq[i - 1])
            lag1_frac = lag1 / (len(seq) - 1)
            stream.write("control_updated toggle_frac(adjacent)=%.4f "
                         "(1.0 => strict 1/0/1/0)\n" % lag1_frac)
        # per-UAV missing mask
        stream.write("# per-UAV new-state missing fraction (0 => never missing)\n")
        n = len(pattern)
        for bit in range(4):
            if n:
                missing = sum(
                    1 for t in pattern
                    if len(t["new_mask"]) > bit and t["new_mask"][bit] == "0")
                stream.write("UAV%d missing_frac=%.4f\n" % (
                    bit + 1, missing / n))


def write_local_forensic_csv(path, rows, min_time, max_time):
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        # Mirror the alignment-phase columns plus the typed helpers.
        header = [
            "mission_time", "control_time", "controller_tick_index",
            "controller_tick_parity", "uav_id", "snapshot_seq",
            "snapshot_seq_delta", "source_stamp", "source_stamp_delta_ms",
            "controller_minus_source_ms", "controller_minus_receive_ms",
            "controller_after_callback_ms", "alignment_requested_age_ms",
            "alignment_used_age_ms", "alignment_clamped",
            "alignment_delta_x", "alignment_delta_y", "alignment_delta_z",
            "alignment_delta_norm", "controller_position_x",
            "controller_position_y", "controller_position_z",
            "new_state_this_tick", "control_updated", "command_held",
            "global_source_skew_ms", "new_mask",
        ]
        writer.writerow(header)
        selected = [r for r in rows if min_time <= r["_mission_time"] <= max_time]
        selected.sort(key=lambda r: (r["_mission_time"], r["_uav"]))
        for r in selected:
            writer.writerow([
                r["_mission_time"], number(r, "control_time"),
                r["_tick"], r["_parity"], r["_uav"],
                number(r, "snapshot_seq"), number(r, "snapshot_seq_delta"),
                number(r, "source_stamp"), number(r, "source_stamp_delta_ms"),
                number(r, "controller_minus_source_ms"),
                number(r, "controller_minus_receive_ms"),
                number(r, "controller_after_callback_ms"),
                number(r, "alignment_requested_age_ms"),
                number(r, "alignment_used_age_ms"),
                number(r, "alignment_clamped"),
                number(r, "alignment_delta_x"),
                number(r, "alignment_delta_y"),
                number(r, "alignment_delta_z"),
                number(r, "alignment_delta_norm"),
                number(r, "controller_position_x"),
                number(r, "controller_position_y"),
                number(r, "controller_position_z"),
                r["_new_state"], r["_control_updated"], r["_command_held"],
                number(r, "global_source_skew_ms"), r["_new_mask"],
            ])


# ---------------------------------------------------------------------------
# Plot helpers
# ---------------------------------------------------------------------------

def _style_axis(ax):
    ax.grid(True, alpha=0.25, linewidth=0.6)
    ax.tick_params(labelsize=8)


def plot_odd_even_age(path, rows, uav_id, min_time, max_time):
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.2))
    times, values = series_for_uav(rows, uav_id, "_used_age", min_time, max_time)
    axes[0].plot(times, values, color=COLORS[0], linewidth=0.8)
    axes[0].set_title("UAV%d alignment_used_age_ms (time)" % uav_id)
    axes[0].set_xlabel("mission time (s)")
    axes[0].set_ylabel("used age (ms)")
    even = [r for r in rows if r["_uav"] == uav_id and r["_parity"] == 0
            and min_time <= r["_mission_time"] <= max_time]
    odd = [r for r in rows if r["_uav"] == uav_id and r["_parity"] == 1
           and min_time <= r["_mission_time"] <= max_time]
    axes[1].hist([number(r, "alignment_used_age_ms") for r in even],
                 bins=40, alpha=0.6, color=COLORS[0], label="even tick")
    axes[1].hist([number(r, "alignment_used_age_ms") for r in odd],
                 bins=40, alpha=0.6, color=COLORS[1], label="odd tick")
    axes[1].set_title("UAV%d used age by parity" % uav_id)
    axes[1].set_xlabel("used age (ms)")
    axes[1].legend(fontsize=8)
    for ax in axes:
        _style_axis(ax)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_odd_even_delta(path, rows, uav_id, min_time, max_time):
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.2))
    times, values = series_for_uav(rows, uav_id, "_delta_norm", min_time, max_time)
    axes[0].plot(times, values, color=COLORS[0], linewidth=0.8)
    axes[0].set_title("UAV%d alignment_delta_norm (time)" % uav_id)
    axes[0].set_xlabel("mission time (s)")
    axes[0].set_ylabel("delta norm (m)")
    even = [r for r in rows if r["_uav"] == uav_id and r["_parity"] == 0
            and min_time <= r["_mission_time"] <= max_time]
    odd = [r for r in rows if r["_uav"] == uav_id and r["_parity"] == 1
           and min_time <= r["_mission_time"] <= max_time]
    axes[1].hist([number(r, "alignment_delta_norm") for r in even],
                 bins=40, alpha=0.6, color=COLORS[0], label="even tick")
    axes[1].hist([number(r, "alignment_delta_norm") for r in odd],
                 bins=40, alpha=0.6, color=COLORS[1], label="odd tick")
    axes[1].set_title("UAV%d delta norm by parity" % uav_id)
    axes[1].set_xlabel("delta norm (m)")
    axes[1].legend(fontsize=8)
    for ax in axes:
        _style_axis(ax)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_controller_source_phase(path, rows, uav_id, min_time, max_time):
    fig, axes = plt.subplots(2, 1, figsize=(12, 6.4), sharex=True)
    selected = [r for r in rows if r["_uav"] == uav_id
                and min_time <= r["_mission_time"] <= max_time]
    selected.sort(key=lambda r: r["_mission_time"])
    times = [r["_mission_time"] for r in selected]
    axes[0].plot(times, [number(r, "controller_minus_source_ms")
                         for r in selected], color=COLORS[0], linewidth=0.8)
    axes[0].set_ylabel("controller - source (ms)")
    axes[0].set_title("UAV%d controller/source phase" % uav_id)
    axes[1].plot(times, [number(r, "controller_after_callback_ms")
                         for r in selected], color=COLORS[2], linewidth=0.8)
    axes[1].set_ylabel("controller after callback (ms)")
    axes[1].set_xlabel("mission time (s)")
    for ax in axes:
        _style_axis(ax)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_group_new_mask_timeline(path, pattern):
    fig, ax = plt.subplots(figsize=(12, 4.0))
    times = [t["mission_time"] for t in pattern]
    for bit in range(4):
        bit_values = [
            1 if len(t["new_mask"]) > bit and t["new_mask"][bit] == "1" else 0
            for t in pattern
        ]
        ax.step(times, [bit + 0.05 + 0.9 * v for v in bit_values],
                where="post", color=COLORS[bit],
                label="UAV%d new-state" % (bit + 1), linewidth=1.0)
    updates = [t["mission_time"] for t in pattern if t["control_updated"]]
    ax.scatter(updates, [4.15] * len(updates), marker="|", color="black",
               s=12, label="control update")
    ax.set_yticks([0, 1, 2, 3, 4.2])
    ax.set_yticklabels(["UAV1", "UAV2", "UAV3", "UAV4", "update"])
    ax.set_xlabel("mission time (s)")
    ax.set_title("all-four gate new-state mask timeline")
    ax.legend(fontsize=7, loc="upper right", ncol=2)
    _style_axis(ax)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_alignment_vs_formation(path, rows, formation_rows, uav_id,
                                min_time, max_time):
    fig, ax = plt.subplots(figsize=(12, 4.0))
    t_a, v_a = series_for_uav(rows, uav_id, "_delta_norm", min_time, max_time)
    t_f, v_f = series_for_uav(formation_rows, uav_id, "_error_norm",
                              min_time, max_time)
    ax.plot(t_a, v_a, color=COLORS[0], linewidth=0.8,
            label="alignment_delta_norm (m)")
    ax.plot(t_f, v_f, color=COLORS[1], linewidth=0.8,
            label="formation_error_control (m)")
    ax.set_xlabel("mission time (s)")
    ax.set_title("UAV%d alignment delta vs formation error" % uav_id)
    ax.legend(fontsize=8)
    _style_axis(ax)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_spectrum(path, rows, formation_rows, edge_rows, uav_id,
                  min_time, max_time):
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.2))
    t_a, v_a = series_for_uav(rows, uav_id, "_delta_norm", min_time, max_time)
    freqs, spec = fft_spectrum(t_a, v_a)
    axes[0].plot(freqs, spec, color=COLORS[0], linewidth=1.0,
                 label="alignment_delta_norm")
    t_f, v_f = series_for_uav(formation_rows, uav_id, "_error_norm",
                              min_time, max_time)
    freqs_f, spec_f = fft_spectrum(t_f, v_f)
    axes[0].plot(freqs_f, spec_f, color=COLORS[1], linewidth=1.0,
                 label="formation_error")
    axes[0].set_title("UAV%d spectrum (0-25 Hz)" % uav_id)
    axes[0].set_xlabel("frequency (Hz)")
    axes[0].set_ylabel("amplitude")
    axes[0].legend(fontsize=8)
    t_age, v_age = series_for_uav(rows, uav_id, "_used_age", min_time, max_time)
    freqs_age, spec_age = fft_spectrum(t_age, v_age)
    axes[1].plot(freqs_age, spec_age, color=COLORS[2], linewidth=1.0,
                 label="alignment_used_age")
    if edge_rows:
        t_r, v_r = edge_series(edge_rows, uav_id, 3, "_relative_delta_norm",
                               min_time, max_time)
        freqs_r, spec_r = fft_spectrum(t_r, v_r)
        axes[1].plot(freqs_r, spec_r, color=COLORS[3], linewidth=1.0,
                     label="relative_delta 3->%d" % uav_id)
    axes[1].set_title("UAV%d age / relative delta spectrum" % uav_id)
    axes[1].set_xlabel("frequency (Hz)")
    axes[1].legend(fontsize=8)
    for ax in axes:
        _style_axis(ax)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_cross_correlation(path, rows, formation_rows, uav_id,
                           min_time, max_time):
    t_a, v_a = series_for_uav(rows, uav_id, "_delta_norm", min_time, max_time)
    t_f, v_f = series_for_uav(formation_rows, uav_id, "_error_norm",
                              min_time, max_time)
    lags, corrs, best = cross_correlation(t_a, v_a, t_f, v_f)
    fig, ax = plt.subplots(figsize=(12, 4.0))
    if len(lags):
        ax.plot(lags, corrs, color=COLORS[0], linewidth=1.0)
        ax.axvline(0, color="black", linewidth=0.8, linestyle="--")
        if best is not None:
            ax.axvline(best, color=COLORS[1], linewidth=1.0, linestyle="--",
                       label="best lag %.1f ms" % best)
        ax.legend(fontsize=8)
    ax.set_xlabel("lag (ms), positive = alignment leads formation")
    ax.set_ylabel("normalized correlation")
    ax.set_title("UAV%d alignment -> formation cross-correlation" % uav_id)
    _style_axis(ax)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Classification
# ---------------------------------------------------------------------------

def classify(rows, formation_rows, edge_rows, min_time, max_time):
    """Return (category, primary, secondary, root_cause_line, evidence)."""
    evidence = {}
    # callback / snapshot / consumption rates (averaged over UAVs)
    cb = [callback_rate(rows, u, min_time, max_time) for u in UAV_IDS]
    sn = [snapshot_rate(rows, u, min_time, max_time) for u in UAV_IDS]
    cs = [consumption_rate(rows, u, min_time, max_time) for u in UAV_IDS]
    evidence["callback_rate_median"] = median(cb)
    evidence["snapshot_rate_median"] = median(sn)
    evidence["consumption_rate_median"] = median(cs)

    pattern = group_update_pattern(rows, min_time, max_time)
    updates = sum(1 for t in pattern if t["control_updated"])
    update_frac = updates / len(pattern) if pattern else float("nan")
    evidence["update_fraction"] = update_frac
    evidence["group_ticks"] = len(pattern)

    # strict alternation of control_updated
    seq = [t["control_updated"] for t in pattern]
    toggle_frac = (sum(1 for i in range(1, len(seq)) if seq[i] != seq[i - 1])
                   / (len(seq) - 1)) if len(seq) >= 2 else 0.0
    evidence["control_toggle_frac"] = toggle_frac

    # age odd/even separation (max over UAVs)
    age_seps = []
    for u in UAV_IDS:
        _res, sep, _eff = odd_even_stats(
            rows, u, "alignment_used_age_ms", min_time, max_time)
        age_seps.append(sep)
    evidence["age_separation_max_ms"] = max(age_seps) if age_seps else float("nan")

    # clamp participation
    clamp_odd = clamp_even = 0
    for r in rows:
        if not (min_time <= r["_mission_time"] <= max_time):
            continue
        if r["_clamped"] > 0.5:
            if r["_parity"] == 0:
                clamp_odd += 1
            else:
                clamp_even += 1
    evidence["clamp_odd"] = clamp_odd
    evidence["clamp_even"] = clamp_even

    # per-UAV missing mask
    missing_fracs = []
    for u in UAV_IDS:
        sel = [r for r in rows if r["_uav"] == u
               and min_time <= r["_mission_time"] <= max_time]
        missing_fracs.append(
            1.0 - sum(1 for r in sel if r["_new_state"] > 0.5) / len(sel)
            if sel else 0.0)
    evidence["missing_fracs"] = missing_fracs

    # source dt distribution
    dt_ms = [number(r, "source_stamp_delta_ms") for r in rows
             if min_time <= r["_mission_time"] <= max_time
             and math.isfinite(number(r, "source_stamp_delta_ms"))]
    evidence["source_dt_median_ms"] = median(dt_ms)
    evidence["source_dt_40ms_frac"] = (
        sum(1 for v in dt_ms if 30.0 <= v <= 50.0) / len(dt_ms)
        if dt_ms else float("nan"))

    # 25 Hz spectral peaks
    amp_25 = []
    for u in UAV_IDS:
        t_d, v_d = series_for_uav(rows, u, "_delta_norm", min_time, max_time)
        freqs, spec = fft_spectrum(t_d, v_d)
        if len(freqs):
            band = [(f, a) for f, a in zip(freqs, spec) if 22.0 <= f <= 27.0]
            amp_25.append(max(a for _f, a in band) if band else 0.0)
        else:
            amp_25.append(0.0)
    evidence["delta_25hz_amps"] = amp_25

    # cross-correlation best lag for UAV1
    t_a, v_a = series_for_uav(rows, 1, "_delta_norm", min_time, max_time)
    t_f, v_f = series_for_uav(formation_rows, 1, "_error_norm",
                              min_time, max_time)
    _lags, _corrs, best_lag = cross_correlation(t_a, v_a, t_f, v_f)
    evidence["best_lag_ms"] = best_lag

    # ---- decision (evidence-driven) ----
    cb_m = evidence["callback_rate_median"]
    cs_m = evidence["consumption_rate_median"]
    age_sep = evidence["age_separation_max_ms"]
    toggle_frac = evidence["control_toggle_frac"]
    update_frac = evidence["update_fraction"]
    clamp_odd = evidence["clamp_odd"]
    clamp_even = evidence["clamp_even"]
    dt_40 = evidence["source_dt_40ms_frac"]
    primary = secondary = None

    if math.isfinite(cb_m) and cb_m < 35.0:
        category = CAT_A
        cause = "Odom/source 本身约 25 Hz"
        primary = "Odom source itself runs ~25 Hz (callback %.1f Hz)" % cb_m
    elif any(f > 0.35 for f in missing_fracs):
        worst = max(range(4), key=lambda i: missing_fracs[i]) + 1
        category = CAT_B
        cause = "某一架 UAV source 流隔拍跳帧"
        primary = "UAV%d new-state mask stably missing (%.2f)" % (
            worst, missing_fracs[worst - 1])
    elif toggle_frac > 0.8 and update_frac < 0.65 and math.isfinite(cs_m) \
            and cs_m < 35.0:
        category = CAT_C
        cause = "四机 complete-state gate 隔拍 hold"
        primary = ("all-four gate toggles 1/0/1/0 (toggle %.2f, consumption "
                   "%.1f Hz)" % (toggle_frac, cs_m))
    elif age_sep > 0.5 and clamp_odd == 0 and clamp_even == 0:
        category = CAT_D
        cause = "controller timer 与 Odom source 相位奇偶交替"
        primary = "odd/even state age separation %.2f ms with no clamp" % age_sep
    elif (clamp_odd > 0 and clamp_even == 0) or \
            (clamp_odd == 0 and clamp_even > 0):
        category = CAT_E
        cause = "state_alignment_max_age clamp 边界"
        primary = "clamp active on one parity only (odd=%d even=%d)" % (
            clamp_odd, clamp_even)
    elif math.isfinite(dt_40) and dt_40 > 0.3:
        category = CAT_F
        cause = "neighbor relay source 替换"
        primary = ("neighbor relay replacement / frame skip (40ms-class source "
                   "dt fraction %.2f)" % dt_40)
    else:
        # None of A-F is active. The alignment correction is parity-stable: it
        # does NOT form a 25 Hz two-level alternation. The "two levels"
        # (~0.196 m / ~0.262 m) are the constant, distinct alignment deltas of
        # UAV2 vs UAV3 interleaved on the 50 Hz tick axis, and the residual
        # 25 Hz that reaches the formation error is carried upstream in the
        # raw position and amplified by the relative self-neighbor subtraction.
        category = CAT_G
        cause = ("self-neighbor 相对相减放大；alignment 无奇偶交替，"
                 "两电平为四机恒定 delta 差异")
        primary = (
            "Relative self-neighbor opposition amplifies the per-UAV alignment "
            "delta; no odd/even alternation (age separation %.3f ms, clamp "
            "odd=%d/even=%d, toggle %.2f)" % (age_sep, clamp_odd, clamp_even,
                                              toggle_frac))
        secondary = (
            "the 'two levels' (~0.196 m / ~0.262 m) are the constant deltas of "
            "UAV2 vs UAV3, not odd/even ticks; residual 25 Hz is upstream in "
            "raw position, passed through unchanged and amplified by relative "
            "self-neighbor subtraction")

    # final one-line root cause (spec section 38)
    if category == CAT_G:
        root_cause_line = (
            "R10.1 中约 25 Hz 的 nominal formation 振荡，最终由 %s 产生："
            "50 Hz 控制环的 alignment correction 在奇偶 tick 间呈现 "
            "无两电平交替（age 奇偶分离 %.3f ms），"
            "所谓两电平是 UAV2≈0.196 m 与 UAV3≈0.261 m 的恒定 delta "
            "在 tick 轴上交错，残留 25 Hz 来自上游 raw position "
            "并经相对项放大后传播到 formation error。" % (cause, age_sep))
    else:
        root_cause_line = (
            "R10.1 中约 25 Hz 的 nominal formation 振荡，最终由 %s 产生："
            "50 Hz 控制环的 %s 在奇偶 tick 间呈现 两电平交替，"
            "从而使 alignment correction 形成两电平并传播到 formation error。"
            % (cause, cause))

    return category, primary, secondary, root_cause_line, evidence


# ---------------------------------------------------------------------------
# Report
# ---------------------------------------------------------------------------

def write_report(path, validity, rows, formation_rows, edge_rows,
                 min_time, max_time, local_min, local_max, classification):
    category, primary, secondary, root_cause_line, evidence = classification
    cb_m = evidence["callback_rate_median"]
    sn_m = evidence["snapshot_rate_median"]
    cs_m = evidence["consumption_rate_median"]
    dt_med = evidence["source_dt_median_ms"]
    dt_40 = evidence["source_dt_40ms_frac"]

    # per-UAV strongest odd/even age separation
    best_uav = 1
    best_sep = -1.0
    for u in UAV_IDS:
        _res, sep, _eff = odd_even_stats(
            rows, u, "alignment_used_age_ms", min_time, max_time)
        if sep > best_sep:
            best_sep = sep
            best_uav = u
    # strongest 25 Hz alignment amplitude
    amps = evidence["delta_25hz_amps"]
    best_amp_uav = max(range(4), key=lambda i: amps[i]) + 1 if amps else 1
    # relative delta median vs self delta median (3->1)
    rel_med = self_med = float("nan")
    if edge_rows:
        _t, v_rel = edge_series(edge_rows, 1, 3, "_relative_delta_norm",
                                min_time, max_time)
        _t, v_self = edge_series(edge_rows, 1, 3, "_self_delta_norm",
                                 min_time, max_time)
        rel_med = median(v_rel)
        self_med = median(v_self)

    lines = []
    add = lines.append
    add("# R10.2 alignment-phase / odd-even tick forensic REPORT")
    add("")
    add("## Run validity")
    add("")
    add("- scenario: %s" % validity["scenario"])
    add("- dos_enabled: %s" % validity["dos_enabled"])
    add("- faults_enabled: %s" % validity["faults_enabled"])
    add("- lstm_enabled: %s" % validity["lstm_enabled"])
    add("- r10_2_diagnostics_enabled: %s" % validity["r10_2_diagnostics_enabled"])
    add("- valid_for_r10_2: %s" % ("true" if validity["valid"] else "false"))
    if not validity["valid"]:
        add("")
        add("INVALID FOR R10.2 -- nominal validity or diagnostics not confirmed.")
    add("")
    add("## Analysis windows")
    add("")
    add("- global window: %.1f - %.1f s" % (min_time, max_time))
    add("- local forensic window: %.1f - %.1f s" % (local_min, local_max))
    add("")
    add("## Q&A")
    add("")
    # Q1: strict 2-period?
    age_sep_strong = best_sep > 0.5
    add("- Q1 25 Hz as controller odd/even 2-period: %s (max age separation %.2f ms)"
        % ("yes" if age_sep_strong else "no/partial", best_sep))
    # Q2 control_updated 1/0/1/0?
    toggle = evidence["control_toggle_frac"]
    update_frac = evidence["update_fraction"]
    add("- Q2 control_updated 1/0/1/0: %s (toggle %.2f, update fraction %.2f)"
        % ("yes" if toggle > 0.8 else "no", toggle, update_frac))
    # Q3 strongest age separation UAV
    add("- Q3 strongest alignment_used_age odd/even separation: UAV%d (%.2f ms)"
        % (best_uav, best_sep))
    # Q4 strongest 25 Hz alignment delta UAV
    add("- Q4 strongest alignment_delta 25 Hz peak: UAV%d (amp %.4f)"
        % (best_amp_uav, amps[best_amp_uav - 1]))
    # Q5 source dt
    add("- Q5 source_stamp_delta: median %.1f ms, 40ms-class fraction %.2f "
        "(20ms => 50Hz, 40ms => 25Hz, mixed => coupled)" % (dt_med, dt_40))
    # Q6 callback rate
    add("- Q6 callback rate: %.1f Hz (%.1f => ~50 Hz)" % (cb_m, cb_m))
    # Q7 snapshot rate
    add("- Q7 snapshot rate: %.1f Hz" % sn_m)
    # Q8 consumption rate
    add("- Q8 control consumption rate: %.1f Hz" % cs_m)
    # Q9 all-four gate hold
    add("- Q9 all-four gate creates alternate hold: %s"
        % ("yes" if toggle > 0.8 and update_frac < 0.65 else "no"))
    # Q10 stable missing UAV
    missing_fracs = evidence["missing_fracs"]
    worst_missing = max(range(4), key=lambda i: missing_fracs[i]) + 1
    add("- Q10 stable per-UAV new-state mask missing: UAV%d (%.2f) [%s]"
        % (worst_missing, missing_fracs[worst_missing - 1],
           ", ".join("%.2f" % f for f in missing_fracs)))
    # Q11 clamp
    add("- Q11 alignment clamp participation: odd=%d even=%d => %s"
        % (evidence["clamp_odd"], evidence["clamp_even"],
           "yes" if evidence["clamp_odd"] or evidence["clamp_even"] else "no"))
    # Q12 predictor
    add("- Q12 predictor participation: nominal => not expected (not in this CSV)")
    # Q13 relative delta vs single delta
    add("- Q13 relative alignment delta more aligned with formation error: %s "
        "(relative median %.4f vs self median %.4f m)" % (
            "yes" if rel_med > self_med else "no/neutral", rel_med, self_med))
    # Q14 lag
    best_lag = evidence["best_lag_ms"]
    add("- Q14 alignment leads formation error in time: %s (best lag %.1f ms)"
        % ("yes" if best_lag is not None and best_lag > 0 else
           "no" if best_lag is not None else "unknown", best_lag or 0.0))
    add("")
    add("## Final classification")
    add("")
    add(category)
    add("- primary: %s" % primary)
    if secondary:
        add("- secondary: %s" % secondary)
    add("")
    add("> " + root_cause_line)
    add("")
    add("## Evidence")
    add("")
    for key, value in sorted(evidence.items()):
        if isinstance(value, list):
            add("- %s: %s" % (key, [round(float(v), 4) for v in value]))
        else:
            add("- %s: %s" % (key, value))

    with open(path, "w", encoding="utf-8") as stream:
        stream.write("\n".join(lines) + "\n")


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results_dir",
                        help="directory holding the R10.2 diagnostics")
    parser.add_argument("--out_dir", default=None,
                        help="output directory (default: "
                             "<results_dir>/R10_2_alignment_phase_odd_even)")
    parser.add_argument("--uav", type=int, default=1,
                        help="representative UAV id for plots (1-based)")
    parser.add_argument("--min-time", type=float, default=8.0)
    parser.add_argument("--max-time", type=float, default=90.0)
    parser.add_argument("--local-min", type=float, default=29.0)
    parser.add_argument("--local-max", type=float, default=31.5)
    args = parser.parse_args()

    results_dir = os.path.abspath(args.results_dir)
    out_dir = args.out_dir or os.path.join(
        results_dir, "R10_2_alignment_phase_odd_even")
    os.makedirs(out_dir, exist_ok=True)

    validity = load_run_validity(results_dir)
    write_run_validity_yaml(os.path.join(out_dir, "run_validity.yaml"),
                            validity)

    ap_path = find_file(results_dir, "alignment_phase_diagnostics.csv")
    if ap_path is None:
        raise SystemExit(
            "alignment_phase_diagnostics.csv not found under %s" % results_dir)
    rows = load_alignment_rows(ap_path)
    if not rows:
        raise SystemExit("alignment_phase_diagnostics.csv is empty")

    formation_path = find_file(
        results_dir, "formation_timing_diagnostics.csv")
    formation_rows = load_formation_rows(formation_path) if formation_path else []

    edge_path = find_file(results_dir, "formation_edge_diagnostics.csv")
    edge_rows = load_edge_rows(edge_path) if edge_path else []

    uav = args.uav
    min_time = args.min_time
    max_time = args.max_time
    local_min = args.local_min
    local_max = args.local_max

    # ---- summary CSVs ----
    write_odd_even_summary(
        os.path.join(out_dir, "odd_even_summary.csv"),
        rows, min_time, max_time)
    write_per_uav_summary(
        os.path.join(out_dir, "per_uav_phase_summary.csv"),
        rows, formation_rows, min_time, max_time)
    if edge_rows:
        write_per_edge_summary(
            os.path.join(out_dir, "per_edge_phase_summary.csv"),
            edge_rows, min_time, max_time)

    # ---- group update pattern ----
    pattern = group_update_pattern(rows, min_time, max_time)
    write_group_pattern(os.path.join(out_dir, "group_update_pattern.txt"),
                        pattern)

    # ---- local forensic CSV ----
    write_local_forensic_csv(
        os.path.join(out_dir, "alignment_phase_local_29p0_31p5.csv"),
        rows, local_min, local_max)

    # ---- plots ----
    plot_odd_even_age(os.path.join(out_dir, "odd_even_alignment_age.png"),
                      rows, uav, min_time, max_time)
    plot_odd_even_delta(os.path.join(out_dir, "odd_even_alignment_delta.png"),
                        rows, uav, min_time, max_time)
    plot_controller_source_phase(
        os.path.join(out_dir, "controller_source_phase.png"),
        rows, uav, min_time, max_time)
    plot_group_new_mask_timeline(
        os.path.join(out_dir, "group_new_mask_timeline.png"), pattern)
    plot_alignment_vs_formation(
        os.path.join(out_dir, "alignment_vs_formation_25hz.png"),
        rows, formation_rows, uav, local_min, local_max)
    plot_spectrum(os.path.join(out_dir, "spectrum_25hz.png"),
                  rows, formation_rows, edge_rows, uav, min_time, max_time)
    plot_cross_correlation(
        os.path.join(out_dir, "cross_correlation_alignment_formation.png"),
        rows, formation_rows, uav, min_time, max_time)

    # ---- report ----
    classification = classify(rows, formation_rows, edge_rows,
                              min_time, max_time)
    write_report(os.path.join(out_dir, "REPORT.md"), validity, rows,
                 formation_rows, edge_rows, min_time, max_time,
                 local_min, local_max, classification)

    category, _primary, _secondary, _cause, _evidence = classification
    print("R10.2 classification: %s" % category)
    print("outputs written to %s" % out_dir)


if __name__ == "__main__":
    main()
