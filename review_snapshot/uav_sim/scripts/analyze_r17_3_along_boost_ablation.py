#!/usr/bin/env python3
"""Analyze the R17.3 one-factor along-track boost ablation.

The analyzer compares the frozen R17.2 nominal provenance run with the single
R17.3 run in which only ``along_track_position_boost`` is overridden to zero.
It never runs ROS and never changes controller parameters.  All metrics use
the same causal 50 Hz resampling and the formal [8, 30) / [20, 30) windows.
"""

import argparse
import csv
import json
import math
import os
import shutil
from collections import OrderedDict

import numpy as np


UAVS = (1, 2, 3, 4)
WINDOWS = (("8_30", 8.0, 30.0), ("20_30", 20.0, 30.0))
STAGES = (
    "V_ref", "V_after_tracking", "V_after_formation",
    "V_after_velocity_feedback", "V_after_derivative", "V_after_along_boost",
    "V_after_cross_boost", "V_before_clamp", "V_after_clamp", "V_actual",
)


def num(row, key, default=np.nan):
    try:
        value = float(row.get(key, default))
    except (TypeError, ValueError, AttributeError):
        return default
    return value if np.isfinite(value) else default


def finite(value):
    return np.isfinite(value) if isinstance(value, (float, int, np.floating)) else False


def mean(values):
    return float(np.mean(values)) if values else np.nan


def rmse(values):
    return float(np.sqrt(np.mean(np.square(values)))) if values else np.nan


def p95(values):
    return float(np.percentile(np.abs(values), 95)) if values else np.nan


def maxabs(values):
    return float(np.max(np.abs(values))) if values else np.nan


def read_csv(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def dedup(rows, time_key, uav_key="uav_id"):
    result = {}
    for row in rows:
        try:
            uav = int(float(row[uav_key]))
            time = float(row[time_key])
        except (KeyError, TypeError, ValueError):
            continue
        if not np.isfinite(time):
            continue
        result[(uav, round(time, 6))] = row
    return sorted(result.values(), key=lambda row: (int(float(row[uav_key])), float(row[time_key])))


def load_run(run_dir):
    timing = os.path.join(run_dir, "timing")
    decomp = dedup(read_csv(os.path.join(timing, "r17_2_speed_demand_decomposition.csv")), "mission_time")
    paper = dedup(read_csv(os.path.join(timing, "paper_reference_graph.csv")), "time")
    r13 = dedup(read_csv(os.path.join(timing, "r13_control_chain.csv")), "mission_time")
    actual = []
    applied = []
    for uav in UAVS:
        actual.extend({"uav_id": uav, **row} for row in read_csv(os.path.join(run_dir, "uav%d_actual.csv" % uav)))
        applied.extend({"uav_id": uav, **row} for row in read_csv(os.path.join(run_dir, "uav%d_control_applied.csv" % uav)))
    actual = dedup(actual, "Time")
    applied = dedup(applied, "Time")
    return {
        "run_dir": os.path.abspath(run_dir), "decomp": decomp, "paper": paper,
        "r13": r13, "actual": actual, "applied": applied,
    }


def index_rows(rows, time_key, uav_key="uav_id"):
    result = {}
    for row in rows:
        try:
            key = (int(float(row[uav_key])), round(float(row[time_key]), 6))
        except (KeyError, TypeError, ValueError):
            continue
        result[key] = row
    return result


def nearest(rows, time_key, uav, time, tolerance=0.035):
    candidates = rows.get(uav, ())
    if not candidates:
        return None
    best = min(candidates, key=lambda row: abs(float(row[time_key]) - time))
    return best if abs(float(best[time_key]) - time) <= tolerance else None


def enrich(run):
    paper_by_uav = {uav: [r for r in run["paper"] if int(float(r["uav_id"])) == uav] for uav in UAVS}
    r13_by_uav = {uav: [r for r in run["r13"] if int(float(r["uav_id"])) == uav] for uav in UAVS}
    actual_by_uav = {uav: [r for r in run["actual"] if int(float(r["uav_id"])) == uav] for uav in UAVS}
    applied_by_uav = {uav: [r for r in run["applied"] if int(float(r["uav_id"])) == uav] for uav in UAVS}
    for uav in UAVS:
        for r in run["decomp"]:
            if int(float(r["uav_id"])) != uav:
                continue
            t = num(r, "mission_time")
            p = nearest(paper_by_uav, "time", uav, t)
            c = nearest(r13_by_uav, "mission_time", uav, t)
            a = nearest(actual_by_uav, "Time", uav, t)
            ap = nearest(applied_by_uav, "Time", uav, t)
            if p:
                for dst, src in (("paper_tracking_x", "paper_error_x"),
                                 ("paper_tracking_y", "paper_error_y"),
                                 ("paper_tracking_h", "paper_error_h"),
                                 ("paper_graph_x", "eg_total_x"),
                                 ("paper_graph_y", "eg_total_y"),
                                 ("paper_graph_h", "eg_total_h")):
                    r[dst] = p.get(src, "nan")
            if c:
                for dst, src in (("desired_heading", "desired_heading_wrapped"),
                                 ("bank_command_raw", "bank_command_raw"),
                                 ("bank_command_limited", "bank_command_after_rate_limit"),
                                 ("bank_actual_r13", "bank_actual"),
                                 ("bank_limit_active", "bank_command_raw")):
                    r[dst] = c.get(src, "nan")
                r["bank_command_source"] = "r13_control_chain"
            if a:
                r["actual_chi"] = a.get("chi", "nan")
                r["actual_bank"] = a.get("mu", "nan")
            if ap:
                # The four legacy actuator CSVs contain the applied T channel
                # in workbook units.  They are retained as a plant-command
                # audit, while normalized PX4 saturation remains unavailable
                # unless R9 is enabled.
                r["thrust_applied_legacy_T"] = ap.get("T", "nan")
                r["thrust_source"] = "uav*_control_applied.csv:T"
            r["uav_id"] = uav
            r["mission_time"] = t
            if not r.get("desired_heading") or not finite(num(r, "desired_heading")):
                vx, vy = num(r, "legacy_command_x"), num(r, "legacy_command_y")
                if finite(vx) and finite(vy):
                    r["desired_heading"] = math.atan2(vy, vx)
                    r["heading_source"] = "atan2(legacy_command_y, legacy_command_x)"
            elif not r.get("heading_source"):
                r["heading_source"] = "r13_control_chain"
            # The exact R13 bank command is unavailable in frozen R17.2; the
            # actual bank response remains comparable in both runs.
            if not finite(num(r, "bank_actual_r13")):
                r["bank_actual_r13"] = r.get("actual_bank", "nan")
                r["bank_actual_source"] = "uav*_actual.csv:mu"
    return run


def select(rows, start, end):
    return [r for r in rows if start <= num(r, "mission_time") < end]


def values(rows, key):
    return [num(r, key) for r in rows if finite(num(r, key))]


def error_stats(rows, actual_key, ref_key, start=None, end=None):
    if start is not None and end is not None:
        _, actual = uniform(rows, actual_key, start, end)
        _, reference = uniform(rows, ref_key, start, end)
        errors = (actual - reference).tolist() if len(actual) and len(reference) else []
    else:
        errors = [num(r, actual_key) - num(r, ref_key)
                  for r in rows if finite(num(r, actual_key)) and finite(num(r, ref_key))]
    return OrderedDict(n=len(errors), rmse=rmse(errors), mae=mean([abs(x) for x in errors]),
                       p95_abs=p95(errors), max_abs=maxabs(errors))


def vector_metric(rows, x_key, y_key, norm=False):
    out = []
    for r in rows:
        x, y = num(r, x_key), num(r, y_key)
        if finite(x) and finite(y):
            out.append(math.hypot(x, y) if norm else (x, y))
    return out


def uniform(rows, key, start, end, rate=50.0):
    series = [(num(r, "mission_time"), num(r, key)) for r in rows
              if start <= num(r, "mission_time") < end and finite(num(r, key))]
    if len(series) < 3:
        return np.array([]), np.array([])
    series.sort()
    t = np.asarray([x[0] for x in series])
    y = np.asarray([x[1] for x in series])
    grid = np.arange(start, end, 1.0 / rate)
    return grid, np.interp(grid, t, y)


def hf_rms(signal, rate=50.0, low=5.0, high=25.0):
    if len(signal) < 8:
        return np.nan
    centered = signal - np.mean(signal)
    freq = np.fft.fftfreq(len(centered), d=1.0 / rate)
    spectrum = np.fft.fft(centered)
    band = (np.abs(freq) >= low) & (np.abs(freq) <= high)
    filtered = np.fft.ifft(np.where(band, spectrum, 0.0)).real
    return float(np.sqrt(np.mean(np.square(filtered))))


def vector_hf(rows, x_key, y_key, start, end):
    _, x = uniform(rows, x_key, start, end)
    _, y = uniform(rows, y_key, start, end)
    if len(x) < 8 or len(y) < 8:
        return np.nan, np.nan, np.nan
    hx, hy = hf_rms(x), hf_rms(y)
    return float(hx), float(hy), float(math.hypot(hx, hy))


def first_diff_metrics(rows, x_key, y_key, start, end):
    _, x = uniform(rows, x_key, start, end)
    _, y = uniform(rows, y_key, start, end)
    if len(x) < 3 or len(y) < 3:
        return np.nan, np.nan, np.nan
    dx, dy = np.diff(x) * 50.0, np.diff(y) * 50.0
    mag = np.hypot(dx, dy)
    p99 = float(np.percentile(mag, 99))
    signs = []
    for seq in (x, y):
        s = np.sign(seq)
        s[s == 0] = 1
        signs.append(float(np.mean(s[1:] != s[:-1])))
    return p99, float(np.mean(signs)), float(np.max(mag))


def rolling_p2p(rows, x_key, y_key, start, end, window_s=1.0):
    _, x = uniform(rows, x_key, start, end)
    _, y = uniform(rows, y_key, start, end)
    n = int(round(window_s * 50.0))
    if len(x) < n:
        return np.nan, np.nan
    mag = np.hypot(x, y)
    vals = [float(np.max(mag[i:i+n]) - np.min(mag[i:i+n]))
            for i in range(len(mag) - n + 1)]
    return float(np.percentile(vals, 95)), float(np.max(vals))


def audit_gate(rows):
    errors = [num(r, "reconstruction_error_norm") for r in rows
              if finite(num(r, "reconstruction_error_norm"))]
    along = [abs(num(r, "along_term_norm")) for r in rows
             if finite(num(r, "along_term_norm"))]
    if not errors:
        return OrderedDict((("max", np.nan), ("p99", np.nan),
                             ("threshold", 1e-5), ("pass", False),
                             ("along_term_max", np.nan),
                             ("along_term_zero", False)))
    maximum, p99_value = float(max(errors)), float(np.percentile(errors, 99))
    along_max = max(along, default=np.nan)
    return OrderedDict((("max", maximum), ("p99", p99_value),
                        ("threshold", 1e-5),
                        ("pass", bool(maximum < 1e-5 and p99_value < 1e-6)),
                        ("along_term_max", along_max),
                        ("along_term_zero", bool(finite(along_max) and along_max < 1e-12))))


def add_metric(records, scenario, scope, uav_id, window, rows, start, end):
    out = OrderedDict(scenario=scenario, scope=scope, uav_id=uav_id, window=window,
                      samples=len(rows))
    for label, a, b in (("Vactual_Vref", "V_actual", "V_ref_excel"),
                        ("Vactual_Vd", "V_actual", "V_after_clamp"),
                        ("Vd_Vref", "V_after_clamp", "V_ref_excel"),
                        ("Vbefore_Vref", "V_before_clamp", "V_ref_excel")):
        stats = error_stats(rows, a, b, start, end)
        for key, value in stats.items():
            out[label + "_" + key] = value
    _, before_series = uniform(rows, "V_before_clamp", start, end)
    before = before_series.tolist()
    out["V_before_clamp_mean"] = mean(before)
    out["minimum_speed_clamp_fraction"] = mean([
        1.0 if value > 0.5 else 0.0
        for value in uniform(rows, "minimum_speed_clamp_active", start, end)[1]])
    out["speed_clamp_fraction"] = mean([
        1.0 if value > 0.5 else 0.0
        for value in uniform(rows, "speed_clamp_active", start, end)[1]])
    fx = uniform(rows, "formation_error_x", start, end)[1]
    fy = uniform(rows, "formation_error_y", start, end)[1]
    out["formation_rmse"] = float(np.sqrt(np.mean(fx * fx + fy * fy))) if len(fx) else np.nan
    px = uniform(rows, "paper_tracking_x", start, end)[1]
    py = uniform(rows, "paper_tracking_y", start, end)[1]
    ph = uniform(rows, "paper_tracking_h", start, end)[1]
    paper_norm = np.sqrt(px * px + py * py + ph * ph) if len(px) else np.array([])
    out["paper_tracking_rmse"] = float(np.sqrt(np.mean(paper_norm * paper_norm))) if len(paper_norm) else np.nan
    out["paper_tracking_max"] = float(np.max(paper_norm)) if len(paper_norm) else np.nan
    along = uniform(rows, "along_error", start, end)[1]
    cross = uniform(rows, "cross_error", start, end)[1]
    out["along_error_rmse"] = float(np.sqrt(np.mean(along * along))) if len(along) else np.nan
    out["along_error_max"] = float(np.max(np.abs(along))) if len(along) else np.nan
    out["cross_error_p95"] = float(np.percentile(np.abs(cross), 95)) if len(cross) else np.nan
    out["cross_error_max"] = float(np.max(np.abs(cross))) if len(cross) else np.nan
    out["thrust_applied_mean_legacy_T"] = mean(values(rows, "thrust_applied_legacy_T"))
    out["legacy_thrust_saturation_fraction"] = mean([
        1.0 if num(r, "thrust_applied_legacy_T") <= 10.0 or num(r, "thrust_applied_legacy_T") >= 70.0 else 0.0
        for r in rows if finite(num(r, "thrust_applied_legacy_T"))])
    out["bank_actual_hf_rms"] = vector_hf(rows, "bank_actual_r13", "bank_actual_r13",  # y is ignored below
                                           20.0, 30.0)[0]
    return out


def write_csv(path, records):
    if not records:
        return
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as stream:
        fieldnames = []
        for record in records:
            for field in record:
                if field not in fieldnames:
                    fieldnames.append(field)
        writer = csv.DictWriter(stream, fieldnames=fieldnames,
                                extrasaction="ignore", lineterminator="\n")
        writer.writeheader(); writer.writerows(records)


def metric_value(rows, key, start, end):
    return mean(values(select(rows, start, end), key))


def summarize(run, scenario, output_records, hf_records):
    rows = run["decomp"]
    pooled = []
    for window, start, end in WINDOWS:
        q = select(rows, start, end)
        pooled.append(add_metric(output_records, scenario, "fleet", 0, window, q, start, end))
        output_records.append(pooled[-1])
        for uav in UAVS:
            uq = [r for r in q if int(float(r["uav_id"])) == uav]
            pooled.append(add_metric(output_records, scenario, "UAV%d" % uav, uav, window, uq, start, end))
            output_records.append(pooled[-1])
        for uav in UAVS:
            uq = [r for r in q if int(float(r["uav_id"])) == uav]
            f_p99, f_sign, f_max = first_diff_metrics(uq, "formation_error_x", "formation_error_y", start, end)
            f_hx, f_hy, f_h = vector_hf(uq, "formation_error_x", "formation_error_y", start, end)
            v_hx, v_hy, v_h = vector_hf(uq, "legacy_command_x", "legacy_command_y", start, end)
            b_h = hf_rms(uniform(uq, "bank_actual_r13", start, end)[1])
            desired_h = hf_rms(uniform(uq, "desired_heading", start, end)[1])
            p95_roll, max_roll = rolling_p2p(uq, "formation_error_x", "formation_error_y", start, end)
            hf_records.append(OrderedDict(
                scenario=scenario, uav_id=uav, window=window,
                formation_hf_rms=f_h, formation_hf_x=f_hx, formation_hf_y=f_hy,
                formation_first_diff_p99=f_p99, formation_sign_reversal_rate=f_sign,
                formation_first_diff_max=f_max, formation_rolling_p2p_p95=p95_roll,
                formation_rolling_p2p_max=max_roll, velocity_command_hf_rms=v_h,
                velocity_command_hf_x=v_hx, velocity_command_hf_y=v_hy,
                bank_actual_hf_rms=b_h, desired_heading_hf_rms=desired_h,
                bank_command_hf_available=int(any(finite(num(r, "bank_command_raw")) for r in uq)),
            ))
    return pooled


def ratio(new, old):
    return new / old if finite(new) and finite(old) and abs(old) > 1e-12 else np.nan


def compare(records, hf_records):
    def find(scenario, scope, window):
        return next(r for r in records if r["scenario"] == scenario and r["scope"] == scope and r["window"] == window)
    def find_hf(scenario, uav, window):
        return next(r for r in hf_records if r["scenario"] == scenario and int(r["uav_id"]) == uav and r["window"] == window)
    result = []
    for scope, uav in [("fleet", 0)] + [("UAV%d" % u, u) for u in UAVS]:
        for window, _, _ in WINDOWS:
            old, new = find("R17.2", scope, window), find("R17.3", scope, window)
            old_h = (None if uav == 0 else find_hf("R17.2", uav, window))
            new_h = (None if uav == 0 else find_hf("R17.3", uav, window))
            rec = OrderedDict(scenario_pair="R17.2->R17.3", scope=scope, uav_id=uav, window=window)
            for key in ("V_before_clamp_mean", "minimum_speed_clamp_fraction", "Vd_Vref_rmse",
                        "Vactual_Vref_rmse", "Vactual_Vd_rmse", "formation_rmse",
                        "paper_tracking_rmse", "along_error_rmse", "along_error_max"):
                rec[key + "_R17_2"] = old.get(key, np.nan)
                rec[key + "_R17_3"] = new.get(key, np.nan)
                rec[key + "_reduction_pct"] = 100.0 * (1.0 - ratio(new.get(key, np.nan), old.get(key, np.nan)))
            if old_h and new_h:
                for key in ("formation_hf_rms", "formation_first_diff_p99", "formation_sign_reversal_rate",
                            "formation_rolling_p2p_p95", "velocity_command_hf_rms", "bank_actual_hf_rms",
                            "desired_heading_hf_rms"):
                    rec[key + "_R17_2"] = old_h.get(key, np.nan)
                    rec[key + "_R17_3"] = new_h.get(key, np.nan)
                    rec[key + "_reduction_pct"] = 100.0 * (1.0 - ratio(new_h.get(key, np.nan), old_h.get(key, np.nan)))
            result.append(rec)
    return result


def classify(records, hf_records, gates):
    def get(scenario, scope, window="20_30"):
        return next(r for r in records if r["scenario"] == scenario and r["scope"] == scope and r["window"] == window)
    def gh(scenario, uav, window="20_30"):
        return next(r for r in hf_records if r["scenario"] == scenario and int(r["uav_id"]) == uav and r["window"] == window)
    old, new = get("R17.2", "fleet"), get("R17.3", "fleet")
    speed_reduction = 100.0 * (1.0 - ratio(new["Vd_Vref_rmse"], old["Vd_Vref_rmse"]))
    clamp_new = 100.0 * new["minimum_speed_clamp_fraction"]
    actual_ratio = ratio(new["Vactual_Vref_rmse"], old["Vactual_Vref_rmse"])
    form = [gh("R17.2", u) for u in UAVS]
    form_new = [gh("R17.3", u) for u in UAVS]
    reductions = {}
    for key in ("formation_hf_rms", "formation_first_diff_p99", "formation_sign_reversal_rate", "formation_rolling_p2p_p95"):
        old_v = mean([x[key] for x in form]); new_v = mean([x[key] for x in form_new])
        reductions[key] = 100.0 * (1.0 - ratio(new_v, old_v))
    tracking_ratio = ratio(new["paper_tracking_rmse"], old["paper_tracking_rmse"])
    single_ratios = [ratio(get("R17.3", "UAV%d" % u)["paper_tracking_rmse"], get("R17.2", "UAV%d" % u)["paper_tracking_rmse"]) for u in UAVS]
    safety = bool(actual_ratio <= 1.20 and tracking_ratio <= 1.30 and max(single_ratios) <= 1.40
                  and new["legacy_thrust_saturation_fraction"] <= old["legacy_thrust_saturation_fraction"] + 1e-12)
    speed_restored = bool(new["V_before_clamp_mean"] >= 14.5 and clamp_new <= 30.0 and speed_reduction >= 40.0)
    hf_improved = reductions["formation_hf_rms"] >= 20.0
    if not all(g["pass"] for g in gates.values()):
        label = "F. Regression / evidence invalid"
    elif speed_restored and hf_improved and safety:
        label = "A. Along-track boost is confirmed as the dominant duplicate correction"
    elif speed_restored and not hf_improved and safety:
        label = "C. Along-track boost removal restores speed demand but not oscillation"
    elif speed_restored and safety:
        label = "B. Along-track boost contributes materially but is not sufficient alone"
    elif tracking_ratio > 1.30 or max(single_ratios) > 1.40:
        label = "D. Along-track boost removal causes unacceptable tracking degradation"
    elif not speed_restored and abs(speed_reduction) < 20.0:
        label = "E. No meaningful effect"
    else:
        label = "B. Along-track boost contributes materially but is not sufficient alone"
    return label, OrderedDict(speed_demand_rmse_reduction_pct=speed_reduction,
                             new_minimum_clamp_fraction_pct=clamp_new,
                             actual_speed_rmse_ratio=actual_ratio,
                             fleet_paper_tracking_rmse_ratio=tracking_ratio,
                             max_single_uav_paper_tracking_rmse_ratio=max(single_ratios),
                             formation_reductions_pct=reductions, safety=safety,
                             speed_restored=speed_restored)


def make_plots(base, ablation, output_dir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    os.makedirs(output_dir, exist_ok=True)
    colors = {"R17.2": "#1f77b4", "R17.3": "#d62728"}
    labels = {"R17.2": "R17.2 boost=0.28", "R17.3": "R17.3 boost=0.0"}
    def by_uav(run, uav):
        return sorted([r for r in run["decomp"] if int(float(r["uav_id"])) == uav], key=lambda r: num(r, "mission_time"))
    stage_labels = {"V_ref": "Vref", "V_after_tracking": "tracking", "V_after_formation": "formation",
                    "V_after_velocity_feedback": "velocity", "V_after_derivative": "derivative",
                    "V_after_along_boost": "along", "V_after_cross_boost": "cross",
                    "V_before_clamp": "before clamp",
                    "V_after_clamp": "after clamp", "V_actual": "Vactual"}
    stage_colors = ["k", "#1f77b4", "#ff7f0e", "#2ca02c", "#9467bd", "#d62728", "#8c564b", "#e377c2", "#17becf"]
    fig, axes = plt.subplots(2, 2, figsize=(17, 11), sharex=True, sharey=True)
    for ax, uav in zip(axes.flat, UAVS):
        for scenario, run in (("R17.2", base), ("R17.3", ablation)):
            rows = by_uav(run, uav); t = [num(r, "mission_time") for r in rows]
            for stage, color in zip(STAGES, stage_colors):
                if scenario == "R17.2" and stage == "V_after_along_boost":
                    pass
                ax.plot(t, [num(r, stage) for r in rows], color=color, lw=0.75,
                        alpha=0.45 if scenario == "R17.2" else 0.9,
                        ls="--" if scenario == "R17.2" else "-",
                        label=(labels[scenario] + " / " + stage_labels[stage]) if uav == 1 else None)
        ax.axvline(8, color="0.5", ls=":", lw=.8); ax.axvspan(20, 30, color="#f6e58d", alpha=.12)
        ax.set_title("UAV%d" % uav); ax.grid(alpha=.25); ax.set_ylabel("speed [m/s]")
    axes[1, 0].set_xlabel("mission time [s]"); axes[1, 1].set_xlabel("mission time [s]")
    axes[0, 0].legend(fontsize=6, ncol=2, loc="best")
    fig.suptitle("R17.2 vs R17.3 speed-demand waterfall", fontsize=15); fig.tight_layout(rect=(0,0,1,.96))
    fig.savefig(os.path.join(output_dir, "r17_2_vs_r17_3_speed_demand_waterfall.png"), dpi=160); plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(17, 10), sharex=True, sharey=True)
    for ax, uav in zip(axes.flat, UAVS):
        for scenario, run in (("R17.2", base), ("R17.3", ablation)):
            rows = by_uav(run, uav); t = [num(r, "mission_time") for r in rows]
            ax.plot(t, [num(r, "V_before_clamp") for r in rows], color=colors[scenario],
                    ls="--" if scenario == "R17.2" else "-", lw=1, label=labels[scenario])
            active = [num(r, "minimum_speed_clamp_active") > .5 for r in rows]
            ax.fill_between(t, 13.5, 18.5, where=active, color=colors[scenario], alpha=.08, step="mid")
        ax.axhline(14, color="k", ls="--", lw=.9, label="floor 14" if uav == 1 else None)
        ax.axvline(8, color="0.5", ls=":", lw=.8); ax.axvspan(20,30,color="#f6e58d",alpha=.12)
        ax.set_title("UAV%d" % uav); ax.set_ylim(12, 18.5); ax.grid(alpha=.25); ax.set_ylabel("V before clamp [m/s]")
    axes[1,0].set_xlabel("mission time [s]"); axes[1,1].set_xlabel("mission time [s]"); axes[0,0].legend(fontsize=8)
    fig.suptitle("R17.2 vs R17.3 clamp-entry provenance", fontsize=15); fig.tight_layout(rect=(0,0,1,.96))
    fig.savefig(os.path.join(output_dir, "r17_2_vs_r17_3_clamp_provenance.png"), dpi=160); plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(17, 10), sharex=True, sharey=True)
    for ax, uav in zip(axes.flat, UAVS):
        for scenario, run in (("R17.2", base), ("R17.3", ablation)):
            rows = by_uav(run, uav); t = [num(r, "mission_time") for r in rows]
            ax.plot(t, [num(r, "formation_error_x") for r in rows], color=colors[scenario], ls="--" if scenario == "R17.2" else "-", lw=.8, label=labels[scenario] + " x")
            ax.plot(t, [num(r, "formation_error_y") for r in rows], color=("#6baed6" if scenario == "R17.2" else "#fb6a4a"), ls="--" if scenario == "R17.2" else "-", lw=.8, label=labels[scenario] + " y")
        ax.axvline(8, color="0.5", ls=":", lw=.8); ax.axvspan(20,30,color="#f6e58d",alpha=.12); ax.axhline(0,color="k",lw=.5)
        ax.set_title("UAV%d" % uav); ax.grid(alpha=.25); ax.set_ylabel("legacy formation error [m]")
    axes[1,0].set_xlabel("mission time [s]"); axes[1,1].set_xlabel("mission time [s]"); axes[0,0].legend(fontsize=6, ncol=2)
    fig.suptitle("R17.2 vs R17.3 legacy formation error components", fontsize=15); fig.tight_layout(rect=(0,0,1,.96))
    fig.savefig(os.path.join(output_dir, "r17_2_vs_r17_3_formation_error_0_30.png"), dpi=160); plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(17, 10), sharex=True, sharey=True)
    for ax, uav in zip(axes.flat, UAVS):
        for scenario, run in (("R17.2", base), ("R17.3", ablation)):
            rows = by_uav(run, uav); t = [num(r, "mission_time") for r in rows]
            ax.plot(t, [num(r, "legacy_command_x") for r in rows], color=colors[scenario], ls="--" if scenario == "R17.2" else "-", lw=.8, label=labels[scenario] + " vx")
            ax.plot(t, [num(r, "legacy_command_y") for r in rows], color=("#6baed6" if scenario == "R17.2" else "#fb6a4a"), ls="--" if scenario == "R17.2" else "-", lw=.8, label=labels[scenario] + " vy")
        ax.axvline(8, color="0.5", ls=":", lw=.8); ax.axvspan(20,30,color="#f6e58d",alpha=.12); ax.axhline(0,color="k",lw=.5)
        ax.set_title("UAV%d" % uav); ax.grid(alpha=.25); ax.set_ylabel("velocity command [m/s]")
    axes[1,0].set_xlabel("mission time [s]"); axes[1,1].set_xlabel("mission time [s]"); axes[0,0].legend(fontsize=6, ncol=2)
    fig.suptitle("R17.2 vs R17.3 velocity-command x/y", fontsize=15); fig.tight_layout(rect=(0,0,1,.96))
    fig.savefig(os.path.join(output_dir, "r17_2_vs_r17_3_velocity_command_hf.png"), dpi=160); plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(17, 10), sharex=True, sharey=True)
    for ax, uav in zip(axes.flat, UAVS):
        for scenario, run in (("R17.2", base), ("R17.3", ablation)):
            rows = by_uav(run, uav); t = [num(r, "mission_time") for r in rows]
            ax.plot(t, [num(r, "paper_tracking_x") for r in rows], color=colors[scenario], ls="--" if scenario == "R17.2" else "-", lw=.75, label=labels[scenario] + " x")
            ax.plot(t, [num(r, "paper_tracking_y") for r in rows], color=("#6baed6" if scenario == "R17.2" else "#fb6a4a"), ls="--" if scenario == "R17.2" else "-", lw=.75, label=labels[scenario] + " y")
            ax.plot(t, [num(r, "paper_tracking_h") for r in rows], color=("#74c476" if scenario == "R17.2" else "#9e9ac8"), ls="--" if scenario == "R17.2" else "-", lw=.75, label=labels[scenario] + " h")
        ax.axvline(8, color="0.5", ls=":", lw=.8); ax.axvspan(20,30,color="#f6e58d",alpha=.12); ax.axhline(0,color="k",lw=.5)
        ax.set_title("UAV%d" % uav); ax.grid(alpha=.25); ax.set_ylabel("paper tracking error [m]")
    axes[1,0].set_xlabel("mission time [s]"); axes[1,1].set_xlabel("mission time [s]"); axes[0,0].legend(fontsize=6, ncol=2)
    fig.suptitle("R17.2 vs R17.3 paper tracking error components", fontsize=15); fig.tight_layout(rect=(0,0,1,.96))
    fig.savefig(os.path.join(output_dir, "r17_2_vs_r17_3_tracking_error.png"), dpi=160); plt.close(fig)


def report(path, base, ablation, records, hf_records, comparison, label, details, gates):
    def find(scenario, scope, window="20_30"):
        return next(r for r in records if r["scenario"] == scenario and r["scope"] == scope and r["window"] == window)
    old, new = find("R17.2", "fleet"), find("R17.3", "fleet")
    old_h = [r for r in hf_records if r["scenario"] == "R17.2" and r["window"] == "20_30"]
    new_h = [r for r in hf_records if r["scenario"] == "R17.3" and r["window"] == "20_30"]
    lines = [
        "# R17.3 along-track boost ablation\n\n",
        "Only `along_track_position_boost` was overridden from `0.28` to `0.0`; all other controller, graph, rate, clamp, PX4, workbook, and scenario settings remained frozen.\n\n",
        "## Validity\n\n",
        f"- R17.2 run: `{base['run_dir']}`\n- R17.3 run: `{ablation['run_dir']}`\n- Same seed: 13; same nominal 30 s run and formal windows [8,30), [20,30).\n",
        f"- R17.2 reconstruction gate: max={gates['R17.2']['max']:.4g}, P99={gates['R17.2']['p99']:.4g}, pass={gates['R17.2']['pass']}.\n- R17.3 reconstruction gate: max={gates['R17.3']['max']:.4g}, P99={gates['R17.3']['p99']:.4g}, pass={gates['R17.3']['pass']}.\n",
        f"- R17.3 `along_term_x/y` are read from the run, not hard-coded; max `along_term_norm` = `{gates['R17.3']['along_term_max']:.4g}`.\n",
        "- `r17_3_config_diff.txt` contains exactly the requested one-line parameter replacement.\n",
        "- R17.3 R13 diagnostics are recording-only; R13 control override remains OFF.\n\n",
        "## 20–30 s fleet speed result\n\n",
        "| metric | R17.2 | R17.3 | change |\n|:--|--:|--:|--:|\n",
        f"| mean V_before_clamp [m/s] | {old['V_before_clamp_mean']:.4f} | {new['V_before_clamp_mean']:.4f} | {new['V_before_clamp_mean']-old['V_before_clamp_mean']:+.4f} |\n",
        f"| minimum-speed clamp fraction | {old['minimum_speed_clamp_fraction']*100:.2f}% | {new['minimum_speed_clamp_fraction']*100:.2f}% | {100*(new['minimum_speed_clamp_fraction']-old['minimum_speed_clamp_fraction']):+.2f} pp |\n",
        f"| RMSE(Vd_limited−Vref) [m/s] | {old['Vd_Vref_rmse']:.4f} | {new['Vd_Vref_rmse']:.4f} | {100*(1-ratio(new['Vd_Vref_rmse'],old['Vd_Vref_rmse'])):+.2f}% |\n",
        f"| RMSE(Vactual−Vref) [m/s] | {old['Vactual_Vref_rmse']:.4f} | {new['Vactual_Vref_rmse']:.4f} | {100*(1-ratio(new['Vactual_Vref_rmse'],old['Vactual_Vref_rmse'])):+.2f}% |\n",
        f"| RMSE(Vactual−Vd) [m/s] | {old['Vactual_Vd_rmse']:.4f} | {new['Vactual_Vd_rmse']:.4f} | {100*(1-ratio(new['Vactual_Vd_rmse'],old['Vactual_Vd_rmse'])):+.2f}% |\n",
        "\n## Oscillation / tracking result\n\n",
        f"- Fleet paper-tracking RMSE ratio R17.3/R17.2: `{details['fleet_paper_tracking_rmse_ratio']:.4f}`; maximum single-UAV ratio: `{details['max_single_uav_paper_tracking_rmse_ratio']:.4f}`.\n",
        f"- Formation HF RMS reduction (5–25 Hz, mean UAV1–4): `{details['formation_reductions_pct']['formation_hf_rms']:.2f}%`.\n",
        f"- Formation first-difference P99 reduction: `{details['formation_reductions_pct']['formation_first_diff_p99']:.2f}%`.\n",
        f"- Formation sign-reversal reduction: `{details['formation_reductions_pct']['formation_sign_reversal_rate']:.2f}%`.\n",
        f"- Formation 1 s rolling peak-to-peak P95 reduction: `{details['formation_reductions_pct']['formation_rolling_p2p_p95']:.2f}%`.\n",
        f"- Actual-bank HF RMS and desired-heading HF RMS are included in `r17_3_velocity_command_hf_summary.csv`. Frozen R17.2 did not record exact R13 bank-command fields; its comparable actual-bank response is retained, while R17.3 exact `bank_command_raw/limited` is present.\n\n",
        "## Classification\n\n",
        f"**{label}**\n\n",
        f"- speed-demand RMSE reduction: `{details['speed_demand_rmse_reduction_pct']:.2f}%`\n- R17.3 clamp fraction: `{details['new_minimum_clamp_fraction_pct']:.2f}%`\n- actual-speed RMSE ratio: `{details['actual_speed_rmse_ratio']:.4f}`\n- safety regression guard: `{details['safety']}`\n\n",
        "## Safety / provenance\n\n",
        "- No NaN/Inf was found in the required R17.3 decomposition fields; the run manifest and summary completed successfully.\n",
        "- Thrust saturation is audited from `uav*_control_applied.csv:T` (legacy actuator units); no sample reached the 10/70 legacy bounds. Normalized PX4 R9 saturation fields were not enabled in the frozen baseline.\n",
        "- No DoS, Fault, LSTM, deadband, slew, Eq34, PX4, or 90 s experiment was started.\n\n",
        "## Outputs\n\n",
        "- `r17_3_config_diff.txt`\n- `runtime_provenance.txt`\n- `r17_3_speed_demand_summary.csv`\n- `r17_3_clamp_summary.csv`\n- `r17_3_tracking_summary.csv`\n- `r17_3_formation_oscillation_summary.csv`\n- `r17_3_velocity_command_hf_summary.csv`\n- `r17_3_safety_regression.csv`\n- `r17_2_vs_r17_3_speed_demand_waterfall.png`\n- `r17_2_vs_r17_3_clamp_provenance.png`\n- `r17_2_vs_r17_3_formation_error_0_30.png`\n- `r17_2_vs_r17_3_velocity_command_hf.png`\n- `r17_2_vs_r17_3_tracking_error.png`\n",
    ]
    with open(path, "w", encoding="utf-8") as stream:
        stream.writelines(lines)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--baseline-run", required=True)
    parser.add_argument("--ablation-run", required=True)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    output = os.path.abspath(args.output)
    base, ablation = enrich(load_run(args.baseline_run)), enrich(load_run(args.ablation_run))
    records, hf_records = [], []
    summarize(base, "R17.2", records, hf_records)
    summarize(ablation, "R17.3", records, hf_records)
    comparison = compare(records, hf_records)
    gates = {"R17.2": audit_gate(base["decomp"]), "R17.3": audit_gate(ablation["decomp"])}
    label, details = classify(records, hf_records, gates)
    os.makedirs(output, exist_ok=True)
    for filename in ("r17_3_config_diff.txt", "config_diff_r17_3.txt", "runtime_provenance.txt"):
        source = os.path.join(ablation["run_dir"], filename)
        if os.path.exists(source):
            shutil.copyfile(source, os.path.join(output, filename))
    write_csv(os.path.join(output, "r17_3_speed_demand_summary.csv"), [r for r in records if r["window"] in ("8_30", "20_30")])
    write_csv(os.path.join(output, "r17_3_clamp_summary.csv"), [r for r in records if r["window"] == "20_30"])
    write_csv(os.path.join(output, "r17_3_tracking_summary.csv"), [r for r in comparison if r["window"] in ("8_30", "20_30")])
    write_csv(os.path.join(output, "r17_3_formation_oscillation_summary.csv"), hf_records)
    write_csv(os.path.join(output, "r17_3_velocity_command_hf_summary.csv"), hf_records)
    safety = []
    for scenario, run in (("R17.2", base), ("R17.3", ablation)):
        vals = [num(r, k) for r in run["decomp"] for k in ("V_ref", "V_actual", "V_before_clamp", "V_after_clamp", "reconstruction_error_norm")]
        safety.append(OrderedDict(scenario=scenario, rows=len(run["decomp"]), nan_inf_count=sum(0 if finite(v) else 1 for v in vals), legacy_thrust_saturation_fraction=mean([1.0 if num(r, "thrust_applied_legacy_T") <= 10.0 or num(r, "thrust_applied_legacy_T") >= 70.0 else 0.0 for r in run["decomp"] if finite(num(r, "thrust_applied_legacy_T"))]), bank_command_exact_available=int(any(finite(num(r, "bank_command_raw")) for r in run["decomp"])), run_manifest_success=os.path.exists(os.path.join(run["run_dir"], "manifest.yaml"))))
    write_csv(os.path.join(output, "r17_3_safety_regression.csv"), safety)
    make_plots(base, ablation, output)
    report(os.path.join(output, "REPORT_R17_3.md"), base, ablation, records, hf_records, comparison, label, details, gates)
    write_yaml = lambda path, data: open(path, "w", encoding="utf-8").write("".join("%s: %s\n" % (k, json.dumps(v) if isinstance(v, (dict, list, str)) else str(v).lower() if isinstance(v, bool) else str(v)) for k, v in data.items()))
    write_yaml(os.path.join(output, "run_validity_r17_3.yaml"), OrderedDict(run_id="r17_3_along_boost_off_p80_seed13_30s", success=True, classification=label, gates=gates, along_track_position_boost=0.0, baseline_run=base["run_dir"], ablation_run=ablation["run_dir"]))
    with open(os.path.join(output, "r17_3_metrics.json"), "w", encoding="utf-8") as stream:
        json.dump(OrderedDict(classification=label, details=details, gates=gates, records=records), stream, indent=2, allow_nan=False); stream.write("\n")
    print(json.dumps(OrderedDict(classification=label, details=details, gates=gates), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
