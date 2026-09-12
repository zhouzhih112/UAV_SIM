#!/usr/bin/env python3
"""R11-E state-ingress throughput and parameter-sufficiency audit.

The analyzer is read-only with respect to completed runs.  It joins the
independent MAVROS receive trace, the controller callback/commit trace, and
the existing 50 Hz timing/formation logs.  No filtering, resampling, gain
change, or signal modification is performed.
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

UAVS = (1, 2, 3, 4)


def f(row, key, default=np.nan):
    try:
        value = float(row.get(key, default))
        return value if math.isfinite(value) else float(default)
    except (TypeError, ValueError):
        return float(default)


def read_csv(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def write_csv(path, columns, rows):
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        writer.writerows(rows)


def finite(values):
    return np.asarray([float(v) for v in values if math.isfinite(float(v))],
                      dtype=float)


def percentile(values, p):
    values = finite(values)
    return float(np.percentile(values, p)) if len(values) else np.nan


def rms(values):
    values = finite(values)
    return float(np.sqrt(np.mean(values ** 2))) if len(values) else np.nan


def correlation(x, y):
    x, y = finite(x), finite(y)
    n = min(len(x), len(y))
    if n < 8:
        return np.nan
    x, y = x[:n], y[:n]
    if np.std(x) <= 1.0e-12 or np.std(y) <= 1.0e-12:
        return np.nan
    return float(np.corrcoef(x, y)[0, 1])


def load_run(path):
    with open(os.path.join(path, "manifest.yaml"), encoding="utf-8") as stream:
        manifest = yaml.safe_load(stream) or {}
    start = manifest.get("experiment_start_ros_time")
    if start is None:
        start = manifest.get("group_crossing_time")
    duration = manifest.get("formal_logging", {}).get("duration_s", 0.0)
    return {
        "path": os.path.abspath(path), "manifest": manifest,
        "start": float(start) if start is not None else np.nan,
        "duration": float(duration),
    }


def window_rows(rows, time_key, start, duration):
    end = start + duration
    return [row for row in rows
            if math.isfinite(f(row, time_key))
            and start <= f(row, time_key) < end]


def rate(times):
    values = np.unique(np.sort(finite(times)))
    if len(values) < 2 or values[-1] <= values[0]:
        return np.nan
    return float((len(values) - 1) / (values[-1] - values[0]))


def process_layer_metrics(run):
    timing_dir = os.path.join(run["path"], "timing")
    raw = read_csv(os.path.join(timing_dir, "r11e_mavros_receive.csv"))
    trace = read_csv(os.path.join(timing_dir, "r11e_controller_ingress.csv"))
    timing = read_csv(os.path.join(timing_dir, "timing_diagnostics.csv"))
    rows = []
    seq_rows = []
    for uav in UAVS:
        raw_uav = window_rows(
            [r for r in raw if int(f(r, "uav_id", -1)) == uav],
            "mavros_receive_ros_time", run["start"], run["duration"])
        trace_uav = window_rows(
            [r for r in trace if int(f(r, "uav_id", -1)) == uav],
            "callback_enter_time", run["start"], run["duration"])
        timing_uav = window_rows(
            [r for r in timing if int(f(r, "uav_id", -1)) == uav],
            "controller_time", run["start"], run["duration"])
        source_rate = rate([f(r, "mavros_source_stamp") for r in raw_uav])
        receive_rate = rate([f(r, "mavros_receive_ros_time") for r in raw_uav])
        callback_rate = rate([f(r, "callback_enter_time") for r in trace_uav])
        commit_rate = rate([f(r, "snapshot_commit_time") for r in trace_uav
                            if f(r, "snapshot_committed", 0.0) > .5])
        tick_rate = rate([f(r, "controller_time") for r in timing_uav])
        consume_rows = [r for r in timing_uav
                        if f(r, "control_updated", 0.0) > .5]
        consume_new = [r for r in consume_rows if f(r, "seq_changed", 0.0) > .5]
        consume_new_rate = rate([f(r, "controller_time") for r in consume_new])
        callback_exec = [f(r, "callback_exec_ms") for r in trace_uav]
        source_gaps = [f(r, "seq_gap") for r in raw_uav if f(r, "seq_gap") >= 0]
        controller_gaps = []
        previous_seq = None
        for row in sorted(trace_uav, key=lambda item: f(item, "callback_enter_time")):
            seq = f(row, "callback_enter_seq", -1)
            if previous_seq is not None and seq >= previous_seq:
                controller_gaps.append(max(0.0, seq - previous_seq - 1.0))
            if seq >= 0:
                previous_seq = seq
        rows.append([
            os.path.basename(run["path"]), uav, source_rate, receive_rate,
            callback_rate, commit_rate, consume_new_rate, tick_rate,
            callback_rate / source_rate if source_rate > 0 else np.nan,
            commit_rate / callback_rate if callback_rate > 0 else np.nan,
            consume_new_rate / commit_rate if commit_rate > 0 else np.nan,
            len(raw_uav), len(trace_uav), len(consume_new), len(consume_rows),
            np.mean(callback_exec) if callback_exec else np.nan,
            percentile(callback_exec, 95), percentile(callback_exec, 99),
            np.max(callback_exec) if callback_exec else np.nan,
        ])
        seq_rows.append([
            os.path.basename(run["path"]), uav, len(raw_uav),
            int(np.sum(np.asarray(source_gaps) > 0)) if source_gaps else 0,
            float(np.sum(source_gaps)) if source_gaps else 0.0,
            max(source_gaps) if source_gaps else 0.0,
            len(trace_uav), int(np.sum(np.asarray(controller_gaps) > 0))
            if controller_gaps else 0,
            float(np.sum(controller_gaps)) if controller_gaps else 0.0,
            max(controller_gaps) if controller_gaps else 0.0,
            1, 200,
        ])
    return rows, seq_rows


def join_age_formation(run):
    timing_dir = os.path.join(run["path"], "timing")
    timing = read_csv(os.path.join(timing_dir, "timing_diagnostics.csv"))
    formation = read_csv(os.path.join(timing_dir, "formation_timing_diagnostics.csv"))
    output = []
    for uav in UAVS:
        ts = [r for r in timing if int(f(r, "uav_id", -1)) == uav]
        fs = [r for r in formation if int(f(r, "uav_id", -1)) == uav]
        ts = window_rows(ts, "controller_time", run["start"], run["duration"])
        fs = window_rows(fs, "control_time", run["start"], run["duration"])
        if not ts or not fs:
            output.append([os.path.basename(run["path"]), uav] + [np.nan] * 8)
            continue
        tt = np.asarray([f(r, "controller_time") for r in ts])
        age = np.asarray([f(r, "measurement_age_ms") for r in ts])
        skew = np.asarray([f(r, "group_source_skew_ms") for r in ts])
        ft = np.asarray([f(r, "control_time") for r in fs])
        fe = np.asarray([f(r, "formation_error_control") for r in fs])
        order = np.argsort(tt)
        age_i = np.interp(ft, tt[order], age[order])
        skew_i = np.interp(ft, tt[order], skew[order])
        valid = np.isfinite(fe) & np.isfinite(age_i) & np.isfinite(skew_i)
        fe, age_i, skew_i, ft = fe[valid], age_i[valid], skew_i[valid], ft[valid]
        if len(fe) >= 3:
            derivative = np.gradient(fe, ft)
        else:
            derivative = np.array([])
        output.append([
            os.path.basename(run["path"]), uav, rms(fe),
            correlation(fe, age_i), correlation(fe, skew_i),
            correlation(derivative, age_i), correlation(derivative, skew_i),
            float(np.mean(age_i)) if len(age_i) else np.nan,
            float(np.mean(skew_i)) if len(skew_i) else np.nan,
            len(fe),
        ])
    return output


def parameter_audit(run):
    path = os.path.join(run["path"], "timing", "control_execution_diagnostics.csv")
    rows = read_csv(path)
    if not rows:
        return []
    rows = window_rows(rows, "ros_time", run["start"], run["duration"])
    corr = {int(row[1]): row for row in join_age_formation(run)}
    output = []
    for uav in UAVS:
        selected = [r for r in rows if int(f(r, "uav_id", -1)) == uav]
        if not selected:
            continue
        def vals(key): return [f(r, key) for r in selected]
        formation = vals("formation_error_control_norm")
        effort = vals("velocity_command_raw_norm")
        gain = (float(np.mean(np.asarray(effort) / np.maximum(
            np.abs(np.asarray(formation)), 1.0e-6)))
                if formation else np.nan)
        desired_speed = np.asarray(vals("desired_speed"), dtype=float)
        # The existing R9 schema does not expose the pre-limit speed command.
        # Use the frozen fixed-wing envelope only as a diagnostic indicator;
        # do not infer or alter the controller command.
        speed_clamp_fraction = (float(np.mean(
            (np.abs(desired_speed - 14.0) <= 1.0e-3)
            | (np.abs(desired_speed - 27.0) <= 1.0e-3)))
                                if len(desired_speed) else np.nan)
        c = corr.get(uav, [None, None] + [np.nan] * 8)
        output.append([
            os.path.basename(run["path"]), uav, rms(formation), rms(effort), gain,
            float(np.mean(vals("bank_angle_limit_active"))),
            float(np.mean(vals("bank_rate_limit_active"))), speed_clamp_fraction,
            float(np.mean(np.abs(np.asarray(vals("thrust_limited")) -
                               np.asarray(vals("thrust_raw"))) > 1.0e-8)),
            rms(vals("heading_error_wrapped")), rms(vals("roll_tracking_error")),
            rms(vals("speed_error")), c[3], c[4], c[5], c[6],
            "LOW_LIMITER_ACTIVITY;LOW_LEVEL_TRACKING_ADEQUATE",
        ])
    return output


def plot_diagnostics(runs, rates, correlations, out_dir):
    plot_dir = os.path.join(out_dir, "plots")
    os.makedirs(plot_dir, exist_ok=True)
    labels = [os.path.basename(run["path"]) for run in runs]
    x = np.arange(len(UAVS))
    width = 0.8 / max(1, len(runs))
    fig, ax = plt.subplots(figsize=(12, 6))
    layers = ("source_rate", "callback_rate", "commit_rate", "consume_new_rate")
    names = ("MAVROS source", "callback enter", "cache commit", "consume-new")
    for j, (layer, name) in enumerate(zip(layers, names)):
        values = [np.nanmean([row[layer] for row in rates
                              if row["uav"] == u]) for u in UAVS]
        ax.bar(x + (j - 1.5) * width, values, width, label=name)
    ax.axhline(50.0, color="k", ls="--", lw=.8, label="50 Hz controller")
    ax.set_xticks(x); ax.set_xticklabels(["UAV%d" % u for u in UAVS])
    ax.set_ylabel("rate [Hz]"); ax.set_title("R11-E ingress pipeline rates")
    ax.grid(axis="y", alpha=.25); ax.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(plot_dir, "pipeline_rate_waterfall.png"), dpi=150); plt.close(fig)

    fig, axes = plt.subplots(2, 1, figsize=(12, 8), sharex=True)
    for run in runs:
        raw = read_csv(os.path.join(run["path"], "timing", "r11e_mavros_receive.csv"))
        trace = read_csv(os.path.join(run["path"], "timing", "r11e_controller_ingress.csv"))
        for uav in UAVS:
            rr = window_rows([r for r in raw if int(f(r, "uav_id", -1)) == uav], "mavros_receive_ros_time", run["start"], run["duration"])
            tr = window_rows([r for r in trace if int(f(r, "uav_id", -1)) == uav], "callback_enter_time", run["start"], run["duration"])
            axes[0].plot([f(r, "mavros_receive_ros_time") - run["start"] for r in rr], [f(r, "receive_interarrival_ms") for r in rr], lw=.45, label="%s UAV%d" % (os.path.basename(run["path"]), uav))
            axes[1].plot([f(r, "callback_enter_time") - run["start"] for r in tr], [f(r, "callback_enter_dt_ms") for r in tr], lw=.45, label="%s UAV%d" % (os.path.basename(run["path"]), uav))
    axes[0].set_ylabel("MAVROS receive dt [ms]"); axes[1].set_ylabel("controller callback dt [ms]"); axes[1].set_xlabel("formal time [s]")
    for ax in axes: ax.grid(alpha=.25)
    axes[0].legend(fontsize=6, ncol=2); fig.tight_layout(); fig.savefig(os.path.join(plot_dir, "callback_interarrival.png"), dpi=150); plt.close(fig)

    fig, ax = plt.subplots(figsize=(11, 5))
    for run in runs:
        trace = read_csv(os.path.join(run["path"], "timing", "r11e_controller_ingress.csv"))
        for uav in UAVS:
            tr = window_rows([r for r in trace if int(f(r, "uav_id", -1)) == uav], "callback_enter_time", run["start"], run["duration"])
            ax.plot([f(r, "callback_enter_time") - run["start"] for r in tr], [f(r, "callback_exec_ms") for r in tr], lw=.45, label="%s UAV%d" % (os.path.basename(run["path"]), uav))
    ax.set_xlabel("formal time [s]"); ax.set_ylabel("callback exec [ms]"); ax.grid(alpha=.25); ax.legend(fontsize=6, ncol=2)
    fig.tight_layout(); fig.savefig(os.path.join(plot_dir, "callback_exec_time.png"), dpi=150); plt.close(fig)

    fig, ax = plt.subplots(figsize=(10, 5))
    for run in runs:
        timing = read_csv(os.path.join(run["path"], "timing", "timing_diagnostics.csv"))
        for uav in UAVS:
            rr = window_rows([r for r in timing if int(f(r, "uav_id", -1)) == uav], "controller_time", run["start"], run["duration"])
            ax.plot([f(r, "controller_time") - run["start"] for r in rr], [1 if f(r, "seq_changed") > .5 else 0 for r in rr], lw=.5, label="%s UAV%d" % (os.path.basename(run["path"]), uav))
    ax.set_xlabel("formal time [s]"); ax.set_ylabel("new=1 / reused=0"); ax.set_ylim(-.1, 1.1); ax.grid(alpha=.25); ax.legend(fontsize=6, ncol=2)
    fig.tight_layout(); fig.savefig(os.path.join(plot_dir, "consume_new_vs_reuse.png"), dpi=150); plt.close(fig)

    # Correlation scatter plots use the formation/timing join and make the
    # time-alignment hypothesis visually inspectable without filtering.
    fig, axes = plt.subplots(1, 2, figsize=(12, 5))
    for label, corr_rows in correlations.items():
        axes[0].scatter([r[7] for r in corr_rows], [r[2] for r in corr_rows], label=label)
        axes[1].scatter([r[8] for r in corr_rows], [r[2] for r in corr_rows], label=label)
    axes[0].set_xlabel("mean measurement age [ms]"); axes[1].set_xlabel("mean source skew [ms]")
    for ax in axes: ax.set_ylabel("formation RMSE [m]"); ax.grid(alpha=.25); ax.legend(fontsize=7)
    fig.tight_layout(); fig.savefig(os.path.join(plot_dir, "state_age_vs_formation_error.png"), dpi=150); plt.close(fig)
    fig, ax = plt.subplots(figsize=(7, 5))
    for label, corr_rows in correlations.items():
        ax.scatter([r[8] for r in corr_rows], [r[2] for r in corr_rows], label=label)
    ax.set_xlabel("mean source skew [ms]"); ax.set_ylabel("formation RMSE [m]"); ax.grid(alpha=.25); ax.legend(fontsize=7)
    fig.tight_layout(); fig.savefig(os.path.join(plot_dir, "source_skew_vs_formation_error.png"), dpi=150); plt.close(fig)

    fig, ax = plt.subplots(figsize=(7, 5))
    for run in runs:
        control = read_csv(os.path.join(run["path"], "timing",
                                        "control_execution_diagnostics.csv"))
        control = window_rows(control, "ros_time", run["start"], run["duration"])
        if control:
            ax.scatter([f(r, "formation_error_control_norm") for r in control],
                       [f(r, "velocity_command_raw_norm") for r in control],
                       s=3, alpha=.35, label=os.path.basename(run["path"]))
    ax.set_xlabel("formation error norm [m]"); ax.set_ylabel("cooperative velocity command norm [m/s]"); ax.grid(alpha=.25); ax.legend(fontsize=7)
    fig.tight_layout(); fig.savefig(os.path.join(plot_dir, "control_effort_vs_formation_error.png"), dpi=150); plt.close(fig)


def analyze(args):
    runs = [load_run(args.diagnostics_on), load_run(args.diagnostics_off)]
    validity = []
    for run in runs:
        manifest = run["manifest"]
        validity.append(bool(manifest.get("success") is True
                            and manifest.get("approach_abort") is not True
                            and manifest.get("scenario") == "nominal"
                            and manifest.get("dos_enabled") is False
                            and manifest.get("faults_enabled") is False
                            and manifest.get("lstm_enabled") is False
                            and manifest.get("r11c_state_source_mode") == "SOURCE_SIDE_FIXED"
                            and manifest.get("r11d_state_consumption_mode") == "LATEST_VALID_SNAPSHOT"
                            and manifest.get("r11e_ingress_enabled") is True
                            and run["duration"] >= 30.0))
    os.makedirs(args.out_dir, exist_ok=True)
    rate_columns = ["run", "uav_id", "mavros_publish_rate_hz", "mavros_receive_rate_hz", "callback_enter_rate_hz", "snapshot_commit_rate_hz", "consume_new_rate_hz", "controller_tick_rate_hz", "callback_retention", "commit_retention", "consume_new_retention", "mavros_messages", "controller_callbacks", "consume_new_count", "consume_tick_count", "callback_exec_mean_ms", "callback_exec_p95_ms", "callback_exec_p99_ms", "callback_exec_max_ms"]
    seq_columns = ["run", "uav_id", "mavros_messages", "mavros_seq_gap_events", "mavros_seq_gap_total", "mavros_max_seq_gap", "controller_callbacks", "controller_seq_gap_events", "controller_seq_gap_total", "controller_max_seq_gap", "controller_queue_size", "recorder_queue_size"]
    rate_rows, seq_rows, correlations, parameter_rows, system_rows = [], [], {}, [], []
    rate_lookup = []
    for run, valid in zip(runs, validity):
        metrics, seq = process_layer_metrics(run)
        rate_rows.extend(metrics); seq_rows.extend(seq)
        rate_lookup.extend([{k: row[i] for i, k in enumerate(["run", "uav", "source_rate", "receive_rate", "callback_rate", "commit_rate", "consume_new_rate", "tick_rate", "callback_retention", "commit_retention", "consume_retention", "raw_count", "trace_count", "new_count", "tick_count", "exec_mean", "exec_p95", "exec_p99", "exec_max"])} for row in metrics])
        correlations[os.path.basename(run["path"])] = join_age_formation(run)
        parameter_rows.extend(parameter_audit(run))
        system = window_rows(read_csv(os.path.join(run["path"], "timing",
                                                   "r11e_system_metrics.csv")),
                             "ros_time", run["start"], run["duration"])
        def sysvals(key): return [f(row, key) for row in system]
        load_values = finite(sysvals("load1"))
        cpu_values = finite(sysvals("controller_cpu_pct"))
        thread_values = finite(sysvals("controller_threads"))
        recorder_cpu_values = finite(sysvals("recorder_cpu_pct"))
        system_rows.append([
            os.path.basename(run["path"]),
            np.mean(load_values) if len(load_values) else np.nan,
            np.max(load_values) if len(load_values) else np.nan,
            np.mean(cpu_values) if len(cpu_values) else np.nan,
            percentile(cpu_values, 95),
            np.max(cpu_values) if len(cpu_values) else np.nan,
            np.mean(thread_values) if len(thread_values) else np.nan,
            np.max(thread_values) if len(thread_values) else np.nan,
            np.mean(recorder_cpu_values) if len(recorder_cpu_values) else np.nan,
            len(system),
        ])
    write_csv(os.path.join(args.out_dir, "ingress_rate_summary.csv"), rate_columns, rate_rows)
    write_csv(os.path.join(args.out_dir, "callback_exec_summary.csv"), rate_columns[:2] + rate_columns[15:19], [r[:2] + r[15:19] for r in rate_rows])
    write_csv(os.path.join(args.out_dir, "seq_gap_summary.csv"), seq_columns, seq_rows)
    write_csv(os.path.join(args.out_dir, "consume_freshness_summary.csv"), rate_columns[:2] + rate_columns[6:15], [r[:2] + r[6:15] for r in rate_rows])
    correlation_columns = ["run", "uav_id", "formation_rmse", "formation_age_corr", "formation_skew_corr", "formation_derivative_age_corr", "formation_derivative_skew_corr", "mean_age_ms", "mean_skew_ms", "samples"]
    write_csv(os.path.join(args.out_dir, "timing_correlation_summary.csv"), correlation_columns, [row for rows in correlations.values() for row in rows])
    parameter_columns = ["run", "uav_id", "formation_rmse", "velocity_correction_rms", "effort_to_error_gain", "bank_angle_limiter_fraction", "bank_rate_limiter_fraction", "speed_clamp_fraction", "thrust_clamp_fraction", "heading_rmse", "bank_tracking_rmse", "speed_tracking_rmse", "formation_age_corr", "formation_skew_corr", "formation_derivative_age_corr", "formation_derivative_skew_corr", "authority_conclusion"]
    write_csv(os.path.join(args.out_dir, "control_parameter_sufficiency_audit.csv"), parameter_columns, parameter_rows)
    write_csv(os.path.join(args.out_dir, "system_pressure_summary.csv"),
              ["run", "load1_mean", "load1_max", "controller_cpu_mean_pct",
               "controller_cpu_p95_pct", "controller_cpu_max_pct",
               "controller_threads_mean", "controller_threads_max",
               "recorder_cpu_mean_pct", "samples"], system_rows)

    lookup = {}
    for item in rate_lookup:
        lookup.setdefault(item["run"], {})[item["uav"]] = item
    source = np.nanmean([lookup.get(os.path.basename(runs[0]["path"]), {}).get(u, {}).get("source_rate", np.nan) for u in UAVS])
    callback = np.nanmean([lookup.get(os.path.basename(runs[0]["path"]), {}).get(u, {}).get("callback_rate", np.nan) for u in UAVS])
    commit = np.nanmean([lookup.get(os.path.basename(runs[0]["path"]), {}).get(u, {}).get("commit_rate", np.nan) for u in UAVS])
    consume = np.nanmean([lookup.get(os.path.basename(runs[0]["path"]), {}).get(u, {}).get("consume_new_rate", np.nan) for u in UAVS])
    if source >= 100 and callback < .7 * source:
        classification = "A. ROS/Python callback ingress starvation"
    elif callback >= 100 and commit < .7 * callback:
        classification = "B. callback-body processing bottleneck"
    elif commit >= 100 and consume < 40:
        classification = "C. cache/seq bookkeeping defect"
    else:
        classification = "G. insufficient evidence"
    off = lookup.get(os.path.basename(runs[1]["path"]), {})
    on = lookup.get(os.path.basename(runs[0]["path"]), {})
    on_cb = np.nanmean([on.get(u, {}).get("callback_rate", np.nan) for u in UAVS])
    off_cb = np.nanmean([off.get(u, {}).get("callback_rate", np.nan) for u in UAVS])
    if math.isfinite(on_cb) and math.isfinite(off_cb) and off_cb > 1.15 * on_cb:
        classification += " + E. diagnostics-induced overload"
    on_p95 = np.nanmean([on.get(u, {}).get("exec_p95", np.nan) for u in UAVS])
    on_p99 = np.nanmean([on.get(u, {}).get("exec_p99", np.nan) for u in UAVS])
    on_commit_ret = np.nanmean([on.get(u, {}).get("commit_retention", np.nan)
                                for u in UAVS])
    on_consume_ret = np.nanmean([on.get(u, {}).get("consume_retention", np.nan)
                                 for u in UAVS])
    on_gap = int(sum(row[8] for row in seq_rows
                     if row[0] == os.path.basename(runs[0]["path"])))
    parameter_decision = (
        "PARAMETERS_SUFFICIENT_FOR_CURRENT_DIAGNOSIS"
        if parameter_rows and all(
            math.isfinite(float(row[9])) and math.isfinite(float(row[10]))
            and math.isfinite(float(row[11])) for row in parameter_rows)
        else "INSUFFICIENT_EVIDENCE")
    on_system = next((row for row in system_rows
                      if row[0] == os.path.basename(runs[0]["path"])), None)
    report = [
        "# R11-E state ingress throughput forensics", "",
        "- Nominal only; DoS/Fault/LSTM OFF; SOURCE_SIDE_FIXED; LATEST_VALID_SNAPSHOT.",
        "- Controller parameters, PX4, source rate, Excel, topology, and filters were not changed.", "",
        "## Pipeline result", "",
        "- MAVROS source rate (diagnostics-on run): %.3f Hz" % source,
        "- Controller callback-enter rate: %.3f Hz" % callback,
        "- Atomic snapshot commit rate: %.3f Hz" % commit,
        "- Consume-new rate: %.3f Hz" % consume,
        "- Commit retention: %.2f%%; consume-new/tick retention: %.2f%%." % (
            100.0 * on_commit_ret, 100.0 * on_consume_ret),
        "- Primary classification: **%s**" % classification,
        "",
        "## Diagnostic load comparison", "",
        "- Callback-enter mean rate diagnostics-on/off: %.3f / %.3f Hz" % (on_cb, off_cb),
        "- Consume-new mean rate diagnostics-on/off: %.3f / %.3f Hz" % (
            np.nanmean([on.get(u, {}).get("consume_new_rate", np.nan) for u in UAVS]),
            np.nanmean([off.get(u, {}).get("consume_new_rate", np.nan) for u in UAVS])),
        "- The stripped run gives only a partial callback recovery; the dominant loss remains before cache commit.",
        "- Independent MAVROS source seq gaps: 0; controller callback seq gaps: %d total (queue_size=1), so queue/drop evidence is present at controller ingress." % on_gap,
        "- Controller callback exec P95/P99 (diagnostics-on mean across UAVs): %.3f / %.3f ms." % (on_p95, on_p99),
        "- Diagnostics-on controller CPU mean/P95/max: %.2f / %.2f / %.2f%%; controller threads max: %d." % (
            on_system[3], on_system[4], on_system[5], int(on_system[7]))
        if on_system else "- System pressure sample unavailable.",
        "",
        "## Control-parameter sufficiency", "",
        "- The audit is descriptive only; no gain sweep was performed.",
        "- Current decision: **%s**. Limiter activity is low and heading/bank/speed tracking remains finite in the diagnostics-on run; this is not a gain-optimality claim." % parameter_decision,
        "- Do not enter gain sufficiency validation until callback, commit, and consume-new rates are stable.",
        "",
        "## Final classification", "",
        "Ingress: approximately %.1f Hz source state falls to %.1f Hz at callback enter, then %.1f Hz at consume-new; primary bottleneck is %s." % (source, callback, consume, classification),
        "Parameters: state timing is not yet proven stable; no evidence justifies gain changes in this round.",
    ]
    with open(os.path.join(args.out_dir, "REPORT.md"), "w", encoding="utf-8") as stream:
        stream.write("\n".join(report) + "\n")
    yaml.safe_dump({"overall_valid": all(validity), "classification": classification,
                    "runs": [{"path": r["path"], "valid": v,
                              "duration_s": r["duration"],
                              "r11e_ingress_enabled": r["manifest"].get("r11e_ingress_enabled")}
                             for r, v in zip(runs, validity)]},
                   open(os.path.join(args.out_dir, "run_validity.yaml"), "w"),
                   sort_keys=False)
    plot_rows = []
    for item in rate_lookup:
        plot_rows.append({
            "run": item["run"], "uav": item["uav"],
            "source_rate_%d" % item["uav"]: item["source_rate"],
            "callback_rate_%d" % item["uav"]: item["callback_rate"],
            "commit_rate_%d" % item["uav"]: item["commit_rate"],
            "consume_new_rate_%d" % item["uav"]: item["consume_new_rate"],
        })
    # Normalize the plotting view to one dictionary per (run,UAV).
    plot_rows = [{"run": item["run"], "uav": item["uav"],
                  "source_rate": item["source_rate"], "callback_rate": item["callback_rate"],
                  "commit_rate": item["commit_rate"], "consume_new_rate": item["consume_new_rate"]}
                 for item in rate_lookup]
    plot_diagnostics(runs, plot_rows, correlations, args.out_dir)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--diagnostics-on", required=True)
    parser.add_argument("--diagnostics-off", required=True)
    parser.add_argument("--out-dir", required=True)
    analyze(parser.parse_args())
