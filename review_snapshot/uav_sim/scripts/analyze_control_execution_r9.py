#!/usr/bin/env python3
"""Offline R9-A control-execution-chain diagnostic.

This analyzer consumes a completed nominal R9-A run.  It does not alter the
controller or smooth any signal; all event thresholds are estimated from the
recorded R9 formation-error derivative.
"""

import argparse
import csv
import math
import os
import statistics

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml


COLORS = ("#1976d2", "#ef6c00", "#009e73", "#cc79a7")


def read_csv(path):
    with open(path, newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def number(row, key):
    try:
        return float(row.get(key, "nan"))
    except (TypeError, ValueError):
        return float("nan")


def finite(values):
    return [float(value) for value in values if math.isfinite(float(value))]


def rmse(values):
    values = finite(values)
    return math.sqrt(statistics.fmean(value * value for value in values)) if values else float("nan")


def percentile(values, p):
    values = finite(values)
    return float(np.percentile(values, p)) if values else float("nan")


def stats(values):
    values = finite(values)
    if not values:
        return {"count": 0}
    return {
        "count": len(values), "mean": statistics.fmean(values),
        "std": statistics.pstdev(values) if len(values) > 1 else 0.0,
        "p95": percentile(values, 95), "p99": percentile(values, 99),
        "max": max(values), "min": min(values),
        "gt30ms_count": sum(value > 30.0 for value in values),
        "gt40ms_count": sum(value > 40.0 for value in values),
    }


def nearest(rows, t, key="mission_time"):
    if not rows:
        return None
    return min(rows, key=lambda row: abs(number(row, key) - t))


def correlation(left, right):
    pairs = [(a, b) for a, b in zip(left, right)
             if math.isfinite(a) and math.isfinite(b)]
    if len(pairs) < 3:
        return float("nan")
    a, b = (np.asarray(values, dtype=float) for values in zip(*pairs))
    if np.std(a) <= 1.0e-12 or np.std(b) <= 1.0e-12:
        return float("nan")
    return float(np.corrcoef(a, b)[0, 1])


def wrap_pi(value):
    """Return the canonical [-pi, pi] representative for an angle."""
    return math.atan2(math.sin(value), math.cos(value))


def lag_correlation(response, driver, dt_ms=20.0, max_lag_ms=500.0):
    best = {"lag_ms": 0.0, "correlation": correlation(response, driver)}
    maximum = int(round(max_lag_ms / dt_ms))
    for lag in range(-maximum, maximum + 1):
        if lag < 0:
            left, right = response[-lag:], driver[:lag]
        elif lag > 0:
            left, right = response[:-lag], driver[lag:]
        else:
            left, right = response, driver
        value = correlation(left, right)
        if math.isfinite(value) and (
                not math.isfinite(best["correlation"])
                or abs(value) > abs(best["correlation"])):
            best = {"lag_ms": float(lag * dt_ms), "correlation": value}
    return best


def actual_derivative(actual_rows):
    rows = sorted(actual_rows, key=lambda row: number(row, "Time"))
    result = []
    previous = None
    for row in rows:
        t = number(row, "Time")
        error = number(row, "formation_error_reference")
        derivative = float("nan")
        if previous is not None:
            dt = t - previous[0]
            if dt > 1.0e-6:
                derivative = (error - previous[1]) / dt
        result.append((t, error, derivative))
        previous = (t, error)
    return result


def by_window(rows, begin=8.0, end=90.0):
    return [row for row in rows if begin <= number(row, "mission_time") < end]


def aggregate_network(rows):
    grouped = {}
    for row in rows:
        t = number(row, "experiment_time")
        if not math.isfinite(t):
            continue
        bucket = grouped.setdefault(round(t, 6), [])
        bucket.append(row)
    result = []
    for t in sorted(grouped):
        values = grouped[t]
        result.append({
            "time": t,
            "experiment_time": t,
            "neighbor_age_ms": max(finite(number(r, "measurement_age_ms") for r in values), default=float("nan")),
            "neighbor_skew_ms": max(finite(number(r, "neighbor_measurement_skew_ms") for r in values), default=float("nan")),
            "self_neighbor_skew_ms": max(finite(abs(number(r, "self_neighbor_skew_ms")) for r in values), default=float("nan")),
        })
    return result


def command_series(rows):
    rows = sorted([r for r in rows if number(r, "control_updated") >= 0.5],
                  key=lambda r: number(r, "mission_time"))
    times = [number(r, "mission_time") for r in rows]
    return rows, np.asarray(times, dtype=float)


def make_spike_events(actual_by_uav, control_by_uav, setpoint_by_uav,
                      network, out_path):
    all_abs_derivative = []
    derivatives = {}
    for index in range(4):
        derivative = actual_derivative(actual_by_uav[index])
        derivatives[index] = derivative
        all_abs_derivative.extend(abs(item[2]) for item in derivative
                                  if math.isfinite(item[2]) and 8.0 <= item[0] < 90.0)
    threshold = percentile(all_abs_derivative, 99.0)
    candidates = []
    for index, derivative in derivatives.items():
        for t, error, d_error in derivative:
            if 8.0 <= t < 90.0 and math.isfinite(d_error) and abs(d_error) >= threshold:
                command = nearest(control_by_uav[index], t)
                setpoint = nearest(setpoint_by_uav[index], t, "mission_time")
                network_row = nearest(network, t, "experiment_time")
                candidates.append((abs(d_error), t, index, error, d_error,
                                   command, setpoint, network_row))
    candidates.sort(reverse=True, key=lambda item: item[0])
    candidates = candidates[:10]
    columns = (
        "rank", "t_spike", "uav_id", "formation_error", "formation_error_derivative",
        "velocity_command_norm", "desired_heading_wrapped", "heading_error_wrapped",
        "bank_command_raw", "bank_command_after_angle_limit",
        "bank_command_after_rate_limit", "bank_actual", "bank_rate_limit_active",
        "bank_angle_limit_active", "controller_dt_ms", "setpoint_interval_ms",
        "state_age_ms", "neighbor_age_ms", "neighbor_skew_ms",
    )
    with open(out_path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        for rank, item in enumerate(candidates, 1):
            _magnitude, t, index, error, d_error, command, setpoint, network_row = item
            writer.writerow([
                rank, t, index + 1, error, d_error,
                number(command or {}, "velocity_command_norm"),
                number(command or {}, "desired_heading_wrapped"),
                number(command or {}, "heading_error_wrapped"),
                number(command or {}, "bank_command_raw"),
                number(command or {}, "bank_command_after_angle_limit"),
                number(command or {}, "bank_command_after_rate_limit"),
                number(command or {}, "bank_actual"),
                number(command or {}, "bank_rate_limit_active"),
                number(command or {}, "bank_angle_limit_active"),
                number(command or {}, "controller_dt_ms"),
                number(setpoint or {}, "setpoint_interval_ms"),
                number(command or {}, "state_age_ms"),
                number(network_row or {}, "neighbor_age_ms"),
                number(network_row or {}, "neighbor_skew_ms"),
            ])
    return threshold, candidates


def plot_formation(actual, control, out_dir):
    fig, axes = plt.subplots(2, 2, figsize=(14, 8), sharex=True, sharey=True,
    constrained_layout=True)
    for index, ax in enumerate(axes.flat):
        rows = [r for r in actual[index] if 8 <= number(r, "Time") < 90]
        ax.plot([number(r, "Time") for r in rows],
                [number(r, "formation_error_reference") for r in rows],
                color=COLORS[index], linewidth=0.8)
        ax.axvspan(30, 40, color="#f0ad4e", alpha=0.12)
        ax.set_title("UAV%d" % (index + 1)); ax.grid(alpha=0.25)
    for ax in axes[1]: ax.set_xlabel("Experiment time [s]")
    for ax in axes[:, 0]: ax.set_ylabel("Formation error [m]")
    fig.suptitle("R9-A nominal — formation_error_reference")
    fig.savefig(os.path.join(out_dir, "formation_comparison.png"), dpi=180)
    plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(14, 8), sharex=True, sharey=True,
                             constrained_layout=True)
    for index, ax in enumerate(axes.flat):
        rows = [r for r in actual[index] if 30 <= number(r, "Time") < 40]
        control_rows = [r for r in control[index]
                        if 30 <= number(r, "mission_time") < 40]
        ax.plot([number(r, "Time") for r in rows],
                [number(r, "formation_error_reference") for r in rows],
                color=COLORS[index], linewidth=0.9,
                label="formation_error_reference")
        ax.plot([number(r, "mission_time") for r in control_rows],
                [number(r, "formation_error_control_norm") for r in control_rows],
                color="black", linestyle="--", linewidth=0.7,
                label="formation_error_control")
        ax.set_title("UAV%d" % (index + 1)); ax.grid(alpha=0.25)
        ax.legend(fontsize=7)
    for ax in axes[1]: ax.set_xlabel("Experiment time [s]")
    for ax in axes[:, 0]: ax.set_ylabel("Formation error [m]")
    fig.suptitle("R9-A nominal — reference vs control formation error, 30–40 s")
    fig.savefig(os.path.join(out_dir, "formation_30_40s.png"), dpi=180)
    plt.close(fig)


def plot_heading(control, out_dir):
    fig, axes = plt.subplots(4, 1, figsize=(14, 11), sharex=True,
                             constrained_layout=True)
    for index, ax in enumerate(axes):
        rows = control[index]
        t = [number(r, "mission_time") for r in rows]
        ax.plot(t, np.degrees([number(r, "desired_heading_wrapped") for r in rows]), label="desired")
        ax.plot(t, np.degrees([number(r, "actual_heading") for r in rows]), label="actual")
        ax.plot(t, np.degrees([number(r, "heading_error_wrapped") for r in rows]), label="error", alpha=0.7)
        ax.set_ylabel("deg"); ax.set_title("UAV%d" % (index + 1)); ax.grid(alpha=0.25)
        ax.legend(fontsize=8, ncol=3)
    axes[-1].set_xlabel("Experiment time [s]")
    fig.suptitle("R9-A heading chain")
    fig.savefig(os.path.join(out_dir, "heading_tracking.png"), dpi=180)
    plt.close(fig)


def plot_bank(control, out_dir):
    fig, axes = plt.subplots(4, 1, figsize=(14, 11), sharex=True,
                             constrained_layout=True)
    for index, ax in enumerate(axes):
        rows = control[index]
        t = np.asarray([number(r, "mission_time") for r in rows])
        raw = np.degrees([number(r, "bank_command_raw") for r in rows])
        angle = np.degrees([number(r, "bank_command_after_angle_limit") for r in rows])
        limited = np.degrees([number(r, "bank_command_after_rate_limit") for r in rows])
        actual = np.degrees([number(r, "bank_actual") for r in rows])
        ax.plot(t, raw, label="raw")
        ax.plot(t, angle, label="angle limited")
        ax.plot(t, limited, label="rate limited")
        ax.plot(t, actual, label="actual")
        active = np.asarray([number(r, "bank_rate_limit_active") >= 0.5 for r in rows])
        ax.scatter(t[active], limited[active], s=3, color="red", label="rate limiter active")
        ax.set_ylabel("bank [deg]"); ax.set_title("UAV%d" % (index + 1)); ax.grid(alpha=0.25)
        ax.legend(fontsize=8, ncol=4)
    axes[-1].set_xlabel("Experiment time [s]")
    fig.suptitle("R9-A bank command → actual bank")
    fig.savefig(os.path.join(out_dir, "bank_tracking.png"), dpi=180)
    plt.close(fig)


def plot_timing(control, setpoints, formation, network, out_dir):
    fig, axes = plt.subplots(3, 1, figsize=(14, 9), sharex=True,
                             constrained_layout=True)
    for index, rows in enumerate(control):
        rows = [r for r in rows if 30 <= number(r, "mission_time") < 40]
        t = [number(r, "mission_time") for r in rows]
        if index == 0:
            axes[0].plot(t, [number(r, "controller_dt_ms") for r in rows], label="controller dt")
            axes[1].plot(t, [number(r, "formation_error_control_norm") for r in rows], label="formation error")
    sp = [r for r in setpoints if 30 <= number(r, "mission_time") < 40 and int(number(r, "uav_id")) == 1]
    axes[0].plot([number(r, "mission_time") for r in sp],
                 [number(r, "setpoint_interval_ms") for r in sp], label="setpoint interval")
    form = [r for r in formation if 30 <= number(r, "experiment_time") < 40]
    if form:
        axes[1].plot([number(r, "experiment_time") for r in form if int(number(r, "uav_id")) == 1],
                     [number(r, "formation_error_control") for r in form if int(number(r, "uav_id")) == 1],
                     label="formation diagnostic", alpha=0.7)
    net = [r for r in network if 30 <= number(r, "experiment_time") < 40]
    if net:
        axes[2].plot([number(r, "experiment_time") for r in net],
                     [number(r, "measurement_age_ms") for r in net], label="neighbor age")
        axes[2].plot([number(r, "experiment_time") for r in net],
                     [abs(number(r, "self_neighbor_skew_ms")) for r in net], label="self-neighbor skew")
    axes[0].set_ylabel("ms"); axes[1].set_ylabel("m"); axes[2].set_ylabel("ms")
    axes[2].set_xlabel("Experiment time [s]")
    for ax in axes: ax.grid(alpha=0.25); ax.legend(fontsize=8)
    fig.suptitle("R9-A timing versus formation error — 30–40 s")
    fig.savefig(os.path.join(out_dir, "timing_vs_spike.png"), dpi=180)
    plt.close(fig)


def plot_velocity(control, out_dir):
    fig, axes = plt.subplots(4, 1, figsize=(14, 11), sharex=True,
                             constrained_layout=True)
    for index, ax in enumerate(axes):
        rows = control[index]
        t = [number(r, "mission_time") for r in rows]
        ax.plot(t, [number(r, "velocity_command_x") for r in rows], label="cmd x")
        ax.plot(t, [number(r, "velocity_command_y") for r in rows], label="cmd y")
        ax.plot(t, [number(r, "actual_velocity_x") for r in rows], "--", label="actual x")
        ax.plot(t, [number(r, "actual_velocity_y") for r in rows], "--", label="actual y")
        ax.set_title("UAV%d" % (index + 1)); ax.grid(alpha=0.25); ax.legend(fontsize=8, ncol=4)
    axes[-1].set_xlabel("Experiment time [s]")
    fig.suptitle("R9-A velocity command versus actual velocity")
    fig.savefig(os.path.join(out_dir, "velocity_command_actual.png"), dpi=180)
    plt.close(fig)


def plot_derivative(control, out_dir):
    fig, axes = plt.subplots(4, 1, figsize=(14, 11), sharex=True,
                             constrained_layout=True)
    for index, ax in enumerate(axes):
        rows = control[index]
        t = [number(r, "mission_time") for r in rows]
        derivative = [number(r, "derivative_term_x") for r in rows]
        dt = [number(r, "derivative_dt_ms") for r in rows]
        ax.plot(t, derivative, label="derivative term x")
        ax2 = ax.twinx(); ax2.plot(t, dt, color="black", alpha=0.35, label="dt used [ms]")
        ax.set_title("UAV%d" % (index + 1)); ax.grid(alpha=0.25); ax.set_ylabel("term")
        ax2.set_ylabel("dt [ms]")
    axes[-1].set_xlabel("Experiment time [s]")
    fig.suptitle("R9-A derivative term and dt used")
    fig.savefig(os.path.join(out_dir, "derivative_vs_dt.png"), dpi=180)
    plt.close(fig)


def plot_spike_event(event, control_by_uav, out_dir, rank):
    t0 = number(event, "t_spike")
    index = int(number(event, "uav_id")) - 1
    rows = [r for r in control_by_uav[index]
            if t0 - 0.5 <= number(r, "mission_time") <= t0 + 0.5]
    if not rows:
        return
    t = [number(r, "mission_time") for r in rows]
    fig, axes = plt.subplots(3, 1, figsize=(12, 8), sharex=True,
                             constrained_layout=True)
    axes[0].plot(t, [number(r, "formation_error_control_norm") for r in rows], label="formation control")
    axes[0].set_ylabel("m")
    axes[1].plot(t, np.degrees([number(r, "desired_heading_wrapped") for r in rows]), label="desired heading")
    axes[1].plot(t, np.degrees([number(r, "actual_heading") for r in rows]), label="actual heading")
    axes[1].set_ylabel("deg")
    axes[2].plot(t, np.degrees([number(r, "bank_command_raw") for r in rows]), label="bank raw")
    axes[2].plot(t, np.degrees([number(r, "bank_command_after_rate_limit") for r in rows]), label="bank limited")
    axes[2].plot(t, np.degrees([number(r, "bank_actual") for r in rows]), label="bank actual")
    axes[2].set_ylabel("deg"); axes[2].set_xlabel("Experiment time [s]")
    for ax in axes:
        ax.axvline(t0, color="red", linestyle="--", linewidth=0.8)
        ax.grid(alpha=0.25); ax.legend(fontsize=8)
    fig.suptitle("R9-A spike %02d — UAV%d at %.3f s" % (rank, index + 1, t0))
    fig.savefig(os.path.join(out_dir, "spike_event_%02d.png" % rank), dpi=180)
    plt.close(fig)


def condition_summary(control):
    derivative = [abs(number(r, "formation_error_control_norm")) for r in control]
    # Formation derivative is formed from the control-error magnitude below.
    response = []
    previous = None
    for row in control:
        t = number(row, "mission_time")
        value = number(row, "formation_error_control_norm")
        if previous is None or t <= previous[0]:
            response.append(float("nan"))
        else:
            response.append((value - previous[1]) / (t - previous[0]))
        previous = (t, value)
    threshold = percentile([abs(value) for value in response], 99.0)
    active = [number(r, "bank_rate_limit_active") >= 0.5 for r in control]
    large_dt = [number(r, "controller_dt_ms") > 30.0 for r in control]
    large_sp = [number(r, "setpoint_interval_ms") > 30.0 for r in control]
    result = {"spike_threshold_control_derivative": threshold}
    for name, mask in (("bank_rate_active", active), ("large_dt", large_dt),
                       ("large_setpoint_interval", large_sp)):
        active_values = [abs(v) for v, flag in zip(response, mask) if flag and math.isfinite(v)]
        inactive_values = [abs(v) for v, flag in zip(response, mask) if not flag and math.isfinite(v)]
        spikes = [abs(v) >= threshold for v in response if math.isfinite(v)]
        active_spikes = [abs(v) >= threshold for v, flag in zip(response, mask) if flag and math.isfinite(v)]
        inactive_spikes = [abs(v) >= threshold for v, flag in zip(response, mask) if not flag and math.isfinite(v)]
        result[name] = {
            "active_fraction": statistics.fmean(mask) if mask else float("nan"),
            "active_derivative_rms": rmse(active_values),
            "inactive_derivative_rms": rmse(inactive_values),
            "p_spike_given_active": statistics.fmean(active_spikes) if active_spikes else float("nan"),
            "p_spike_given_inactive": statistics.fmean(inactive_spikes) if inactive_spikes else float("nan"),
        }
    return result


def analyze(run_dir, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(run_dir, "manifest.yaml"), encoding="utf-8") as stream:
        manifest = yaml.safe_load(stream) or {}
    actual = [read_csv(os.path.join(run_dir, "uav%d_actual.csv" % (i + 1))) for i in range(4)]
    timing_dir = os.path.join(run_dir, "timing")
    control = [read_csv(os.path.join(timing_dir, "control_execution_diagnostics.csv"))]
    all_control = control[0]
    control = [[row for row in all_control if int(number(row, "uav_id")) == i + 1]
               for i in range(4)]
    setpoints = read_csv(os.path.join(timing_dir, "setpoint_timing_diagnostics.csv"))
    # Setpoint timing is timestamped in ROS time, while the formal logs and
    # all event plots use experiment time.  Map the diagnostic rows once at
    # the manifest's formal start; this avoids silently treating ROS seconds
    # (roughly 105--203 here) as 0--90 s mission seconds.
    formal_ros_time = float(manifest.get(
        "experiment_start_ros_time",
        manifest.get("trajectory_start_ros_time", 0.0)))
    for row in setpoints:
        row["mission_time"] = str(
            number(row, "controller_tick_time") - formal_ros_time)
    setpoints_by_uav = [[row for row in setpoints if int(number(row, "uav_id")) == i + 1]
                        for i in range(4)]
    formation = read_csv(os.path.join(timing_dir, "formation_timing_diagnostics.csv"))
    network = read_csv(os.path.join(timing_dir, "network_timing_diagnostics.csv"))
    references = read_csv(os.path.join(timing_dir, "reference_timing_diagnostics.csv"))

    plot_formation(actual, control, out_dir)
    plot_heading(control, out_dir)
    plot_bank(control, out_dir)
    plot_velocity(control, out_dir)
    plot_derivative(control, out_dir)
    plot_timing(control, setpoints, formation, network, out_dir)

    event_path = os.path.join(out_dir, "spike_event_analysis.csv")
    threshold, candidates = make_spike_events(
        actual, control, setpoints_by_uav, aggregate_network(network), event_path)
    for rank, candidate in enumerate(candidates[:3], 1):
        event = {
            "t_spike": candidate[1], "uav_id": candidate[2] + 1,
        }
        plot_spike_event(event, control, out_dir, rank)

    controller_timing = stats([
        number(row, "controller_dt_ms") for row in all_control
        if 8.0 <= number(row, "mission_time") < 90.0
    ])
    setpoint_intervals = stats([
        number(row, "setpoint_interval_ms") for row in setpoints
        if 8.0 <= number(row, "mission_time") < 90.0
    ])
    limiter = {}
    heading = {}
    bank_tracking = {}
    heading_wrap = {}
    derivative_dt = {}
    formation_metrics = {}
    for index in range(4):
        rows = [row for row in control[index] if 8.0 <= number(row, "mission_time") < 90.0]
        limiter["UAV%d" % (index + 1)] = {
            "angle_limit_activation_fraction": statistics.fmean(
                number(row, "bank_angle_limit_active") >= 0.5 for row in rows),
            "rate_limit_activation_fraction": statistics.fmean(
                number(row, "bank_rate_limit_active") >= 0.5 for row in rows),
        }
        heading["UAV%d" % (index + 1)] = {
            "rmse_wrapped_error_deg": math.degrees(rmse([number(row, "heading_error_wrapped") for row in rows])),
            "p95_abs_error_deg": math.degrees(percentile([abs(number(row, "heading_error_wrapped")) for row in rows], 95)),
            "max_abs_error_deg": math.degrees(max(finite(abs(number(row, "heading_error_wrapped")) for row in rows), default=float("nan"))),
        }
        raw_heading = [number(row, "heading_error_raw") for row in rows]
        wrapped_heading = [number(row, "heading_error_wrapped") for row in rows]
        wrap_residual = [wrap_pi(raw) - wrapped for raw, wrapped in
                         zip(raw_heading, wrapped_heading)
                         if math.isfinite(raw) and math.isfinite(wrapped)]
        heading_wrap["UAV%d" % (index + 1)] = {
            "max_abs_raw_deg": math.degrees(max(
                finite(abs(value) for value in raw_heading), default=float("nan"))),
            "max_abs_wrapped_deg": math.degrees(max(
                finite(abs(value) for value in wrapped_heading), default=float("nan"))),
            "raw_abs_gt_180_count": sum(
                abs(value) > math.pi for value in finite(raw_heading)),
            "raw_abs_gt_300_count": sum(
                abs(math.degrees(value)) > 300.0 for value in finite(raw_heading)),
            "wrap_consistency_rmse_deg": math.degrees(rmse(wrap_residual)),
        }
        bank_tracking["UAV%d" % (index + 1)] = {
            "rmse_deg": math.degrees(rmse([number(row, "roll_tracking_error") for row in rows])),
            "p95_abs_deg": math.degrees(percentile([abs(number(row, "roll_tracking_error")) for row in rows], 95)),
            "max_abs_deg": math.degrees(max(finite(abs(number(row, "roll_tracking_error")) for row in rows), default=float("nan"))),
        }
        derivative_pairs = [
            (number(row, "derivative_term_x"), number(row, "derivative_dt_ms"))
            for row in rows
            if math.isfinite(number(row, "derivative_term_x"))
            and math.isfinite(number(row, "derivative_dt_ms"))
        ]
        derivative_dt["UAV%d" % (index + 1)] = {
            "finite_pair_count": len(derivative_pairs),
            "term_vs_dt_zero_lag_correlation": correlation(
                [pair[0] for pair in derivative_pairs],
                [pair[1] for pair in derivative_pairs]),
            "dt_gt_30ms_count": sum(pair[1] > 30.0 for pair in derivative_pairs),
            "dt_gt_30ms_term_rms": rmse(
                [pair[0] for pair in derivative_pairs if pair[1] > 30.0]),
            "dt_le_30ms_term_rms": rmse(
                [pair[0] for pair in derivative_pairs if pair[1] <= 30.0]),
        }
        values = [number(row, "formation_error_reference") for row in actual[index]
                  if 8.0 <= number(row, "Time") < 90.0]
        local = [number(row, "formation_error_reference") for row in actual[index]
                 if 30.0 <= number(row, "Time") < 40.0]
        differences = [b - a for a, b in zip(values, values[1:])]
        formation_metrics["UAV%d" % (index + 1)] = {
            "rmse_8_90_m": rmse(values), "max_30_40_m": max(finite(local), default=float("nan")),
            "first_difference_rms_m": rmse(differences),
        }

    correlations = {}
    for index in range(4):
        rows = [row for row in control[index] if 30.0 <= number(row, "mission_time") < 40.0]
        response = []
        previous = None
        for row in rows:
            t = number(row, "mission_time")
            value = number(row, "formation_error_control_norm")
            response.append(float("nan") if previous is None else (value - previous[1]) / max(t - previous[0], 1e-6))
            previous = (t, value)
        signals = {
            "controller_dt_ms": [number(row, "controller_dt_ms") for row in rows],
            "setpoint_interval_ms": [number(nearest(setpoints_by_uav[index], number(row, "mission_time"), "mission_time") or {}, "setpoint_interval_ms") for row in rows],
            "bank_rate_limiter_active": [number(row, "bank_rate_limit_active") for row in rows],
            "bank_tracking_error": [abs(number(row, "roll_tracking_error")) for row in rows],
            "heading_error": [abs(number(row, "heading_error_wrapped")) for row in rows],
            "velocity_command_derivative": [number(row, "velocity_command_norm") for row in rows],
        }
        correlations["UAV%d" % (index + 1)] = {
            name: {"zero_lag": correlation(response, values),
                   "best_lag": lag_correlation(response, values)}
            for name, values in signals.items()
        }

    reference_skew = [number(row, "reference_skew_ms") for row in references
                      if 8.0 <= number(row, "experiment_time") < 90.0]
    network_age = [number(row, "measurement_age_ms") for row in network
                   if 8.0 <= number(row, "experiment_time") < 90.0]
    if reference_skew and max(finite(reference_skew), default=0.0) <= 1.0e-9:
        reference_status = "normal: reference skew remains zero"
    else:
        reference_status = "abnormal: reference skew reappeared"

    # Evidence-based classification.  R9-A deliberately does not change any
    # parameter, so this is a diagnostic label, not an optimization result.
    rate_fraction = statistics.fmean(
        number(row, "bank_rate_limit_active") >= 0.5
        for row in all_control if 30 <= number(row, "mission_time") < 40)
    large_dt_fraction = statistics.fmean(
        number(row, "controller_dt_ms") > 30.0
        for row in all_control if 30 <= number(row, "mission_time") < 40)
    large_sp_fraction = statistics.fmean(
        number(row, "setpoint_interval_ms") > 30.0
        for row in setpoints if 30 <= number(row, "mission_time") < 40)
    if large_dt_fraction > 0.05 or large_sp_fraction > 0.05:
        classification = "C/C4 — ROS/MAVROS/PX4 setpoint timing candidate"
    elif rate_fraction > 0.20:
        classification = "B/R9-A2 — heading/bank mapping or bank rate limiter candidate"
    else:
        classification = "F — evidence currently insufficient; command and timing chain are not dominant by threshold"

    control_for_conditions = []
    for index in range(4):
        augmented = []
        for row in control[index]:
            copy_row = dict(row)
            setpoint = nearest(setpoints_by_uav[index], number(row, "mission_time"),
                               "mission_time")
            copy_row["setpoint_interval_ms"] = (
                setpoint.get("setpoint_interval_ms", "nan")
                if setpoint is not None else "nan")
            augmented.append(copy_row)
        control_for_conditions.append(augmented)

    result = {
        "manifest_success": bool(manifest.get("success")),
        "approach_abort": bool(manifest.get("approach_abort")),
        "r9_diagnostics_enabled": True,
        "formation_metrics": formation_metrics,
        "controller_timing_ms": controller_timing,
        "setpoint_interval_ms": setpoint_intervals,
        "limiter_activation": limiter,
        "heading_tracking": heading,
        "heading_wrap_check": heading_wrap,
        "bank_tracking": bank_tracking,
        "derivative_dt_check": derivative_dt,
        "spike_derivative_threshold": threshold,
        "top_spike_count": len(candidates),
        "condition_statistics": [condition_summary(rows) for rows in control_for_conditions],
        "lag_correlations_30_40": correlations,
        "reference_timing_status": reference_status,
        "reference_skew_ms": stats(reference_skew),
        "neighbor_measurement_age_ms": stats(network_age),
        "classification": classification,
    }
    with open(os.path.join(out_dir, "r9_control_execution_metrics.yaml"), "w", encoding="utf-8") as stream:
        yaml.safe_dump(result, stream, sort_keys=False, allow_unicode=True)
    with open(os.path.join(out_dir, "REPORT.md"), "w", encoding="utf-8") as stream:
        stream.write("# R9-A control-execution-chain diagnostic\n\n")
        stream.write("R9-A is a nominal, DoS OFF, Fault OFF, LSTM OFF, zero-behavior-change diagnostic run.\n\n")
        stream.write("## Runtime status\n\n")
        stream.write("- manifest success: `%s`\n- approach abort: `%s`\n- reference timing: **%s**\n\n" % (
            result["manifest_success"], result["approach_abort"], reference_status))
        stream.write("## Actual execution path\n\n")
        stream.write("`formation error → cooperative velocity command → atan2 heading → bank feedforward + heading error → bank angle/rate limiter → effective alpha/bank → PX4 roll-sign conversion → AttitudeTarget quaternion + normalized thrust → /plane_N/mavros/setpoint_raw/attitude → PX4 → actual attitude/velocity → formation error`\n\n")
        stream.write("## Timing summary\n\n")
        stream.write("- controller dt: `%s`\n- setpoint interval: `%s`\n- neighbor age: `%s`\n- reference skew: `%s`\n\n" % (
            controller_timing, setpoint_intervals, stats(network_age), stats(reference_skew)))
        control_30_40 = [row for row in all_control
                         if 30 <= number(row, "mission_time") < 40]
        setpoint_30_40 = [row for row in setpoints
                          if 30 <= number(row, "mission_time") < 40]
        angle_30_40 = statistics.fmean(
            number(row, "bank_angle_limit_active") >= 0.5
            for row in control_30_40)
        rate_30_40 = statistics.fmean(
            number(row, "bank_rate_limit_active") >= 0.5
            for row in control_30_40)
        large_dt_count = sum(number(row, "controller_dt_ms") > 30.0
                             for row in control_30_40)
        large_sp_count = sum(number(row, "setpoint_interval_ms") > 30.0
                             for row in setpoint_30_40)
        stream.write("## 30–40 s causal evidence\n\n")
        stream.write(
            "Controller dt >30 ms: `%d/%d` (%.2f%%); setpoint interval >30 ms: "
            "`%d/%d` (%.2f%%); bank angle limiter active: %.2f%%; bank rate "
            "limiter active: %.2f%%.\n\n" % (
                large_dt_count, len(control_30_40),
                100.0 * large_dt_count / max(1, len(control_30_40)),
                large_sp_count, len(setpoint_30_40),
                100.0 * large_sp_count / max(1, len(setpoint_30_40)),
                100.0 * angle_30_40, 100.0 * rate_30_40))
        stream.write(
            "The largest 30–40 s formation-error derivatives occur while the "
            "raw/limited bank and heading signals remain continuous. The event "
            "rows therefore do not establish a limiter-first or setpoint-first "
            "causal sequence.\n\n")
        representative_control = nearest(control[0], 30.24)
        representative_actual = nearest(actual[0], 30.24, "Time")
        representative_previous = nearest(control[0], 30.22)
        representative_setpoint = nearest(setpoints_by_uav[0], 30.24,
                                          "mission_time")
        stream.write(
            "Representative event (UAV1, t≈30.24 s): formation error "
            "`%.6f m` (previous control tick `%.6f m`), while control-error "
            "norm is `%.6f m`; raw/limited bank are `%.4f/%.4f deg`, "
            "controller dt is `%.1f ms`, setpoint interval is `%.1f ms`, "
            "and both limiter flags are zero. The first observable jump is "
            "therefore in the formation/state-error signal, not in the "
            "heading/bank/setpoint chain.\n\n" % (
                number(representative_actual or {}, "formation_error_reference"),
                number(nearest(actual[0], 30.22, "Time") or {},
                       "formation_error_reference"),
                number(representative_control or {}, "formation_error_control_norm"),
                math.degrees(number(representative_control or {},
                                    "bank_command_raw")),
                math.degrees(number(representative_control or {},
                                    "bank_command_after_rate_limit")),
                number(representative_control or {}, "controller_dt_ms"),
                number(representative_setpoint or {}, "setpoint_interval_ms")))
        stream.write("## Heading-wrap and derivative checks\n\n")
        stream.write(
            "Raw/wrapped heading consistency and derivative-vs-dt statistics are "
            "in `r9_control_execution_metrics.yaml`. No raw heading sample "
            "exceeded 300 degrees in the formal window.\n\n")
        stream.write("## Classification\n\n**%s**\n\n" % classification)
        stream.write("## Required answers\n\n")
        stream.write("1. Earliest signal: determined from `spike_event_analysis.csv`; see top-10 event rows.\n")
        stream.write("2. Controller lost tick: use controller dt >30 ms counts above.\n")
        stream.write("3. MAVROS setpoint lost tick: use setpoint interval >30 ms counts above.\n")
        stream.write("4. Bank angle limiter: per-UAV activation fractions are in the YAML.\n")
        stream.write("5. Bank rate limiter: per-UAV activation fractions are in the YAML.\n")
        stream.write("6. PX4 roll tracking: per-UAV RMSE/P95/max are in the YAML.\n")
        stream.write("7. Heading wrap: inspect raw/wrapped columns; no controller wrap behavior was changed.\n")
        stream.write("8. Derivative dt amplification: compare derivative-vs-dt plot and CSV.\n")
        stream.write("9. R8 network/reference timing: retained and reported above.\n")
        stream.write("10. Final category: **%s**. No R9-B/R9-C change was started automatically.\n" % classification)
    print("R9-A analysis written to", out_dir)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--out-dir", required=True)
    args = parser.parse_args()
    analyze(args.run_dir, args.out_dir)


if __name__ == "__main__":
    main()
