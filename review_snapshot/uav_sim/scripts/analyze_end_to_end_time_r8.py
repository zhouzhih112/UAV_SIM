#!/usr/bin/env python3
"""Compare the R7 baseline with the R8 end-to-end timing-only repair."""

import argparse
import bisect
import csv
import json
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
        value = float(row.get(key, "nan"))
    except (TypeError, ValueError):
        return float("nan")
    return value


def percentile(values, probability):
    data = np.asarray([value for value in values if math.isfinite(value)], dtype=float)
    if not len(data):
        return float("nan")
    return float(np.percentile(data, probability))


def stats(values):
    data = [value for value in values if math.isfinite(value)]
    if not data:
        return {"count": 0}
    return {
        "count": len(data), "mean": statistics.fmean(data),
        "p95": percentile(data, 95), "p99": percentile(data, 99),
        "max": max(data),
    }


def rmse(values):
    data = [value for value in values if math.isfinite(value)]
    return math.sqrt(statistics.fmean(value * value for value in data)) if data else float("nan")


def window(rows, begin, end, key="Time"):
    return [row for row in rows if begin <= number(row, key) < end]


def nearest(time, values, target):
    if not len(time):
        return float("nan")
    index = int(np.searchsorted(time, target))
    choices = [candidate for candidate in (index - 1, index)
               if 0 <= candidate < len(time)]
    selected = min(choices, key=lambda candidate: abs(time[candidate] - target))
    return float(values[selected])


def aggregate_network(rows):
    grouped = {}
    for row in rows:
        time_value = number(row, "experiment_time")
        if not math.isfinite(time_value):
            continue
        key = round(time_value, 6)
        bucket = grouped.setdefault(key, {"age": [], "self_skew": [], "neighbor_skew": []})
        bucket["age"].append(number(row, "measurement_age_ms"))
        bucket["self_skew"].append(abs(number(row, "self_neighbor_skew_ms")))
        bucket["neighbor_skew"].append(number(row, "neighbor_measurement_skew_ms"))
    result = []
    for key in sorted(grouped):
        item = grouped[key]
        result.append((key, max_finite(item["age"]), max_finite(item["self_skew"]),
                       max_finite(item["neighbor_skew"])))
    return result


def max_finite(values):
    values = [value for value in values if math.isfinite(value)]
    return max(values) if values else float("nan")


def correlation(left, right):
    pairs = [(a, b) for a, b in zip(left, right)
             if math.isfinite(a) and math.isfinite(b)]
    if len(pairs) < 3:
        return float("nan")
    a, b = (np.asarray(value, dtype=float) for value in zip(*pairs))
    if np.std(a) <= 1.0e-12 or np.std(b) <= 1.0e-12:
        return float("nan")
    return float(np.corrcoef(a, b)[0, 1])


def lag_correlation(signal, driver, maximum_lag=5):
    best = {"lag_samples": 0, "correlation": correlation(signal, driver)}
    for lag in range(-maximum_lag, maximum_lag + 1):
        if lag < 0:
            left, right = signal[-lag:], driver[:lag]
        elif lag > 0:
            left, right = signal[:-lag], driver[lag:]
        else:
            left, right = signal, driver
        value = correlation(left, right)
        if (math.isfinite(value) and
                (not math.isfinite(best["correlation"])
                 or abs(value) > abs(best["correlation"]))):
            best = {"lag_samples": lag, "correlation": value}
    best["lag_ms"] = 20.0 * best["lag_samples"]
    return best


def merge_relay_timing(network_rows, relay_rows, output_path):
    grouped = {}
    for row in relay_rows:
        key = (int(number(row, "sender_id")), int(number(row, "receiver_id")),
               round(number(row, "source_stamp"), 9))
        grouped.setdefault(key, []).append(row)
    for rows in grouped.values():
        rows.sort(key=lambda row: number(row, "relay_publish_time"))
    columns = list(network_rows[0].keys()) + [
        "relay_receive_time", "relay_publish_time",
        "relay_to_controller_ms",
    ]
    with open(output_path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        for row in network_rows:
            key = (int(number(row, "sender_id")), int(number(row, "receiver_id")),
                   round(number(row, "source_stamp"), 9))
            candidates = grouped.get(key, [])
            receive = number(row, "controller_receive_time")
            publish_times = [number(item, "relay_publish_time") for item in candidates]
            selected = None
            if candidates:
                position = bisect.bisect_right(publish_times, receive + 1.0e-6) - 1
                if position >= 0:
                    selected = candidates[position]
            merged = dict(row)
            if selected is None:
                merged.update({"relay_receive_time": "", "relay_publish_time": "",
                               "relay_to_controller_ms": ""})
            else:
                relay_publish = number(selected, "relay_publish_time")
                merged.update({
                    "relay_receive_time": selected["relay_receive_time"],
                    "relay_publish_time": selected["relay_publish_time"],
                    "relay_to_controller_ms": 1000.0 * max(0.0, receive - relay_publish),
                })
            writer.writerow(merged)


def analyze(r7_dir, r8_dir, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(r8_dir, "manifest.yaml"), encoding="utf-8") as stream:
        manifest = yaml.safe_load(stream)
    r7_actual = [read_csv(os.path.join(r7_dir, f"uav{i}_actual.csv")) for i in range(1, 5)]
    r8_actual = [read_csv(os.path.join(r8_dir, f"uav{i}_actual.csv")) for i in range(1, 5)]
    timing_dir = os.path.join(r8_dir, "timing")
    formation = read_csv(os.path.join(timing_dir, "formation_timing_diagnostics.csv"))
    network = read_csv(os.path.join(timing_dir, "network_timing_diagnostics.csv"))
    references = read_csv(os.path.join(timing_dir, "reference_timing_diagnostics.csv"))
    state = read_csv(os.path.join(timing_dir, "timing_diagnostics.csv"))
    relay = read_csv(os.path.join(timing_dir, "network_relay_timing.csv"))
    merge_relay_timing(
        network, relay,
        os.path.join(out_dir, "network_timing_diagnostics_merged.csv"))

    comparison = {"R7": {}, "R8": {}}
    for index in range(4):
        for label, rows in (("R7", r7_actual[index]), ("R8", r8_actual[index])):
            formal = window(rows, 8.0, 90.0)
            local = window(rows, 30.0, 40.0)
            formal_values = [number(row, "formation_error_reference") for row in formal]
            local_values = [number(row, "formation_error_reference") for row in local]
            roughness = [right - left for left, right in zip(formal_values, formal_values[1:])]
            comparison[label][f"UAV{index + 1}"] = {
                "rmse_8_90_m": rmse(formal_values),
                "rmse_30_40_m": rmse(local_values),
                "peak_30_40_m": max_finite(local_values),
                "first_difference_rms_m": rmse(roughness),
            }

    fig, axes = plt.subplots(2, 2, figsize=(14, 8), sharex=True, sharey=True,
                             constrained_layout=True)
    for index, ax in enumerate(axes.flat):
        for label, rows, style in (("R7", r7_actual[index], "--"),
                                   ("R8", r8_actual[index], "-")):
            ax.plot([number(row, "Time") for row in rows],
                    [number(row, "formation_error_reference") for row in rows],
                    style, linewidth=0.9, label=label)
        ax.set_title(f"UAV{index + 1}")
        ax.grid(alpha=0.25)
        ax.legend()
    for ax in axes[1]: ax.set_xlabel("Experiment time [s]")
    for ax in axes[:, 0]: ax.set_ylabel("Formation error [m]")
    fig.suptitle("R7 vs R8 — formation_error_reference")
    fig.savefig(os.path.join(out_dir, "01_r7_vs_r8_formation_reference.png"), dpi=180)
    plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(14, 8), sharex=True, sharey=True,
                             constrained_layout=True)
    for index, ax in enumerate(axes.flat):
        for label, rows, style in (("R7", r7_actual[index], "--"),
                                   ("R8", r8_actual[index], "-")):
            rows = window(rows, 30.0, 40.0)
            ax.plot([number(row, "Time") for row in rows],
                    [number(row, "formation_error_reference") for row in rows],
                    style, linewidth=1.0, label=label)
        ax.set_title(f"UAV{index + 1}")
        ax.grid(alpha=0.25)
        ax.legend()
    for ax in axes[1]: ax.set_xlabel("Experiment time [s]")
    for ax in axes[:, 0]: ax.set_ylabel("Formation error [m]")
    fig.suptitle("R7 vs R8 — 30–40 s detail")
    fig.savefig(os.path.join(out_dir, "02_r7_vs_r8_30_40s.png"), dpi=180)
    plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(14, 8), sharex=True, sharey=True,
                             constrained_layout=True)
    fake_values = []
    fake_vector_values = []
    formation_diagnostics = {}
    for index, ax in enumerate(axes.flat):
        rows = [row for row in formation if int(number(row, "uav_id")) == index + 1]
        actual_time = np.asarray([number(row, "Time") for row in r8_actual[index]])
        actual_ref = np.asarray([number(row, "formation_error_reference") for row in r8_actual[index]])
        time_values = [number(row, "experiment_time") for row in rows]
        control = [number(row, "formation_error_control") for row in rows]
        atomic = [number(row, "formation_error_atomic") for row in rows]
        reference_values = [nearest(actual_time, actual_ref, value) for value in time_values]
        fake_values.extend(number(row, "fake_feedback_error") for row in rows
                           if 8.0 <= number(row, "experiment_time") < 90.0)
        formal_rows = [row for row in rows
                       if 8.0 <= number(row, "experiment_time") < 90.0]
        local_rows = [row for row in rows
                      if 30.0 <= number(row, "experiment_time") < 40.0]
        def vector_fake(row):
            return math.sqrt(sum(
                (number(row, f"control_error_{axis}")
                 - number(row, f"atomic_error_{axis}")) ** 2
                for axis in "xyz"))
        fake_vector_values.extend(vector_fake(row) for row in formal_rows)
        formation_diagnostics[f"UAV{index + 1}"] = {
            "8_90": {
                "formation_error_control_rmse_m": rmse(
                    [number(row, "formation_error_control") for row in formal_rows]),
                "formation_error_atomic_rmse_m": rmse(
                    [number(row, "formation_error_atomic") for row in formal_rows]),
                "formation_error_reference_rmse_m": comparison["R8"][f"UAV{index + 1}"]["rmse_8_90_m"],
                "fake_feedback_vector_rmse_m": rmse(
                    [vector_fake(row) for row in formal_rows]),
            },
            "30_40": {
                "formation_error_control_rmse_m": rmse(
                    [number(row, "formation_error_control") for row in local_rows]),
                "formation_error_atomic_rmse_m": rmse(
                    [number(row, "formation_error_atomic") for row in local_rows]),
                "formation_error_reference_rmse_m": comparison["R8"][f"UAV{index + 1}"]["rmse_30_40_m"],
                "fake_feedback_vector_rmse_m": rmse(
                    [vector_fake(row) for row in local_rows]),
            },
        }
        ax.plot(time_values, control, linewidth=0.8, label="control")
        ax.plot(time_values, atomic, linewidth=0.8, label="atomic")
        ax.plot(time_values, reference_values, linewidth=0.8, label="reference")
        ax.set_title(f"UAV{index + 1}")
        ax.grid(alpha=0.25)
        ax.legend(fontsize=8)
    for ax in axes[1]: ax.set_xlabel("Experiment time [s]")
    for ax in axes[:, 0]: ax.set_ylabel("Formation error [m]")
    fig.suptitle("R8 control vs atomic vs reference formation error")
    fig.savefig(os.path.join(out_dir, "03_r8_three_formation_errors.png"), dpi=180)
    plt.close(fig)

    aggregated = aggregate_network(network)
    agg_time = np.asarray([row[0] for row in aggregated])
    age = np.asarray([row[1] for row in aggregated])
    self_skew = np.asarray([row[2] for row in aggregated])
    neighbor_skew = np.asarray([row[3] for row in aggregated])
    ref_time = np.asarray([number(row, "experiment_time") for row in references])
    ref_skew = np.asarray([number(row, "reference_skew_ms") for row in references])
    control_by_time = {}
    for row in formation:
        key = round(number(row, "experiment_time"), 6)
        control_by_time.setdefault(key, []).append(number(row, "formation_error_control"))
    control = np.asarray([statistics.fmean(control_by_time.get(round(value, 6), [float("nan")]))
                          for value in agg_time])
    aligned_ref_skew = np.asarray([nearest(ref_time, ref_skew, value) for value in agg_time])
    fig, axes = plt.subplots(4, 1, figsize=(14, 10), sharex=True,
                             constrained_layout=True)
    axes[0].plot(agg_time, control, linewidth=0.8); axes[0].set_ylabel("control error [m]")
    axes[1].plot(agg_time, age, linewidth=0.8); axes[1].set_ylabel("neighbor age [ms]")
    axes[2].plot(agg_time, self_skew, label="|self-neighbor|", linewidth=0.8)
    axes[2].plot(agg_time, neighbor_skew, label="neighbor spread", linewidth=0.8)
    axes[2].legend(); axes[2].set_ylabel("skew [ms]")
    axes[3].plot(agg_time, aligned_ref_skew, linewidth=0.8); axes[3].set_ylabel("ref skew [ms]")
    axes[3].set_xlabel("Experiment time [s]")
    for ax in axes: ax.set_xlim(30.0, 40.0); ax.grid(alpha=0.25)
    fig.suptitle("R8 timing diagnostics and control formation error — 30–40 s")
    fig.savefig(os.path.join(out_dir, "04_r8_timing_vs_control_error_30_40s.png"), dpi=180)
    plt.close(fig)

    state_ages = [number(row, "state_age_ms") for row in state
                  if 8.0 <= number(row, "ros_time") - float(manifest["experiment_start_ros_time"]) < 90.0]
    neighbor_ages = [number(row, "measurement_age_ms") for row in network
                     if 8.0 <= number(row, "experiment_time") < 90.0]
    self_neighbor = [abs(number(row, "self_neighbor_skew_ms")) for row in network
                     if 8.0 <= number(row, "experiment_time") < 90.0]
    reference_skews = [number(row, "reference_skew_ms") for row in references
                       if 8.0 <= number(row, "experiment_time") < 90.0]
    self_state_by_uav = {}
    neighbor_age_by_receiver = {}
    for uav in range(1, 5):
        self_state_by_uav[f"UAV{uav}"] = stats([
            number(row, "state_age_ms") for row in state
            if int(number(row, "uav_id")) == uav
            and 8.0 <= number(row, "ros_time")
            - float(manifest["experiment_start_ros_time"]) < 90.0
        ])
        neighbor_age_by_receiver[f"UAV{uav}"] = stats([
            number(row, "measurement_age_ms") for row in network
            if int(number(row, "receiver_id")) == uav
            and 8.0 <= number(row, "experiment_time") < 90.0
        ])
    relay_delay = {}
    for uav in (2, 3):
        samples = []
        for row in references:
            t = number(row, "experiment_time")
            if 8.0 <= t < 90.0:
                source_age = number(row, f"ref_age_ms_uav{uav}")
                receive_age = number(row, f"ref_receive_age_ms_uav{uav}")
                samples.append(max(0.0, source_age - receive_age))
        relay_delay[f"UAV{uav}"] = stats(samples)

    correlations = {}
    for label, begin, end in (("30_40", 30.0, 40.0), ("8_90", 8.0, 90.0)):
        mask = (agg_time >= begin) & (agg_time < end)
        signals = {
            "neighbor_measurement_age": age[mask],
            "self_neighbor_skew": self_skew[mask],
            "neighbor_measurement_skew": neighbor_skew[mask],
            "reference_skew": aligned_ref_skew[mask],
        }
        response = control[mask]
        correlations[label] = {
            name: {"pearson": correlation(response, driver),
                   "best_lag": lag_correlation(response, driver)}
            for name, driver in signals.items()
        }

    r7_rmse = statistics.fmean(comparison["R7"][f"UAV{i}"]["rmse_8_90_m"] for i in range(1, 5))
    r8_rmse = statistics.fmean(comparison["R8"][f"UAV{i}"]["rmse_8_90_m"] for i in range(1, 5))
    r7_peak = max(comparison["R7"][f"UAV{i}"]["peak_30_40_m"] for i in range(1, 5))
    r8_peak = max(comparison["R8"][f"UAV{i}"]["peak_30_40_m"] for i in range(1, 5))
    rmse_improvement = 100.0 * (r7_rmse - r8_rmse) / max(r7_rmse, 1.0e-12)
    peak_improvement = 100.0 * (r7_peak - r8_peak) / max(r7_peak, 1.0e-12)
    r7_roughness = statistics.fmean(
        comparison["R7"][f"UAV{i}"]["first_difference_rms_m"]
        for i in range(1, 5))
    r8_roughness = statistics.fmean(
        comparison["R8"][f"UAV{i}"]["first_difference_rms_m"]
        for i in range(1, 5))
    roughness_improvement = 100.0 * (r7_roughness - r8_roughness) / max(r7_roughness, 1.0e-12)
    fake_rmse = rmse(fake_values)
    fake_vector_rmse = rmse(fake_vector_values)
    if rmse_improvement >= 20.0 and peak_improvement >= 20.0:
        conclusion = "A"
        statement = "端到端时间不一致是主要根因"
    elif (rmse_improvement >= 5.0 or peak_improvement >= 5.0
          or roughness_improvement >= 10.0):
        conclusion = "B"
        statement = "端到端时间不一致是次要因素"
    else:
        conclusion = "C"
        statement = "时间链已基本排除"
    result = {
        "manifest_success": bool(manifest.get("success")),
        "approach_abort": bool(manifest.get("approach_abort")),
        "formal_written_samples": manifest.get("formal_logging", {}).get("formal_written_samples"),
        "formation_comparison": comparison,
        "group_mean_rmse_improvement_percent": rmse_improvement,
        "group_peak_30_40_improvement_percent": peak_improvement,
        "group_first_difference_roughness_improvement_percent": roughness_improvement,
        "fake_feedback_error_rmse_m": fake_rmse,
        "fake_feedback_vector_rmse_m": fake_vector_rmse,
        "formation_r8_diagnostics": formation_diagnostics,
        "self_state_age_ms": stats(state_ages),
        "self_state_age_by_uav_ms": self_state_by_uav,
        "neighbor_measurement_age_ms": stats(neighbor_ages),
        "neighbor_measurement_age_by_receiver_ms": neighbor_age_by_receiver,
        "abs_self_neighbor_skew_ms": stats(self_neighbor),
        "reference_skew_ms": stats(reference_skews),
        "reference_relay_transport_delay_ms": relay_delay,
        "reference_same_group_fraction": statistics.fmean(
            number(row, "same_reference_group") for row in references
            if 8.0 <= number(row, "experiment_time") < 90.0),
        "correlations": correlations,
        "conclusion": conclusion,
        "conclusion_text": statement,
    }
    with open(os.path.join(out_dir, "r8_time_consistency_metrics.json"), "w", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2, ensure_ascii=False)
    with open(os.path.join(out_dir, "REPORT.md"), "w", encoding="utf-8") as stream:
        stream.write("# R8 end-to-end time consistency\n\n")
        stream.write(f"Conclusion: **{conclusion} — {statement}**\n\n")
        stream.write(f"R7→R8 group formation RMSE change: {rmse_improvement:.2f}% improvement.\n\n")
        stream.write(f"R7→R8 30–40 s peak change: {peak_improvement:.2f}% improvement.\n\n")
        stream.write(f"R7→R8 first-difference roughness change: {roughness_improvement:.2f}% improvement.\n\n")
        stream.write(f"R8 fake-feedback vector RMSE: {fake_vector_rmse:.6f} m.\n\n")
        stream.write("The timing repair removes pose/velocity splicing, preserves the MAVROS measurement stamp, and atomically commits nominal four-UAV reference groups.\n")
    print(json.dumps(result, indent=2, ensure_ascii=False))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--r7-dir", required=True)
    parser.add_argument("--r8-dir", required=True)
    parser.add_argument("--out-dir", required=True)
    args = parser.parse_args()
    analyze(args.r7_dir, args.r8_dir, args.out_dir)


if __name__ == "__main__":
    main()
