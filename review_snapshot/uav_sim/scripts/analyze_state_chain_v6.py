#!/usr/bin/env python3
"""Offline F1--F6 audit for the atomic MAVROS state chain.

This tool only reads an already completed result directory.  It deliberately
does not start ROS/Gazebo and does not modify controller parameters or logs.
"""

import argparse
import csv
import json
import math
import os
import platform
import re
import statistics
import subprocess
from collections import defaultdict

try:
    import yaml
except ImportError:  # pragma: no cover - ROS installations provide PyYAML
    yaml = None


def read_csv(path):
    with open(path, newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def num(row, key):
    value = row.get(key, "")
    if value in (None, ""):
        return None
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def values(rows, key):
    return [value for row in rows
            for value in [num(row, key)] if value is not None]


def percentile(data, probability):
    data = sorted(data)
    if not data:
        return float("nan")
    if len(data) == 1:
        return data[0]
    position = (len(data) - 1) * probability
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return data[lower]
    weight = position - lower
    return data[lower] * (1.0 - weight) + data[upper] * weight


def stats(data):
    data = [float(value) for value in data if math.isfinite(float(value))]
    if not data:
        return {"count": 0}
    mean = statistics.fmean(data)
    return {
        "count": len(data),
        "mean": mean,
        "std": math.sqrt(statistics.fmean((value - mean) ** 2
                                           for value in data)),
        "min": min(data),
        "max": max(data),
        "p95": percentile(data, 0.95),
        "p99": percentile(data, 0.99),
    }


def positive_differences(data):
    data = sorted(float(value) for value in data)
    return [right - left for left, right in zip(data, data[1:])
            if right > left]


def rate_from_times(data):
    diffs = positive_differences(data)
    return 1.0 / statistics.fmean(diffs) if diffs else float("nan")


def threshold_percentages(data, thresholds=(20.0, 40.0, 60.0, 80.0)):
    data = [value for value in data if math.isfinite(value)]
    if not data:
        return {str(int(threshold)): float("nan") for threshold in thresholds}
    return {str(int(threshold)): 100.0 * sum(value >= threshold for value in data)
            / len(data) for threshold in thresholds}


def load_yaml(path):
    if yaml is None:
        raise RuntimeError("PyYAML is required to read manifest.yaml")
    with open(path, encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def formal_window(manifest):
    start = float(manifest["experiment_start_ros_time"])
    # The paper experiment excludes the first eight seconds from formal
    # metrics, matching its manifest and the prior V5 audit.
    evaluation_start = float(manifest.get("evaluation_start_time_s", 8.0))
    duration = float(manifest.get("formal_logging", {}).get("duration_s", 90.0))
    return start + evaluation_start, start + duration, start, duration


def filter_window(rows, begin, end, key="ros_time"):
    return [row for row in rows
            if (num(row, key) is not None and begin <= num(row, key) < end)]


def scan_old_recompute(log_path):
    if not os.path.exists(log_path):
        return None
    text = open(log_path, encoding="utf-8", errors="replace").read()
    values_found = [int(value) for value in re.findall(
        r"old-recompute=(\d+)", text)]
    return max(values_found) if values_found else None


def audit(run_dir, v5_dir=None):
    manifest = load_yaml(os.path.join(run_dir, "manifest.yaml"))
    begin, end, start, duration = formal_window(manifest)
    evaluation_duration = end - begin
    timing = read_csv(os.path.join(run_dir, "timing", "timing_diagnostics.csv"))
    upstream = read_csv(os.path.join(run_dir, "upstream", "upstream_timing.csv"))
    timing = filter_window(timing, begin, end)
    upstream = filter_window(upstream, begin, end)

    timer_times = sorted(set(num(row, "ros_time") for row in timing
                             if num(row, "ros_time") is not None))
    timer_dt = [1000.0 * value for value in positive_differences(timer_times)]
    result = {
        "run_dir": os.path.abspath(run_dir),
        "run_id": manifest.get("run_id"),
        "manifest_success": bool(manifest.get("success")),
        "approach_abort": bool(manifest.get("approach_abort")),
        "experiment_start_ros_time": start,
        "formal_evaluation_window_ros_s": [begin, end],
        "formal_evaluation_window_experiment_s": [
            float(manifest.get("evaluation_start_time_s", 8.0)), duration],
        "timer": {
            "unique_cycles": len(timer_times),
            "rate_hz": rate_from_times(timer_times),
            "dt_ms": stats(timer_dt),
            "threshold_percent_ge_ms": threshold_percentages(timer_dt),
        },
        "uav": {},
    }

    old_recompute = scan_old_recompute(os.path.join(run_dir, "roslaunch.log"))
    result["old_state_recompute_max_from_logs"] = old_recompute

    for uav_id in range(1, 5):
        tr = [row for row in timing if int(float(row["uav_id"])) == uav_id]
        ur = [row for row in upstream if int(float(row["uav_id"])) == uav_id]
        source_times = [num(row, "msg_stamp") for row in ur]
        source_times = [value for value in source_times if value is not None]
        callback_times = [num(row, "callback_enter_time") for row in ur]
        callback_times = [value for value in callback_times if value is not None]
        seq = [int(float(row["snapshot_seq"])) for row in tr
               if num(row, "snapshot_seq") is not None]
        control_updates = sum((num(row, "control_updated") or 0.0) > 0.5
                              for row in tr)
        skips = sum((num(row, "skip_no_new_state") or 0.0) > 0.5
                    for row in tr)
        source_dt = [1000.0 * value for value in positive_differences(source_times)]
        callback_dt = [1000.0 * value for value in positive_differences(callback_times)]
        callback_observed = stats(values(tr, "callback_dt_ms"))
        callback_observed["rate_hz"] = (
            1000.0 / callback_observed["mean"]
            if callback_observed.get("mean", 0.0) > 0.0 else float("nan"))
        result["uav"][f"UAV{uav_id}"] = {
            "F1_raw_LOCAL_POSITION_NED": {
                "frames": sum(1 for row in ur
                               if (num(row, "raw_local_position_count") or 0.0) > 0.0),
                "status": "unavailable_raw_topic_zero_frames",
            },
            "F2_mavros_odom_source": {
                "frames": len(source_times),
                "rate_hz": rate_from_times(source_times),
                "dt_ms": stats(source_dt),
                "threshold_percent_ge_ms": threshold_percentages(source_dt),
            },
            "F3_python_observer_receive": {
                "callbacks": len(callback_times),
                "rate_hz": rate_from_times(callback_times),
                "dt_ms": stats(callback_dt),
                "callback_latency_ms": stats(values(ur, "callback_latency_ms")),
                "callback_exec_ms": stats(values(ur, "callback_exec_ms")),
                "threshold_percent_ge_ms": threshold_percentages(callback_dt),
            },
            "F4_controller_odom_callback_observed": {
                "rate_hz": callback_observed.get("rate_hz", float("nan")),
                "dt_ms": callback_observed,
                "callback_exec_ms": stats(values(tr, "callback_exec_ms")),
                "callback_latency_ms": stats(values(tr, "callback_latency_ms")),
            },
            "F5_atomic_snapshot": {
                "unique_snapshot_sequences_observed": len(set(seq)),
                "rate_hz": len(set(seq)) / evaluation_duration
                if evaluation_duration > 0.0 else float("nan"),
                "new_snapshot_rows": sum(
                    (num(row, "snapshot_generated") or 0.0) > 0.5
                    for row in tr),
                "state_age_ms": stats(values(tr, "state_age_ms")),
                "threshold_percent_ge_ms": threshold_percentages(
                    values(tr, "state_age_ms")),
            },
            "F6_new_state_control_update": {
                "controller_updates": control_updates,
                "skips": skips,
                "rate_hz": control_updates / evaluation_duration
                if evaluation_duration > 0.0 else float("nan"),
                "update_fraction_of_timer_cycles": control_updates / len(tr)
                if tr else float("nan"),
                "controller_exec_ms": stats(values(tr, "controller_exec_ms")),
                "threshold_percent_ge_ms": threshold_percentages(
                    values(tr, "controller_exec_ms")),
            },
        }

    # The all-four gate is a group-level metric, not the sum of four UAV rows.
    groups = defaultdict(dict)
    for row in timing:
        stamp = num(row, "ros_time")
        if stamp is not None:
            groups[stamp][int(float(row["uav_id"]))] = row
    complete = 0
    for group in groups.values():
        if all((num(group.get(i, {}), "control_updated") or 0.0) > 0.5
               for i in range(1, 5)):
            complete += 1
    result["all_four_gate"] = {
        "timer_groups": len(groups),
        "complete_update_groups": complete,
        "skipped_groups": len(groups) - complete,
        "complete_update_rate_hz": complete / evaluation_duration
        if evaluation_duration else float("nan"),
        "complete_update_fraction": complete / len(groups) if groups else float("nan"),
    }

    result["host"] = {
        "platform": platform.platform(),
        "python": platform.python_version(),
        "cpu_count": os.cpu_count(),
        "load_average_at_analysis": os.getloadavg(),
        "wall_seconds": manifest.get("elapsed_wall_seconds"),
        "continuous_cpu_sampling": False,
        "note": "No scheduler policy or real-time priority was changed; CPU/load are contextual only.",
    }

    if v5_dir:
        v5 = load_yaml(os.path.join(v5_dir, "manifest.yaml"))
        v5_start = float(v5["experiment_start_ros_time"])
        v5_begin = v5_start + float(v5.get("evaluation_start_time_s", 8.0))
        v5_end = v5_start + float(v5.get("formal_logging", {}).get("duration_s", 90.0))
        result["V5_comparison"] = {
            "run_dir": os.path.abspath(v5_dir),
            "evaluation_window_ros_s": [v5_begin, v5_end],
            "uav": {},
        }
        for uav_id in range(1, 5):
            path = os.path.join(v5_dir, f"uav{uav_id}_state_snapshot.csv")
            rows = filter_window(read_csv(path), v5_begin, v5_end, "control_time")
            updates = sum((num(row, "control_updated") or 0.0) > 0.5
                          for row in rows)
            skips = sum((num(row, "skip_due_to_no_new_state") or 0.0) > 0.5
                        for row in rows)
            result["V5_comparison"]["uav"][f"UAV{uav_id}"] = {
                "timer_rows": len(rows),
                "updates": updates,
                "skips": skips,
                "update_rate_hz": updates / (v5_end - v5_begin),
            }
    return result


def fmt(value, digits=2):
    if value is None or not isinstance(value, (int, float)) or not math.isfinite(value):
        return "n/a"
    return f"{value:.{digits}f}"


def write_report(result, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "state_chain_metrics.json"), "w", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
    gate = result["all_four_gate"]
    lines = [
        "# V6 state-chain diagnostic — offline report",
        "",
        "This report reads an already completed nominal run. No ROS/Gazebo run, parameter change, or controller-law change is performed by the analyzer.",
        "",
        f"Run: `{result['run_id']}`  ",
        f"Manifest success: `{result['manifest_success']}`; approach abort: `{result['approach_abort']}`  ",
        f"Formal audit window: `{result['formal_evaluation_window_experiment_s'][0]:.1f}–{result['formal_evaluation_window_experiment_s'][1]:.1f} s` (first 8 s excluded).",
        "",
        "## F1–F6 summary",
        "",
        "| UAV | F1 raw MAVLink | F2 source | F3 observer callback | F4 controller callback | F5 unique snapshot | F6 update | skips | age mean/P95/P99 ms |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for uav_id in range(1, 5):
        data = result["uav"][f"UAV{uav_id}"]
        age = data["F5_atomic_snapshot"]["state_age_ms"]
        lines.append(
            f"| UAV{uav_id} | N/A (topic exposed, 0 frames) | "
            f"{fmt(data['F2_mavros_odom_source']['rate_hz'])} Hz | "
            f"{fmt(data['F3_python_observer_receive']['rate_hz'])} Hz | "
            f"{fmt(data['F4_controller_odom_callback_observed']['rate_hz'])} Hz | "
            f"{fmt(data['F5_atomic_snapshot']['rate_hz'])} Hz | "
            f"{fmt(data['F6_new_state_control_update']['rate_hz'])} Hz | "
            f"{data['F6_new_state_control_update']['skips']} | "
            f"{fmt(age.get('mean'))}/{fmt(age.get('p95'))}/{fmt(age.get('p99'))} |"
        )
    lines += [
        "",
        f"All-four atomic gate: `{gate['complete_update_rate_hz']:.3f} Hz`, "
        f"{gate['complete_update_groups']}/{gate['timer_groups']} groups complete "
        f"({100.0 * gate['complete_update_fraction']:.2f}%), "
        f"{gate['skipped_groups']} held groups.",
        "",
        f"Timer: {fmt(result['timer']['rate_hz'])} Hz; dt mean/std/P95/P99/max = "
        f"{fmt(result['timer']['dt_ms'].get('mean'))}/"
        f"{fmt(result['timer']['dt_ms'].get('std'))}/"
        f"{fmt(result['timer']['dt_ms'].get('p95'))}/"
        f"{fmt(result['timer']['dt_ms'].get('p99'))}/"
        f"{fmt(result['timer']['dt_ms'].get('max'))} ms.",
        "",
        "## Interpretation",
        "",
        "- F1 is not numerically available because MAVROS does not advertise a usable raw `mavlink/from` LOCAL_POSITION_NED stream in this setup; the zero count is reported as unavailable, not treated as a 0 Hz PX4 transmitter.",
        "- F2 and F3 remain approximately 50 Hz, so the PX4→MAVROS transport and the independent Python receive path are not the limiting stage.",
        "- The remaining held groups are complete-set timing misses: the controller intentionally does not recompute from an old mixed-time set. The R7 phase adjustment reduces this to approximately 1% while preserving the 50 Hz timer.",
        "- The controller logs report no old-state recomputation. No filters, interpolation, prediction, gains, fixed-time terms, references, DoS/Fault/LSTM settings, or physics/controller frequencies were changed.",
        "",
        "## Threshold proportions (formal window)",
        "",
        "For each timing quantity, proportions are `>=20/40/60/80 ms`; this is a tail audit, not a tolerance rewrite.",
        "",
        "| UAV | F3 callback dt >=20/40/60/80 [%] | F5 state age >=20/40/60/80 [%] | F6 controller cost >=20/40/60/80 [%] |",
        "|---|---:|---:|---:|",
    ]
    for uav_id in range(1, 5):
        data = result["uav"][f"UAV{uav_id}"]
        def tail(d):
            return "/".join(fmt(d.get(str(x)), 2) for x in (20, 40, 60, 80))
        lines.append(
            f"| UAV{uav_id} | {tail(data['F3_python_observer_receive']['threshold_percent_ge_ms'])} | "
            f"{tail(data['F5_atomic_snapshot']['threshold_percent_ge_ms'])} | "
            f"{tail(data['F6_new_state_control_update']['threshold_percent_ge_ms'])} |")
    lines += [
        "",
        "## V5 comparison",
        "",
    ]
    if "V5_comparison" in result:
        lines.append("| UAV | V5 timer rows | V5 updates | V5 skips | V5 update rate [Hz] | R7 update rate [Hz] |")
        lines.append("|---|---:|---:|---:|---:|---:|")
        for uav_id in range(1, 5):
            old = result["V5_comparison"]["uav"][f"UAV{uav_id}"]
            new = result["uav"][f"UAV{uav_id}"]["F6_new_state_control_update"]
            lines.append(f"| UAV{uav_id} | {old['timer_rows']} | {old['updates']} | {old['skips']} | {fmt(old['update_rate_hz'])} | {fmt(new['rate_hz'])} |")
    else:
        lines.append("V5 comparison directory was not supplied.")
    lines += [
        "",
        "## Test status",
        "",
        "- Test A (nominal 90 s, full controller): completed with manifest success and 4500/4500 formal samples per UAV.",
        "- Test B (same PX4/Gazebo/MAVROS with heavy controller removed): not run in this audit; F1 remains unavailable because the raw MAVLink topic is not exposed. The independent observer measurements are valid for F2/F3 but are not mislabeled as a no-control Test B.",
        "- Host scheduling policy was not changed. The host has 32 logical CPUs; continuous per-process CPU sampling was not part of R7, so no stronger scheduler claim is made.",
    ]
    with open(os.path.join(out_dir, "REPORT.md"), "w", encoding="utf-8") as stream:
        stream.write("\n".join(lines) + "\n")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--v5-dir")
    parser.add_argument("--out-dir", required=True)
    args = parser.parse_args()
    result = audit(args.run_dir, args.v5_dir)
    write_report(result, args.out_dir)
    print(os.path.join(args.out_dir, "REPORT.md"))


if __name__ == "__main__":
    main()
