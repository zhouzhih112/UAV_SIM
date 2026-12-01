"""Metrics and PASS criteria for the 90-second SIL shadow validation."""

import math

from .reference_types import FORMATION_OFFSETS, INCOMING_SOURCES


ATTACKED_EDGES = {
    "a41": (3, 0, 10.0, 17.0),
    "a13": (0, 2, 20.0, 28.0),
    "a24": (1, 3, 35.0, 42.0),
    "a31": (2, 0, 40.0, 48.0),
    "a42": (3, 1, 50.0, 57.0),
}

LEADER_ATTACKS = {
    "a02": (1, 15.0, 22.0),
    "a03": (2, 65.0, 71.0),
}

def percentile(values, percentage):
    values = sorted(float(value) for value in values)
    if not values:
        return None
    if len(values) == 1:
        return values[0]
    position = (len(values) - 1) * float(percentage) / 100.0
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return values[lower]
    fraction = position - lower
    return values[lower] * (1.0 - fraction) + values[upper] * fraction


def _norm3(values):
    return math.sqrt(sum(float(value) ** 2 for value in values[:3]))


def _nonfinite_counts(value):
    nan_count = 0
    inf_count = 0
    if isinstance(value, dict):
        items = value.values()
    elif isinstance(value, (tuple, list)):
        items = value
    elif value is None or isinstance(value, (str, bool)):
        return 0, 0
    else:
        try:
            number = float(value)
        except (TypeError, ValueError):
            return 0, 0
        return (1, 0) if math.isnan(number) else ((0, 1) if math.isinf(number) else (0, 0))
    for item in items:
        child_nan, child_inf = _nonfinite_counts(item)
        nan_count += child_nan
        inf_count += child_inf
    return nan_count, inf_count


class ChannelStats:
    def __init__(self, channels=3, extreme_limits=None):
        self.count = 0
        self.minimum = [float("inf")] * channels
        self.maximum = [float("-inf")] * channels
        self.total = [0.0] * channels
        self.sum_squares = [0.0] * channels
        self.extreme_count = [0] * channels
        self.extreme_limits = tuple(extreme_limits or [float("inf")] * channels)

    def update(self, values):
        values = tuple(float(value) for value in values)
        if len(values) != len(self.minimum):
            raise ValueError("channel statistic dimension mismatch")
        self.count += 1
        for index, value in enumerate(values):
            self.minimum[index] = min(self.minimum[index], value)
            self.maximum[index] = max(self.maximum[index], value)
            self.total[index] += value
            self.sum_squares[index] += value * value
            if abs(value) > self.extreme_limits[index]:
                self.extreme_count[index] += 1

    def summary(self):
        if self.count == 0:
            return {"min": None, "max": None, "mean": None, "rms": None,
                    "extreme_count": list(self.extreme_count)}
        return {
            "min": list(self.minimum),
            "max": list(self.maximum),
            "mean": [value / self.count for value in self.total],
            "rms": [math.sqrt(value / self.count) for value in self.sum_squares],
            "extreme_count": list(self.extreme_count),
        }


class ShadowValidationMetrics:
    def __init__(self, period, fault_config,
                 u_eff_extreme_limits=(500.0, 10.0, 10.0)):
        self.period = float(period)
        self.wall_dt = []
        self.controller_dt = []
        self.computation_time = []
        self.frequency = []
        self.deadline_misses = 0
        self.nan_count = 0
        self.inf_count = 0
        self.samples = 0
        self.lstm_limit_violations = 0
        self.state_incomplete_count = 0
        self.nominal_zero_edges_in_estimator = 0
        self.uavs = []
        for _index in range(4):
            self.uavs.append({
                "samples": 0,
                "tracking_sum_sq": 0.0,
                "formation_sum_sq": 0.0,
                "max_graph_error": 0.0,
                "max_lstm_residual": [0.0, 0.0, 0.0],
                "lambda_min": [float("inf")] * 3,
                "lambda_max": [float("-inf")] * 3,
                "bias_min": [float("inf")] * 3,
                "bias_max": [float("-inf")] * 3,
                "u_eff_cmd": ChannelStats(3, u_eff_extreme_limits),
                "u_nom": ChannelStats(3),
            })
        self.edges = {
            name: {"source": source, "receiver": receiver, "start": start, "end": end,
                   "dt_sum_sq": 0.0, "dt_samples": 0, "schedule_mismatches": 0,
                   "history": []}
            for name, (source, receiver, start, end) in ATTACKED_EDGES.items()
        }
        self.leaders = {
            name: {"receiver": receiver, "start": start, "end": end,
                   "dt_sum_sq": 0.0, "dt_samples": 0, "schedule_mismatches": 0}
            for name, (receiver, start, end) in LEADER_ATTACKS.items()
        }
        enabled = bool(fault_config["enabled"])
        self.fault = {
            "enabled": enabled,
            "uav": int(fault_config["uav_id"]) - 1 if enabled else None,
            "channel": int(fault_config["channel"]) - 1 if enabled else None,
            "start": float(fault_config["start_time"]) if enabled else None,
            "end": float(fault_config["end_time"]) if enabled else None,
            "mode": str(fault_config["mode"]),
            "active_samples": 0,
            "schedule_mismatches": 0,
        }
        self.max_simultaneous_fault_uavs = 0

    def update_timing(self, wall_dt, controller_dt, computation_time, deadline_miss):
        if wall_dt is not None and wall_dt > 0.0:
            self.wall_dt.append(float(wall_dt))
            self.frequency.append(1.0 / float(wall_dt))
        self.controller_dt.append(float(controller_dt))
        self.computation_time.append(float(computation_time))
        if deadline_miss:
            self.deadline_misses += 1

    def update_cycle(self, time_value, actual_states, reference_rows, leader_reference,
                     results, physical_links, leader_links):
        self.samples += 1
        nan_count, inf_count = _nonfinite_counts(
            (actual_states, reference_rows, leader_reference, results))
        self.nan_count += nan_count
        self.inf_count += inf_count
        actual_center = tuple(
            sum(float(actual_states[index][axis]) - FORMATION_OFFSETS[index][axis]
                for index in range(4)) / 4.0
            for axis in range(3)
        )
        for index, result in enumerate(results):
            metric = self.uavs[index]
            self.nominal_zero_edges_in_estimator += sum(
                source not in INCOMING_SOURCES[index] for source in result["ahat"])
            metric["samples"] += 1
            state = actual_states[index]
            if len(state) != 12 or not all(math.isfinite(float(value)) for value in state):
                self.state_incomplete_count += 1
            desired = tuple(float(reference_rows[index][name]) for name in ("x", "y", "h"))
            tracking = _norm3(tuple(state[axis] - desired[axis] for axis in range(3)))
            formation_desired = tuple(actual_center[axis] + FORMATION_OFFSETS[index][axis]
                                      for axis in range(3))
            formation = _norm3(tuple(state[axis] - formation_desired[axis] for axis in range(3)))
            metric["tracking_sum_sq"] += tracking * tracking
            metric["formation_sum_sq"] += formation * formation
            metric["max_graph_error"] = max(metric["max_graph_error"],
                                              _norm3(result["graph_error"]))
            for channel, value in enumerate(result["lstm_residual"]):
                metric["max_lstm_residual"][channel] = max(
                    metric["max_lstm_residual"][channel], abs(float(value)))
                if abs(float(value)) > (4.0, 0.4, 0.4)[channel] + 1.0e-12:
                    self.lstm_limit_violations += 1
            for key, minimum_key, maximum_key in (
                ("lambda_hat", "lambda_min", "lambda_max"),
                ("bias_hat", "bias_min", "bias_max"),
            ):
                for channel, value in enumerate(result[key]):
                    metric[minimum_key][channel] = min(metric[minimum_key][channel], float(value))
                    metric[maximum_key][channel] = max(metric[maximum_key][channel], float(value))
            metric["u_eff_cmd"].update(result["u_eff_cmd"])
            metric["u_nom"].update(result["u_nom"])

        flags = [bool(float(row["Fault_Flag"]) >= 0.5) for row in reference_rows]
        active_count = sum(flags)
        self.max_simultaneous_fault_uavs = max(
            self.max_simultaneous_fault_uavs, active_count)
        if active_count > 1:
            raise AssertionError("multiple simultaneous Fault_Flag values detected")
        if self.fault["enabled"] and any(
                flag for index, flag in enumerate(flags)
                if index != self.fault["uav"]):
            raise AssertionError("Fault_Flag detected on non-configured UAV")
        expected_active = bool(
            self.fault["enabled"]
            and self.fault["start"] <= time_value < self.fault["end"])
        actual_active = (flags[self.fault["uav"]]
                         if self.fault["enabled"] else any(flags))
        if actual_active:
            self.fault["active_samples"] += 1
        if actual_active != expected_active:
            self.fault["schedule_mismatches"] += 1

        for name, edge in self.edges.items():
            source, receiver = edge["source"], edge["receiver"]
            actual_up = bool(physical_links[receiver][source])
            expected_up = not (edge["start"] <= time_value < edge["end"])
            if actual_up != expected_up:
                edge["schedule_mismatches"] += 1
            ahat = float(results[receiver]["ahat"][source])
            edge["history"].append((float(time_value), 1.0 if actual_up else 0.0, ahat))
            if not actual_up:
                prediction = results[receiver]["neighbor_dt"][source]
                error = _norm3(tuple(actual_states[source][axis] - prediction[axis]
                                     for axis in range(3)))
                edge["dt_sum_sq"] += error * error
                edge["dt_samples"] += 1

        for name, leader in self.leaders.items():
            receiver = leader["receiver"]
            actual_up = bool(leader_links[receiver])
            expected_up = not (leader["start"] <= time_value < leader["end"])
            if actual_up != expected_up:
                leader["schedule_mismatches"] += 1
            if not actual_up:
                prediction = results[receiver]["leader_dt"]
                error = _norm3(tuple(leader_reference[axis] - prediction[axis]
                                     for axis in range(3)))
                leader["dt_sum_sq"] += error * error
                leader["dt_samples"] += 1

    @staticmethod
    def _edge_summary(edge):
        history = edge["history"]
        attacked = [ahat for time_value, _actual, ahat in history
                    if edge["start"] <= time_value < edge["end"]]
        before = [ahat for time_value, _actual, ahat in history if time_value < edge["start"]]
        after = [ahat for time_value, _actual, ahat in history if time_value >= edge["end"]]
        attack_start = attacked[0] if attacked else None
        attack_end = attacked[-1] if attacked else None
        attack_min = min(attacked) if attacked else None
        post_max = max(after) if after else None
        direction_correct = bool(
            attacked and after and attack_end <= attack_start + 1.0e-9
            and attack_min < attack_start - 1.0e-4
            and post_max > attack_min + 1.0e-4
        )
        return {
            "source_uav": edge["source"] + 1,
            "receiver_uav": edge["receiver"] + 1,
            "expected_window": [edge["start"], edge["end"]],
            "samples": edge["dt_samples"],
            "dt_rmse": (math.sqrt(edge["dt_sum_sq"] / edge["dt_samples"])
                        if edge["dt_samples"] else None),
            "schedule_mismatches": edge["schedule_mismatches"],
            "ahat_before_attack": before[-1] if before else None,
            "ahat_attack_start": attack_start,
            "ahat_attack_end": attack_end,
            "ahat_attack_min": attack_min,
            "ahat_post_recovery_max": post_max,
            "ahat_direction_correct": direction_correct,
        }

    def summary(self, run_duration, status, parameter_source, beta_source):
        timing_count = len(self.frequency)
        timing = {
            "mean_frequency": (sum(self.frequency) / timing_count if timing_count else None),
            "min_frequency": (min(self.frequency) if timing_count else None),
            "max_frequency": (max(self.frequency) if timing_count else None),
            "computation_time_p95": percentile(self.computation_time, 95.0),
            "computation_time_p99": percentile(self.computation_time, 99.0),
            "computation_time_max": (max(self.computation_time) if self.computation_time else None),
            "deadline_misses": self.deadline_misses,
            "deadline_miss_ratio": self.deadline_misses / float(max(1, self.samples)),
        }
        uav_summaries = {}
        for index, metric in enumerate(self.uavs):
            count = metric["samples"]
            uav_summaries["UAV%d" % (index + 1)] = {
                "samples": count,
                "tracking_rmse": math.sqrt(metric["tracking_sum_sq"] / count) if count else None,
                "formation_rmse": math.sqrt(metric["formation_sum_sq"] / count) if count else None,
                "max_graph_error": metric["max_graph_error"],
                "max_lstm_residual": list(metric["max_lstm_residual"]),
                "lambda_min": list(metric["lambda_min"]),
                "lambda_max": list(metric["lambda_max"]),
                "bias_min": list(metric["bias_min"]),
                "bias_max": list(metric["bias_max"]),
                "u_nom": metric["u_nom"].summary(),
                "u_eff_cmd": metric["u_eff_cmd"].summary(),
            }
        attacked_edges = {name: self._edge_summary(edge) for name, edge in self.edges.items()}
        leader_links = {}
        for name, leader in self.leaders.items():
            count = leader["dt_samples"]
            leader_links[name] = {
                "receiver_uav": leader["receiver"] + 1,
                "expected_window": [leader["start"], leader["end"]],
                "samples": count,
                "leader_dt_rmse": math.sqrt(leader["dt_sum_sq"] / count) if count else None,
                "schedule_mismatches": leader["schedule_mismatches"],
            }
        full_duration = float(run_duration) >= 90.0 - 1.5 * self.period
        schedules_ok = all(
            item["schedule_mismatches"] == 0 and item["samples"] > 0
            for item in attacked_edges.values())
        leader_schedules_ok = all(
            item["schedule_mismatches"] == 0 and item["samples"] > 0
            for item in leader_links.values())
        fault_event = {
            "enabled": self.fault["enabled"],
            "uav_id": (self.fault["uav"] + 1 if self.fault["enabled"] else None),
            "channel": (self.fault["channel"] + 1 if self.fault["enabled"] else None),
            "mode": self.fault["mode"],
            "expected_window": ([self.fault["start"], self.fault["end"]]
                                if self.fault["enabled"] else None),
            "active_samples": self.fault["active_samples"],
            "schedule_mismatches": self.fault["schedule_mismatches"],
        }
        fault_logic_ok = bool(
            full_duration
            and fault_event["schedule_mismatches"] == 0
            and (fault_event["active_samples"] > 0 if self.fault["enabled"]
                 else fault_event["active_samples"] == 0)
            and self.max_simultaneous_fault_uavs <= 1)
        ahat_ok = all(item["ahat_direction_correct"] for item in attacked_edges.values())
        bounds_ok = all(
            min(metric["lambda_min"]) >= 0.2 - 1.0e-12
            and max(metric["lambda_max"]) <= 1.15 + 1.0e-12
            and all(abs(value) <= limit + 1.0e-12
                    for value, limit in zip(metric["bias_min"], (50.0, 1.5, 1.5)))
            and all(abs(value) <= limit + 1.0e-12
                    for value, limit in zip(metric["bias_max"], (50.0, 1.5, 1.5)))
            for metric in self.uavs
        )
        command_extremes = sum(
            sum(metric["u_eff_cmd"].extreme_count) for metric in self.uavs)
        pass_conditions = {
            "full_90_seconds": full_duration,
            "four_uav_state_complete": self.state_incomplete_count == 0 and self.samples > 0,
            "no_nan_or_inf": self.nan_count == 0 and self.inf_count == 0,
            "controller_completed": status == "completed",
            "deadline_miss_ratio_le_1_percent": timing["deadline_miss_ratio"] <= 0.01,
            "physical_dos_windows_correct": schedules_ok,
            "leader_dos_windows_correct": leader_schedules_ok,
            "ahat_direction_correct": ahat_ok,
            "lstm_within_limits": self.lstm_limit_violations == 0,
            "fault_estimator_within_bounds": bounds_ok,
            "u_eff_cmd_no_extreme_values": command_extremes == 0,
            "nominal_zero_edges_excluded": self.nominal_zero_edges_in_estimator == 0,
            "single_fault_event_logic_correct": fault_logic_ok,
        }
        passed = all(pass_conditions.values())
        unverified = [
            "physical actuator fault injection",
            "fault compensation by the shadow controller",
            "closed-loop application of u_eff_cmd",
        ]
        if parameter_source != "matlab_export":
            unverified.insert(0, "MATLAB LSTM numerical parity")
        return {
            "status": status,
            "pass": passed,
            "pass_conditions": pass_conditions,
            "run_duration": float(run_duration),
            "samples": self.samples,
            **timing,
            "nan_count": self.nan_count,
            "inf_count": self.inf_count,
            "state_incomplete_count": self.state_incomplete_count,
            "beta_source": beta_source,
            "lstm_parameter_source": parameter_source,
            "matlab_lstm_parameter_parity": (
                "LOADED" if parameter_source == "matlab_export" else "PENDING"),
            "fault_event_logic": (
                "DISABLED" if not self.fault["enabled"]
                else ("VERIFIED" if fault_logic_ok else "PENDING")),
            "physical_actuator_fault": "NOT INJECTED",
            "fault_compensation": "NOT YET VALIDATED",
            "setpoint_published": False,
            "uavs": uav_summaries,
            "attacked_edges": attacked_edges,
            "leader_links": leader_links,
            "fault_event": fault_event,
            "max_simultaneous_fault_uavs": self.max_simultaneous_fault_uavs,
            "nominal_zero_edges_in_estimator": self.nominal_zero_edges_in_estimator,
            "unverified_items": unverified,
        }
