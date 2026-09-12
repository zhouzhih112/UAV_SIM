"""Pure synchronized fly-through start logic for four fixed-wing aircraft."""

from __future__ import division

import copy
import math


def wrap_angle(value):
    return math.atan2(math.sin(float(value)), math.cos(float(value)))


def _norm(values):
    return math.sqrt(sum(float(value) ** 2 for value in values))


def _dot(left, right):
    return sum(float(a) * float(b) for a, b in zip(left, right))


def synchronization_speed_correction(progress_error, gain, limit):
    """Bounded correction: an aircraft behind group progress speeds up."""
    value = float(gain) * float(progress_error)
    return max(-float(limit), min(float(limit), value))


class TrackingStartConfig(object):
    FIELDS = (
        "speed_tolerance", "along_speed_tolerance", "altitude_tolerance",
        "heading_tolerance", "gamma_tolerance", "cross_track_tolerance",
        "along_sync_tolerance", "formation_tolerance",
        "crossing_sync_window", "stable_duration", "timeout",
    )

    def __init__(self, values):
        missing = [name for name in self.FIELDS if name not in values]
        if missing:
            raise ValueError("tracking_start is missing: %s" % ", ".join(missing))
        for name in self.FIELDS:
            value = float(values[name])
            if value <= 0.0:
                raise ValueError("tracking_start.%s must be positive" % name)
            setattr(self, name, value)
        if self.speed_tolerance >= 2.5 or self.along_speed_tolerance >= 2.5:
            raise ValueError("tracking-start speed tolerances must reject a 2.5 m/s mismatch")


class TrackingStartManager(object):
    """Kinematic stability plus synchronized start-plane crossing.

    Position is deliberately excluded from the continuous stability timer.
    Each aircraft instead crosses a plane through its row-0 position whose
    normal is the common row-0 tangent.
    """

    KINEMATIC_FLAGS = ("speed", "along_speed", "altitude", "heading", "gamma")

    def __init__(self, references, config):
        if len(references) != 4:
            raise ValueError("exactly four row-0 references are required")
        self.references = tuple(copy.deepcopy(value) for value in references)
        self.config = config
        tangents = [self._tangent(value) for value in self.references]
        if any(_norm(tuple(a - b for a, b in zip(tangents[0], tangent))) > 1.0e-6
               for tangent in tangents[1:]):
            raise ValueError("all row-0 references must share one initial tangent")
        self.tangent = tangents[0]
        self.reset()

    @staticmethod
    def _tangent(reference):
        chi0 = float(reference["chi"])
        gamma0 = float(reference["gamma"])
        value = (math.cos(gamma0) * math.cos(chi0),
                 math.cos(gamma0) * math.sin(chi0), math.sin(gamma0))
        magnitude = _norm(value)
        if magnitude <= 1.0e-9:
            raise ValueError("row-0 tangent is degenerate")
        return tuple(component / magnitude for component in value)

    @property
    def experiment_active(self):
        return self.experiment_start_time is not None

    @property
    def reference_index(self):
        return 0

    @property
    def controller_step_allowed(self):
        return self.experiment_active

    @property
    def dos_fault_clock_active(self):
        return self.experiment_active

    def experiment_time(self, ros_time):
        if not self.experiment_active:
            return 0.0
        return max(0.0, float(ros_time) - self.experiment_start_time)

    def reset(self):
        self.kinematic_ready_since = None
        self.start_armed = False
        self.start_armed_time = None
        self.experiment_start_time = None
        self.last_evaluations = None
        self.previous_sample = None
        self.crossings = [None] * 4
        self.group_crossing_time = None
        self.approach_abort = False
        self.early_crossing_uavs = []

    def pretrack_references(self, s_group):
        """Return a moving formation reference without mutating Excel rows."""
        result = []
        for source in self.references:
            row = copy.deepcopy(source)
            for index, name in enumerate(("x", "y", "h")):
                row[name] = float(source[name]) + float(s_group) * self.tangent[index]
            result.append(row)
        return tuple(result)

    def _aircraft_evaluation(self, reference, actual):
        velocity = tuple(float(value) for value in actual["velocity"])
        position = tuple(float(value) for value in actual["position"])
        speed = _norm(velocity)
        along_speed = _dot(velocity, self.tangent)
        horizontal = max(math.hypot(velocity[0], velocity[1]), 1.0e-9)
        chi = math.atan2(velocity[1], velocity[0])
        gamma = math.atan2(velocity[2], horizontal)
        target = tuple(float(reference[name]) for name in ("x", "y", "h"))
        delta = tuple(a - b for a, b in zip(position, target))
        along = _dot(delta, self.tangent)
        cross_vector = tuple(a - along * b for a, b in zip(delta, self.tangent))
        errors = {
            "speed": speed - float(reference["V"]),
            "along_speed": along_speed - float(reference["V"]),
            "altitude": position[2] - float(reference["h"]),
            "heading": wrap_angle(chi - float(reference["chi"])),
            "gamma": wrap_angle(gamma - float(reference["gamma"])),
            "along": along, "cross_track_vector": cross_vector,
            "cross_track": _norm(cross_vector), "position": _norm(delta),
            "position_xyz": delta,
        }
        flags = {
            "speed": abs(errors["speed"]) <= self.config.speed_tolerance,
            "along_speed": abs(errors["along_speed"]) <= self.config.along_speed_tolerance,
            "altitude": abs(errors["altitude"]) <= self.config.altitude_tolerance,
            "heading": abs(errors["heading"]) <= self.config.heading_tolerance,
            "gamma": abs(errors["gamma"]) <= self.config.gamma_tolerance,
            "cross_track": errors["cross_track"] <= self.config.cross_track_tolerance,
            "along_sync": abs(errors["along"]) <= self.config.along_sync_tolerance,
        }
        kinematic_ready = all(flags[name] for name in self.KINEMATIC_FLAGS)
        return {
            "actual": {"x": position[0], "y": position[1], "h": position[2],
                       "V": speed, "V_along": along_speed, "chi": chi, "gamma": gamma},
            "reference": dict(reference), "errors": errors, "flags": flags,
            "kinematic_ready": kinematic_ready, "ready": kinematic_ready,
        }

    @staticmethod
    def _interpolate_crossing(previous, current, t_previous, t_current):
        denominator = current["errors"]["along"] - previous["errors"]["along"]
        if denominator <= 0.0:
            return None
        alpha = max(0.0, min(1.0, -previous["errors"]["along"] / denominator))
        diagnostics = {}
        for name in ("V", "V_along", "h", "chi", "gamma", "x", "y"):
            before, after = previous["actual"][name], current["actual"][name]
            delta = wrap_angle(after - before) if name in ("chi", "gamma") else after - before
            diagnostics[name] = before + alpha * delta
        before = previous["errors"]["cross_track"]
        after = current["errors"]["cross_track"]
        diagnostics["cross_track"] = before + alpha * (after - before)
        return {"time": t_previous + alpha * (t_current - t_previous),
                "alpha": alpha, "actual": diagnostics,
                "along_interpolated_error": 0.0}

    def evaluate(self, ros_time, actual_states):
        if len(actual_states) != 4:
            raise ValueError("exactly four actual states are required")
        now = float(ros_time)
        evaluations = [self._aircraft_evaluation(reference, actual)
                       for reference, actual in zip(self.references, actual_states)]
        positions = [(v["actual"]["x"], v["actual"]["y"], v["actual"]["h"])
                     for v in evaluations]
        targets = [tuple(float(row[name]) for name in ("x", "y", "h"))
                   for row in self.references]
        relative_errors = []
        for index in range(1, 4):
            error = tuple((positions[index][axis] - positions[0][axis])
                          - (targets[index][axis] - targets[0][axis])
                          for axis in range(3))
            relative_errors.append(_norm(error))
        formation_error = max(relative_errors or [0.0])

        all_kinematic_now = all(v["kinematic_ready"] for v in evaluations)
        if not self.experiment_active:
            if all_kinematic_now:
                if self.kinematic_ready_since is None:
                    self.kinematic_ready_since = now
            else:
                self.kinematic_ready_since = None
                self.start_armed = False
        stable_elapsed = (0.0 if self.kinematic_ready_since is None else
                          max(0.0, now - self.kinematic_ready_since))
        kinematic_stable = all_kinematic_now and stable_elapsed >= self.config.stable_duration
        all_upstream = all(v["errors"]["along"] < 0.0 for v in evaluations)
        if kinematic_stable and all_upstream and not self.approach_abort:
            self.start_armed = True
            if self.start_armed_time is None:
                self.start_armed_time = now

        if self.previous_sample is not None and not self.experiment_active:
            previous_time, previous_values = self.previous_sample
            for index, (previous, current) in enumerate(zip(previous_values, evaluations)):
                crossed = previous["errors"]["along"] < 0.0 <= current["errors"]["along"]
                if not crossed:
                    continue
                if not self.start_armed or not current["kinematic_ready"]:
                    self.approach_abort = True
                    self.start_armed = False
                    if index + 1 not in self.early_crossing_uavs:
                        self.early_crossing_uavs.append(index + 1)
                    continue
                crossing = self._interpolate_crossing(previous, current, previous_time, now)
                if crossing is not None:
                    crossing["valid_cross_track"] = (
                        crossing["actual"]["cross_track"] <= self.config.cross_track_tolerance)
                    self.crossings[index] = crossing
            previous_group = sum(v["errors"]["along"] for v in previous_values) / 4.0
            current_group = sum(v["errors"]["along"] for v in evaluations) / 4.0
            if previous_group < 0.0 <= current_group and self.start_armed:
                alpha = -previous_group / max(current_group - previous_group, 1.0e-12)
                self.group_crossing_time = previous_time + alpha * (now - previous_time)

        crossing_times = [v["time"] for v in self.crossings if v is not None]
        spread = None if len(crossing_times) < 4 else max(crossing_times) - min(crossing_times)
        crossings_valid = (len(crossing_times) == 4
                           and all(v["valid_cross_track"] for v in self.crossings)
                           and spread <= self.config.crossing_sync_window)
        if len(crossing_times) == 4 and not crossings_valid:
            self.approach_abort = True
            self.start_armed = False
        # ``along_sync`` is a useful instantaneous approach diagnostic, but it
        # is not a valid post-crossing gate.  By the time the last aircraft's
        # interpolated crossing is observed, the first aircraft has necessarily
        # moved downstream.  Requiring its *current* distance from the plane to
        # remain inside ``along_sync_tolerance`` races the sampling instant and
        # can reject a set of crossings whose measured time spread is valid.
        # Synchronism at the plane is enforced directly by ``crossings_valid``;
        # cross-track and formation geometry retain their independent gates.
        all_along_synchronized = all(v["flags"]["along_sync"] for v in evaluations)
        start_valid = (self.start_armed and not self.approach_abort and crossings_valid
                       and formation_error <= self.config.formation_tolerance)
        self.last_evaluations = tuple(evaluations)
        self.previous_sample = (now, tuple(copy.deepcopy(evaluations)))
        return {
            "aircraft": self.last_evaluations, "all_ready_now": all_kinematic_now,
            "stable_elapsed": stable_elapsed, "stable": kinematic_stable,
            "kinematic_stable": kinematic_stable, "start_armed": self.start_armed,
            "start_armed_time": self.start_armed_time,
            "start_valid": start_valid, "formation_error": formation_error,
            "current_along_synchronized": all_along_synchronized,
            "crossings": tuple(copy.deepcopy(self.crossings)),
            "crossing_time_spread": spread, "group_crossing_time": self.group_crossing_time,
            "approach_abort": self.approach_abort,
            "early_crossing_uavs": tuple(self.early_crossing_uavs),
        }

    def latch_global_start(self, ros_time, actual_states):
        if self.experiment_active:
            return self.last_evaluations
        result = self.evaluate(ros_time, actual_states)
        if not result["start_valid"]:
            raise RuntimeError("global start requires a valid synchronized plane crossing")
        self.experiment_start_time = float(result["group_crossing_time"] or ros_time)
        return result
