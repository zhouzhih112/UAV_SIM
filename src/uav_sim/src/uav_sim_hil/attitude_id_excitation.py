"""Bounded deterministic healthy-flight roll/pitch ID excitation.

The class is intentionally ROS-free.  It only generates an additive command
increment and applies the configured envelope, slew limits, command headroom,
and safe ramp-out.  It never changes thrust, yaw, references, or controller
gains.
"""

import math


DEG = math.pi / 180.0
DEFAULT_ROLL_FREQUENCIES = (0.18, 0.34, 0.50, 0.66)
DEFAULT_PITCH_FREQUENCIES = (0.26, 0.42, 0.58, 0.74)
DEFAULT_ROLL_AMPLITUDES_DEG = (0.80, 0.60, 0.50, 0.40)
DEFAULT_PITCH_AMPLITUDES_DEG = (0.40, 0.30, 0.25, 0.20)
DEFAULT_ROLL_PHASES = tuple(math.pi * i * (i + 1) / 4.0 for i in range(4))
DEFAULT_PITCH_PHASES = tuple(
    math.pi / 8.0 + math.pi * i * (i + 1) / 4.0 for i in range(4)
)


def clamp(value, low, high):
    return max(float(low), min(float(high), float(value)))


def raised_cosine_envelope(t, schedule):
    """Return the deterministic [0,1] formal envelope."""
    t = float(t)
    start, fade_in_end, fade_out_start, fade_out_end = schedule
    if t < start or t >= fade_out_end:
        return 0.0
    if t < fade_in_end:
        phase = (t - start) / max(fade_in_end - start, 1.0e-12)
        return 0.5 * (1.0 - math.cos(math.pi * phase))
    if t <= fade_out_start:
        return 1.0
    phase = (t - fade_out_start) / max(fade_out_end - fade_out_start, 1.0e-12)
    return 0.5 * (1.0 + math.cos(math.pi * phase))


class AttitudeIdExcitation:
    """Generate one bounded deterministic roll/pitch excitation stream."""

    def __init__(self, config=None, dt=0.02, roll_limit=0.45,
                 pitch_limit=0.65):
        config = dict(config or {})
        self.dt = float(dt)
        if self.dt <= 0.0:
            raise ValueError("dt must be positive")
        self.enabled = bool(config.get("enabled", False))
        self.uav_id = int(config.get("uav_id", 1))
        self.axis_mode = str(config.get("axis_mode", "both")).strip().lower()
        if self.axis_mode not in ("both", "roll_only", "pitch_only"):
            raise ValueError("axis_mode must be both, roll_only, or pitch_only")
        self.scale = float(config.get("scale", 1.0))
        if self.scale < 0.0:
            raise ValueError("scale must be non-negative")
        self.profile = str(config.get("profile", "formal_90s"))
        self.roll_frequencies = tuple(float(x) for x in config.get(
            "roll_frequencies", DEFAULT_ROLL_FREQUENCIES))
        self.pitch_frequencies = tuple(float(x) for x in config.get(
            "pitch_frequencies", DEFAULT_PITCH_FREQUENCIES))
        self.roll_amplitudes = tuple(float(x) * DEG for x in config.get(
            "roll_amplitudes_deg", DEFAULT_ROLL_AMPLITUDES_DEG))
        self.pitch_amplitudes = tuple(float(x) * DEG for x in config.get(
            "pitch_amplitudes_deg", DEFAULT_PITCH_AMPLITUDES_DEG))
        self.roll_phases = tuple(float(x) for x in config.get(
            "roll_phases", DEFAULT_ROLL_PHASES))
        self.pitch_phases = tuple(float(x) for x in config.get(
            "pitch_phases", DEFAULT_PITCH_PHASES))
        if not (len(self.roll_frequencies) == len(self.roll_amplitudes)
                == len(self.roll_phases) == 4):
            raise ValueError("roll tone arrays must each contain four entries")
        if not (len(self.pitch_frequencies) == len(self.pitch_amplitudes)
                == len(self.pitch_phases) == 4):
            raise ValueError("pitch tone arrays must each contain four entries")
        if set(self.roll_frequencies) & set(self.pitch_frequencies):
            raise ValueError("roll and pitch tones must be distinct")
        self.roll_bound = float(config.get("roll_bound_deg", 2.50)) * DEG
        self.pitch_bound = float(config.get("pitch_bound_deg", 1.25)) * DEG
        self.roll_rate_limit = float(config.get("roll_rate_limit_deg_s", 12.0)) * DEG
        self.pitch_rate_limit = float(config.get("pitch_rate_limit_deg_s", 6.0)) * DEG
        if self.profile == "pretest_30s":
            default_schedule = config.get("pretest_envelope_schedule_s", (5.0, 8.0, 22.0, 25.0))
        else:
            default_schedule = config.get("envelope_schedule_s", (10.0, 15.0, 75.0, 80.0))
        self.schedule = tuple(float(x) for x in default_schedule)
        if len(self.schedule) != 4 or not (
                self.schedule[0] <= self.schedule[1] <= self.schedule[2] <= self.schedule[3]):
            raise ValueError("invalid envelope schedule")
        self.roll_limit = abs(float(roll_limit))
        self.pitch_limit = abs(float(pitch_limit))
        self.headroom_fraction = clamp(
            config.get("headroom_fraction", 0.15), 0.0, 0.5)
        self.reset()

    def reset(self):
        self._last_time = None
        self._last_roll_delta = 0.0
        self._last_pitch_delta = 0.0

    @staticmethod
    def _multisine(t, frequencies, amplitudes, phases):
        return sum(amplitude * math.sin(2.0 * math.pi * frequency * t + phase)
                   for frequency, amplitude, phase in zip(
                       frequencies, amplitudes, phases))

    def raw_signal(self, t):
        """Return un-enveloped, scaled roll/pitch waveform in radians."""
        return (
            self.scale * self._multisine(t, self.roll_frequencies,
                                          self.roll_amplitudes, self.roll_phases),
            self.scale * self._multisine(t, self.pitch_frequencies,
                                          self.pitch_amplitudes, self.pitch_phases),
        )

    def _slew(self, target, previous, rate_limit, dt):
        maximum_step = max(0.0, rate_limit) * max(dt, 0.0)
        step = clamp(target - previous, -maximum_step, maximum_step)
        limited = abs(step - (target - previous)) > 1.0e-12
        return previous + step, limited

    def step(self, t, nominal_roll, nominal_pitch, *, active=False,
             selected_uav=False, safety_healthy=True, failsafe=False,
             approach_abort=False, roll_limit=None, pitch_limit=None):
        """Apply one causal excitation update.

        ``active`` is the complete formal-authority gate.  When it becomes
        false, the waveform target is zero and the internal command increment
        ramps down at the configured rate limits.
        """
        t = float(t)
        nominal_roll = float(nominal_roll)
        nominal_pitch = float(nominal_pitch)
        dt = self.dt if self._last_time is None else max(t - self._last_time, 0.0)
        if dt <= 0.0:
            dt = self.dt
        current_roll_limit = self.roll_limit if roll_limit is None else abs(float(roll_limit))
        current_pitch_limit = self.pitch_limit if pitch_limit is None else abs(float(pitch_limit))
        if not self.enabled:
            self._last_time = t
            self._last_roll_delta = 0.0
            self._last_pitch_delta = 0.0
            return {
                "enabled": False, "scale": self.scale, "axis_mode": self.axis_mode,
                "envelope": 0.0, "delta_roll_requested": 0.0,
                "delta_pitch_requested": 0.0, "delta_roll_applied": 0.0,
                "delta_pitch_applied": 0.0, "roll_cmd_applied": nominal_roll,
                "pitch_cmd_applied": nominal_pitch, "roll_rate_limited": False,
                "pitch_rate_limited": False, "command_roll_clipped": False,
                "command_pitch_clipped": False, "headroom_roll_limited": False,
                "headroom_pitch_limited": False,
            }
        # One instance is shared by the controller loop for all UAVs.  A
        # non-selected vehicle must not advance or reset the selected
        # vehicle's causal slew state when its callback is visited.
        if not selected_uav:
            return {
                "enabled": False, "scale": self.scale, "axis_mode": self.axis_mode,
                "envelope": 0.0, "delta_roll_requested": 0.0,
                "delta_pitch_requested": 0.0, "delta_roll_applied": 0.0,
                "delta_pitch_applied": 0.0, "roll_cmd_applied": nominal_roll,
                "pitch_cmd_applied": nominal_pitch, "roll_rate_limited": False,
                "pitch_rate_limited": False, "command_roll_clipped": False,
                "command_pitch_clipped": False, "headroom_roll_limited": False,
                "headroom_pitch_limited": False,
            }
        eligible = bool(self.enabled and active and selected_uav and safety_healthy
                        and not failsafe and not approach_abort)
        envelope = raised_cosine_envelope(t, self.schedule) if eligible else 0.0
        requested_roll, requested_pitch = self.raw_signal(t)
        requested_roll *= envelope
        requested_pitch *= envelope
        if self.axis_mode == "pitch_only":
            requested_roll = 0.0
        elif self.axis_mode == "roll_only":
            requested_pitch = 0.0
        requested_roll = clamp(requested_roll, -self.roll_bound, self.roll_bound)
        requested_pitch = clamp(requested_pitch, -self.pitch_bound, self.pitch_bound)
        applied_roll, roll_rate_limited = self._slew(
            requested_roll, self._last_roll_delta, self.roll_rate_limit, dt)
        applied_pitch, pitch_rate_limited = self._slew(
            requested_pitch, self._last_pitch_delta, self.pitch_rate_limit, dt)
        # Preserve a practical headroom margin around the current validated
        # command limits; do not widen the existing aircraft command authority.
        roll_available = max(0.0, current_roll_limit * (1.0 - self.headroom_fraction)
                             - abs(nominal_roll))
        pitch_available = max(0.0, current_pitch_limit * (1.0 - self.headroom_fraction)
                              - abs(nominal_pitch))
        headroom_roll = abs(applied_roll) > roll_available + 1.0e-12
        headroom_pitch = abs(applied_pitch) > pitch_available + 1.0e-12
        applied_roll = clamp(applied_roll, -roll_available, roll_available)
        applied_pitch = clamp(applied_pitch, -pitch_available, pitch_available)
        final_roll = clamp(nominal_roll + applied_roll, -current_roll_limit, current_roll_limit)
        final_pitch = clamp(nominal_pitch + applied_pitch, -current_pitch_limit, current_pitch_limit)
        command_roll_clipped = abs(final_roll - (nominal_roll + applied_roll)) > 1.0e-12
        command_pitch_clipped = abs(final_pitch - (nominal_pitch + applied_pitch)) > 1.0e-12
        # The post-headroom state is the state used for the next causal step.
        self._last_roll_delta = final_roll - nominal_roll
        self._last_pitch_delta = final_pitch - nominal_pitch
        self._last_time = t
        return {
            "enabled": eligible,
            "scale": self.scale,
            "axis_mode": self.axis_mode,
            "envelope": envelope,
            "delta_roll_requested": requested_roll,
            "delta_pitch_requested": requested_pitch,
            "delta_roll_applied": self._last_roll_delta,
            "delta_pitch_applied": self._last_pitch_delta,
            "roll_cmd_applied": final_roll,
            "pitch_cmd_applied": final_pitch,
            "roll_rate_limited": bool(roll_rate_limited),
            "pitch_rate_limited": bool(pitch_rate_limited),
            "command_roll_clipped": bool(command_roll_clipped or headroom_roll),
            "command_pitch_clipped": bool(command_pitch_clipped or headroom_pitch),
            "headroom_roll_limited": bool(headroom_roll),
            "headroom_pitch_limited": bool(headroom_pitch),
        }
