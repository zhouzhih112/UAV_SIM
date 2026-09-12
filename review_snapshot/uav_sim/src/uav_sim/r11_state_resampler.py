#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Causal timestamp-aware state resampling for R11-B.

This module deliberately contains no ROS imports.  It interpolates complete
numeric pose/velocity samples that already share one source timestamp.  The
controller owns the transport, history and message construction; this class
only defines the deterministic sampling rule so it can be unit tested without
starting ROS.

The target is delayed from the newest received source sample by a fixed amount
(``delay_s``).  That makes the operation causal: only samples already received
by the controller can bracket the target.  It is not a moving average, EMA or
notch filter.
"""

from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class TimestampedState:
    stamp: float
    position: tuple
    velocity: tuple
    quaternion: tuple
    seq: int
    receive_time: float


@dataclass(frozen=True)
class ResampledState:
    state: TimestampedState
    target_stamp: float
    alpha: float
    lower_seq: int
    upper_seq: int
    used_interpolation: bool
    clamped_to_history: bool


def _finite_tuple(values, length):
    if len(values) != length:
        raise ValueError("state vector has the wrong length")
    result = tuple(float(value) for value in values)
    if not all(math.isfinite(value) for value in result):
        raise ValueError("state vector contains a non-finite value")
    return result


def _lerp(lower, upper, alpha):
    return tuple(
        float(a) + float(alpha) * (float(b) - float(a))
        for a, b in zip(lower, upper)
    )


def _normalize_quaternion(quaternion):
    norm = math.sqrt(sum(float(value) ** 2 for value in quaternion))
    if norm <= 1.0e-12:
        return (0.0, 0.0, 0.0, 1.0)
    return tuple(float(value) / norm for value in quaternion)


class TimestampAwareStateResampler:
    """Bounded causal history plus first-order time interpolation."""

    def __init__(self, history_size=4, delay_s=0.009):
        if int(history_size) < 2:
            raise ValueError("history_size must be at least two")
        if float(delay_s) < 0.0:
            raise ValueError("delay_s cannot be negative")
        self.history_size = int(history_size)
        self.delay_s = float(delay_s)
        self._history = deque(maxlen=self.history_size)

    @property
    def history(self):
        return tuple(self._history)

    def clear(self):
        self._history.clear()

    def push(self, sample):
        if not isinstance(sample, TimestampedState):
            raise TypeError("sample must be TimestampedState")
        if not math.isfinite(float(sample.stamp)):
            raise ValueError("sample stamp must be finite")
        normalized = TimestampedState(
            stamp=float(sample.stamp),
            position=_finite_tuple(sample.position, 3),
            velocity=_finite_tuple(sample.velocity, 3),
            quaternion=_normalize_quaternion(
                _finite_tuple(sample.quaternion, 4)),
            seq=int(sample.seq),
            receive_time=float(sample.receive_time),
        )
        if self._history and normalized.stamp <= self._history[-1].stamp:
            # Duplicate/late source stamps are not allowed to create a fake
            # high-frequency component.  Replace an exact duplicate; discard
            # an older packet.
            if abs(normalized.stamp - self._history[-1].stamp) <= 1.0e-9:
                self._history[-1] = normalized
            return
        self._history.append(normalized)

    def sample(self):
        if not self._history:
            return None
        newest = self._history[-1]
        target = newest.stamp - self.delay_s
        history = tuple(self._history)
        if len(history) == 1 or target <= history[0].stamp:
            return ResampledState(
                state=history[0], target_stamp=history[0].stamp,
                alpha=0.0, lower_seq=history[0].seq,
                upper_seq=history[0].seq, used_interpolation=False,
                clamped_to_history=True,
            )
        if target >= newest.stamp:
            return ResampledState(
                state=newest, target_stamp=newest.stamp,
                alpha=1.0, lower_seq=newest.seq,
                upper_seq=newest.seq, used_interpolation=False,
                clamped_to_history=True,
            )
        lower = history[-2]
        upper = newest
        for candidate in reversed(history[:-1]):
            if candidate.stamp <= target:
                lower = candidate
                break
        span = upper.stamp - lower.stamp
        alpha = ((target - lower.stamp) / span) if span > 1.0e-12 else 1.0
        alpha = min(1.0, max(0.0, alpha))
        state = TimestampedState(
            stamp=target,
            position=_lerp(lower.position, upper.position, alpha),
            velocity=_lerp(lower.velocity, upper.velocity, alpha),
            quaternion=_normalize_quaternion(
                _lerp(lower.quaternion, upper.quaternion, alpha)),
            # Keep the newest receive time for age/latency accounting.  The
            # state itself remains stamped at the interpolated source time.
            seq=upper.seq,
            receive_time=upper.receive_time,
        )
        return ResampledState(
            state=state, target_stamp=target, alpha=alpha,
            lower_seq=lower.seq, upper_seq=upper.seq,
            used_interpolation=True, clamped_to_history=False,
        )
