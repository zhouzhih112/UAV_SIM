"""Causal multi-stream timestamp synchronizer used by the R12 controller path."""

from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class CoherentGroup:
    seq: int
    generated_time: float
    t_sync: float
    snapshots: tuple
    pre_sync_skew: float
    post_sync_skew: float
    alphas: tuple


def slerp_quaternion(left, right, alpha):
    """Shortest-arc unit-quaternion interpolation in ``(x, y, z, w)`` order."""
    q0 = [float(value) for value in left]
    q1 = [float(value) for value in right]
    n0 = math.sqrt(sum(value * value for value in q0))
    n1 = math.sqrt(sum(value * value for value in q1))
    if n0 <= 0.0 or n1 <= 0.0:
        raise ValueError("quaternion norm must be positive")
    q0 = [value / n0 for value in q0]
    q1 = [value / n1 for value in q1]
    dot = sum(a * b for a, b in zip(q0, q1))
    if dot < 0.0:
        q1 = [-value for value in q1]
        dot = -dot
    dot = min(1.0, max(-1.0, dot))
    if dot > 0.9995:
        result = [a + float(alpha) * (b - a) for a, b in zip(q0, q1)]
        norm = math.sqrt(sum(value * value for value in result))
        return tuple(value / norm for value in result)
    angle = math.acos(dot)
    sin_angle = math.sin(angle)
    left_weight = math.sin((1.0 - float(alpha)) * angle) / sin_angle
    right_weight = math.sin(float(alpha) * angle) / sin_angle
    return tuple(left_weight * a + right_weight * b
                 for a, b in zip(q0, q1))


class CoherentStateSynchronizer:
    """Create at most one causal coherent group for each increasing ``t_sync``.

    The caller owns synchronization around :meth:`push`; this class performs
    no waiting and no background work.  ``interpolate`` receives the two
    bracketing snapshots, the interpolation fraction and ``t_sync``.
    """

    def __init__(self, stream_count, history_size, max_wait, max_bracket,
                 stamp_getter, interpolate):
        if int(stream_count) < 1:
            raise ValueError("stream_count must be positive")
        if int(history_size) < 2:
            raise ValueError("history_size must be at least two")
        self.histories = [deque(maxlen=int(history_size))
                          for _ in range(int(stream_count))]
        self.max_wait = float(max_wait)
        self.max_bracket = float(max_bracket)
        self.stamp_getter = stamp_getter
        self.interpolate = interpolate
        self.last_generated_t_sync = None
        self.group_seq = 0

    def clear(self):
        for history in self.histories:
            history.clear()
        self.last_generated_t_sync = None
        self.group_seq = 0

    def push(self, stream_index, snapshot, generated_time):
        index = int(stream_index)
        stamp = float(self.stamp_getter(snapshot))
        if not math.isfinite(stamp):
            return None
        history = self.histories[index]
        if history and stamp <= float(self.stamp_getter(history[-1])):
            if stamp == float(self.stamp_getter(history[-1])):
                history[-1] = snapshot
            return None
        history.append(snapshot)
        if any(not values for values in self.histories):
            return None

        latest = [float(self.stamp_getter(values[-1]))
                  for values in self.histories]
        t_sync = min(latest)
        if (self.last_generated_t_sync is not None
                and t_sync <= self.last_generated_t_sync + 1.0e-12):
            return None
        if (self.max_wait >= 0.0
                and float(generated_time) - t_sync > self.max_wait):
            return None

        coherent = []
        alphas = []
        for values in self.histories:
            exact = None
            before = None
            after = None
            for candidate in values:
                candidate_stamp = float(self.stamp_getter(candidate))
                if abs(candidate_stamp - t_sync) <= 1.0e-12:
                    exact = candidate
                    break
                if candidate_stamp < t_sync:
                    before = candidate
                elif candidate_stamp > t_sync:
                    after = candidate
                    break
            if exact is not None:
                coherent.append(exact)
                alphas.append(0.0)
                continue
            if before is None or after is None:
                return None
            left_stamp = float(self.stamp_getter(before))
            right_stamp = float(self.stamp_getter(after))
            width = right_stamp - left_stamp
            if width <= 0.0 or width > self.max_bracket:
                return None
            alpha = (t_sync - left_stamp) / width
            coherent.append(self.interpolate(before, after, alpha, t_sync))
            alphas.append(alpha)

        post_stamps = [float(self.stamp_getter(value)) for value in coherent]
        self.group_seq += 1
        self.last_generated_t_sync = t_sync
        return CoherentGroup(
            seq=self.group_seq,
            generated_time=float(generated_time),
            t_sync=t_sync,
            snapshots=tuple(coherent),
            pre_sync_skew=max(latest) - min(latest),
            post_sync_skew=max(post_stamps) - min(post_stamps),
            alphas=tuple(alphas),
        )
