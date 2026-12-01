"""Replay and online X2 derivative modes."""

from collections import deque

from .fixed_time import wrap_to_pi


def _movmean(values, window):
    half = int(window) // 2
    result = []
    for index in range(len(values)):
        lo = max(0, index - half)
        hi = min(len(values), index + half + 1)
        result.append(sum(values[lo:hi]) / float(hi - lo))
    return result


def replay_derivative(values, dt, window=11, angular=False):
    """Replicate MATLAB ``movmean -> gradient -> movmean`` for replay parity."""
    values = [float(value) for value in values]
    if angular and values:
        # Match MATLAB's angle-log preparation: unwrap before smoothing and
        # differentiation.  The derivative itself is not wrapped.
        unwrapped = [values[0]]
        for value in values[1:]:
            delta = wrap_to_pi(value - unwrapped[-1])
            unwrapped.append(unwrapped[-1] + delta)
        values = unwrapped
    if len(values) < 3:
        return [0.0] * len(values)
    smoothed = _movmean(values, window)
    gradient = [0.0] * len(values)
    gradient[0] = (smoothed[1] - smoothed[0]) / float(dt)
    gradient[-1] = (smoothed[-1] - smoothed[-2]) / float(dt)
    for index in range(1, len(values) - 1):
        gradient[index] = (smoothed[index + 1] - smoothed[index - 1]) / (2.0 * float(dt))
    return _movmean(gradient, window)


class OnlineCausalDerivative:
    def __init__(self, filter_alpha=0.85):
        self.previous = None
        self.previous_time = None
        self.filtered = (0.0, 0.0, 0.0)
        self.alpha = float(filter_alpha)

    def update(self, x2, actual_dt):
        x2 = tuple(float(value) for value in x2)
        if len(x2) != 3 or actual_dt <= 0.0 or self.previous is None:
            self.previous = x2
            self.filtered = (0.0, 0.0, 0.0)
            return self.filtered
        raw = (
            (x2[0] - self.previous[0]) / actual_dt,
            wrap_to_pi(x2[1] - self.previous[1]) / actual_dt,
            wrap_to_pi(x2[2] - self.previous[2]) / actual_dt,
        )
        self.filtered = tuple(
            self.alpha * old + (1.0 - self.alpha) * new
            for old, new in zip(self.filtered, raw)
        )
        self.previous = x2
        return self.filtered
