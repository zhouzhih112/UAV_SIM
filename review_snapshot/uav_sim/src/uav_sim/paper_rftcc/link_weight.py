"""Fixed-time communication-link estimator from paper Eq. (19)."""

import math


DEFAULT_P = 1.4
DEFAULT_Q = 0.6
DEFAULT_C1 = 0.6
DEFAULT_C2 = 0.4
DEFAULT_NU = 2.5


def sigpow(value, exponent):
    value = float(value)
    exponent = float(exponent)
    if not math.isfinite(value) or not math.isfinite(exponent):
        raise ValueError("sigpow inputs must be finite")
    if exponent <= 0.0:
        raise ValueError("sigpow exponent must be positive")
    if value == 0.0:
        return 0.0
    return math.copysign(abs(value) ** exponent, value)


def fixed_time_bound(c1=DEFAULT_C1, c2=DEFAULT_C2, nu=DEFAULT_NU):
    """Return paper Eq. (20): pi*nu/(2*sqrt(c1*c2))."""
    c1, c2, nu = float(c1), float(c2), float(nu)
    if c1 <= 0.0 or c2 <= 0.0 or nu <= 1.0:
        raise ValueError("c1/c2 must be positive and nu must exceed one")
    return math.pi * nu / (2.0 * math.sqrt(c1 * c2))


def update_fixed_time_link_weight(
    ahat,
    actual_a,
    dt,
    c1=DEFAULT_C1,
    c2=DEFAULT_C2,
    p=DEFAULT_P,
    q=DEFAULT_Q,
):
    """Advance Eq. (19) by one explicit-Euler step.

    A target-crossing guard lands exactly on the binary physical link value.
    This is a numerical zero-crossing treatment for the non-Lipschitz q term,
    not an empirical low-pass filter.  No stale-age exponential is applied.
    """
    ahat = float(ahat)
    actual_a = float(actual_a)
    dt = float(dt)
    c1, c2, p, q = map(float, (c1, c2, p, q))
    if not all(math.isfinite(value) for value in (
        ahat, actual_a, dt, c1, c2, p, q
    )):
        raise ValueError("link estimator inputs must be finite")
    if actual_a not in (0.0, 1.0):
        raise ValueError("actual_a must be binary")
    if dt <= 0.0 or c1 <= 0.0 or c2 <= 0.0:
        raise ValueError("dt, c1 and c2 must be positive")
    if p <= 1.0 or not 0.0 < q < 1.0:
        raise ValueError("fixed-time exponents require p>1 and 0<q<1")

    error = ahat - actual_a
    ahat_dot = -c1 * sigpow(error, p) - c2 * sigpow(error, q)
    raw_next = ahat + dt * ahat_dot
    if error == 0.0 or (raw_next - actual_a) * error <= 0.0:
        return actual_a, ahat_dot
    return raw_next, ahat_dot


class PaperLinkWeightEstimator:
    """State holder for one nominal directed communication edge."""

    def __init__(self, initial=0.0, **parameters):
        self.ahat = float(initial)
        self.parameters = dict(parameters)
        self.ahat_dot = 0.0

    def update(self, actual_a, dt):
        self.ahat, self.ahat_dot = update_fixed_time_link_weight(
            self.ahat, actual_a, dt, **self.parameters
        )
        return self.ahat, self.ahat_dot
