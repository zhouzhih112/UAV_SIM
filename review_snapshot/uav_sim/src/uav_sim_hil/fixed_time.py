"""Fixed-time primitives translated directly from the MATLAB baseline."""

import math


def sat(value, lower, upper):
    return max(float(lower), min(float(upper), float(value)))


def sigpow(value, exponent, eps=1.0e-6):
    value = float(value)
    return (abs(value) + float(eps)) ** float(exponent) * (1.0 if value > 0 else -1.0 if value < 0 else 0.0)


def sigpow_vec(values, exponent, eps=1.0e-6):
    return tuple(sigpow(value, exponent, eps) for value in values)


def vecsat(values, limits):
    if isinstance(limits, (int, float)):
        limits = (float(limits),) * len(values)
    return tuple(sat(value, -abs(limit), abs(limit)) for value, limit in zip(values, limits))


def wrap_to_pi(value):
    return (float(value) + math.pi) % (2.0 * math.pi) - math.pi


def update_link_weight(ahat, a_actual, dt, nu=2.5, c1=1.5, c2=1.0):
    """One Euler step of the MATLAB fixed-time link estimator."""
    p = 1.0 + 1.0 / float(nu)
    q = 1.0 - 1.0 / float(nu)
    error = float(ahat) - float(a_actual)
    derivative = -float(c1) * sigpow(error, p) - float(c2) * sigpow(error, q)
    return sat(float(ahat) + float(dt) * derivative, 0.0, 1.0)


def fixed_time_position_velocity(epos, leader_velocity, mu=0.65, nu=1.35,
                                  kp_low=(0.15, 0.15, 0.12),
                                  kp_high=(0.010, 0.010, 0.008)):
    low = sigpow_vec(epos, mu)
    high = sigpow_vec(epos, nu)
    return tuple(
        float(v) + float(klo) * lo + float(khi) * hi
        for v, klo, khi, lo, hi in zip(leader_velocity, kp_low, kp_high, low, high)
    )


def fixed_time_x2_derivative(z2, mu=0.65, nu=1.35,
                             k_low=(0.8, 0.8, 0.8),
                             k_high=(0.15, 0.15, 0.15)):
    low = sigpow_vec(z2, mu)
    high = sigpow_vec(z2, nu)
    return tuple(
        -(float(kl) * lo + float(kh) * hi)
        for kl, kh, lo, hi in zip(k_low, k_high, low, high)
    )
