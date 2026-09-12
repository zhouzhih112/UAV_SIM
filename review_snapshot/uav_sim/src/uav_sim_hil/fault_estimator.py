"""Effective-channel adaptive gain/bias estimator."""

from .fixed_time import sat


def fault_estimator_step(lambda_hat, bias_hat, Ud, x2dot_meas,
                         a_nom, b_nom, dt,
                         lambda_bounds=(0.2, 1.15),
                         bias_limit=(50.0, 1.5, 1.5),
                         gamma_lambda=(0.15, 0.12, 0.12),
                         gamma_bias=(0.08, 0.06, 0.06)):
    ueff = []
    for measured, a, b in zip(x2dot_meas, a_nom, b_nom):
        denominator = float(b)
        if abs(denominator) < 1.0e-4:
            denominator = 1.0e-4 if denominator >= 0.0 else -1.0e-4
        ueff.append((float(measured) - float(a)) / denominator)
    residual = [
        effective - (float(lam) * float(u) + float(bias))
        for effective, lam, u, bias in zip(ueff, lambda_hat, Ud, bias_hat)
    ]
    next_lambda = [
        sat(float(lam) + float(dt) * float(gamma) * float(u) * float(err),
            lambda_bounds[0], lambda_bounds[1])
        for lam, gamma, u, err in zip(lambda_hat, gamma_lambda, Ud, residual)
    ]
    next_bias = [
        sat(float(bias) + float(dt) * float(gamma) * float(err), -limit, limit)
        for bias, gamma, err, limit in zip(bias_hat, gamma_bias, residual, bias_limit)
    ]
    return tuple(next_lambda), tuple(next_bias), tuple(ueff), tuple(residual)
