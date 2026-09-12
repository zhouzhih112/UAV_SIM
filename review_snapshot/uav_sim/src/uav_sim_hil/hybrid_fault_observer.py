"""Dependency-free hybrid fault-observer building blocks.

This module is deliberately not wired into the flight controller yet.  It
provides the causal fast disturbance path, projected RLS slow path, PE
statistics, and bumpless mode logic needed by the Phase-3.14 calibration
stage.  True fault parameters are never accepted by these APIs.
"""

import math


def clamp(value, lower, upper):
    return max(float(lower), min(float(upper), float(value)))


class FirstOrderGDOB:
    """Bounded discrete observer for an approximately constant disturbance."""

    def __init__(self, alpha=0.2, innovation_limit=1.0,
                 estimate_limit=2.0, rate_limit=None):
        if not 0.0 < float(alpha) <= 1.0:
            raise ValueError("alpha must be in (0, 1]")
        self.alpha = float(alpha)
        self.innovation_limit = abs(float(innovation_limit))
        self.estimate_limit = abs(float(estimate_limit))
        self.rate_limit = (None if rate_limit is None
                           else abs(float(rate_limit)))
        self.estimate = 0.0

    def reset(self, estimate=0.0):
        self.estimate = clamp(estimate, -self.estimate_limit,
                              self.estimate_limit)

    def update(self, measured_disturbance):
        innovation = clamp(float(measured_disturbance) - self.estimate,
                           -self.innovation_limit, self.innovation_limit)
        step = self.alpha * innovation
        if self.rate_limit is not None:
            step = clamp(step, -self.rate_limit, self.rate_limit)
        self.estimate = clamp(self.estimate + step,
                              -self.estimate_limit, self.estimate_limit)
        return self.estimate, innovation


class BoundedRLS:
    """Projected two-parameter RLS for ``effective = rho*u + bias``."""

    def __init__(self, forgetting=0.995, covariance=100.0,
                 rho_bounds=(0.2, 1.0), bias_bound=1.5):
        if not 0.0 < float(forgetting) <= 1.0:
            raise ValueError("forgetting must be in (0, 1]")
        self.forgetting = float(forgetting)
        self.rho_bounds = tuple(float(value) for value in rho_bounds)
        self.bias_bound = abs(float(bias_bound))
        self.theta = [1.0, 0.0]
        self.covariance = [[float(covariance), 0.0],
                           [0.0, float(covariance)]]

    def reset(self):
        self.theta[:] = (1.0, 0.0)
        diagonal = self.covariance[0][0] + self.covariance[1][1]
        self.covariance = [[diagonal / 2.0, 0.0], [0.0, diagonal / 2.0]]

    def update(self, command, effective_measurement, enabled=True):
        u = float(command)
        y = float(effective_measurement)
        phi = (u, 1.0)
        prediction = phi[0] * self.theta[0] + self.theta[1]
        innovation = y - prediction
        if enabled:
            pphi = (
                self.covariance[0][0] * phi[0] + self.covariance[0][1],
                self.covariance[1][0] * phi[0] + self.covariance[1][1],
            )
            denominator = self.forgetting + phi[0] * pphi[0] + pphi[1]
            gain = (pphi[0] / max(denominator, 1.0e-12),
                    pphi[1] / max(denominator, 1.0e-12))
            self.theta[0] = clamp(self.theta[0] + gain[0] * innovation,
                                  self.rho_bounds[0], self.rho_bounds[1])
            self.theta[1] = clamp(self.theta[1] + gain[1] * innovation,
                                  -self.bias_bound, self.bias_bound)
            outer = (
                (gain[0] * phi[0], gain[0]),
                (gain[1] * phi[0], gain[1]),
            )
            updated = [[self.covariance[r][c] -
                        outer[r][0] * self.covariance[0][c] -
                        outer[r][1] * self.covariance[1][c]
                        for c in range(2)] for r in range(2)]
            self.covariance = [[value / self.forgetting for value in row]
                               for row in updated]
        return tuple(self.theta), innovation


class HybridFaultObserver:
    """Fast DOB + slow RLS with detector persistence and confidence logic."""

    HEALTHY = "HEALTHY"
    FAST = "FAST_DOB_COMPENSATION"
    PARAMETER = "PARAMETER_INVERSE_COMPENSATION"

    def __init__(self, alpha=0.2, innovation_limit=1.0,
                 disturbance_limit=2.0, detection_threshold=5.0,
                 persistence_samples=5, rho_bounds=(0.2, 1.0),
                 bias_bound=1.5, blend_samples=25,
                 exit_threshold_ratio=0.5):
        self.fast = FirstOrderGDOB(alpha, innovation_limit,
                                   disturbance_limit)
        self.rls = BoundedRLS(rho_bounds=rho_bounds, bias_bound=bias_bound)
        self.detection_threshold = abs(float(detection_threshold))
        self.exit_threshold = self.detection_threshold * max(
            0.0, min(1.0, float(exit_threshold_ratio)))
        self.persistence_samples = max(1, int(persistence_samples))
        self.blend_samples = max(1, int(blend_samples))
        self.mode = self.HEALTHY
        self.persistence = 0
        self.blend = 0.0
        self.sigma = 1.0

    def reset(self):
        self.fast.reset()
        self.rls.reset()
        self.mode = self.HEALTHY
        self.persistence = 0
        self.blend = 0.0

    def set_nominal_sigma(self, sigma):
        self.sigma = max(abs(float(sigma)), 1.0e-9)

    def update(self, command, effective_measurement, measured_disturbance,
               parameter_confidence=False):
        previous_mode = self.mode
        d_hat, innovation = self.fast.update(measured_disturbance)
        # A persistent fault is represented by a persistent equivalent
        # disturbance.  Innovation alone decays to zero as the DOB tracks a
        # constant fault and would therefore cause a false healthy transition.
        # Keep innovation in the return value for diagnostics, but drive the
        # persistence detector from the filtered disturbance estimate.
        score = abs(d_hat) / self.sigma
        if score >= self.detection_threshold:
            self.persistence += 1
        elif score <= self.exit_threshold:
            self.persistence = max(0, self.persistence - 1)
        detected = self.persistence >= self.persistence_samples
        if detected and self.mode == self.HEALTHY:
            self.mode = self.FAST
            self.blend = 0.0
        elif (self.mode != self.HEALTHY and self.persistence == 0 and
              score <= self.exit_threshold):
            # The DOB estimate has decayed before release, so returning to the
            # nominal command is bumpless to numerical precision.
            self.mode = self.HEALTHY
            self.blend = 0.0
        if self.mode == self.FAST:
            theta, _ = self.rls.update(command, effective_measurement,
                                       enabled=True)
            if parameter_confidence:
                self.mode = self.PARAMETER
                self.blend = 0.0
        else:
            theta, _ = self.rls.update(command, effective_measurement,
                                       enabled=False)
        if self.mode == self.PARAMETER:
            self.blend = min(1.0, self.blend + 1.0 / self.blend_samples)
        rho, bias = theta
        u_fast = float(command) - d_hat
        u_param = ((float(command) - bias) / max(rho, self.rls.rho_bounds[0]))
        compensation = ((1.0 - self.blend) * u_fast + self.blend * u_param
                        if self.mode == self.PARAMETER else u_fast
                        if self.mode == self.FAST else float(command))
        return {
            "d_hat": d_hat, "innovation": innovation, "score": score,
            "detected": self.mode != self.HEALTHY, "mode": self.mode, "rho_hat": rho,
            "bias_hat": bias, "blend": self.blend,
            "persistence": self.persistence,
            "detection_threshold": self.detection_threshold,
            "exit_threshold": self.exit_threshold,
            "sigma": self.sigma,
            "recovered": previous_mode != self.HEALTHY and self.mode == self.HEALTHY,
            "compensation": compensation,
        }


def pe_statistics(commands):
    """Return sliding-independent PE eigenvalue and condition number."""
    gram = [[0.0, 0.0], [0.0, 0.0]]
    for value in commands:
        phi = (float(value), 1.0)
        for row in range(2):
            for column in range(2):
                gram[row][column] += phi[row] * phi[column]
    trace = gram[0][0] + gram[1][1]
    determinant = gram[0][0] * gram[1][1] - gram[0][1] * gram[1][0]
    discriminant = max(0.0, trace * trace - 4.0 * determinant)
    eigenvalues = ((trace - math.sqrt(discriminant)) / 2.0,
                   (trace + math.sqrt(discriminant)) / 2.0)
    return {"gram": gram, "lambda_min": eigenvalues[0],
            "condition_number": (eigenvalues[1] / max(eigenvalues[0], 1e-12)),
            "confidence": ("HIGH" if eigenvalues[0] > 1.0 and
                           eigenvalues[1] / max(eigenvalues[0], 1e-12) < 1e4
                           else "LOW")}
