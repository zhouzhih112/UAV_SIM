"""Causal runtime A0 p/r residual detector.

The detector is intentionally independent of the legacy bounded DOB.  A0
predicts the next body-rate sample from the current FRD state, attitude, and
command.  Detection uses only the p/r residual Mahalanobis statistic; q is
logged neither as a detection input nor as a compensation channel.
"""

import json
import math
import os

import numpy as np


def _finite(value):
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


class A0PRModel:
    """Frozen Phase-3.15B A0 one-step model plus p/r healthy statistics."""

    def __init__(self, model_path, stats_path, covariance_epsilon=1.0e-12):
        self.model_path = os.path.abspath(os.path.expanduser(str(model_path)))
        self.stats_path = os.path.abspath(os.path.expanduser(str(stats_path)))
        raw = np.load(self.model_path, allow_pickle=True)
        self.weights = np.asarray(raw["weights"], dtype=float)
        self.feature_mean = np.asarray(raw["feature_mean"], dtype=float)
        self.feature_std = np.asarray(raw["feature_std"], dtype=float)
        self.feature_std = np.where(np.abs(self.feature_std) < 1.0e-12,
                                    1.0, self.feature_std)
        with open(self.stats_path, encoding="utf-8") as stream:
            stats = json.load(stream)
        residual_mean = np.asarray(stats["mean"], dtype=float)
        covariance = np.asarray(stats["covariance"], dtype=float)
        self.mean_pr = residual_mean[[0, 2]]
        self.covariance_pr = covariance[np.ix_([0, 2], [0, 2])]
        self.sigma_pr = np.sqrt(np.maximum(np.diag(self.covariance_pr), 1.0e-12))
        self.covariance_epsilon = max(float(covariance_epsilon), 0.0)
        self.covariance_reg = self.covariance_pr + (
            self.covariance_epsilon * np.eye(2))
        self._covariance_condition = float(np.linalg.cond(self.covariance_reg))

    def predict(self, p, q, r, roll, pitch, roll_cmd, pitch_cmd):
        features = np.asarray(
            [p, q, r, roll, pitch, roll_cmd, pitch_cmd], dtype=float)
        if features.shape != (7,) or not np.all(np.isfinite(features)):
            return np.full(3, np.nan)
        scaled = (features - self.feature_mean) / self.feature_std
        return np.asarray([1.0, *scaled], dtype=float).dot(self.weights)

    def score(self, residual_pr):
        centered = np.asarray(residual_pr, dtype=float) - self.mean_pr
        if centered.shape != (2,) or not np.all(np.isfinite(centered)):
            return float("nan"), (float("nan"), float("nan")), (
                float("nan"), float("nan"))
        solved = np.linalg.solve(self.covariance_reg, centered)
        score = math.sqrt(max(0.0, float(centered.dot(solved))))
        z = centered / self.sigma_pr
        return score, (float(z[0]), float(z[1])), (
            float(centered[0]), float(centered[1]))


class A0PRResidualDetector:
    """Causal p/r residual detector with a diagnostic-only V1 observer."""

    MODE = "a0_pr_residual"

    def __init__(self, model, threshold, persistence_samples=3,
                 exit_ratio=0.50, v1_gain=0.20):
        self.model = model
        self.threshold = abs(float(threshold))
        self.exit_threshold = self.threshold * max(
            0.0, min(1.0, float(exit_ratio)))
        self.persistence_samples = max(1, int(persistence_samples))
        self.v1_gain = max(0.0, min(1.0, float(v1_gain)))
        self.reset()

    def reset(self):
        self.pending_prediction = None
        self.pending_timestamp = None
        self.v1_dhat = np.zeros(2, dtype=float)
        self.persistence = 0
        self.confirmed = False

    def _empty(self, now_timestamp=float("nan")):
        return {
            "mode": self.MODE, "valid": False,
            "p_hat": float("nan"), "q_hat": float("nan"),
            "r_hat": float("nan"), "e_p": float("nan"),
            "e_q": float("nan"), "e_r": float("nan"),
            "mu_p": float(self.model.mean_pr[0]),
            "mu_r": float(self.model.mean_pr[1]),
            "sigma_p": float(self.model.sigma_pr[0]),
            "sigma_r": float(self.model.sigma_pr[1]),
            "z_p": float("nan"), "z_r": float("nan"),
            "v1_dhat_p": float(self.v1_dhat[0]),
            "v1_dhat_r": float(self.v1_dhat[1]),
            "j_raw": float("nan"), "j_plot": float("nan"),
            "threshold": self.threshold,
            "exit_threshold": self.exit_threshold,
            "above_threshold": False, "persistence": self.persistence,
            "confirmed": self.confirmed, "recovered": False,
            "prediction_timestamp": (float(self.pending_timestamp)
                                      if self.pending_timestamp is not None
                                      else float("nan")),
            "measurement_timestamp": float(now_timestamp),
            "detector_timestamp": float(now_timestamp),
            "covariance_condition": self.model._covariance_condition,
        }

    def step(self, now_timestamp, p, q, r, roll, pitch, roll_cmd,
             pitch_cmd, ready=True):
        """Consume one current sample and return causal diagnostic fields."""
        now_timestamp = float(now_timestamp)
        if not ready:
            self.reset()
            return self._empty(now_timestamp)

        current_prediction = self.model.predict(
            p, q, r, roll, pitch, roll_cmd, pitch_cmd)
        result = self._empty(now_timestamp)
        result["p_hat"] = float(
            self.pending_prediction[0]) if self.pending_prediction is not None else float("nan")
        result["q_hat"] = float(
            self.pending_prediction[1]) if self.pending_prediction is not None else float("nan")
        result["r_hat"] = float(
            self.pending_prediction[2]) if self.pending_prediction is not None else float("nan")
        result["prediction_timestamp"] = (
            float(self.pending_timestamp)
            if self.pending_timestamp is not None else float("nan"))

        actual = np.asarray([p, q, r], dtype=float)
        valid = (self.pending_prediction is not None
                 and np.all(np.isfinite(self.pending_prediction))
                 and np.all(np.isfinite(actual)))
        recovered = False
        if valid:
            residual = actual - self.pending_prediction
            result["e_p"] = float(residual[0])
            result["e_q"] = float(residual[1])
            result["e_r"] = float(residual[2])
            score, z_pr, _centered = self.model.score(residual[[0, 2]])
            result["valid"] = _finite(score)
            result["z_p"], result["z_r"] = z_pr
            result["j_raw"] = score
            result["j_plot"] = min(max(score, 0.0), 10.0) if _finite(score) else float("nan")
            centered = np.asarray([
                residual[0] - self.model.mean_pr[0],
                residual[2] - self.model.mean_pr[1],
            ], dtype=float)
            self.v1_dhat += self.v1_gain * (centered - self.v1_dhat)
            if score >= self.threshold:
                self.persistence += 1
            elif score <= self.exit_threshold:
                self.persistence = max(0, self.persistence - 1)
            was_confirmed = self.confirmed
            if not self.confirmed and self.persistence >= self.persistence_samples:
                self.confirmed = True
            elif (self.confirmed and self.persistence == 0
                  and score <= self.exit_threshold):
                self.confirmed = False
            recovered = bool(was_confirmed and not self.confirmed)
        result["v1_dhat_p"] = float(self.v1_dhat[0])
        result["v1_dhat_r"] = float(self.v1_dhat[1])
        result["above_threshold"] = bool(
            result["valid"] and result["j_raw"] >= self.threshold)
        result["persistence"] = self.persistence
        result["confirmed"] = self.confirmed
        result["recovered"] = recovered
        result["measurement_timestamp"] = now_timestamp
        result["detector_timestamp"] = now_timestamp
        self.pending_prediction = current_prediction
        self.pending_timestamp = now_timestamp
        return result
