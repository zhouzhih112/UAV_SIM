"""Pure Python implementation of the corrected MATLAB DT-LSTM control law.

There is intentionally no ``rospy`` import here.  This class is one UAV's
stateful controller and can be exercised with recorded arrays before a ROS
adapter is written.
"""

import math

from .digital_twin import BoundedLinkDigitalTwin, RESYNC
from .fault_estimator import fault_estimator_step
from .fixed_time import (
    fixed_time_position_velocity,
    fixed_time_x2_derivative,
    update_link_weight,
    wrap_to_pi,
)
from .lstm_residual import LSTMResidual
from .position_to_x2 import VECTOR_NORM, position_to_x2
from .reference_types import (
    FORMATION_OFFSETS,
    INCOMING_SOURCES,
    LEADER_PINNED,
)


FORMATION_GENERATED = "formation_generated"
REFERENCE_ONLY_DIAGNOSTIC = "reference_only_diagnostic"


def _tuple3(values, name):
    values = tuple(float(value) for value in values)
    if len(values) != 3:
        raise ValueError("%s must contain three values" % name)
    return values


def _state12(state):
    if isinstance(state, dict):
        names = ("x", "y", "h", "V", "chi", "gamma",
                 "mu", "alpha", "beta", "p", "q", "r")
        missing = [name for name in names if name not in state]
        if missing:
            raise ValueError("own_state missing: %s" % ", ".join(missing))
        return tuple(float(state[name]) for name in names)
    values = tuple(float(value) for value in state)
    if len(values) != 12:
        raise ValueError("own_state must contain the 12 MATLAB state values")
    return values


def _state6(state):
    if isinstance(state, dict):
        names = ("x", "y", "h", "V", "chi", "gamma")
        return tuple(float(state[name]) for name in names)
    values = tuple(float(value) for value in state)
    if len(values) == 12:
        return values[:6]
    if len(values) != 6:
        raise ValueError("neighbor state must contain six or twelve values")
    return values


def _leader6(reference):
    if isinstance(reference, dict):
        names = ("x", "y", "h", "V", "chi", "gamma")
        return tuple(float(reference[name]) for name in names)
    values = tuple(float(value) for value in reference)
    if len(values) != 6:
        raise ValueError("leader_reference must contain [x,y,h,V,chi,gamma]")
    return values


def _lookup_status(status, source):
    if isinstance(status, dict):
        return bool(status.get(source, status.get(source + 1, False)))
    if isinstance(status, (tuple, list)):
        if source < len(status):
            return bool(status[source])
    return False


def _limit_x2_rate(previous, current, limits, dt):
    if previous is None:
        return tuple(current)
    result = []
    for index, (old, new, limit) in enumerate(zip(previous, current, limits)):
        delta = (wrap_to_pi(new - old) if index in (1, 2) else new - old)
        maximum = abs(float(limit)) * float(dt)
        delta = max(-maximum, min(maximum, delta))
        value = old + delta
        result.append(wrap_to_pi(value) if index in (1, 2) else value)
    return tuple(result)


class ControllerParameters:
    """Numerical parameters loaded from the MATLAB candidate export."""

    def __init__(self, values=None):
        values = dict(values or {})
        self.nu_link = float(values.get("nu_link", 2.5))
        self.c_link1 = float(values.get("c_link1", 1.5))
        self.c_link2 = float(values.get("c_link2", 1.0))
        self.ksync_pos = float(values.get("Ksync_pos", 4.0))
        self.ksync_x2 = float(values.get("Ksync_x2", 3.0))
        self.mu1 = float(values.get("mu1", 0.65))
        self.nu1 = float(values.get("nu1", 1.35))
        self.kp_low = _tuple3(values.get("kp_low", (0.15, 0.15, 0.12)), "kp_low")
        self.kp_high = _tuple3(values.get("kp_high", (0.010, 0.010, 0.008)), "kp_high")
        self.mu2 = float(values.get("mu2", 0.65))
        self.nu2 = float(values.get("nu2", 1.35))
        self.kx2_low = _tuple3(values.get("kx2_low", (0.8, 0.8, 0.8)), "kx2_low")
        self.kx2_high = _tuple3(values.get("kx2_high", (0.15, 0.15, 0.15)), "kx2_high")
        self.position_to_x2_mode = str(
            values.get("position_to_x2_mode", VECTOR_NORM)
        ).strip().lower()
        self.speed_command_mode = str(
            values.get("speed_command_mode", FORMATION_GENERATED)
        ).strip().lower()
        if self.speed_command_mode not in (
                FORMATION_GENERATED, REFERENCE_ONLY_DIAGNOSTIC):
            raise ValueError("unsupported speed_command_mode: %s" % self.speed_command_mode)
        self.speed_bounds = tuple(float(value) for value in values.get(
            "fixed_wing_speed_bounds", (14.0, 27.0)
        ))
        self.max_along_speed_correction = values.get(
            "max_along_speed_correction", None
        )
        # Effective lateral channel psi3 = alpha*cos(mu) is the longitudinal
        # component of (alpha, mu).  For normal fixed-wing flight alpha > 0
        # and |mu| < 90 deg, so psi3 must stay strictly positive.  An
        # unconstrained gamma-channel inversion can push it negative, which
        # makes atan2(psi2, psi3) jump quadrant and reverses the mapped PX4
        # roll -> positive heading feedback.  Keep a small positive floor.
        self.min_effective_psi3 = float(values.get("min_effective_psi3", 1.0e-3))
        self.lambda_bounds = tuple(float(value) for value in values.get("lambda_bounds", (0.2, 1.15)))
        self.bias_limit = _tuple3(values.get("bias_limit", (50.0, 1.5, 1.5)), "bias_limit")
        self.gamma_lambda = _tuple3(values.get("Gamma_lambda", (0.15, 0.12, 0.12)), "Gamma_lambda")
        self.gamma_bias = _tuple3(values.get("Gamma_bias", (0.08, 0.06, 0.06)), "Gamma_bias")
        self.leader_prediction_horizon = float(values.get("leader_prediction_horizon", 10.0))
        self.leader_derivative_decay_tau = float(values.get("leader_derivative_decay_tau", 8.0))
        self.leader_confidence_tau = float(values.get("leader_confidence_tau", 10.0))
        self.leader_confidence_min = float(values.get("leader_confidence_min", 0.3))
        self.leader_resync_duration = float(values.get("leader_resync_duration", 1.5))
        self.neighbor_resync_duration = float(values.get("neighbor_resync_duration", 0.75))
        self.derivative_filter = float(values.get("dt_derivative_filter", 0.8))
        self.leader_confidence_enabled = bool(values.get("leader_confidence_enabled", True))
        self.leader_freeze_after_horizon = bool(values.get("leader_freeze_after_horizon", False))
        self.x2_des_rate_limits = _tuple3(
            values.get("x2_des_recovery_rate_limits", (1.20, 0.035, 0.009)),
            "x2_des_recovery_rate_limits")
        self.a_nom = tuple(tuple(float(value) for value in row)
                           for row in values.get("a_nom", ((0.0,) * 3,) * 4))
        self.b_nom = tuple(tuple(float(value) for value in row)
                           for row in values.get("b_nom", ((1.0,) * 3,) * 4))
        if len(self.lambda_bounds) != 2:
            raise ValueError("lambda_bounds must contain [lower, upper]")
        if len(self.a_nom) != 4 or any(len(row) != 3 for row in self.a_nom):
            raise ValueError("a_nom must be a 4x3 array")
        if len(self.b_nom) != 4 or any(len(row) != 3 for row in self.b_nom):
            raise ValueError("b_nom must be a 4x3 array")
        calibration_valid = values.get("calibration_valid", None)
        if hasattr(calibration_valid, "tolist"):
            calibration_valid = calibration_valid.tolist()
        self.calibration_valid = calibration_valid
        self.parameter_source = str(values.get("parameter_source", "unknown"))
        self.lstm = dict(values)

    @classmethod
    def from_matlab_file(cls, path):
        """Load ``controller_params_candidate.mat`` without random defaults.

        The corrected MATLAB exporter does not save ``Wout`` because its
        initial value is exactly zero.  A missing ``Wout`` is therefore
        reconstructed as a deterministic zero matrix; every recurrent gate
        weight remains mandatory.
        """
        try:
            from scipy.io import loadmat
        except ImportError as exc:  # pragma: no cover - environment-specific
            raise RuntimeError("scipy is required to load MATLAB parameters") from exc
        raw = loadmat(path, squeeze_me=True, struct_as_record=False)
        values = {key: value for key, value in raw.items() if not key.startswith("__")}

        def scalar(name, default=None):
            value = values.get(name, default)
            if value is None:
                return None
            return float(value)

        def vector(name, default):
            value = values.get(name, default)
            if hasattr(value, "reshape"):
                value = value.reshape(-1).tolist()
            return tuple(float(item) for item in value)

        def matrix(name, required=True):
            value = values.get(name)
            if value is None:
                if required:
                    raise ValueError("MATLAB parameter %s is missing" % name)
                return None
            if hasattr(value, "tolist"):
                value = value.tolist()
            return [[float(item) for item in row] for row in value]

        required = ("Wf", "bf", "Wi", "bi", "Wc", "bc", "Wo", "bo")
        for name in required:
            if name not in values:
                raise ValueError("MATLAB parameter %s is missing" % name)
        params = {
            "Wf": matrix("Wf"), "bf": vector("bf", ()),
            "Wi": matrix("Wi"), "bi": vector("bi", ()),
            "Wc": matrix("Wc"), "bc": vector("bc", ()),
            "Wo": matrix("Wo"), "bo": vector("bo", ()),
            "Wout": matrix("Wout", required=False),
            "etaW": scalar("etaW", 0.20),
            "sigmaW": scalar("sigmaW", 0.010),
            "lstm_limit": vector("lstm_limit", (4.0, 0.4, 0.4)),
            "nu_link": scalar("nu_link", 2.5),
            "c_link1": scalar("c_link1", 1.5),
            "c_link2": scalar("c_link2", 1.0),
            "Ksync_pos": scalar("Ksync_pos", 4.0),
            "Ksync_x2": scalar("Ksync_x2", 3.0),
            "mu1": scalar("mu1", 0.65), "nu1": scalar("nu1", 1.35),
            "kp_low": vector("kp_low", (0.15, 0.15, 0.12)),
            "kp_high": vector("kp_high", (0.010, 0.010, 0.008)),
            "mu2": scalar("mu2", 0.65), "nu2": scalar("nu2", 1.35),
            "kx2_low": vector("kx2_low", (0.8, 0.8, 0.8)),
            "kx2_high": vector("kx2_high", (0.15, 0.15, 0.15)),
            "lambda_bounds": vector("lambda_bounds", (0.2, 1.15)),
            "bias_limit": vector("bias_limit", (50.0, 1.5, 1.5)),
            "Gamma_lambda": vector("Gamma_lambda", (0.15, 0.12, 0.12)),
            "Gamma_bias": vector("Gamma_bias", (0.08, 0.06, 0.06)),
            "a_nom": matrix("a_nom", required=False),
            "b_nom": matrix("b_nom", required=False),
            "calibration_valid": values.get("calibration_valid", None),
        }
        hidden = len(params["bf"])
        if params["Wout"] is None:
            params["Wout"] = [[0.0] * hidden for _ in range(3)]
        if params["a_nom"] is None:
            params["a_nom"] = ((0.0,) * 3,) * 4
        if params["b_nom"] is None:
            params["b_nom"] = ((1.0,) * 3,) * 4
        # Candidate files contain calibration matrices; validity is explicit
        # only when every fitted channel was marked valid by MATLAB.
        if params["calibration_valid"] is None:
            params["calibration_valid"] = True
        params["parameter_source"] = "matlab_export"
        return cls(params)

    @classmethod
    def temporary_python(cls, values=None):
        """Build deterministic non-MATLAB weights for SIL shadow testing.

        This mode intentionally uses zero gate/output weights.  It keeps the
        residual path numerically safe while the real MATLAB export is not
        available; callers must report the resulting parity as pending.
        """
        values = dict(values or {})
        hidden = int(values.get("lstm_hidden_size", 14))
        if hidden <= 0:
            raise ValueError("lstm_hidden_size must be positive")
        zero_matrix = [[0.0] * (18 + hidden) for _ in range(hidden)]
        values.update({
            "Wf": zero_matrix, "bf": [0.0] * hidden,
            "Wi": zero_matrix, "bi": [0.0] * hidden,
            "Wc": zero_matrix, "bc": [0.0] * hidden,
            "Wo": zero_matrix, "bo": [0.0] * hidden,
            "Wout": [[0.0] * hidden for _ in range(3)],
            # Without exported a_nom/b_nom the estimator residual has no
            # physical calibration.  Updating lambda/bias in that condition
            # creates a false fault estimate even in an exact nominal replay.
            # Keep the estimator identity in temporary mode; MATLAB export
            # restores the source gains together with its identified model.
            "Gamma_lambda": (0.0, 0.0, 0.0),
            "Gamma_bias": (0.0, 0.0, 0.0),
            "calibration_valid": True,
            "parameter_source": "temporary_python",
        })
        result = cls(values)
        result.parameter_source = "temporary_python"
        return result

    @classmethod
    def debug_zero_weights(cls):
        """Explicit test-only weights; never used as validated calibration."""
        hidden = 14
        zero_matrix = [[0.0] * (18 + hidden) for _ in range(hidden)]
        return cls({
            "Wf": zero_matrix, "bf": [0.0] * hidden,
            "Wi": zero_matrix, "bi": [0.0] * hidden,
            "Wc": zero_matrix, "bc": [0.0] * hidden,
            "Wo": zero_matrix, "bo": [0.0] * hidden,
            "Wout": [[0.0] * hidden for _ in range(3)],
            "calibration_valid": False,
            "parameter_source": "debug",
        })


class DTControllerCore:
    """One independent UAV instance of the corrected replay control law."""

    def __init__(self, uav_id, controller_parameters, D_i=None,
                 incoming_sources=None, leader_pinned=None,
                 formation_offsets=None):
        self.uav_id = int(uav_id)
        if self.uav_id not in range(4):
            raise ValueError("uav_id must be in [0,3]")
        self.parameters = (controller_parameters if isinstance(controller_parameters, ControllerParameters)
                           else ControllerParameters(controller_parameters))
        offsets = formation_offsets if formation_offsets is not None else FORMATION_OFFSETS
        if len(offsets) != 4 or any(len(offset) != 3 for offset in offsets):
            raise ValueError("formation_offsets must be a 4x3 array")
        self.formation_offsets = tuple(
            tuple(float(value) for value in offset) for offset in offsets
        )
        self.D = tuple(
            D_i if D_i is not None else self.formation_offsets[self.uav_id]
        )
        self.incoming_sources = tuple(incoming_sources if incoming_sources is not None
                                      else INCOMING_SOURCES[self.uav_id])
        self.leader_pinned = (LEADER_PINNED[self.uav_id] if leader_pinned is None
                              else bool(leader_pinned))
        self.ahat = {}
        self.neighbor_dt = {}
        self.neighbor_trackers = {}
        self.leader_dt = None
        self.leader_tracker = None
        self.lstm = LSTMResidual(self.parameters.lstm)
        self.lambda_hat = (1.0, 1.0, 1.0)
        self.bias_hat = (0.0, 0.0, 0.0)
        self.previous_replay_x2dot = None
        self.previous_leader_x2 = None
        self.previous_desired_x2 = None
        self.initialized = False

    def _calibration_valid(self):
        value = self.parameters.calibration_valid
        if value is None:
            return False
        if isinstance(value, bool):
            return value
        return all(bool(item) for row in value for item in (row if isinstance(row, (tuple, list)) else (row,)))

    def step(self, own_state, leader_reference, neighbor_states,
             physical_link_status, leader_link_status, fault_flag, dos_flag,
             replay_x2dot, replay_control, dt,
             neighbor_x2dot=None, neighbor_lstm_residual=None,
             reference_speed_derivative=0.0,
             enable_speed_reference_derivative=False):
        """Execute one deterministic replay step and return diagnostics.

        ``neighbor_x2dot`` and ``neighbor_lstm_residual`` are optional parity
        inputs.  The MATLAB replay computes all four streams centrally; a
        later online adapter will replace these with packet fields or local
        causal estimates.
        """
        if float(dt) <= 0.0:
            raise ValueError("dt must be positive")
        own = _state12(own_state)
        leader = _leader6(leader_reference)
        own_position = own[0:3]
        own_x2 = own[3:6]
        replay_x2dot = _tuple3(replay_x2dot, "replay_x2dot")
        replay_control = _tuple3(replay_control, "replay_effective_control")
        neighbor_x2dot = neighbor_x2dot or {}
        neighbor_lstm_residual = neighbor_lstm_residual or {}

        # 1-2. Read the current link estimate.  MATLAB stores the Euler update
        # in k+1, so the current sample is used by control and advanced only
        # after the command has been formed below.
        for source in self.incoming_sources:
            actual = 1.0 if _lookup_status(physical_link_status, source) else 0.0
            if source not in self.ahat:
                self.ahat[source] = actual
        comm_quality = sum(_lookup_status(physical_link_status, source)
                           for source in self.incoming_sources) / float(len(self.incoming_sources))

        # 3. The pinned Leader is consumed through a causal packet boundary.
        # During DoS the current ``leader`` argument is deliberately ignored
        # by BoundedLinkDigitalTwin; only its cached state/rate can propagate.
        leader_available = bool(leader_link_status) if self.leader_pinned else False
        leader_info = None
        if self.leader_pinned:
            if self.leader_tracker is None:
                self.leader_tracker = BoundedLinkDigitalTwin(
                    prediction_horizon=self.parameters.leader_prediction_horizon,
                    derivative_decay_tau=self.parameters.leader_derivative_decay_tau,
                    confidence_tau=self.parameters.leader_confidence_tau,
                    confidence_min=self.parameters.leader_confidence_min,
                    resync_duration=self.parameters.leader_resync_duration,
                    ksync_pos=self.parameters.ksync_pos,
                    ksync_x2=self.parameters.ksync_x2,
                    derivative_filter=self.parameters.derivative_filter,
                    confidence_enabled=self.parameters.leader_confidence_enabled,
                    freeze_after_horizon=self.parameters.leader_freeze_after_horizon,
                )
            leader_info = self.leader_tracker.update(
                leader, leader_available, dt, received_rate=None)
            leader_used = leader_info["state"]
            self.leader_dt = leader_used
        else:
            leader_used = leader

        # 4. Own LSTM stream uses the reconstructed Leader, never a future
        # Excel Leader sample while a pinned Leader link is unavailable.
        ep_ref = tuple(
            leader_used[index] + self.D[index] - own_position[index]
            for index in range(3))
        lstm_features = own_x2 + own[6:9] + own[9:12] + replay_control + ep_ref + (
            float(fault_flag), float(dos_flag), float(comm_quality))
        target = replay_x2dot if self.previous_replay_x2dot is None else tuple(
            current - previous for current, previous in zip(replay_x2dot, self.previous_replay_x2dot))
        lstm_residual = self.lstm.step(lstm_features, target, dt)
        self.previous_replay_x2dot = replay_x2dot

        # 5. Incoming DTs use only nominal incoming sources. Current neighbor
        # state/rate packets are ignored by each tracker while its edge is down.
        reconstructed_neighbors = {}
        neighbor_dt_current = {}
        neighbor_diagnostics = {}
        for source in self.incoming_sources:
            if source not in neighbor_states:
                raise ValueError("missing nominal incoming neighbor UAV%d" % (source + 1))
            current_neighbor = _state6(neighbor_states[source])
            # Only override the reconstructed derivative when a genuine
            # neighbor derivative measurement was supplied.  Passing a zero
            # tuple otherwise suppresses the twin's own causal differentiation
            # and makes a turning neighbor look stationary.
            if source in neighbor_x2dot:
                base_rate = tuple(float(v) for v in neighbor_x2dot[source])
                res_rate = tuple(float(v) for v in neighbor_lstm_residual.get(
                    source, (0.0, 0.0, 0.0)))
                rate = tuple(a + b for a, b in zip(base_rate, res_rate))
            else:
                rate = None
            link_ok = _lookup_status(physical_link_status, source)
            if source not in self.neighbor_trackers:
                self.neighbor_trackers[source] = BoundedLinkDigitalTwin(
                    prediction_horizon=self.parameters.leader_prediction_horizon,
                    derivative_decay_tau=self.parameters.leader_derivative_decay_tau,
                    confidence_tau=self.parameters.leader_confidence_tau,
                    confidence_min=self.parameters.leader_confidence_min,
                    resync_duration=self.parameters.neighbor_resync_duration,
                    ksync_pos=self.parameters.ksync_pos,
                    ksync_x2=self.parameters.ksync_x2,
                    derivative_filter=self.parameters.derivative_filter,
                    confidence_enabled=False,
                )
            info = self.neighbor_trackers[source].update(
                current_neighbor, link_ok, dt, received_rate=rate)
            neighbor_diagnostics[source] = info
            neighbor_dt_current[source] = info["state"]
            reconstructed_neighbors[source] = info["state"]
            self.neighbor_dt[source] = info["state"]

        # 7-10. Distributed graph error and fixed-time position layer.
        eg_neighbor = [0.0, 0.0, 0.0]
        eg_leader = [0.0, 0.0, 0.0]
        denominator = 0.0
        for source in self.incoming_sources:
            weight = self.ahat[source]
            neighbor_position = reconstructed_neighbors[source][0:3]
            neighbor_offset = self.formation_offsets[source]
            for axis in range(3):
                eg_neighbor[axis] += weight * (
                    (own_position[axis] - self.D[axis])
                    - (neighbor_position[axis] - neighbor_offset[axis]))
            denominator += weight
        leader_confidence = 0.0
        if self.leader_pinned:
            for axis in range(3):
                eg_leader[axis] = (
                    (own_position[axis] - self.D[axis]) - leader_used[axis])
            leader_confidence = float(leader_info["confidence"])
            denominator += leader_confidence
        graph_error = tuple(
            neighbor + leader_confidence * leader_error
            for neighbor, leader_error in zip(eg_neighbor, eg_leader))
        epos = tuple(-value / max(denominator, 1.0e-6) for value in graph_error)

        v0xyz = (
            leader_used[3] * math.cos(leader_used[5]) * math.cos(leader_used[4]),
            leader_used[3] * math.cos(leader_used[5]) * math.sin(leader_used[4]),
            leader_used[3] * math.sin(leader_used[5]),
        )
        vref_xyz = fixed_time_position_velocity(
            epos, v0xyz, self.parameters.mu1, self.parameters.nu1,
            self.parameters.kp_low, self.parameters.kp_high)
        position_correction_xyz = tuple(
            desired - base for desired, base in zip(vref_xyz, v0xyz)
        )
        # Always forward the speed envelope and along-track authority,
        # including in vector_norm mode.  tangent_speed is the physical mode
        # for fixed-wing flight: only the along-track component may change
        # scalar airspeed, so lateral path corrections during a turn cannot
        # inflate the speed target and drive thrust to saturation.
        x2_mapping = position_to_x2(
            leader_used[3], leader_used[4], leader_used[5],
            position_correction_xyz,
            mode=self.parameters.position_to_x2_mode,
            speed_bounds=self.parameters.speed_bounds,
            max_along_speed_correction=self.parameters.max_along_speed_correction,
        )
        desired_x2_raw = x2_mapping["desired_x2"]
        if self.parameters.speed_command_mode == REFERENCE_ONLY_DIAGNOSTIC:
            # Phase 3.7 diagnostic only: bypass the position layer for the
            # scalar speed target.  Direction remains the original
            # position-generated chi/gamma, and the default mode above keeps
            # the production controller unchanged.
            desired_x2_raw = (
                float(leader_used[3]), desired_x2_raw[1], desired_x2_raw[2]
            )
        desired_x2 = (
            _limit_x2_rate(self.previous_desired_x2, desired_x2_raw,
                           self.parameters.x2_des_rate_limits, dt)
            if self.leader_pinned and leader_info["mode"] == RESYNC
            else desired_x2_raw
        )
        self.previous_desired_x2 = desired_x2
        z2 = (own_x2[0] - desired_x2[0],
              wrap_to_pi(own_x2[1] - desired_x2[1]),
              wrap_to_pi(own_x2[2] - desired_x2[2]))
        desired_x2dot = list(
            value - residual for value, residual in zip(
                fixed_time_x2_derivative(z2, self.parameters.mu2, self.parameters.nu2,
                                         self.parameters.kx2_low, self.parameters.kx2_high),
                lstm_residual)
        )
        # Speed-only feed-forward experiment. Heading and flight-path angle
        # retain the original MATLAB-derived fixed-time expressions.
        if enable_speed_reference_derivative:
            desired_x2dot[0] += float(reference_speed_derivative)
        desired_x2dot = tuple(desired_x2dot)

        # 16-19. Effective-channel inversion, adaptation and command.
        a_nom = self.parameters.a_nom[self.uav_id]
        b_nom = self.parameters.b_nom[self.uav_id]
        u_nom = []
        # Fixed per-channel authority.  The original 0.5*|feedforward| rule
        # scales the thrust limit with the Excel thrust trim (~27), allowing a
        # single correction step of up to ~13.5 thrust units.  With an
        # uncalibrated thrust channel that drove the formation divergent.
        # Keep thrust increments small until the thrust model is identified.
        channel_limits = (3.0, 0.35, 0.35)
        for ch_idx, (desired, a, b, feedforward) in enumerate(
                zip(desired_x2dot, a_nom, b_nom, replay_control)):
            denominator_b = float(b) if abs(float(b)) >= 1.0e-4 else (1.0e-4 if float(b) >= 0 else -1.0e-4)
            correction = (desired - float(a)) / denominator_b
            limit = channel_limits[ch_idx]
            correction = max(-limit, min(limit, correction))
            channel_command = float(feedforward) + correction
            if ch_idx == 2:
                # psi3 = alpha*cos(mu) must be positive in normal flight.
                # A negative value flips atan2(psi2, psi3) into the wrong
                # quadrant, reversing the roll command and producing
                # positive heading feedback (observed as +/-2 rad divergence).
                channel_command = max(
                    channel_command, self.parameters.min_effective_psi3
                )
            u_nom.append(channel_command)
        lambda_before = self.lambda_hat
        bias_before = self.bias_hat
        next_lambda, next_bias, ueff_meas, estimator_residual = fault_estimator_step(
            self.lambda_hat, self.bias_hat, replay_control, replay_x2dot,
            a_nom, b_nom, dt, self.parameters.lambda_bounds,
            self.parameters.bias_limit, self.parameters.gamma_lambda,
            self.parameters.gamma_bias)
        u_cmd = tuple(
            (nominal - bias) / max(lam, self.parameters.lambda_bounds[0])
            for nominal, bias, lam in zip(u_nom, bias_before, lambda_before)
        )
        self.lambda_hat, self.bias_hat = next_lambda, next_bias

        # Advance the fixed-time link weights. DT states were already advanced
        # above so the reconstructed state is the only information used by
        # this control cycle.
        ahat_current = dict(self.ahat)
        for source in self.incoming_sources:
            actual = 1.0 if _lookup_status(physical_link_status, source) else 0.0
            self.ahat[source] = update_link_weight(
                self.ahat[source], actual, dt,
                self.parameters.nu_link, self.parameters.c_link1, self.parameters.c_link2)
        absolute_error = tuple(
            leader_used[index] + self.D[index] - own_position[index]
            for index in range(3))
        valid = self._calibration_valid() and all(math.isfinite(value) for value in u_cmd)
        self.initialized = True
        return {
            "u_eff_cmd": u_cmd,
            "u_cmd": u_cmd,
            "u_nom": tuple(u_nom),
            "desired_x2": desired_x2,
            "desired_x2_raw": desired_x2_raw,
            "desired_x2_used": desired_x2,
            "x2_error": z2,
            "desired_x2dot": desired_x2dot,
            "reference_speed_derivative": float(reference_speed_derivative),
            "graph_error": tuple(graph_error),
            "graph_denominator": float(denominator),
            "eg_neighbor": tuple(eg_neighbor),
            "eg_leader": tuple(eg_leader),
            "eg_total": tuple(graph_error),
            "absolute_reference_error": absolute_error,
            "epos": epos,
            "v0xyz": tuple(v0xyz),
            "position_correction_xyz": position_correction_xyz,
            "vref_xyz": tuple(vref_xyz),
            "position_to_x2_mode": self.parameters.position_to_x2_mode,
            "speed_command_mode": self.parameters.speed_command_mode,
            "c_along": x2_mapping["c_along"],
            "c_cross": x2_mapping["c_cross"],
            "c_normal": x2_mapping["c_normal"],
            "tangent_speed_raw": x2_mapping["tangent_speed_raw"],
            "ahat": ahat_current,
            "neighbor_dt": neighbor_dt_current,
            "neighbor_reconstructed": reconstructed_neighbors,
            "neighbor_diagnostics": neighbor_diagnostics,
            "leader_dt": leader_used if self.leader_pinned else None,
            "leader_used": leader_used if self.leader_pinned else None,
            "leader_received": (leader_info["last_received"]
                                if self.leader_pinned else None),
            "leader_mode": (leader_info["mode"] if self.leader_pinned else "UNPINNED"),
            "leader_prediction_age": (leader_info["prediction_age"]
                                      if self.leader_pinned else 0.0),
            "leader_confidence": leader_confidence,
            "leader_resync_alpha": (leader_info["resync_alpha"]
                                    if self.leader_pinned else 0.0),
            "lstm_residual": lstm_residual,
            "lambda_hat": lambda_before,
            "bias_hat": bias_before,
            "ueff_meas": ueff_meas,
            "estimator_residual": estimator_residual,
            "comm_quality": comm_quality,
            "valid": valid,
        }
