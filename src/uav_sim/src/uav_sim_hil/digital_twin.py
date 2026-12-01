"""Causal, bounded digital twins for neighbor and virtual-Leader links."""

import math


SYNCED = "LEADER_SYNCED"
PREDICTING = "LEADER_PREDICTING"
RESYNC = "LEADER_RESYNC"


def wrap_to_pi(value):
    return (float(value) + math.pi) % (2.0 * math.pi) - math.pi


def _as6(values):
    values = tuple(float(value) for value in values)
    if len(values) != 6:
        raise ValueError("digital-twin state must contain [x,y,h,V,chi,gamma]")
    return values


def _as3(values):
    values = tuple(float(value) for value in values)
    if len(values) != 3:
        raise ValueError("digital-twin derivative must contain [Vdot,chidot,gammadot]")
    return values


def _kinematic_derivative(state, x2_rate):
    state = _as6(state)
    x2_rate = _as3(x2_rate)
    _x, _y, _h, speed, chi, gamma = state
    return (
        speed * math.cos(gamma) * math.cos(chi),
        speed * math.cos(gamma) * math.sin(chi),
        speed * math.sin(gamma),
        x2_rate[0], x2_rate[1], x2_rate[2],
    )


def propagate_state(state, x2_rate, dt, speed_bounds=(0.0, 60.0),
                    gamma_limit=math.pi / 2.0 - 1.0e-3):
    """Advance the six-state kinematic model without ever freezing position."""
    state = _as6(state)
    derivative = _kinematic_derivative(state, x2_rate)
    result = [value + float(dt) * rate for value, rate in zip(state, derivative)]
    result[3] = max(float(speed_bounds[0]), min(float(speed_bounds[1]), result[3]))
    result[4] = wrap_to_pi(result[4])
    result[5] = max(-abs(float(gamma_limit)), min(abs(float(gamma_limit)), result[5]))
    return tuple(result)


def smoothstep5(value):
    value = max(0.0, min(1.0, float(value)))
    return value ** 3 * (10.0 + value * (-15.0 + 6.0 * value))


def blend_state(left, right, alpha):
    """Blend a six-state vector with wrapped chi/gamma errors."""
    left, right = _as6(left), _as6(right)
    alpha = max(0.0, min(1.0, float(alpha)))
    result = [left[index] + alpha * (right[index] - left[index]) for index in range(4)]
    result.extend(
        left[index] + alpha * wrap_to_pi(right[index] - left[index])
        for index in (4, 5)
    )
    result[4] = wrap_to_pi(result[4])
    return tuple(result)


class BoundedLinkDigitalTwin:
    """Continuously running DT with prediction, confidence and C2 resync.

    Received state/rate values are consumed only while ``link_available`` is
    true. This is the causal information boundary used during SIL DoS.
    Beyond ``prediction_horizon`` cached derivatives keep decaying, while
    kinematic position propagation continues; there is no freeze branch.
    """

    def __init__(self, prediction_horizon=10.0, derivative_decay_tau=8.0,
                 confidence_tau=10.0, confidence_min=0.3,
                 resync_duration=1.5, ksync_pos=4.0, ksync_x2=3.0,
                 derivative_filter=0.8, confidence_enabled=True,
                 freeze_after_horizon=False):
        self.prediction_horizon = float(prediction_horizon)
        self.derivative_decay_tau = float(derivative_decay_tau)
        self.confidence_tau = float(confidence_tau)
        self.confidence_min = float(confidence_min)
        self.resync_duration = float(resync_duration)
        self.ksync_pos = float(ksync_pos)
        self.ksync_x2 = float(ksync_x2)
        self.derivative_filter = float(derivative_filter)
        self.confidence_enabled = bool(confidence_enabled)
        self.freeze_after_horizon = bool(freeze_after_horizon)
        if self.prediction_horizon <= 0.0 or self.derivative_decay_tau <= 0.0:
            raise ValueError("prediction horizon and derivative decay tau must be positive")
        if self.confidence_tau <= 0.0 or not 0.0 <= self.confidence_min <= 1.0:
            raise ValueError("invalid confidence configuration")
        if self.resync_duration < 0.0 or not 0.0 <= self.derivative_filter < 1.0:
            raise ValueError("invalid resync/filter configuration")
        self.state = None
        self.mode = SYNCED
        self.prediction_age = 0.0
        self.resync_elapsed = 0.0
        self.resync_alpha = 1.0
        self.confidence = 1.0
        self.resync_start_confidence = 1.0
        self.filtered_rate = (0.0, 0.0, 0.0)
        self.last_received = None
        self.last_link_available = None

    @staticmethod
    def _measured_rate(previous, current, dt):
        if previous is None or float(dt) <= 0.0:
            return (0.0, 0.0, 0.0)
        return (
            (current[3] - previous[3]) / float(dt),
            wrap_to_pi(current[4] - previous[4]) / float(dt),
            wrap_to_pi(current[5] - previous[5]) / float(dt),
        )

    def _filter_rate(self, measured):
        alpha = self.derivative_filter
        self.filtered_rate = tuple(
            alpha * old + (1.0 - alpha) * new
            for old, new in zip(self.filtered_rate, _as3(measured))
        )

    def _normal_sync(self, predicted, received, dt):
        pos_alpha = 1.0 - math.exp(-self.ksync_pos * float(dt))
        x2_alpha = 1.0 - math.exp(-self.ksync_x2 * float(dt))
        result = list(predicted)
        for index in range(3):
            result[index] += pos_alpha * (received[index] - predicted[index])
        result[3] += x2_alpha * (received[3] - predicted[3])
        for index in (4, 5):
            result[index] += x2_alpha * wrap_to_pi(received[index] - predicted[index])
        result[4] = wrap_to_pi(result[4])
        return tuple(result)

    def update(self, received_state, link_available, dt, received_rate=None):
        dt = float(dt)
        if dt <= 0.0:
            raise ValueError("dt must be positive")
        link_available = bool(link_available)
        received = _as6(received_state) if link_available else None
        if self.state is None:
            if received is None:
                raise ValueError("digital twin requires one valid packet before prediction")
            self.state = received
            self.last_received = received
            self.last_link_available = True
            return self.diagnostics()

        recovered = link_available and self.last_link_available is False
        lost = not link_available and self.last_link_available is not False

        if link_available:
            # Never differentiate the first recovered packet against the
            # pre-DoS packet using one controller period; that would create a
            # false derivative impulse spanning the entire outage.
            measured = (
                self.filtered_rate if recovered else
                (_as3(received_rate) if received_rate is not None
                 else self._measured_rate(self.last_received, received, dt))
            )
            self._filter_rate(measured)
            predicted = propagate_state(self.state, self.filtered_rate, dt)
            if recovered:
                self.mode = RESYNC
                self.resync_elapsed = 0.0
                self.resync_alpha = 0.0
                self.resync_start_confidence = self.confidence
            if self.mode == RESYNC:
                self.resync_elapsed += dt
                fraction = (1.0 if self.resync_duration == 0.0
                            else self.resync_elapsed / self.resync_duration)
                self.resync_alpha = smoothstep5(fraction)
                self.state = blend_state(predicted, received, self.resync_alpha)
                self.confidence = (
                    self.resync_start_confidence
                    + self.resync_alpha * (1.0 - self.resync_start_confidence)
                    if self.confidence_enabled else 1.0
                )
                if fraction >= 1.0:
                    self.mode = SYNCED
                    self.resync_alpha = 1.0
            else:
                self.mode = SYNCED
                self.resync_alpha = 1.0
                self.state = self._normal_sync(predicted, received, dt)
                self.confidence = 1.0
            self.prediction_age = 0.0
            self.last_received = received
        else:
            if lost:
                self.prediction_age = 0.0
            self.mode = PREDICTING
            self.prediction_age += dt
            decay = math.exp(-self.prediction_age / self.derivative_decay_tau)
            prediction_rate = tuple(value * decay for value in self.filtered_rate)
            if self.freeze_after_horizon and self.prediction_age > self.prediction_horizon:
                # Retained solely for the explicit legacy ablation mode.
                prediction_rate = (0.0, 0.0, 0.0)
                next_state = self.state
            else:
                next_state = propagate_state(self.state, prediction_rate, dt)
            self.state = next_state
            self.resync_alpha = 0.0
            self.confidence = (
                max(self.confidence_min,
                    math.exp(-self.prediction_age / self.confidence_tau))
                if self.confidence_enabled else 1.0
            )
        self.last_link_available = link_available
        return self.diagnostics()

    def diagnostics(self):
        return {
            "state": self.state,
            "mode": self.mode,
            "prediction_age": self.prediction_age,
            "confidence": self.confidence,
            "resync_alpha": self.resync_alpha,
            "last_received": self.last_received,
            "filtered_rate": self.filtered_rate,
            "prediction_horizon": self.prediction_horizon,
        }


def _dt_step(xdt, xtrue, x2rate, link_available, dt,
             ksync_pos=4.0, ksync_x2=3.0):
    """Compatibility one-step primitive retained for MATLAB parity tests."""
    xdt, xtrue = _as6(xdt), _as6(xtrue)
    predicted = propagate_state(xdt, x2rate, dt)
    if not link_available:
        return predicted
    correction = (
        ksync_pos * (xtrue[0] - xdt[0]),
        ksync_pos * (xtrue[1] - xdt[1]),
        ksync_pos * (xtrue[2] - xdt[2]),
        ksync_x2 * (xtrue[3] - xdt[3]),
        ksync_x2 * wrap_to_pi(xtrue[4] - xdt[4]),
        ksync_x2 * wrap_to_pi(xtrue[5] - xdt[5]),
    )
    return tuple(value + float(dt) * sync for value, sync in zip(predicted, correction))


def neighbor_dt_step(xdt, xtrue, x2rate, link_available, dt,
                     ksync_pos=4.0, ksync_x2=3.0):
    return _dt_step(xdt, xtrue, x2rate, link_available, dt,
                    ksync_pos, ksync_x2)


def leader_dt_step(ldt, leader_reference, x2rate, link_available, dt,
                   ksync_pos=4.0, ksync_x2=3.0):
    return _dt_step(ldt, leader_reference, x2rate, link_available, dt,
                    ksync_pos, ksync_x2)
