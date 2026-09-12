"""DoS virtual transmitted neighbor state from paper Eqs. (21)--(23)."""

import math


def _finite3(value, name):
    if len(value) != 3:
        raise ValueError("%s must have exactly three components" % name)
    result = tuple(float(component) for component in value)
    if not all(math.isfinite(component) for component in result):
        raise ValueError("%s must contain only finite values" % name)
    return result


class PaperVirtualNeighborState:
    """Causal state holder for one incoming follower edge.

    Healthy samples copy all actual transmitted coordinates.  During DoS,
    x_a advances using the last successfully received xdot, while y_a and h_a
    retain their latest successful values.  This intentionally differs from
    the legacy three-axis constant-velocity predictor.
    """

    def __init__(self):
        self.initialized = False
        self.last_success_position = None
        self.last_success_xdot = None
        self.last_update_time = None
        self.virtual_position = None

    def reset(self):
        self.__init__()

    def update(
        self,
        actual_position,
        actual_xdot,
        communication_healthy,
        timestamp,
    ):
        position = _finite3(actual_position, "actual_position")
        xdot = float(actual_xdot)
        timestamp = float(timestamp)
        if not math.isfinite(xdot) or not math.isfinite(timestamp):
            raise ValueError("actual_xdot and timestamp must be finite")
        healthy = bool(communication_healthy)

        if healthy:
            self.initialized = True
            self.last_success_position = position
            self.last_success_xdot = xdot
            self.last_update_time = timestamp
            self.virtual_position = position
            return self.virtual_position

        if not self.initialized:
            raise RuntimeError(
                "virtual neighbor cannot enter DoS before one successful sample"
            )
        if timestamp < self.last_update_time:
            raise ValueError("timestamp must be monotonic")
        tau0 = timestamp - self.last_update_time
        self.virtual_position = (
            self.virtual_position[0] + tau0 * self.last_success_xdot,
            self.last_success_position[1],
            self.last_success_position[2],
        )
        self.last_update_time = timestamp
        return self.virtual_position
