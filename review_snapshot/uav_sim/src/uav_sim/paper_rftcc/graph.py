"""Sparse directed graph and cooperative error for R17.

The edge and weighted-sum semantics match paper Eqs. (24)--(26).  The
four-follower graph and leader pins are an explicitly documented extension.
No total-weight normalization is performed anywhere in this module.
"""

import math

from .reference import relative_offset


# PAPER-EXTENSION-4UAV-SPARSE. Indices are zero-based internally.
INCOMING_SOURCES = (
    (2, 3),  # UAV1 <- UAV3, UAV4
    (0, 3),  # UAV2 <- UAV1, UAV4
    (0,),    # UAV3 <- UAV1
    (1, 2),  # UAV4 <- UAV2, UAV3
)
LEADER_PINNED = (False, True, True, False)


def _vector3(value, name):
    if len(value) != 3:
        raise ValueError("%s must have exactly three components" % name)
    result = tuple(float(component) for component in value)
    if not all(math.isfinite(component) for component in result):
        raise ValueError("%s must contain only finite values" % name)
    return result


def edge_error(receiver, sender, receiver_position, neighbor_position):
    """Return X_i - X_j - D_i,j for one directed follower edge."""
    if int(sender) not in INCOMING_SOURCES[int(receiver)]:
        raise ValueError(
            "UAV%d -> UAV%d is not an edge in the R17 nominal graph"
            % (int(sender) + 1, int(receiver) + 1)
        )
    own = _vector3(receiver_position, "receiver_position")
    neighbor = _vector3(neighbor_position, "neighbor_position")
    d_ij = relative_offset(receiver, sender)
    return tuple(
        own[axis] - neighbor[axis] - d_ij[axis] for axis in range(3)
    )


def cooperative_graph_error(
    receiver,
    receiver_position,
    neighbor_positions,
    link_weights,
    leader_position=None,
    leader_weight=1.0,
):
    """Return separate neighbor, leader-pin and total paper graph errors.

    ``sum(a_hat_ij * e_ij)`` is returned directly.  In particular, two unit
    errors with unit weights return 2, not their normalized average of 1.
    """
    receiver = int(receiver)
    own = _vector3(receiver_position, "receiver_position")
    neighbor_sum = [0.0, 0.0, 0.0]
    edge_errors = {}
    for sender in INCOMING_SOURCES[receiver]:
        if sender not in neighbor_positions:
            raise ValueError("missing virtual neighbor state for UAV%d" % (sender + 1))
        if sender not in link_weights:
            raise ValueError("missing link weight for UAV%d" % (sender + 1))
        weight = float(link_weights[sender])
        if not math.isfinite(weight) or weight < 0.0:
            raise ValueError("link weights must be finite and non-negative")
        value = edge_error(
            receiver, sender, own, neighbor_positions[sender]
        )
        edge_errors[sender] = value
        for axis in range(3):
            neighbor_sum[axis] += weight * value[axis]

    leader = [0.0, 0.0, 0.0]
    if LEADER_PINNED[receiver]:
        if leader_position is None:
            raise ValueError("leader_position is required for a leader-pinned UAV")
        pin_weight = float(leader_weight)
        if not math.isfinite(pin_weight) or pin_weight < 0.0:
            raise ValueError("leader_weight must be finite and non-negative")
        from .reference import paper_tracking_error
        value = paper_tracking_error(own, leader_position, receiver)
        leader = [pin_weight * component for component in value]

    total = tuple(neighbor_sum[axis] + leader[axis] for axis in range(3))
    return {
        "edge_errors": edge_errors,
        "eg_neighbor": tuple(neighbor_sum),
        "eg_leader": tuple(leader),
        "eg_total": total,
    }
