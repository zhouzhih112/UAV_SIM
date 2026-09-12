"""Single-virtual-leader reference semantics for R17.

PAPER-EXACT-SEMANTICS:
    X_ref_i = X_leader + D_i0 and D_ij = D_i0 - D_j0.

PAPER-EXTENSION-4UAV-FIXED:
    The paper's numerical example has three followers and time-varying D_i0.
    This mission has four followers and the fixed offsets below (Ddot_i0=0).
"""

import math


FORMATION_OFFSETS = (
    (0.0, -40.0, 0.0),
    (-12.0, 0.0, 0.0),
    (-24.0, 40.0, 0.0),
    (-36.0, 80.0, 0.0),
)

VIRTUAL_LEADER_PACKET_FIELDS = (
    "source_stamp", "x", "y", "h", "V", "chi", "gamma",
    "sequence", "epoch",
)


def _vector3(value, name):
    if len(value) != 3:
        raise ValueError("%s must have exactly three components" % name)
    result = tuple(float(component) for component in value)
    if not all(math.isfinite(component) for component in result):
        raise ValueError("%s must contain only finite values" % name)
    return result


def formation_offset(uav_id):
    try:
        return FORMATION_OFFSETS[int(uav_id)]
    except (IndexError, TypeError, ValueError):
        raise ValueError("uav_id must identify one of the four followers")


def follower_reference(leader_position, uav_id):
    leader = _vector3(leader_position, "leader_position")
    return tuple(
        leader[axis] + formation_offset(uav_id)[axis] for axis in range(3)
    )


def leader_candidate(follower_reference_position, uav_id):
    follower = _vector3(
        follower_reference_position, "follower_reference_position"
    )
    return tuple(
        follower[axis] - formation_offset(uav_id)[axis]
        for axis in range(3)
    )


def relative_offset(receiver, sender):
    """Return D_i,j = D_i,0 - D_j,0 (paper Eq. 25 semantics)."""
    own = formation_offset(receiver)
    neighbor = formation_offset(sender)
    return tuple(own[axis] - neighbor[axis] for axis in range(3))


def paper_tracking_error(actual_position, leader_position, uav_id):
    """Return X_i - X_0 - D_i0, the error evaluated in paper Fig. 5."""
    actual = _vector3(actual_position, "actual_position")
    expected = follower_reference(leader_position, uav_id)
    return tuple(actual[axis] - expected[axis] for axis in range(3))


def parse_virtual_leader_packet(values):
    """Parse the ROS-independent payload of the unique leader topic."""
    if len(values) != len(VIRTUAL_LEADER_PACKET_FIELDS):
        raise ValueError(
            "virtual leader packet must contain %d values"
            % len(VIRTUAL_LEADER_PACKET_FIELDS)
        )
    packet = dict(zip(
        VIRTUAL_LEADER_PACKET_FIELDS,
        (float(value) for value in values),
    ))
    if not all(math.isfinite(value) for value in packet.values()):
        raise ValueError("virtual leader packet must contain only finite values")
    packet["sequence"] = int(round(packet["sequence"]))
    packet["epoch"] = int(round(packet["epoch"]))
    return packet


def authoritative_follower_row(leader_packet, uav_id, legacy_row=None):
    """Build one follower row with leader-authoritative trajectory fields.

    Fields not carried by the minimum leader topic (alpha and event labels,
    for example) remain engineering metadata copied from ``legacy_row``. They
    are not authoritative position or trajectory sources.
    """
    row = dict(legacy_row or {})
    expected = follower_reference(
        (leader_packet["x"], leader_packet["y"], leader_packet["h"]),
        uav_id,
    )
    row.update({
        "x": expected[0], "y": expected[1], "h": expected[2],
        "V": float(leader_packet["V"]),
        "chi": float(leader_packet["chi"]),
        "gamma": float(leader_packet["gamma"]),
    })
    return row
