"""Fixed formation and graph semantics shared by parity tests and the core."""

FORMATION_OFFSETS = (
    (0.0, -40.0, 0.0),
    (-12.0, 0.0, 0.0),
    (-24.0, 40.0, 0.0),
    (-36.0, 80.0, 0.0),
)

INCOMING_SOURCES = (
    (2, 3),  # UAV1: UAV3, UAV4
    (0, 3),  # UAV2: UAV1, UAV4
    (0,),    # UAV3: UAV1
    (1, 2),  # UAV4: UAV2, UAV3
)

LEADER_PINNED = (False, True, True, False)
NOMINAL_LEADER = (False, True, True, False)


def reference_position(leader_position, uav_id):
    return tuple(float(a) + float(b) for a, b in zip(leader_position, FORMATION_OFFSETS[uav_id]))
