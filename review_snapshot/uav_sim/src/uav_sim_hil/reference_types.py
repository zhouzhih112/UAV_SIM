"""Compatibility exports for the shared formation and graph semantics."""

from uav_sim.paper_rftcc.graph import INCOMING_SOURCES, LEADER_PINNED
from uav_sim.paper_rftcc.reference import FORMATION_OFFSETS
NOMINAL_LEADER = (False, True, True, False)


def reference_position(leader_position, uav_id):
    return tuple(float(a) + float(b) for a, b in zip(leader_position, FORMATION_OFFSETS[uav_id]))
