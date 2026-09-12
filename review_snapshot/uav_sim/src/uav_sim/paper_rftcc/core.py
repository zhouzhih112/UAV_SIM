"""ROS-free PAPER_GRAPH_ONLY diagnostic core."""

import math

from .graph import INCOMING_SOURCES, LEADER_PINNED, cooperative_graph_error
from .link_weight import PaperLinkWeightEstimator
from .reference import (
    formation_offset,
    follower_reference,
    paper_tracking_error,
    relative_offset,
)
from .virtual_neighbor import PaperVirtualNeighborState


class PaperGraphDiagnosticCore:
    """Evaluate Eqs. (19), (21)--(26) without producing control commands."""

    def __init__(self, initial_link_weight=0.0):
        self.edge_estimators = {}
        self.edge_virtual_states = {}
        for receiver, sources in enumerate(INCOMING_SOURCES):
            for sender in sources:
                key = (sender, receiver)
                self.edge_estimators[key] = PaperLinkWeightEstimator(
                    initial=initial_link_weight)
                self.edge_virtual_states[key] = PaperVirtualNeighborState()
        self.leader_estimators = {
            receiver: PaperLinkWeightEstimator(initial=initial_link_weight)
            for receiver, pinned in enumerate(LEADER_PINNED) if pinned
        }
        self.leader_virtual_states = {
            receiver: PaperVirtualNeighborState()
            for receiver, pinned in enumerate(LEADER_PINNED) if pinned
        }

    @staticmethod
    def _validate_states(values, name):
        if len(values) != 4:
            raise ValueError("%s must contain all four followers" % name)
        result = []
        for vector in values:
            if len(vector) != 3:
                raise ValueError("each %s item must have three components" % name)
            item = tuple(float(component) for component in vector)
            if not all(math.isfinite(component) for component in item):
                raise ValueError("%s must be finite" % name)
            result.append(item)
        return tuple(result)

    def step(
        self,
        time,
        actual_positions,
        actual_velocities,
        leader_position,
        leader_velocity,
        physical_link_status,
        leader_link_status,
        dt,
    ):
        time, dt = float(time), float(dt)
        if not math.isfinite(time) or not math.isfinite(dt) or dt <= 0.0:
            raise ValueError("time must be finite and dt must be positive")
        positions = self._validate_states(actual_positions, "actual_positions")
        velocities = self._validate_states(actual_velocities, "actual_velocities")
        leader_position = tuple(float(value) for value in leader_position)
        leader_velocity = tuple(float(value) for value in leader_velocity)
        if len(leader_position) != 3 or len(leader_velocity) != 3:
            raise ValueError("leader state must be three-dimensional")

        weights = {receiver: {} for receiver in range(4)}
        virtual = {receiver: {} for receiver in range(4)}
        edge_rows = []
        link_rows = []
        for receiver, sources in enumerate(INCOMING_SOURCES):
            for sender in sources:
                key = (sender, receiver)
                healthy = bool(physical_link_status.get(key, False))
                actual_a = 1.0 if healthy else 0.0
                ahat, ahat_dot = self.edge_estimators[key].update(actual_a, dt)
                xa = self.edge_virtual_states[key].update(
                    positions[sender], velocities[sender][0], healthy, time
                )
                weights[receiver][sender] = ahat
                virtual[receiver][sender] = xa
                d_ij = relative_offset(receiver, sender)
                error = tuple(
                    positions[receiver][axis] - xa[axis] - d_ij[axis]
                    for axis in range(3)
                )
                edge_rows.append({
                    "receiver": receiver, "sender": sender,
                    "a_actual": actual_a, "a_hat": ahat,
                    "a_hat_dot": ahat_dot, "D_ij": d_ij,
                    "neighbor_actual": positions[sender],
                    "neighbor_virtual": xa, "edge_error": error,
                    "dos_active": not healthy,
                })
                link_rows.append({
                    "receiver": receiver, "sender": sender,
                    "a_actual": actual_a, "a_hat": ahat,
                    "ea": ahat - actual_a, "a_hat_dot": ahat_dot,
                })

        leader_weights = {}
        leader_virtual = {}
        for receiver in self.leader_estimators:
            healthy = bool(leader_link_status[receiver])
            actual_a = 1.0 if healthy else 0.0
            ahat, ahat_dot = self.leader_estimators[receiver].update(actual_a, dt)
            xa = self.leader_virtual_states[receiver].update(
                leader_position, leader_velocity[0], healthy, time
            )
            leader_weights[receiver] = ahat
            leader_virtual[receiver] = xa
            link_rows.append({
                "receiver": receiver, "sender": -1,
                "a_actual": actual_a, "a_hat": ahat,
                "ea": ahat - actual_a, "a_hat_dot": ahat_dot,
            })

        reference_rows = []
        graph_results = {}
        for receiver in range(4):
            graph = cooperative_graph_error(
                receiver,
                positions[receiver],
                virtual[receiver],
                weights[receiver],
                leader_position=leader_virtual.get(receiver),
                leader_weight=leader_weights.get(receiver, 0.0),
            )
            graph_results[receiver] = graph
            reference_rows.append({
                "uav_id": receiver,
                "leader_position": leader_position,
                "D_i0": formation_offset(receiver),
                "reference_position": follower_reference(
                    leader_position, receiver),
                "actual_position": positions[receiver],
                "paper_tracking_error": paper_tracking_error(
                    positions[receiver], leader_position, receiver),
                "eg_neighbor": graph["eg_neighbor"],
                "eg_leader": graph["eg_leader"],
                "eg_total": graph["eg_total"],
            })
        return {
            "reference_rows": reference_rows,
            "edge_rows": edge_rows,
            "link_rows": link_rows,
            "graph_results": graph_results,
        }
