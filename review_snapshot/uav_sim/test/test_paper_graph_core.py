#!/usr/bin/env python3

import unittest

from uav_sim.paper_rftcc.core import PaperGraphDiagnosticCore
from uav_sim.paper_rftcc.graph import INCOMING_SOURCES, LEADER_PINNED
from uav_sim.paper_rftcc.reference import follower_reference


class PaperGraphCoreTest(unittest.TestCase):
    def test_nominal_expected_formation(self):
        leader = (100.0, 10.0, 50.0)
        positions = tuple(follower_reference(leader, index) for index in range(4))
        velocities = ((17.0, 0.0, 0.0),) * 4
        links = {
            (sender, receiver): True
            for receiver, sources in enumerate(INCOMING_SOURCES)
            for sender in sources
        }
        result = PaperGraphDiagnosticCore(initial_link_weight=1.0).step(
            0.0, positions, velocities, leader, (17.0, 0.0, 0.0),
            links, LEADER_PINNED, 0.02,
        )
        self.assertEqual(len(result["edge_rows"]), 7)
        self.assertEqual(len(result["link_rows"]), 9)
        for row in result["reference_rows"]:
            self.assertEqual(row["paper_tracking_error"], (0.0, 0.0, 0.0))
            self.assertEqual(row["eg_total"], (0.0, 0.0, 0.0))

    def test_only_nominal_edges_exist(self):
        core = PaperGraphDiagnosticCore()
        self.assertEqual(set(core.edge_estimators), {
            (2, 0), (3, 0), (0, 1), (3, 1),
            (0, 2), (1, 3), (2, 3),
        })


if __name__ == "__main__":
    unittest.main()
