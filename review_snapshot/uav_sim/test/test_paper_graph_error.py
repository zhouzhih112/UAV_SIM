#!/usr/bin/env python3

import unittest

from uav_sim.paper_rftcc.graph import (
    INCOMING_SOURCES,
    cooperative_graph_error,
    edge_error,
)
from uav_sim.paper_rftcc.reference import follower_reference


class PaperGraphErrorTest(unittest.TestCase):
    def setUp(self):
        self.leader = (100.0, 20.0, 50.0)
        self.positions = {
            index: follower_reference(self.leader, index) for index in range(4)
        }

    def test_expected_formation_has_zero_errors(self):
        for receiver in range(4):
            result = cooperative_graph_error(
                receiver,
                self.positions[receiver],
                {sender: self.positions[sender]
                 for sender in INCOMING_SOURCES[receiver]},
                {sender: 1.0 for sender in INCOMING_SOURCES[receiver]},
                leader_position=self.leader,
            )
            self.assertEqual(result["eg_neighbor"], (0.0, 0.0, 0.0))
            self.assertEqual(result["eg_leader"], (0.0, 0.0, 0.0))
            self.assertEqual(result["eg_total"], (0.0, 0.0, 0.0))

    def test_one_metre_offset_is_hand_calculable(self):
        own = list(self.positions[0])
        own[0] += 1.0
        result = cooperative_graph_error(
            0,
            own,
            {sender: self.positions[sender] for sender in INCOMING_SOURCES[0]},
            {sender: 1.0 for sender in INCOMING_SOURCES[0]},
        )
        self.assertEqual(result["edge_errors"][2], (1.0, 0.0, 0.0))
        self.assertEqual(result["edge_errors"][3], (1.0, 0.0, 0.0))
        # This is the explicit no-normalization test: 1 + 1 == 2, not 1.
        self.assertEqual(result["eg_neighbor"], (2.0, 0.0, 0.0))
        self.assertEqual(result["eg_total"], (2.0, 0.0, 0.0))

    def test_non_edge_is_rejected(self):
        with self.assertRaises(ValueError):
            edge_error(0, 1, self.positions[0], self.positions[1])


if __name__ == "__main__":
    unittest.main()
