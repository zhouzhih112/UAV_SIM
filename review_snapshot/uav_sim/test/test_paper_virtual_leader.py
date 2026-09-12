#!/usr/bin/env python3

import unittest

from uav_sim.paper_rftcc.reference import (
    FORMATION_OFFSETS,
    authoritative_follower_row,
    follower_reference,
    leader_candidate,
    parse_virtual_leader_packet,
    relative_offset,
)


class PaperVirtualLeaderTest(unittest.TestCase):
    def test_single_leader_generates_all_four_references(self):
        leader = (123.25, -9.5, 50.75)
        references = [
            follower_reference(leader, index)
            for index in range(len(FORMATION_OFFSETS))
        ]
        for index, reference in enumerate(references):
            self.assertEqual(leader_candidate(reference, index), leader)
        for receiver in range(len(references)):
            for sender in range(len(references)):
                difference = tuple(
                    references[receiver][axis] - references[sender][axis]
                    for axis in range(3)
                )
                self.assertEqual(difference, relative_offset(receiver, sender))

    def test_unique_leader_packet_is_authoritative(self):
        packet = parse_virtual_leader_packet(
            (123.0, 10.0, 20.0, 50.0, 17.0, 0.2, -0.01, 42, 1)
        )
        legacy = {
            "x": -999.0, "y": -999.0, "h": -999.0,
            "V": -1.0, "chi": -1.0, "gamma": -1.0,
            "alpha": 0.01,
        }
        row = authoritative_follower_row(packet, 2, legacy)
        self.assertEqual((row["x"], row["y"], row["h"]), (-14.0, 60.0, 50.0))
        self.assertEqual((row["V"], row["chi"], row["gamma"]), (17.0, 0.2, -0.01))
        self.assertEqual(row["alpha"], 0.01)


if __name__ == "__main__":
    unittest.main()
