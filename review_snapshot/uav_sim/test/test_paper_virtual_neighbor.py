#!/usr/bin/env python3

import unittest

from uav_sim.paper_rftcc.virtual_neighbor import PaperVirtualNeighborState


class PaperVirtualNeighborTest(unittest.TestCase):
    def test_healthy_dos_and_recovery_semantics(self):
        state = PaperVirtualNeighborState()
        self.assertEqual(
            state.update((10.0, 20.0, 30.0), 4.0, True, 1.0),
            (10.0, 20.0, 30.0),
        )
        self.assertEqual(
            state.update((999.0, 998.0, 997.0), -20.0, False, 1.25),
            (11.0, 20.0, 30.0),
        )
        self.assertEqual(
            state.update((999.0, 998.0, 997.0), -20.0, False, 1.50),
            (12.0, 20.0, 30.0),
        )
        # Recovery accepts the real state immediately.
        self.assertEqual(
            state.update((12.2, 21.0, 31.0), 4.1, True, 1.51),
            (12.2, 21.0, 31.0),
        )

    def test_dos_before_first_success_is_rejected(self):
        with self.assertRaises(RuntimeError):
            PaperVirtualNeighborState().update((0, 0, 0), 1.0, False, 0.0)


if __name__ == "__main__":
    unittest.main()
