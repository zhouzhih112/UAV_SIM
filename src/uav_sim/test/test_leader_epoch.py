#!/usr/bin/env python3

import unittest

from uav_sim.leader_epoch import FORMAL_EPOCH, PRETRACK_EPOCH, LeaderPacketGate


class LeaderEpochGateTest(unittest.TestCase):
    def test_late_pretrack_packet_is_rejected(self):
        gate = LeaderPacketGate()
        gate.set_start_time(10.0)
        self.assertEqual(gate.validate(PRETRACK_EPOCH, 9.98, 7),
                         (False, "STALE_EPOCH"))
        gate.set_active(True)
        accepted, reason = gate.validate(PRETRACK_EPOCH, 9.99, 8)
        self.assertFalse(accepted)
        self.assertEqual(reason, "STALE_EPOCH")

    def test_pretrack_packet_is_accepted_before_crossing_is_known(self):
        gate = LeaderPacketGate()
        accepted, reason = gate.validate(PRETRACK_EPOCH, 9.98, 7)
        self.assertTrue(accepted)
        self.assertIsNone(reason)

    def test_formal_packet_is_accepted_at_t0(self):
        gate = LeaderPacketGate()
        gate.set_start_time(10.0)
        accepted, reason = gate.validate(FORMAL_EPOCH, 10.0, 11)
        self.assertTrue(accepted)
        self.assertIsNone(reason)

    def test_old_formal_timestamp_is_rejected(self):
        gate = LeaderPacketGate()
        gate.set_start_time(10.0)
        gate.set_active(True)
        accepted, reason = gate.validate(FORMAL_EPOCH, 9.99, 1)
        self.assertFalse(accepted)
        self.assertEqual(reason, "OLD_TIMESTAMP")

    def test_out_of_order_formal_packet_is_rejected(self):
        gate = LeaderPacketGate()
        gate.set_start_time(10.0)
        gate.set_active(True)
        self.assertEqual(gate.validate(FORMAL_EPOCH, 10.0, 100),
                         (True, None))
        self.assertEqual(gate.validate(FORMAL_EPOCH, 10.02, 101),
                         (True, None))
        accepted, reason = gate.validate(FORMAL_EPOCH, 10.01, 99)
        self.assertFalse(accepted)
        self.assertEqual(reason, "OUT_OF_ORDER")


if __name__ == "__main__":
    unittest.main()
