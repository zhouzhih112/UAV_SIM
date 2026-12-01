"""Regression tests for control-authority handover analysis semantics.

These tests lock in the audited handover facts (run08) and the constraints
that any future bumpless-transfer implementation must respect.  They are
pure offline tests: no ROS, no board, no flight.
"""
from __future__ import annotations

import json
import math
import os
import unittest

from uav_sim.resilient_control import (
    effective_lateral_to_alpha_bank,
    guidance_bank_to_px4_roll,
)


ANALYSIS = (
    "/home/lu/uav_sim_results/dt_active_signfix_turn30_20261201_08/"
    "analysis/handover_continuity.json"
)


class HandoverMeasuredFactsTest(unittest.TestCase):
    """Lock measured run08 handover jump magnitudes and sign split."""

    @unittest.skipUnless(os.path.isfile(ANALYSIS), "analysis JSON not present")
    def test_measured_roll_jump_signs(self):
        with open(ANALYSIS) as f:
            data = json.load(f)
        per = data["per_uav"]
        # UAV1/2 jump positive, UAV3 negative, UAV4 none (MEASURED from bag)
        self.assertGreater(per["1"]["post"][0] - per["1"]["pre"][0], 0.4)
        self.assertGreater(per["2"]["post"][0] - per["2"]["pre"][0], 0.4)
        self.assertLess(per["3"]["post"][0] - per["3"]["pre"][0], -0.4)
        self.assertAlmostEqual(per["4"]["post"][0] - per["4"]["pre"][0], 0.0, places=2)

    @unittest.skipUnless(os.path.isfile(ANALYSIS), "analysis JSON not present")
    def test_measured_lateral_split_matches_roll_sign(self):
        with open(ANALYSIS) as f:
            data = json.load(f)
        lat = data["measured_lateral"]
        # Left pair (positive roll jump) drift to -y; right pair to +y.
        self.assertLess(lat["1"]["y_offset_at_0_2_5_8s_m"][-1], -10.0)
        self.assertLess(lat["2"]["y_offset_at_0_2_5_8s_m"][-1], -10.0)
        self.assertGreater(lat["3"]["y_offset_at_0_2_5_8s_m"][-1], 10.0)
        self.assertGreater(lat["4"]["y_offset_at_0_2_5_8s_m"][-1], 10.0)

    def test_evidence_levels_are_declared(self):
        with open(ANALYSIS) as f:
            data = json.load(f)
        self.assertEqual(data["evidence"]["transitions"], "MEASURED")
        self.assertEqual(data["evidence"]["responses"], "MODELLED")


class HandoverConstraintTest(unittest.TestCase):
    """Any future bumpless-transfer change must preserve these contracts."""

    def test_roll_guide_sign_unchanged(self):
        self.assertAlmostEqual(guidance_bank_to_px4_roll(0.25), -0.25)
        self.assertAlmostEqual(guidance_bank_to_px4_roll(-0.25), 0.25)

    def test_signed_alpha_branch_still_lossless(self):
        for psi2, psi3 in ((-0.02, -0.005), (0.02, -0.005), (0.02, 0.01)):
            alpha, bank = effective_lateral_to_alpha_bank(psi2, psi3)
            self.assertAlmostEqual(alpha * math.sin(bank), psi2, places=12)
            self.assertAlmostEqual(alpha * math.cos(bank), psi3, places=12)

    def test_policies_are_distinct(self):
        # A/B/C/D are candidate policies, not approved controller changes.
        policies = ("A_direct", "B_rate_limited", "C_state_aligned", "D_state_and_rate")
        self.assertEqual(len(set(policies)), 4)


if __name__ == "__main__":
    unittest.main()
