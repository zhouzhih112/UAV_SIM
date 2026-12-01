import unittest

from uav_sim_hil.dt_controller_core import (
    ControllerParameters,
    DTControllerCore,
    REFERENCE_ONLY_DIAGNOSTIC,
)
from uav_sim_hil.reference_types import (
    FORMATION_OFFSETS,
    INCOMING_SOURCES,
    LEADER_PINNED,
)


def state(x=0.0, y=0.0):
    return (x, y, 50.0, 14.0, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0)


class ControllerCoreTest(unittest.TestCase):
    def test_temporary_parameters_do_not_adapt_uncalibrated_fault_state(self):
        parameters = ControllerParameters.temporary_python()
        self.assertEqual(parameters.gamma_lambda, (0.0, 0.0, 0.0))
        self.assertEqual(parameters.gamma_bias, (0.0, 0.0, 0.0))

    def test_runtime_formation_offsets_replace_legacy_geometry(self):
        radius = 41.0
        offsets = (
            (radius, 0.0, 0.0),
            (0.0, radius, 0.0),
            (-radius, 0.0, 0.0),
            (0.0, -radius, 0.0),
        )
        leader = (100.0, 200.0, 50.0, 17.0, 0.0, 0.0)
        states = [
            state(leader[0] + offset[0], leader[1] + offset[1])
            for offset in offsets
        ]
        core = DTControllerCore(
            0, ControllerParameters.debug_zero_weights(),
            leader_pinned=True, formation_offsets=offsets,
        )
        result = core.step(
            states[0], leader,
            {source: states[source][:6] for source in INCOMING_SOURCES[0]},
            {source: True for source in INCOMING_SOURCES[0]},
            True, 0.0, 0.0, (0.0, 0.0, 0.0),
            (28.0, 0.01, 0.01), 0.02,
        )
        self.assertEqual(core.formation_offsets, offsets)
        self.assertAlmostEqual(result["graph_error"][0], 0.0)
        self.assertAlmostEqual(result["graph_error"][1], 0.0)
        self.assertAlmostEqual(result["absolute_reference_error"][0], 0.0)
        self.assertAlmostEqual(result["absolute_reference_error"][1], 0.0)

    def test_reference_only_diagnostic_replaces_speed_but_not_direction(self):
        standard = ControllerParameters.debug_zero_weights()
        diagnostic = ControllerParameters.debug_zero_weights()
        diagnostic.speed_command_mode = REFERENCE_ONLY_DIAGNOSTIC
        own = (0.0, 0.0, 50.0, 14.0, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0)
        leader = (10.0, 4.0, 52.0, 17.0, 0.2, 0.04)
        neighbors = {source: own[:6] for source in range(4) if source != 0}
        healthy = {source: True for source in INCOMING_SOURCES[0]}
        args = (own, leader, neighbors, healthy, True, 0.0, 0.0,
                (0.0, 0.0, 0.0), (28.0, 0.01, 0.01), 0.02)
        original = DTControllerCore(0, standard).step(*args)
        overridden = DTControllerCore(0, diagnostic).step(*args)
        self.assertAlmostEqual(overridden["desired_x2"][0], leader[3])
        self.assertNotAlmostEqual(original["desired_x2"][0], leader[3])
        self.assertEqual(overridden["desired_x2"][1:], original["desired_x2"][1:])

    def test_common_translation_is_invisible_without_leader_pinning(self):
        # Every shifted follower has the same (p-D), hence every relative
        # edge cancels. Only UAV2/UAV3's leader term sees the 10 m shift.
        shifted = []
        leader = (0.0, 0.0, 50.0, 17.0, 0.0, 0.0)
        for offset in FORMATION_OFFSETS:
            shifted.append((offset[0] - 10.0, offset[1], leader[2] + offset[2],
                            17.0, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0))
        for i in range(4):
            core = DTControllerCore(i, ControllerParameters.debug_zero_weights())
            neighbors = {j: shifted[j][:6] for j in range(4) if j != i}
            healthy = {j: True for j in INCOMING_SOURCES[i]}
            result = core.step(shifted[i], leader, neighbors, healthy, True,
                               0.0, 0.0, (0.0, 0.0, 0.0),
                               (28.0, 0.01, 0.01), 0.02)
            self.assertAlmostEqual(result["eg_neighbor"][0], 0.0)
            if LEADER_PINNED[i]:
                self.assertAlmostEqual(result["eg_leader"][0], -10.0)
                self.assertGreater(result["epos"][0], 0.0)
            else:
                self.assertAlmostEqual(result["graph_error"][0], 0.0)
    def test_uav2_uses_only_uav1_and_uav4_and_leader(self):
        params = ControllerParameters.debug_zero_weights()
        core = DTControllerCore(1, params)
        neighbors = {0: state(0.0, 0.0), 3: state(1.0, 0.0)}
        result = core.step(
            state(0.0, 0.0), (0.0, 0.0, 50.0, 14.0, 0.0, 0.0), neighbors,
            {0: True, 3: True}, True, 0.0, 0.0,
            (0.0, 0.0, 0.0), (28.0, 0.01, 0.01), 0.01)
        self.assertEqual(set(result["ahat"]), set(INCOMING_SOURCES[1]))
        self.assertFalse(result["valid"])
        self.assertEqual(len(result["desired_x2"]), 3)

    def test_uav2_neighbors_remain_active_during_a02(self):
        core = DTControllerCore(1, ControllerParameters.debug_zero_weights())
        neighbors = {0: state(0.0, -40.0), 3: state(-36.0, 80.0)}
        args = (
            state(-12.0, 0.0), (0.0, 0.0, 50.0, 14.0, 0.0, 0.0),
            neighbors, {0: True, 3: True})
        core.step(*args, True, 0.0, 0.0, (0, 0, 0), (28, 0.01, 0.01), 0.02)
        result = core.step(
            *args, False, 0.0, 1.0, (0, 0, 0), (28, 0.01, 0.01), 0.02)
        self.assertEqual(result["comm_quality"], 1.0)
        self.assertEqual(result["leader_mode"], "LEADER_PREDICTING")
        self.assertEqual(set(result["neighbor_reconstructed"]), {0, 3})
        self.assertGreater(result["leader_confidence"], 0.3)

    def test_speed_reference_derivative_changes_only_speed_channel(self):
        args = (
            state(0.0, -40.0), (0.0, 0.0, 50.0, 14.0, 0.0, 0.0),
            {2: state(-24.0, 40.0), 3: state(-36.0, 80.0)},
            {2: True, 3: True}, False, 0.0, 0.0,
            (0.0, 0.0, 0.0), (28.0, 0.01, 0.01), 0.02,
        )
        without = DTControllerCore(
            0, ControllerParameters.debug_zero_weights()
        ).step(*args)
        with_feedforward = DTControllerCore(
            0, ControllerParameters.debug_zero_weights()
        ).step(
            *args, reference_speed_derivative=0.7,
            enable_speed_reference_derivative=True
        )
        self.assertAlmostEqual(
            with_feedforward["desired_x2dot"][0]
            - without["desired_x2dot"][0], 0.7
        )
        self.assertEqual(
            with_feedforward["desired_x2dot"][1:],
            without["desired_x2dot"][1:],
        )

    def test_longitudinal_position_correction_sign_and_normalization(self):
        """A lagging aircraft speeds up and an aircraft ahead slows down."""
        leader = (0.0, 0.0, 50.0, 17.0, 0.0, 0.0)
        for uav_id in range(4):
            neighbors = {
                source: state(
                    FORMATION_OFFSETS[source][0],
                    FORMATION_OFFSETS[source][1],
                )
                for source in INCOMING_SOURCES[uav_id]
            }
            expected_denominator = len(INCOMING_SOURCES[uav_id]) + int(
                LEADER_PINNED[uav_id]
            )
            for longitudinal_error in (-10.0, 10.0):
                offset = FORMATION_OFFSETS[uav_id]
                own = state(
                    offset[0] + longitudinal_error,
                    offset[1],
                )
                result = DTControllerCore(
                    uav_id, ControllerParameters.debug_zero_weights()
                ).step(
                    own, leader, neighbors,
                    {source: True for source in INCOMING_SOURCES[uav_id]},
                    LEADER_PINNED[uav_id], 0.0, 0.0,
                    (0.0, 0.0, 0.0), (28.0, 0.01, 0.01), 0.02,
                )
                self.assertAlmostEqual(
                    result["graph_denominator"], expected_denominator
                )
                self.assertAlmostEqual(
                    result["eg_neighbor"][0],
                    len(INCOMING_SOURCES[uav_id]) * longitudinal_error,
                )
                self.assertAlmostEqual(
                    result["eg_leader"][0],
                    longitudinal_error if LEADER_PINNED[uav_id] else 0.0,
                )
                self.assertAlmostEqual(
                    result["graph_error"][0],
                    expected_denominator * longitudinal_error,
                )
                self.assertAlmostEqual(
                    result["epos"][0], -longitudinal_error
                )
                if longitudinal_error < 0.0:
                    self.assertGreater(result["desired_x2_raw"][0], 17.0)
                else:
                    self.assertLess(result["desired_x2_raw"][0], 17.0)


if __name__ == "__main__":
    unittest.main()
