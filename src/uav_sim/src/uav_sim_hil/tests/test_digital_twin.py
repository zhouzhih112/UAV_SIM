import math
import unittest

from uav_sim_hil.digital_twin import (
    BoundedLinkDigitalTwin,
    PREDICTING,
    RESYNC,
    leader_dt_step,
    neighbor_dt_step,
    wrap_to_pi,
)


class DigitalTwinTest(unittest.TestCase):
    def test_prediction_only_uses_kinematics(self):
        state = (0.0, 0.0, 50.0, 10.0, 0.0, 0.0)
        result = neighbor_dt_step(state, (100.0, 100.0, 100.0, 20.0, 1.0, 1.0),
                                  (2.0, 0.0, 0.0), False, 0.1)
        self.assertAlmostEqual(result[0], 1.0)
        self.assertAlmostEqual(result[3], 10.2)

    def test_healthy_sync_is_applied(self):
        result = leader_dt_step((0.0, 0.0, 50.0, 10.0, 0.0, 0.0),
                                (1.0, 0.0, 50.0, 10.0, 0.0, 0.0),
                                (0.0, 0.0, 0.0), True, 0.1)
        self.assertGreater(result[0], 1.0)

    def test_leader_dos_prediction_7s(self):
        twin = BoundedLinkDigitalTwin(prediction_horizon=10.0)
        twin.update((0, 0, 50, 15, 0, 0), True, 0.02, (0, 0.02, 0))
        for _ in range(350):
            info = twin.update((999, 999, 999, 0, 0, 0), False, 0.02)
        self.assertEqual(info["mode"], PREDICTING)
        self.assertAlmostEqual(info["prediction_age"], 7.0, places=8)
        self.assertGreater(info["state"][0], 100.0)

    def test_leader_no_freeze_after_5s(self):
        twin = BoundedLinkDigitalTwin(prediction_horizon=10.0)
        twin.update((0, 0, 50, 15, 0, 0), True, 0.02)
        positions = []
        for step in range(400):
            info = twin.update((999, 999, 999, 0, 0, 0), False, 0.02)
            if step in (249, 299, 349, 399):
                positions.append(info["state"][0])
        self.assertTrue(all(right > left for left, right in zip(positions, positions[1:])))

    def test_leader_smooth_recovery(self):
        twin = BoundedLinkDigitalTwin(resync_duration=1.5)
        initial = (0, 0, 50, 15, 0, 0)
        twin.update(initial, True, 0.02)
        for _ in range(350):
            twin.update(initial, False, 0.02)
        before = twin.state
        first = twin.update((110, 2, 50, 15, 0.1, 0), True, 0.02)
        self.assertEqual(first["mode"], RESYNC)
        self.assertLess(first["resync_alpha"], 0.001)
        self.assertLess(abs(first["state"][0] - before[0]), 1.0)

    def test_leader_angle_wrap_recovery(self):
        twin = BoundedLinkDigitalTwin(resync_duration=1.5)
        twin.update((0, 0, 50, 15, math.pi - 0.01, 0), True, 0.02)
        twin.update((0, 0, 50, 15, 0, 0), False, 0.02)
        first = twin.update((0.3, 0, 50, 15, -math.pi + 0.01, 0), True, 0.02)
        self.assertLess(abs(first["state"][4]), math.pi)
        self.assertLess(abs(wrap_to_pi(first["state"][4] - (math.pi - 0.01))), 0.1)

    def test_neighbor_smooth_recovery(self):
        twin = BoundedLinkDigitalTwin(resync_duration=0.75)
        state = (0, 0, 50, 14, 0, 0)
        twin.update(state, True, 0.02, (0, 0, 0))
        for _ in range(100):
            twin.update(state, False, 0.02)
        before = twin.state
        recovered = twin.update((40, 0, 50, 14, 0, 0), True, 0.02, (0, 0, 0))
        self.assertEqual(recovered["mode"], RESYNC)
        self.assertLess(abs(recovered["state"][0] - before[0]), 1.0)


if __name__ == "__main__":
    unittest.main()
