#!/usr/bin/env python3

import unittest

from uav_sim.hil_config import (
    BOARD_CONFIG,
    UNASSIGNED_IPS,
    board_for_ip,
    board_for_uav,
    validate_uav_id,
)


class HilConfigTest(unittest.TestCase):
    def test_fixed_assignments_are_complete_and_password_free(self):
        self.assertEqual(set(BOARD_CONFIG), {
            "192.168.1.105", "192.168.1.106",
            "192.168.1.103", "192.168.1.104",
        })
        self.assertEqual(
            sorted(item["uav_id"] for item in BOARD_CONFIG.values()),
            [0, 1, 2, 3],
        )
        self.assertTrue(all("password" not in item for item in BOARD_CONFIG.values()))

    def test_lookup_returns_copies(self):
        result = board_for_ip("192.168.1.105")
        result["uav_id"] = 99
        self.assertEqual(BOARD_CONFIG["192.168.1.105"]["uav_id"], 0)
        self.assertEqual(board_for_uav(3)[0], "192.168.1.104")

    def test_unassigned_and_invalid_ids(self):
        self.assertEqual(
            UNASSIGNED_IPS,
            frozenset(("192.168.1.101", "192.168.1.102")),
        )
        with self.assertRaises(ValueError):
            validate_uav_id(4)


if __name__ == "__main__":
    unittest.main()
