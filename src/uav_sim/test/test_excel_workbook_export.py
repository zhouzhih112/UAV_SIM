#!/usr/bin/env python3

import os
import tempfile
import unittest

from uav_sim.excel_workbook import (
    COLUMNS,
    LINK_NAMES,
    UAV_NAMES,
    load_communication_links,
    load_workbook,
    write_numeric_workbook,
)


class NumericWorkbookExportTest(unittest.TestCase):
    def test_matlab_compatible_actual_workbook_round_trip(self):
        row = (
            0.0, 1.0, 2.0, 50.0, 17.4, 0.0, 0.0, 0.0, 0.01,
            0.0, 0.1, 0.2, 0.3, 28.0, 0.0, 0.01, 0.0, 0.0,
        )
        communication = (0.0,) + (1.0,) * len(LINK_NAMES)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "gazebo_actual_states.xlsx")
            sheets = [
                (name, COLUMNS, (row,))
                for name in UAV_NAMES
            ]
            sheets.append(
                (
                    "Communication_Links",
                    ("Time",) + LINK_NAMES,
                    (communication,),
                )
            )
            write_numeric_workbook(path, sheets)

            workbook = load_workbook(path)
            links = load_communication_links(path)
            self.assertEqual(set(workbook), set(UAV_NAMES))
            self.assertEqual(tuple(workbook["UAV1"][0]), COLUMNS)
            self.assertEqual(workbook["UAV1"][0]["p"], 0.1)
            self.assertEqual(workbook["UAV1"][0]["T"], 28.0)
            self.assertEqual(links[0]["Time"], 0.0)
            self.assertTrue(all(links[0][name] == 1.0 for name in LINK_NAMES))


if __name__ == "__main__":
    unittest.main()
