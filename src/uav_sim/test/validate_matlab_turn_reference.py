#!/usr/bin/env python3
"""Read-only validation of the default MATLAB 90-degree turn reference.

Run from any directory with ``python3 /path/to/test/validate_matlab_turn_reference.py``.
The repository's src directory is added to sys.path; no ROS setup, simulation,
Excel writer, or third-party Python package is required. JSON is written only
to stdout, and a nonzero exit status indicates a validation failure.
"""

import argparse
import itertools
import json
import math
from pathlib import Path
import statistics
import sys
import xml.etree.ElementTree as ET
from zipfile import BadZipFile, ZipFile


ROOT = Path(__file__).resolve().parents[1]
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT / "src"))

from uav_sim.excel_workbook import (  # noqa: E402
    COLUMNS,
    COMMUNICATION_SHEET,
    LINK_NAMES,
    NS_MAIN,
    UAV_NAMES,
    load_communication_links,
    load_workbook,
)


PRESERVED = (
    "Time", "h", "V", "gamma", "alpha", "beta", "T", "Fault_Flag", "DoS_Flag",
)
SERIALIZATION_TOL = 1e-10
GEOMETRY_TOL = 1e-8
SAMPLES = 18001
DT = 0.005


def sheet_names(path):
    with ZipFile(path) as archive:
        workbook = ET.fromstring(archive.read("xl/workbook.xml"))
    return [sheet.attrib["name"] for sheet in
            workbook.findall("{%s}sheets/{%s}sheet" % (NS_MAIN, NS_MAIN))]


def gradient(rows, index, column):
    """Central differences internally; one-sided differences at endpoints."""
    left = max(0, index - 1)
    right = min(len(rows) - 1, index + 1)
    return ((rows[right][column] - rows[left][column]) /
            (rows[right]["Time"] - rows[left]["Time"]))


def validate(source_path, output_path):
    expected_sheets = set(UAV_NAMES) | {COMMUNICATION_SHEET}
    for label, path in (("source", source_path), ("output", output_path)):
        names = sheet_names(path)
        if len(names) != 5 or set(names) != expected_sheets:
            raise ValueError("%s must contain exactly the five expected sheets" % label)

    # These project readers validate all headers, finite numbers, flags, links,
    # and the shared strictly increasing UAV time grids.
    source = load_workbook(str(source_path))
    output = load_workbook(str(output_path))
    source_links = load_communication_links(str(source_path))
    output_links = load_communication_links(str(output_path))
    for label, workbook in (("source", source), ("output", output)):
        if any(len(workbook[name]) != SAMPLES for name in UAV_NAMES):
            raise ValueError("%s must have 18001 rows per UAV" % label)
    if len(source_links) != SAMPLES or len(output_links) != SAMPLES:
        raise ValueError("Both Communication_Links sheets must have 18001 rows")

    failures = []

    def require(condition, message):
        if not condition:
            failures.append(message)

    time_error = max(
        abs(row["Time"] - index * DT)
        for workbook in (source, output)
        for rows in workbook.values()
        for index, row in enumerate(rows)
    )
    dt_error = max(
        abs(right["Time"] - left["Time"] - DT)
        for rows in output.values()
        for left, right in zip(rows, rows[1:])
    )
    require(time_error <= SERIALIZATION_TOL, "Time grid must be 0..90 s at 0.005 s")
    preserved_error = {
        column: max(abs(before[column] - after[column])
                    for name in UAV_NAMES
                    for before, after in zip(source[name], output[name]))
        for column in PRESERVED
    }
    require(max(preserved_error.values()) <= SERIALIZATION_TOL,
            "Protected source columns changed")
    communication_error = max(
        abs(before[column] - after[column])
        for before, after in zip(source_links, output_links)
        for column in ("Time",) + LINK_NAMES
    )
    communication_time_error = max(
        abs(row["Time"] - index * DT)
        for rows in (source_links, output_links)
        for index, row in enumerate(rows)
    )
    require(communication_error <= SERIALIZATION_TOL, "Communication_Links changed")
    require(communication_time_error <= SERIALIZATION_TOL,
            "Communication_Links time grid differs from UAV time grid")

    radii = []
    source_start = source[UAV_NAMES[0]][0]["Time"]
    for index, row in enumerate(source[UAV_NAMES[0]]):
        if row["Time"] > source_start + 8.0:
            break
        cx = sum(source[name][index]["x"] for name in UAV_NAMES) / 4.0
        cy = sum(source[name][index]["y"] for name in UAV_NAMES) / 4.0
        radii.extend(math.hypot(source[name][index]["x"] - cx,
                                source[name][index]["y"] - cy)
                     for name in UAV_NAMES)
    radius = min(60.0, max(15.0, statistics.median(radii)))
    offsets = ((radius, 0.0, 0.0), (0.0, radius, 0.0),
               (-radius, 0.0, 0.0), (0.0, -radius, 0.0))
    position_columns = ("x", "y", "h")
    pairs = list(itertools.combinations(range(4), 2))
    distance_min = [float("inf")] * len(pairs)
    distance_max = [0.0] * len(pairs)
    heading_error = offset_error = pair_distance_error = psi_error = 0.0
    velocity_error = 0.0
    velocity_component_error = [0.0, 0.0, 0.0]
    for index in range(SAMPLES):
        rows = [output[name][index] for name in UAV_NAMES]
        center = [sum(row[column] for row in rows) / 4.0
                  for column in position_columns]
        for uav, row in enumerate(rows):
            s = min(1.0, max(0.0, (row["Time"] - 20.0) / 45.0))
            expected_chi = math.pi / 2.0 * (10*s**3 - 15*s**4 + 6*s**5)
            heading_error = max(heading_error, abs(row["chi"] - expected_chi))
            offset_error = max(offset_error, *(
                abs(row[column] - center[axis] - offsets[uav][axis])
                for axis, column in enumerate(position_columns)))
            expected_velocity = (
                row["V"] * math.cos(row["gamma"]) * math.cos(row["chi"]),
                row["V"] * math.cos(row["gamma"]) * math.sin(row["chi"]),
                row["V"] * math.sin(row["gamma"]),
            )
            residual = [gradient(output[UAV_NAMES[uav]], index, column) - expected
                        for column, expected in zip(position_columns, expected_velocity)]
            velocity_error = max(velocity_error, math.sqrt(sum(x*x for x in residual)))
            velocity_component_error = [max(previous, abs(value))
                                        for previous, value in
                                        zip(velocity_component_error, residual)]
            psi_error = max(psi_error,
                            abs(row["psi2"] - row["alpha"] * math.sin(row["mu"])),
                            abs(row["psi3"] - row["alpha"] * math.cos(row["mu"])))
        for pair_index, (left, right) in enumerate(pairs):
            distance = math.sqrt(sum((rows[left][column] - rows[right][column])**2
                                     for column in position_columns))
            expected = math.sqrt(sum((a - b)**2 for a, b in
                                     zip(offsets[left], offsets[right])))
            pair_distance_error = max(pair_distance_error, abs(distance - expected))
            distance_min[pair_index] = min(distance_min[pair_index], distance)
            distance_max[pair_index] = max(distance_max[pair_index], distance)
    pair_drift = max(high - low for high, low in zip(distance_max, distance_min))
    require(heading_error <= SERIALIZATION_TOL, "Heading is not the 20..65 s quintic 0..pi/2 turn")
    require(offset_error < GEOMETRY_TOL, "Diamond offsets are not fixed in the world frame")
    require(pair_distance_error < GEOMETRY_TOL and pair_drift < GEOMETRY_TOL,
            "Pairwise distances do not match the fixed diamond")
    require(velocity_error < 0.01, "Position derivatives disagree with V/chi/gamma by >=0.01 m/s")
    require(psi_error <= SERIALIZATION_TOL, "psi2/psi3 disagree with alpha*sin/cos(mu)")

    return {
        "passed": not failures,
        "sheets": 5,
        "uav_columns": len(COLUMNS),
        "rows_per_uav": SAMPLES,
        "communication_rows": len(output_links),
        "time_range_s": [output[UAV_NAMES[0]][0]["Time"], output[UAV_NAMES[0]][-1]["Time"]],
        "dt_s": DT,
        "max_time_grid_error_s": time_error,
        "max_dt_error_s": dt_error,
        "max_preserved_error": preserved_error,
        "max_communication_error": communication_error,
        "max_communication_time_error_s": communication_time_error,
        "diamond_radius_m": radius,
        "max_heading_error_rad": heading_error,
        "max_world_offset_error_m": offset_error,
        "max_pair_distance_error_m": pair_distance_error,
        "max_pair_distance_drift_m": pair_drift,
        "max_velocity_component_error_mps": dict(zip(position_columns, velocity_component_error)),
        "max_velocity_vector_error_mps": velocity_error,
        "max_psi_error_rad": psi_error,
        "failures": failures,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path,
                        default=ROOT / "data/UAV_dataset_4uav_ros_vtol_combined.xlsx")
    parser.add_argument("--output", type=Path,
                        default=ROOT / "data/turn_reference_output/UAV_dataset_4uav_ros_vtol_turn90.xlsx")
    args = parser.parse_args()
    try:
        result = validate(args.source, args.output)
    except (OSError, ValueError, KeyError, BadZipFile, ET.ParseError) as error:
        result = {"passed": False, "error": str(error)}
    print(json.dumps(result, sort_keys=True, allow_nan=False))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
