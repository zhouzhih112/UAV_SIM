#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Validate the canonical paper configuration and reference workbook."""

import argparse
import hashlib
import math
import os
import sys

import rospkg
import yaml

from uav_sim.excel_workbook import COLUMNS, DEFAULT_WORKBOOK, UAV_NAMES, load_workbook
from uav_sim.paper_scenario import SCENARIO_NAMES, fault_profiles, validate_scenario_config


def digest(path):
    value = hashlib.sha256()
    with open(path, "rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            value.update(block)
    return value.hexdigest()


def minimum_reference_separation(workbook):
    result = float("inf")
    for rows in zip(*(workbook[name] for name in UAV_NAMES)):
        positions = [(row["x"], row["y"], row["h"]) for row in rows]
        for left in range(len(positions)):
            for right in range(left + 1, len(positions)):
                result = min(
                    result,
                    math.sqrt(
                        sum(
                            (positions[left][axis] - positions[right][axis]) ** 2
                            for axis in range(3)
                        )
                    ),
                )
    return result


def main():
    package_root = rospkg.RosPack().get_path("uav_sim")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config",
        default=os.path.join(package_root, "config", "paper_scenarios.yaml"),
    )
    parser.add_argument(
        "--excel",
        default=os.path.join(package_root, "data", DEFAULT_WORKBOOK),
    )
    arguments = parser.parse_args()
    config_path = os.path.abspath(os.path.expanduser(arguments.config))
    excel_path = os.path.abspath(os.path.expanduser(arguments.excel))
    with open(config_path, encoding="utf-8") as stream:
        config = validate_scenario_config(yaml.safe_load(stream))
    workbook = load_workbook(excel_path)
    duration = config["experiment"]["duration"]
    for name in UAV_NAMES:
        rows = workbook[name]
        if tuple(rows[0]) != COLUMNS:
            raise ValueError("%s columns do not match the canonical header" % name)
        if rows[0]["Time"] > 0.0 or rows[-1]["Time"] + 1e-9 < duration:
            raise ValueError("%s does not cover [0, %.3f] s" % (name, duration))
    rho, bias = fault_profiles(config)
    print("Configuration: %s" % config_path)
    print("Workbook:      %s" % excel_path)
    print("Workbook SHA256: %s" % digest(excel_path))
    print("Samples/UAV: %d; duration: %.3f s" % (len(workbook["UAV1"]), duration))
    print("Scenarios: %s" % ", ".join(SCENARIO_NAMES))
    print("DoS events: %d; actuator faults: %d" % (
        len(config.get("dos_events", [])), len(config.get("fault_events", []))
    ))
    print("Fault rho:  %s" % (rho,))
    print("Fault bias: %s" % (bias,))
    print("Minimum reference separation: %.3f m" % minimum_reference_separation(workbook))
    print("VALIDATION PASSED")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as error:
        print("VALIDATION FAILED: %s" % error, file=sys.stderr)
        sys.exit(1)
