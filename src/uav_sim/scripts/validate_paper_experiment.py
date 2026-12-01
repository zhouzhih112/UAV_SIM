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
from uav_sim.paper_scenario import (
    SCENARIO_NAMES,
    fault_profiles,
    schedule_state,
    validate_scenario_config,
)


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
    parser.add_argument(
        "--scenario",
        default="nominal",
        choices=SCENARIO_NAMES,
        help="scenario whose effective fault profile and schedule are reported",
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
    scenario = arguments.scenario.strip().lower()
    # Resolve one state as an early check that the selected scenario can be
    # evaluated with the canonical schedule semantics.
    schedule_state(config, scenario, 0.0)
    rho, bias = fault_profiles(config, scenario)
    print("Configuration: %s" % config_path)
    print("Workbook:      %s" % excel_path)
    print("Workbook SHA256: %s" % digest(excel_path))
    print("Samples/UAV: %d; duration: %.3f s" % (len(workbook["UAV1"]), duration))
    print("Scenarios: %s" % ", ".join(SCENARIO_NAMES))
    fault_events = config.get("fault_events", [])
    persistent = config.get(scenario) if scenario in (
        "actuator_fault_source_exact", "actuator_fault_recoverable_demo"
    ) else None
    if persistent is not None:
        fault_count = sum(
            1 for name in UAV_NAMES
            if persistent[name.lower()].get("enabled", True) is not False
        )
    else:
        fault_count = len(fault_events) or int(bool(config["fault"]["enabled"]))
    print("DoS events: %d; effective-channel faults: %d" % (
        len(config.get("dos_events", [])), fault_count
    ))
    print("Selected scenario: %s" % scenario)
    if persistent is not None:
        label = ("EXACT SOURCE" if scenario == "actuator_fault_source_exact"
                 else "RECOVERABLE DEMO")
        print("Fault selection: %s PERSISTENT PROFILE" % label)
        for name in UAV_NAMES:
            entry = persistent[name.lower()]
            if entry.get("enabled", True) is False:
                print("  %s HEALTHY (no source parameters supplied)" % name)
                continue
            print("  %s t > %.3f s through experiment end rho=%s bias=%s" % (
                name, entry["onset_s"], entry["rho"], entry["bias"]
            ))
    elif fault_events:
        print("Fault selection: AUTHORITATIVE FOUR-UAV PROFILE")
        for event in fault_events:
            print("  %s %s [%.3f, %.3f) rho=%s bias=%s" % (
                event["id"], event["uav"].upper(), event["start"],
                event["end"], event["rho"], event["bias"],
            ))
    elif config["fault"]["enabled"]:
        print("Fault selection: UAV%d channel%d [%.3f, %.3f)" % (
            config["fault"]["uav_id"], config["fault"]["channel"],
            config["fault"]["start_time"], config["fault"]["end_time"]))
    else:
        print("Fault selection: DISABLED (no effective-channel fault injected)")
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
