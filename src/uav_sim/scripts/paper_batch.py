#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Run a reproducible matrix of headless ROS/PX4 paper experiments."""

import argparse
import csv
import datetime
import os
import subprocess
import sys

import yaml

from uav_sim.paper_scenario import MODE_NAMES, parse_controller_mode


def comma_values(value):
    return [item.strip() for item in value.split(",") if item.strip()]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scenarios",
        default="nominal,dos_only,fault_only,combined",
        help="comma-separated scenario names",
    )
    parser.add_argument(
        "--controllers",
        default="feedforward,cooperative,resilient",
        help="comma-separated controller names or 0/1/2",
    )
    parser.add_argument("--repeat", type=int, default=1)
    parser.add_argument("--seed-start", type=int, default=1)
    parser.add_argument("--results-root", default="~/uav_sim_results")
    parser.add_argument("--excel", default="")
    parser.add_argument("--gazebo-gui", action="store_true")
    parser.add_argument(
        "--model-profile",
        choices=("standard", "matlab_25kg_scaled"),
        default="standard",
    )
    parser.add_argument("--no-bag", action="store_true")
    parser.add_argument("--skip-analysis", action="store_true")
    parser.add_argument("--continue-on-error", action="store_true")
    parser.add_argument("--dry-run", action="store_true")
    arguments = parser.parse_args()
    if arguments.repeat <= 0:
        parser.error("--repeat must be positive")
    scenarios = comma_values(arguments.scenarios)
    controllers = [parse_controller_mode(value) for value in comma_values(arguments.controllers)]
    valid_scenarios = {"nominal", "dos_only", "fault_only", "combined"}
    if any(scenario not in valid_scenarios for scenario in scenarios):
        parser.error("unknown scenario in --scenarios")

    results_root = os.path.abspath(os.path.expanduser(arguments.results_root))
    os.makedirs(results_root, exist_ok=True)
    batch_stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    batch_path = os.path.join(results_root, "batch_%s.csv" % batch_stamp)
    environment = os.environ.copy()
    environment["ROS_MASTER_URI"] = "http://127.0.0.1:11311"
    environment["ROS_HOSTNAME"] = "localhost"
    environment.pop("ROS_IP", None)
    results = []

    for scenario in scenarios:
        for mode in controllers:
            for repeat_index in range(arguments.repeat):
                seed = arguments.seed_start + repeat_index
                run_id = "%s_%s_c%d_seed%03d" % (
                    batch_stamp, scenario, mode, seed
                )
                command = [
                    "roslaunch", "uav_sim", "paper_experiment.launch",
                    "scenario:=%s" % scenario,
                    "controller_mode:=%d" % mode,
                    "seed:=%d" % seed,
                    "run_id:=%s" % run_id,
                    "results_root:=%s" % results_root,
                    "gazebo_gui:=%s" % str(arguments.gazebo_gui).lower(),
                    "record_bag:=%s" % str(not arguments.no_bag).lower(),
                    "model_profile:=%s" % arguments.model_profile,
                ]
                if arguments.excel:
                    command.append(
                        "excel_path:=%s"
                        % os.path.abspath(os.path.expanduser(arguments.excel))
                    )
                print("RUN:", " ".join(command), flush=True)
                if arguments.dry_run:
                    return_code = 0
                else:
                    return_code = subprocess.call(command, env=environment)
                run_dir = os.path.join(results_root, run_id)
                manifest_success = False
                manifest_path = os.path.join(run_dir, "manifest.yaml")
                if os.path.isfile(manifest_path):
                    with open(manifest_path, encoding="utf-8") as stream:
                        manifest_success = bool(yaml.safe_load(stream).get("success", False))
                if (
                    not arguments.dry_run
                    and manifest_success
                    and not arguments.skip_analysis
                ):
                    subprocess.call(
                        ["rosrun", "uav_sim", "paper_analyze.py", "--run-dir", run_dir],
                        env=environment,
                    )
                results.append(
                    (run_id, scenario, mode, MODE_NAMES[mode], seed, return_code, manifest_success)
                )
                with open(batch_path, "w", newline="", encoding="utf-8") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(
                        ("run_id", "scenario", "controller_mode", "controller_name", "seed", "return_code", "success")
                    )
                    writer.writerows(results)
                if not manifest_success and not arguments.continue_on_error and not arguments.dry_run:
                    print("Batch stopped after failed run: %s" % run_id, file=sys.stderr)
                    return 1
    print("Batch manifest: %s" % batch_path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
