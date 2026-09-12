#!/usr/bin/env python3
"""Audit whether four workbook references come from one virtual leader."""

import argparse
import csv
import json
import math
import os

from uav_sim.excel_workbook import DEFAULT_WORKBOOK, UAV_NAMES, load_workbook
from uav_sim.paper_rftcc.reference import leader_candidate


def percentile(values, probability):
    ordered = sorted(values)
    location = (len(ordered) - 1) * float(probability)
    lower = int(location)
    upper = min(lower + 1, len(ordered) - 1)
    return ordered[lower] + (
        ordered[upper] - ordered[lower]
    ) * (location - lower)


def audit(excel_path):
    workbook = load_workbook(excel_path)
    rows = []
    series = {name: [] for name in ("x", "y", "z", "norm")}
    for sample_index in range(len(workbook[UAV_NAMES[0]])):
        candidates = []
        for uav_id, name in enumerate(UAV_NAMES):
            row = workbook[name][sample_index]
            candidates.append(
                leader_candidate((row["x"], row["y"], row["h"]), uav_id)
            )
        spread = tuple(
            max(value[axis] for value in candidates)
            - min(value[axis] for value in candidates)
            for axis in range(3)
        )
        norm = math.sqrt(sum(value * value for value in spread))
        values = spread + (norm,)
        for name, value in zip(series, values):
            series[name].append(value)
        rows.append((workbook[UAV_NAMES[0]][sample_index]["Time"],) + values)
    summary = {
        name: {
            "max": max(values),
            "p95": percentile(values, 0.95),
            "rms": math.sqrt(sum(value * value for value in values) / len(values)),
        }
        for name, values in series.items()
    }
    return rows, summary


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--excel", default=os.path.join("data", DEFAULT_WORKBOOK))
    parser.add_argument("--output", required=True)
    parser.add_argument("--summary")
    args = parser.parse_args()
    rows, summary = audit(args.excel)
    output = os.path.abspath(args.output)
    os.makedirs(os.path.dirname(output), exist_ok=True)
    with open(output, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow((
            "time", "leader_candidate_spread_x",
            "leader_candidate_spread_y", "leader_candidate_spread_z",
            "leader_candidate_spread_norm",
        ))
        writer.writerows(rows)
    if args.summary:
        with open(args.summary, "w", encoding="utf-8") as stream:
            json.dump(summary, stream, indent=2, sort_keys=True)
            stream.write("\n")
    print(json.dumps(summary, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
