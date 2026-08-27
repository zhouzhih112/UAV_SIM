#!/usr/bin/env python3
"""CLI entry point for the Python port of the MATLAB ACO planner."""

import argparse
import os
import sys
import time

from aco_swarm_bridge.aco_python import (
    AcoConfig, export_result, publish_payload, run_aco,
)


def _csv_ints(value):
    try:
        return tuple(int(item.strip()) for item in value.split(",") if item.strip())
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--uav-count", type=int, default=8)
    parser.add_argument("--ant-count", type=int, default=6)
    parser.add_argument("--iterations", type=int, default=12)
    parser.add_argument("--stage-iterations", type=_csv_ints, default=(3, 6, 9, 12))
    parser.add_argument("--path-steps", type=_csv_ints, default=(6, 8, 10, 12))
    parser.add_argument("--min-lookahead", type=int, default=1)
    parser.add_argument("--max-lookahead", type=int, default=3)
    parser.add_argument("--lookahead-gain", type=float, default=1.5)
    parser.add_argument("--goal-cluster-size", type=int, default=6)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--meters-per-cell", type=float, default=125.0)
    parser.add_argument("--altitude", type=float, default=30.0)
    parser.add_argument("--spawn-spacing", type=float, default=10.0)
    parser.add_argument("--host", default=os.environ.get("ACO_DISPATCHER_HOST", "127.0.0.1"))
    parser.add_argument("--port", type=int, default=15000)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--no-publish", action="store_true")
    args = parser.parse_args()

    config = AcoConfig(
        uav_count=args.uav_count, ant_count=args.ant_count,
        iterations=args.iterations, stage_iterations=args.stage_iterations,
        path_steps=args.path_steps, min_lookahead=args.min_lookahead,
        max_lookahead=args.max_lookahead, lookahead_gain=args.lookahead_gain,
        goal_cluster_size=args.goal_cluster_size, random_seed=args.seed,
        meters_per_cell=args.meters_per_cell, flight_altitude_m=args.altitude,
        spawn_spacing_m=args.spawn_spacing, dispatcher_host=args.host,
        dispatcher_port=args.port, publish_tcp=not args.no_publish,
        output_dir=args.output_dir,
    )
    started = time.monotonic()

    def progress(iteration, total, score):
        print("PROGRESS %d/%d best_score=%.6f" % (iteration, total, score), flush=True)

    result = run_aco(config, progress=progress)
    payload, json_path, xlsx_path = export_result(result, config)
    print("RESULT json=%s" % json_path, flush=True)
    print("RESULT excel=%s" % xlsx_path, flush=True)
    print("RESULT coverage=%.6f targets=%d elapsed=%.3fs" %
          (result["coverage"], result["discovered_targets"],
           time.monotonic() - started), flush=True)
    if config.publish_tcp:
        ack = publish_payload(payload, config)
        print("PUBLISHED %d paths" % len(ack.get("published", [])), flush=True)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as exc:
        print("ERROR %s" % exc, file=sys.stderr, flush=True)
        raise
