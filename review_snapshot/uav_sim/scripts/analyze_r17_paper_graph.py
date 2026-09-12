#!/usr/bin/env python3
"""Validate and plot R17 PAPER_GRAPH_ONLY diagnostics."""

import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import yaml


EXPECTED_EDGES = {
    (3, 1), (4, 1), (1, 2), (4, 2),
    (1, 3), (2, 4), (3, 4),
}
EXPECTED_LEADER_LINKS = {(0, 2), (0, 3)}


def load_rows(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def vector(row, prefix):
    return tuple(float(row[prefix + axis]) for axis in ("x", "y", "h"))


def norm(values):
    return math.sqrt(sum(value * value for value in values))


def difference(left, right):
    return tuple(a - b for a, b in zip(left, right))


def finite_rows(rows, excluded=("receiver", "sender", "uav_id")):
    for row in rows:
        for key, value in row.items():
            if key not in excluded and value != "" and not math.isfinite(float(value)):
                return False
    return True


def maximum(errors):
    return max(errors) if errors else float("nan")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("run_directory", type=Path)
    parser.add_argument("output_directory", type=Path)
    arguments = parser.parse_args()

    timing = arguments.run_directory / "timing"
    output = arguments.output_directory
    plots = output / "plots"
    output.mkdir(parents=True, exist_ok=True)
    plots.mkdir(parents=True, exist_ok=True)

    reference_rows = load_rows(timing / "paper_reference_graph.csv")
    edge_rows = load_rows(timing / "paper_edge_error.csv")
    link_rows = load_rows(timing / "paper_link_weight.csv")

    references = defaultdict(list)
    edges = defaultdict(list)
    links = defaultdict(list)
    for row in reference_rows:
        references[int(row["uav_id"])].append(row)
    for row in edge_rows:
        edges[(int(row["sender"]), int(row["receiver"]))].append(row)
    for row in link_rows:
        links[(int(row["sender"]), int(row["receiver"]))].append(row)

    step_counts = {len(rows) for rows in references.values()}
    if len(step_counts) != 1:
        raise RuntimeError("per-UAV paper diagnostic lengths differ")
    control_steps = step_counts.pop()
    if any(len(rows) != control_steps for rows in edges.values()):
        raise RuntimeError("per-edge paper diagnostic lengths differ")
    if any(len(rows) != control_steps for rows in links.values()):
        raise RuntimeError("per-link paper diagnostic lengths differ")

    reference_reconstruction_error = []
    paper_error_identity_error = []
    leader_spread = []
    edge_offset_error = []
    healthy_virtual_error = []
    edge_identity_error = []
    graph_identity_error = []

    for step in range(control_steps):
        leader_vectors = []
        for uav_id in range(1, 5):
            row = references[uav_id][step]
            leader = vector(row, "leader_")
            offset = vector(row, "D_i0_")
            reference = vector(row, "ref_")
            actual = vector(row, "actual_")
            logged_error = vector(row, "paper_error_")
            leader_vectors.append(leader)
            reference_reconstruction_error.append(norm(difference(
                reference, tuple(a + b for a, b in zip(leader, offset)))))
            paper_error_identity_error.append(norm(difference(
                logged_error, difference(actual, reference))))
        mean_leader = tuple(
            sum(item[axis] for item in leader_vectors) / 4.0
            for axis in range(3))
        leader_spread.append(max(
            norm(difference(item, mean_leader)) for item in leader_vectors))

        neighbor_sums = {uav_id: [0.0, 0.0, 0.0] for uav_id in range(1, 5)}
        for sender, receiver in EXPECTED_EDGES:
            row = edges[(sender, receiver)][step]
            receiver_row = references[receiver][step]
            sender_row = references[sender][step]
            expected_offset = difference(
                vector(receiver_row, "D_i0_"), vector(sender_row, "D_i0_"))
            logged_offset = vector(row, "D_ij_")
            edge_offset_error.append(norm(difference(logged_offset, expected_offset)))
            neighbor_actual = vector(row, "neighbor_actual_")
            neighbor_virtual = vector(row, "neighbor_virtual_")
            healthy_virtual_error.append(norm(difference(
                neighbor_virtual, neighbor_actual)))
            expected_edge = difference(
                difference(vector(receiver_row, "actual_"), neighbor_virtual),
                logged_offset)
            logged_edge = vector(row, "edge_error_")
            edge_identity_error.append(norm(difference(logged_edge, expected_edge)))
            weight = float(row["a_hat"])
            for axis in range(3):
                neighbor_sums[receiver][axis] += weight * logged_edge[axis]

        for uav_id in range(1, 5):
            row = references[uav_id][step]
            expected = list(neighbor_sums[uav_id])
            if (0, uav_id) in EXPECTED_LEADER_LINKS:
                leader_weight = float(links[(0, uav_id)][step]["a_hat"])
                tracking_error = vector(row, "paper_error_")
                expected = [
                    value + leader_weight * error
                    for value, error in zip(expected, tracking_error)]
            graph_identity_error.append(norm(difference(
                vector(row, "eg_total_"), expected)))

    convergence_steps = {}
    for link, rows in links.items():
        convergence_steps[str(link)] = next(
            index for index, row in enumerate(rows)
            if abs(float(row["a_hat"]) - 1.0) <= 1e-6)
    worst_convergence_steps = max(convergence_steps.values())
    theoretical_bound = math.pi * 2.5 / (2.0 * math.sqrt(0.6 * 0.4))

    unique_times = sorted({float(row["time"]) for row in references[1]})
    summary = {
        "run_id": arguments.run_directory.name,
        "mode": "PAPER_GRAPH_ONLY",
        "control_output": "LEGACY_BASELINE",
        "control_compute_samples_per_uav": control_steps,
        "unique_reference_times": len(unique_times),
        "diagnostic_time_first_s": unique_times[0],
        "diagnostic_time_last_s": unique_times[-1],
        "finite": {
            "paper_reference_graph": finite_rows(reference_rows),
            "paper_edge_error": finite_rows(edge_rows),
            "paper_link_weight": finite_rows(link_rows),
        },
        "reference_reconstruction_max_error_m": maximum(reference_reconstruction_error),
        "single_leader_cross_uav_spread_max_m": maximum(leader_spread),
        "paper_error_identity_max_error_m": maximum(paper_error_identity_error),
        "edge_offset_identity_max_error_m": maximum(edge_offset_error),
        "healthy_virtual_neighbor_max_error_m": maximum(healthy_virtual_error),
        "edge_error_identity_max_error_m": maximum(edge_identity_error),
        "graph_sum_identity_max_error_m": maximum(graph_identity_error),
        "observed_edges": [list(item) for item in sorted(edges)],
        "expected_edges": [list(item) for item in sorted(EXPECTED_EDGES)],
        "observed_links_including_leader": [list(item) for item in sorted(links)],
        "dos_active_values": sorted({int(row["dos_active"]) for row in edge_rows}),
        "actual_link_values": sorted({float(row["a_actual"]) for row in link_rows}),
        "paper_tracking_rmse_m": {
            "UAV%d" % uav_id: math.sqrt(sum(
                norm(vector(row, "paper_error_")) ** 2 for row in rows
            ) / len(rows))
            for uav_id, rows in sorted(references.items())
        },
        "paper_graph_error_rmse_m": {
            "UAV%d" % uav_id: math.sqrt(sum(
                norm(vector(row, "eg_total_")) ** 2 for row in rows
            ) / len(rows))
            for uav_id, rows in sorted(references.items())
        },
        "ahat_final_range": [
            min(float(rows[-1]["a_hat"]) for rows in links.values()),
            max(float(rows[-1]["a_hat"]) for rows in links.values()),
        ],
        "ahat_worst_convergence_steps_1e_6": worst_convergence_steps,
        "ahat_worst_convergence_time_at_50hz_s": worst_convergence_steps / 50.0,
        "ahat_theoretical_fixed_time_bound_s": theoretical_bound,
        "pass": False,
    }
    summary["pass"] = all(summary["finite"].values()) and all((
        summary["reference_reconstruction_max_error_m"] < 1e-10,
        summary["single_leader_cross_uav_spread_max_m"] < 1e-10,
        summary["paper_error_identity_max_error_m"] < 1e-10,
        summary["edge_offset_identity_max_error_m"] < 1e-10,
        summary["healthy_virtual_neighbor_max_error_m"] < 1e-10,
        summary["edge_error_identity_max_error_m"] < 1e-10,
        summary["graph_sum_identity_max_error_m"] < 1e-10,
        set(edges) == EXPECTED_EDGES,
        set(links) == EXPECTED_EDGES | EXPECTED_LEADER_LINKS,
        summary["dos_active_values"] == [0],
        summary["actual_link_values"] == [1.0],
        summary["ahat_final_range"] == [1.0, 1.0],
        summary["ahat_worst_convergence_time_at_50hz_s"] <= theoretical_bound,
    ))

    with (output / "paper_graph_validation.yaml").open("w") as stream:
        yaml.safe_dump(summary, stream, sort_keys=False)

    fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
    for uav_id, rows in sorted(references.items()):
        times = [float(row["time"]) for row in rows]
        for axis, suffix in enumerate(("x", "y", "h")):
            axes[axis].plot(times, [float(row["paper_error_" + suffix]) for row in rows],
                            label="UAV%d" % uav_id, linewidth=0.9)
            axes[axis].set_ylabel("e_%s [m]" % suffix)
            axes[axis].grid(True, alpha=0.3)
    axes[0].legend(ncol=4)
    axes[-1].set_xlabel("Experiment time [s]")
    fig.suptitle("R17 paper tracking error: X_i - X_0 - D_i0")
    fig.tight_layout()
    fig.savefig(plots / "paper_tracking_error_xyz_0_30.png", dpi=160)
    plt.close(fig)

    fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
    for uav_id, rows in sorted(references.items()):
        times = [float(row["time"]) for row in rows]
        for axis, suffix in enumerate(("x", "y", "h")):
            axes[axis].plot(times, [float(row["eg_total_" + suffix]) for row in rows],
                            label="UAV%d" % uav_id, linewidth=0.9)
            axes[axis].set_ylabel("eg_%s [m]" % suffix)
            axes[axis].grid(True, alpha=0.3)
    axes[0].legend(ncol=4)
    axes[-1].set_xlabel("Experiment time [s]")
    fig.suptitle("R17 unnormalized cooperative graph error")
    fig.tight_layout()
    fig.savefig(plots / "graph_error_xyz_0_30.png", dpi=160)
    plt.close(fig)

    fig, axis = plt.subplots(figsize=(12, 5))
    for link, rows in sorted(links.items()):
        axis.plot([index / 50.0 for index in range(len(rows))],
                  [float(row["a_hat"]) for row in rows],
                  label="%d->%d" % link, linewidth=1.0)
    axis.axvline(theoretical_bound, color="black", linestyle="--",
                 linewidth=1.0, label="theoretical bound")
    axis.set(xlabel="Estimator integration time [s]", ylabel="a_hat",
             title="R17 Eq. (19) nominal link-weight convergence")
    axis.grid(True, alpha=0.3)
    axis.legend(ncol=5, fontsize=8)
    fig.tight_layout()
    fig.savefig(plots / "paper_link_weight_nominal_0_30.png", dpi=160)
    plt.close(fig)

    print(yaml.safe_dump(summary, sort_keys=False))
    return 0 if summary["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
