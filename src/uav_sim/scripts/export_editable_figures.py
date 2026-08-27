#!/usr/bin/env python3
"""Export the final GUI-style result plots as vector files and MATLAB data."""

import argparse
import bisect
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.io import savemat

from analyze_gazebo_results import analyse
from uav_sim.excel_workbook import UAV_NAMES


COLORS = ("#0072BD", "#D98200", "#7E57C2", "#009E73")
DOS_EVENTS = (
    (10.0, 17.0, "DoS01 a41"),
    (15.0, 22.0, "DoS02 a02"),
    (20.0, 28.0, "DoS03 a13"),
    (35.0, 42.0, "DoS04 a24"),
    (40.0, 48.0, "DoS05 a31"),
    (50.0, 57.0, "DoS06 a42"),
    (65.0, 71.0, "DoS07 a03"),
)
FAULT_EVENTS = (
    (30.0, 90.0, "UAV1 fault"),
    (45.0, 90.0, "UAV2 fault"),
    (55.0, 90.0, "UAV3 fault"),
)


def aligned_arrays(references, actual, reference_times, series):
    times = np.asarray([row["Time"] for row in actual[UAV_NAMES[0]]])
    mask = times >= 8.0 - 1e-9
    times = times[mask]
    result = {"time": times}
    for field in ("V", "chi", "h"):
        actual_values = []
        reference_values = []
        for name in UAV_NAMES:
            rows = actual[name]
            current_actual = np.asarray([row[field] for row in rows])[mask]
            current_reference = []
            for time_value in times:
                index = bisect.bisect_right(
                    reference_times, float(time_value) + 1e-9
                ) - 1
                index = max(0, min(index, len(reference_times) - 1))
                current_reference.append(references[name][index][field])
            actual_values.append(current_actual)
            reference_values.append(np.asarray(current_reference))
        result["actual_%s" % field] = np.column_stack(actual_values)
        result["reference_%s" % field] = np.column_stack(reference_values)
    result["tracking_error"] = np.column_stack(
        [np.asarray(series[name]["tracking"]) for name in UAV_NAMES]
    )
    result["formation_error"] = np.column_stack(
        [np.asarray(series[name]["formation"]) for name in UAV_NAMES]
    )
    return result


def shade_events(axis, eps_mode=False):
    dos_color = "#FFF4DC" if eps_mode else "#F59E0B"
    fault_colors = (
        "#FCE8E8" if eps_mode else "#EF4444",
        "#F9DADA" if eps_mode else "#EF4444",
        "#F6CCCC" if eps_mode else "#EF4444",
    )
    for start, end, _label in DOS_EVENTS:
        axis.axvspan(
            start, end, color=dos_color,
            alpha=1.0 if eps_mode else 0.08, linewidth=0, zorder=0,
        )
    for event_index, (start, end, _label) in enumerate(FAULT_EVENTS):
        axis.axvspan(
            start, end, color=fault_colors[event_index],
            alpha=1.0 if eps_mode else 0.035, linewidth=0, zorder=0,
        )


def plot_reference_actual(axis, data, field, ylabel, eps_mode=False):
    shade_events(axis, eps_mode=eps_mode)
    for index, name in enumerate(UAV_NAMES):
        axis.plot(
            data["time"], data["reference_%s" % field][:, index],
            "--", color=COLORS[index], linewidth=1.0,
            label="%s reference" % name,
        )
        axis.plot(
            data["time"], data["actual_%s" % field][:, index],
            "-", color=COLORS[index], linewidth=1.15,
            label="%s actual" % name,
        )
    axis.set_ylabel(ylabel)
    axis.set_xlim(8.0, 90.0)
    axis.grid(True, color="#D1D5DB", linewidth=0.5, alpha=0.6)


def plot_error(axis, data, field, ylabel, eps_mode=False, fixed_limit=False):
    shade_events(axis, eps_mode=eps_mode)
    for index, name in enumerate(UAV_NAMES):
        axis.plot(
            data["time"], data[field][:, index],
            color=COLORS[index], linewidth=1.1, label=name,
        )
    axis.set_ylabel(ylabel)
    axis.set_xlim(8.0, 90.0)
    if fixed_limit:
        axis.set_ylim(0.0, 20.0)
    else:
        axis.set_ylim(bottom=0.0)
    axis.grid(True, color="#D1D5DB", linewidth=0.5, alpha=0.6)


def add_event_labels(axis):
    top = axis.get_ylim()[1]
    for start, _end, label in DOS_EVENTS:
        axis.text(
            start + 0.15, top * 0.985, label,
            rotation=90, va="top", ha="left", fontsize=6.5,
            color="#A66300", clip_on=True,
        )
    for start, _end, label in FAULT_EVENTS:
        axis.text(
            start + 0.15, top * 0.985, label,
            rotation=90, va="top", ha="left", fontsize=6.5,
            color="#B42318", clip_on=True,
        )


def save_all_formats(figure, base_path):
    figure.savefig(base_path + ".eps", format="eps", bbox_inches="tight")
    figure.savefig(base_path + ".svg", format="svg", bbox_inches="tight")
    figure.savefig(base_path + ".pdf", format="pdf", bbox_inches="tight")


def create_combined(data, output_dir, eps_mode=False):
    figure, axes = plt.subplots(5, 1, figsize=(13.0, 12.0), sharex=True)
    plot_reference_actual(axes[0], data, "V", r"$V$ (m/s)", eps_mode)
    plot_reference_actual(axes[1], data, "chi", r"$\chi$ (rad)", eps_mode)
    plot_reference_actual(axes[2], data, "h", r"$h$ (m)", eps_mode)
    plot_error(
        axes[3], data, "tracking_error", "tracking error (m)",
        eps_mode, fixed_limit=True,
    )
    plot_error(
        axes[4], data, "formation_error", "formation error (m)",
        eps_mode, fixed_limit=True,
    )
    axes[0].legend(ncol=4, fontsize=7.5, loc="upper right")
    axes[3].legend(ncol=4, fontsize=8, loc="upper right")
    axes[4].legend(ncol=4, fontsize=8, loc="upper right")
    axes[4].set_xlabel("Experiment time (s)")
    add_event_labels(axes[0])
    figure.suptitle(
        "Four-VTOL Closed-Loop Response under DoS and Actuator Faults\n"
        "dashed: Excel reference; solid: PX4/Gazebo actual",
        fontsize=13,
    )
    figure.tight_layout(rect=(0, 0, 1, 0.965))
    suffix = "_eps_palette" if eps_mode else ""
    save_all_formats(
        figure, os.path.join(output_dir, "combined_5panel_editable" + suffix)
    )
    plt.close(figure)


def create_individual(data, output_dir, eps_mode=False):
    specifications = (
        ("speed_V", "V", r"$V$ (m/s)", "Speed Magnitude", True),
        ("course_chi", "chi", r"$\chi$ (rad)", "Course Angle", True),
        ("altitude_h", "h", r"$h$ (m)", "Altitude", True),
        (
            "tracking_error", "tracking_error", "tracking error (m)",
            "Three-Dimensional Tracking Error", False,
        ),
        (
            "formation_error", "formation_error", "formation error (m)",
            "Formation Error", False,
        ),
    )
    for filename, field, ylabel, title, is_reference_plot in specifications:
        figure, axis = plt.subplots(figsize=(10.5, 4.4))
        if is_reference_plot:
            plot_reference_actual(axis, data, field, ylabel, eps_mode)
            axis.legend(ncol=4, fontsize=8, loc="best")
        else:
            plot_error(axis, data, field, ylabel, eps_mode, fixed_limit=False)
            axis.legend(ncol=4, fontsize=8, loc="best")
        axis.set_xlabel("Experiment time (s)")
        axis.set_title(title)
        figure.tight_layout()
        suffix = "_eps_palette" if eps_mode else ""
        save_all_formats(
            figure, os.path.join(output_dir, filename + "_editable" + suffix)
        )
        plt.close(figure)


def write_matlab_data(data, output_dir):
    payload = dict(data)
    payload["uav_names"] = np.asarray(UAV_NAMES, dtype=object)
    payload["dos_events"] = np.asarray(
        [[start, end] for start, end, _label in DOS_EVENTS], dtype=float
    )
    payload["fault_events"] = np.asarray(
        [[start, end] for start, end, _label in FAULT_EVENTS], dtype=float
    )
    savemat(
        os.path.join(output_dir, "uav_plot_data.mat"),
        payload,
        do_compression=True,
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--reference", required=True)
    parser.add_argument("--export-dir", required=True)
    parser.add_argument("--output-dir", required=True)
    arguments = parser.parse_args()
    output_dir = os.path.abspath(os.path.expanduser(arguments.output_dir))
    os.makedirs(output_dir, exist_ok=True)
    references, actual, reference_times, series, _metrics = analyse(
        os.path.abspath(os.path.expanduser(arguments.reference)),
        os.path.abspath(os.path.expanduser(arguments.export_dir)),
    )
    data = aligned_arrays(references, actual, reference_times, series)
    plt.rcParams.update(
        {
            "font.family": "DejaVu Sans",
            "font.size": 9.5,
            "axes.linewidth": 0.8,
            "pdf.fonttype": 42,
            "ps.fonttype": 42,
            "svg.fonttype": "none",
        }
    )
    # EPS does not support transparency, so use a dedicated opaque pastel
    # palette for EPS while retaining transparent event bands in SVG/PDF.
    create_combined(data, output_dir, eps_mode=False)
    create_combined(data, output_dir, eps_mode=True)
    create_individual(data, output_dir, eps_mode=False)
    create_individual(data, output_dir, eps_mode=True)
    write_matlab_data(data, output_dir)
    print(output_dir)


if __name__ == "__main__":
    main()
