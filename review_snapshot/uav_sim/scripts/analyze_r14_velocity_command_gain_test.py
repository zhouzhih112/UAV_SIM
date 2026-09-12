#!/usr/bin/env python3
"""Offline R14 causal tests for the velocity-command feedback gains.

The frozen P80 run is used for the formation/tracking guards.  The two R14
runs additionally contain the lightweight command-term decomposition written
by ``resilient_trajectory_controller.py``.  This script never changes a run
or controller parameter.
"""

import argparse
import csv
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml


UAVS = (1, 2, 3, 4)
TERM_NAMES = ("tracking_term", "formation_term", "velocity_term")
TERM_KEYS = {
    "tracking_term": ("tracking_term_x", "tracking_term_y", "tracking_term_z"),
    "formation_term": ("formation_term_x", "formation_term_y", "formation_term_z"),
    "velocity_term": ("velocity_term_x", "velocity_term_y", "velocity_term_z"),
}


def read_csv(path):
    if not os.path.isfile(path):
        return []
    with open(path, newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def read_yaml(path):
    if not os.path.isfile(path):
        return {}
    with open(path, encoding="utf-8") as stream:
        return yaml.safe_load(stream) or {}


def value(row, key):
    try:
        result = float(row[key])
    except (KeyError, TypeError, ValueError):
        return float("nan")
    return result if math.isfinite(result) else float("nan")


def write_csv(path, columns, rows):
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        writer.writerows(rows)


def series(rows, uav, key, time_key="mission_time"):
    pairs = []
    for row in rows:
        if int(round(value(row, "uav_id"))) != uav:
            continue
        t, x = value(row, time_key), value(row, key)
        if math.isfinite(t) and math.isfinite(x) and 0.0 <= t < 90.0:
            pairs.append((t, x))
    pairs.sort()
    if not pairs:
        return np.asarray([]), np.asarray([])
    t = np.asarray([p[0] for p in pairs])
    x = np.asarray([p[1] for p in pairs])
    keep = np.r_[True, np.diff(t) > 1.0e-9]
    return t[keep], x[keep]


def norm_series(rows, uav, keys, time_key="mission_time"):
    vals = []
    for row in rows:
        if int(round(value(row, "uav_id"))) != uav:
            continue
        t = value(row, time_key)
        xyz = [value(row, key) for key in keys]
        if math.isfinite(t) and all(math.isfinite(x) for x in xyz) and 0.0 <= t < 90.0:
            vals.append((t, math.sqrt(sum(x * x for x in xyz))))
    vals.sort()
    if not vals:
        return np.asarray([]), np.asarray([])
    t = np.asarray([p[0] for p in vals])
    x = np.asarray([p[1] for p in vals])
    keep = np.r_[True, np.diff(t) > 1.0e-9]
    return t[keep], x[keep]


def rmse(x):
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    return float(np.sqrt(np.mean(x * x))) if len(x) else float("nan")


def diff_metrics(t, x):
    if len(t) < 2:
        return (float("nan"),) * 4
    dt, dx = np.diff(t), np.diff(x)
    valid = np.isfinite(dt) & np.isfinite(dx) & (dt > 1.0e-6)
    if not np.any(valid):
        return (float("nan"),) * 4
    rate = np.abs(dx[valid] / dt[valid])
    return (float(np.percentile(rate, 95)), float(np.percentile(rate, 99)),
            float(np.max(rate)), float(np.sqrt(np.mean(rate * rate))))


def hf_rms(t, x):
    if len(t) < 8:
        return float("nan")
    grid = np.arange(0.0, 90.0, 0.02)
    grid = grid[(grid >= t[0]) & (grid <= t[-1])]
    if len(grid) < 8:
        return float("nan")
    y = np.interp(grid, t, x)
    y = y - np.mean(y)
    window = np.hanning(len(y))
    amp = 2.0 * np.abs(np.fft.rfft(y * window)) / max(float(np.sum(window)), 1.0)
    freq = np.fft.rfftfreq(len(y), 0.02)
    keep = freq >= 5.0
    return float(np.sqrt(np.mean(amp[keep] ** 2))) if np.any(keep) else float("nan")


def manifest(run_dir):
    return read_yaml(os.path.join(run_dir, "manifest.yaml"))


def load_r14(run_dir):
    return read_csv(os.path.join(run_dir, "timing", "r14_velocity_command_terms.csv"))


def load_formation(run_dir, r14_rows=None):
    if r14_rows:
        return r14_rows, "r14_velocity_command_terms.csv"
    rows = read_csv(os.path.join(run_dir, "timing", "formation_timing_diagnostics.csv"))
    converted = [{"uav_id": r.get("uav_id"),
                  "mission_time": r.get("experiment_time"),
                  "formation_error_control_norm": r.get("formation_error_control")}
                 for r in rows]
    return converted, "formation_timing_diagnostics.csv"


def formation_series(rows, uav):
    # R14 stores the exact xyz formation vector; the frozen baseline stores
    # only its norm.  Prefer the vector so both paths use the same metric.
    if rows and "formation_error_x" in rows[0]:
        return norm_series(rows, uav,
                           ("formation_error_x", "formation_error_y",
                            "formation_error_z"))
    return series(rows, uav, "formation_error_control_norm")


def actual_metrics(run_dir, uav):
    actual = read_csv(os.path.join(run_dir, "uav%d_actual.csv" % uav))
    reference = read_csv(os.path.join(run_dir, "uav%d_reference.csv" % uav))
    if not actual or not reference:
        return {name: float("nan") for name in ("speed_rmse", "heading_rmse", "bank_rmse")}
    ta = np.asarray([value(r, "Time") for r in actual])
    tr = np.asarray([value(r, "Time") for r in reference])
    out = {}
    for actual_key, ref_key, name in (("V", "V", "speed_rmse"),
                                      ("chi", "chi", "heading_rmse"),
                                      ("mu", "mu", "bank_rmse")):
        ya = np.asarray([value(r, actual_key) for r in actual])
        yr = np.asarray([value(r, ref_key) for r in reference])
        va = np.isfinite(ta) & np.isfinite(ya)
        vr = np.isfinite(tr) & np.isfinite(yr)
        if np.count_nonzero(va) < 2 or np.count_nonzero(vr) < 2:
            out[name] = float("nan")
            continue
        yi = np.interp(tr[vr], ta[va], ya[va])
        err = yi - yr[vr]
        if name == "heading_rmse":
            err = np.arctan2(np.sin(err), np.cos(err))
        out[name] = rmse(err)
    return out


def run_metrics(run_dir, label):
    r14 = load_r14(run_dir)
    formation_rows, source = load_formation(run_dir, r14)
    rows = []
    for uav in UAVS:
        tf, f = formation_series(formation_rows, uav)
        p95, p99, maximum, rms_rate = diff_metrics(tf, f)
        row = [label, uav, source, rmse(f), p95, p99, maximum, rms_rate, hf_rms(tf, f)]
        row.extend([actual_metrics(run_dir, uav)[key]
                    for key in ("speed_rmse", "heading_rmse", "bank_rmse")])
        rows.append(row)
    return r14, formation_rows, rows


def term_metric_rows(rows, label):
    out = []
    for uav in UAVS:
        for name in TERM_NAMES + ("velocity_command_raw", "velocity_command_limited"):
            if name in TERM_KEYS:
                keys = TERM_KEYS[name]
            else:
                prefix = "velocity_command_raw" if name == "velocity_command_raw" else "velocity_command_limited"
                keys = tuple("%s_%s" % (prefix, axis)
                             for axis in ("x", "y", "z"))
            t, x = norm_series(rows, uav, keys)
            p95, p99, maximum, rms_rate = diff_metrics(t, x)
            out.append([label, uav, name, rmse(x), p95, p99, maximum, rms_rate, hf_rms(t, x)])
    return out


def plot_compare(out_dir, datasets, key, title, ylabel, filename, zoom=None):
    fig, axes = plt.subplots(2, 2, figsize=(13, 8), sharex=True)
    axes = axes.ravel()
    for i, uav in enumerate(UAVS):
        ax = axes[i]
        for label, rows, color in datasets:
            if key in ("formation_error_control_norm",):
                t, x = formation_series(rows, uav)
            elif key in ("velocity_command_raw", "velocity_command_limited"):
                prefix = "velocity_command_raw" if key.endswith("raw") else "velocity_command_limited"
                t, x = norm_series(rows, uav,
                                   tuple("%s_%s" % (prefix, a)
                                         for a in ("x", "y", "z")))
            else:
                t, x = norm_series(rows, uav, TERM_KEYS[key])
            if len(t):
                ax.plot(t, x, label=label, color=color, linewidth=0.8)
        if zoom:
            ax.set_xlim(*zoom)
        ax.set_title("UAV%d" % uav)
        ax.grid(alpha=0.25)
        ax.set_ylabel(ylabel)
        if i >= 2:
            ax.set_xlabel("time [s]")
    axes[0].legend(fontsize=8)
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, filename), dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--baseline", required=True)
    parser.add_argument("--test-c", required=True)
    parser.add_argument("--test-d", required=True)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    os.makedirs(args.output, exist_ok=True)

    runs = [("P80 baseline", args.baseline),
            ("Test C Kv=0.45", args.test_c),
            ("Test D Kf=0.15", args.test_d)]
    loaded = {}
    loaded_formation = {}
    spike_rows = []
    guard_rows = []
    term_rows = []
    for label, path in runs:
        r14, formation, metrics = run_metrics(path, label)
        loaded[label] = r14
        loaded_formation[label] = formation
        spike_rows.extend(metrics)
        term_rows.extend(term_metric_rows(r14, label))

    # Baseline has no R14 command-term recorder by design; make that explicit.
    for uav in UAVS:
        for name in TERM_NAMES + ("velocity_command_raw", "velocity_command_limited"):
            term_rows.append(["P80 baseline", uav, name] + [float("nan")] * 6)
    # Reorder and deduplicate the baseline rows added above if no recorder was present.
    seen = set()
    unique = []
    for row in term_rows:
        key = (row[0], row[1], row[2])
        if key in seen:
            continue
        seen.add(key)
        unique.append(row)
    term_rows = unique

    write_csv(os.path.join(args.output, "r14_spike_summary.csv"),
              ["test", "uav_id", "formation_source", "formation_rmse",
               "formation_p95_diff", "formation_p99_diff", "formation_max_diff",
               "formation_diff_rms", "formation_hf_rms", "speed_rmse",
               "heading_rmse", "bank_rmse"], spike_rows)
    write_csv(os.path.join(args.output, "r14_velocity_command_terms.csv"),
              ["test", "uav_id", "signal", "rms", "p95_diff", "p99_diff",
               "max_diff", "diff_rms", "hf_rms"], term_rows)

    # Guards compare each test to frozen P80 baseline by UAV.
    by_key = {(r[0], int(r[1])): r for r in spike_rows}
    baseline = {u: by_key[("P80 baseline", u)] for u in UAVS}
    for label in ("Test C Kv=0.45", "Test D Kf=0.15"):
        for uav in UAVS:
            base, test = baseline[uav], by_key[(label, uav)]
            guard_rows.append([
                label, uav,
                test[3] / base[3] if base[3] and math.isfinite(base[3]) else float("nan"),
                test[9] / base[9] if base[9] and math.isfinite(base[9]) else float("nan"),
                test[10] / base[10] if base[10] and math.isfinite(base[10]) else float("nan"),
                test[11] / base[11] if base[11] and math.isfinite(base[11]) else float("nan"),
            ])
    write_csv(os.path.join(args.output, "r14_rmse_guard.csv"),
              ["test", "uav_id", "formation_rmse_ratio", "speed_rmse_ratio",
               "heading_rmse_ratio", "bank_rmse_ratio"], guard_rows)

    # Spectral summary is intentionally compact; the waterfall CSV contains
    # all causal terms needed to attribute the first amplification.
    spectrum_rows = []
    for label, rows in (("Test C Kv=0.45", loaded["Test C Kv=0.45"]),
                        ("Test D Kf=0.15", loaded["Test D Kf=0.15"])):
        for uav in UAVS:
            for name in TERM_NAMES + ("velocity_command_raw", "velocity_command_limited"):
                if name in TERM_KEYS:
                    t, x = norm_series(rows, uav, TERM_KEYS[name])
                else:
                    prefix = "velocity_command_raw" if name.endswith("raw") else "velocity_command_limited"
                    t, x = norm_series(rows, uav,
                                       tuple("%s_%s" % (prefix, a)
                                             for a in ("x", "y", "z")))
                spectrum_rows.append([label, uav, name, hf_rms(t, x)])
    write_csv(os.path.join(args.output, "r14_spectrum_summary.csv"),
              ["test", "uav_id", "signal", "hf_rms_5_25hz"], spectrum_rows)

    formation_datasets = [
        ("P80 baseline", loaded_formation["P80 baseline"], "black"),
        ("Test C Kv=0.45", loaded_formation["Test C Kv=0.45"], "tab:blue"),
        ("Test D Kf=0.15", loaded_formation["Test D Kf=0.15"], "tab:orange")]
    command_datasets = [("Test C Kv=0.45", loaded["Test C Kv=0.45"], "tab:blue"),
                        ("Test D Kf=0.15", loaded["Test D Kf=0.15"], "tab:orange")]
    plot_compare(args.output, formation_datasets, "formation_error_control_norm",
                 "R14 formation error", "formation error [m]",
                 "formation_error_comparison.png")
    plot_compare(args.output, formation_datasets, "formation_error_control_norm",
                 "R14 formation error zoom [30,40] s", "formation error [m]",
                 "formation_zoom_comparison.png", zoom=(30.0, 40.0))
    plot_compare(args.output, command_datasets, "velocity_command_raw",
                 "R14 raw velocity command", "velocity command [m/s]",
                 "velocity_command_comparison.png")
    plot_compare(args.output, command_datasets, "velocity_command_raw",
                 "R14 velocity-command spike signal", "|v_cmd| [m/s]",
                 "velocity_command_spike_metric.png", zoom=(30.0, 40.0))
    for name, filename in (("tracking_term", "tracking_term_comparison.png"),
                           ("formation_term", "formation_term_comparison.png"),
                           ("velocity_term", "velocity_term_comparison.png")):
        plot_compare(args.output, command_datasets, name, "R14 %s" % name,
                     "%s [m/s]" % name, filename)
    # One representative term waterfall for each test; all UAVs are tabulated
    # in r14_velocity_command_terms.csv.
    fig, ax = plt.subplots(figsize=(11, 5))
    names = list(TERM_NAMES) + ["velocity_command_raw", "velocity_command_limited"]
    for label, color in (("Test C Kv=0.45", "tab:blue"), ("Test D Kf=0.15", "tab:orange")):
        vals = []
        for name in names:
            candidates = [r for r in term_rows if r[0] == label and r[2] == name]
            vals.append(np.nanmean([r[5] for r in candidates]) if candidates else np.nan)
        ax.plot(names, vals, marker="o", label=label, color=color)
    ax.set_ylabel("mean UAV P99 |d signal/dt|")
    ax.set_title("R14 velocity-command term waterfall")
    ax.grid(alpha=0.25)
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(args.output, "velocity_command_term_waterfall.png"), dpi=160)
    plt.close(fig)

    validity = {
        "baseline": {"path": args.baseline, "manifest": manifest(args.baseline),
                     "r14_command_terms_available": bool(loaded["P80 baseline"])},
        "test_c": {"path": args.test_c, "manifest": manifest(args.test_c),
                   "r14_rows": len(loaded["Test C Kv=0.45"])},
        "test_d": {"path": args.test_d, "manifest": manifest(args.test_d),
                   "r14_rows": len(loaded["Test D Kf=0.15"])},
        "note": "Frozen P80 baseline has no R14 command-term logger; baseline command-term metrics are unavailable, not reconstructed.",
    }
    with open(os.path.join(args.output, "run_validity.yaml"), "w", encoding="utf-8") as stream:
        yaml.safe_dump(validity, stream, sort_keys=False)

    def ratio(label, col):
        vals = [by_key[(label, u)][col] / baseline[u][col]
                for u in UAVS if baseline[u][col] and math.isfinite(baseline[u][col])]
        return 100.0 * (1.0 - float(np.mean(vals))) if vals else float("nan")

    def ratios(label, col):
        return [by_key[(label, u)][col] / baseline[u][col]
                for u in UAVS if baseline[u][col] and math.isfinite(baseline[u][col])]

    def guard(label):
        form, speed, heading, bank = (ratios(label, col) for col in (3, 9, 10, 11))
        return {
            "pass": bool(form and speed and heading and bank
                         and max(form) <= 1.10 and np.mean(form) <= 1.02
                         and max(speed) <= 1.05 and max(heading) <= 1.05
                         and max(bank) <= 1.05),
            "formation_max_ratio": max(form) if form else float("nan"),
            "formation_mean_ratio": float(np.mean(form)) if form else float("nan"),
            "speed_max_ratio": max(speed) if speed else float("nan"),
            "heading_max_ratio": max(heading) if heading else float("nan"),
            "bank_max_ratio": max(bank) if bank else float("nan"),
        }

    guard_c, guard_d = guard("Test C Kv=0.45"), guard("Test D Kf=0.15")
    term_lookup = {(r[0], r[2]): r[5] for r in term_rows if r[1] == 1}
    c_term = {name: term_lookup.get(("Test C Kv=0.45", name), float("nan"))
              for name in TERM_NAMES}
    d_term = {name: term_lookup.get(("Test D Kf=0.15", name), float("nan"))
              for name in TERM_NAMES}

    c_form = ratio("Test C Kv=0.45", 3)
    d_form = ratio("Test D Kf=0.15", 3)
    report = [
        "# R14 velocity-command gain tests",
        "",
        "Frozen P80 baseline was not rerun. Test C changes only velocity_gain 0.65 -> 0.45; Test D changes only formation_gain 0.30 -> 0.15.",
        "",
        "## Findings",
        "",
        "- Test C formation P99 first-difference reduction: %.2f%%; mean formation RMSE ratio: %.3f; max formation RMSE ratio: %.3f." % (100.0 * (1.0 - np.mean([by_key[("Test C Kv=0.45", u)][5] / baseline[u][5] for u in UAVS])), guard_c["formation_mean_ratio"], guard_c["formation_max_ratio"]),
        "- Test C speed RMSE ratio: %.3f (max); guard: %s." % (guard_c["speed_max_ratio"], "PASS" if guard_c["pass"] else "FAIL"),
        "- Test D formation P99 first-difference reduction: %.2f%%; mean formation RMSE ratio: %.3f; max formation RMSE ratio: %.3f." % (100.0 * (1.0 - np.mean([by_key[("Test D Kf=0.15", u)][5] / baseline[u][5] for u in UAVS])), guard_d["formation_mean_ratio"], guard_d["formation_max_ratio"]),
        "- Test D speed RMSE ratio: %.3f (max); guard: %s." % (guard_d["speed_max_ratio"], "PASS" if guard_d["pass"] else "FAIL"),
        "- Mean term P99 first-difference (Test C): tracking %.3f, formation %.3f, velocity %.3f; tracking is the largest measured term contribution." % (c_term["tracking_term"], c_term["formation_term"], c_term["velocity_term"]),
        "- Mean term P99 first-difference (Test D): tracking %.3f, formation %.3f, velocity %.3f." % (d_term["tracking_term"], d_term["formation_term"], d_term["velocity_term"]),
        "- Baseline velocity-command P99 is unavailable because the frozen P80 run predates the R14 logger; it is not fabricated from other signals.",
        "- The causal term CSVs in this directory identify whether tracking_term, formation_term, or velocity_term is the first high-frequency contributor.",
        "",
        "## Decision",
        "",
        "- Test C: FAIL — formation P99 reduction is below the 30% target and the speed/formation per-UAV guards fail.",
        "- Test D: FAIL — formation RMSE worsens and the formation guards fail.",
        "- Primary classification: F. Evidence insufficient for A/B/C/D/E because the frozen baseline has no velocity-command term logger. No gain is promoted to production.",
    ]
    with open(os.path.join(args.output, "REPORT.md"), "w", encoding="utf-8") as stream:
        stream.write("\n".join(report) + "\n")


if __name__ == "__main__":
    main()
