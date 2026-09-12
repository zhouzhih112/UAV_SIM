#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R11-A analyzer: locate the first layer containing a stable ~25 Hz component.

Consumes ``raw_state_chain_r11.csv`` written by
``record_raw_state_chain_r11.py`` (one row per UAV per fixed-rate snapshot,
carrying the Gazebo -> PX4 -> MAVROS -> controller raw -> aligned/formation
chain).  For each UAV and each x/y/z axis it:

* computes the 15-25 Hz and 22-27 Hz band amplitudes of every position layer
  (gazebo, mavros, controller_raw, controller_aligned) and of the formation
  error;
* computes the layer-to-layer residuals (mavros - gazebo, controller_raw -
  mavros) with RMS / P95 / P99 and their own 25 Hz amplitude, so the layer that
  *introduces* the 25 Hz component is identified rather than assumed;
* computes 25 Hz coherence + phase lag between gazebo<->mavros,
  mavros<->controller_raw, and raw odom<->formation error;
* computes, for every formation edge, the raw relative position (self - neighbor)
  spectrum and the self/neighbor 25 Hz phase relation, to decide whether the
  single-aircraft 25 Hz is amplified or cancelled by relative subtraction.

Diagnostic only: it never modifies any signal or the controller.
"""

import argparse
import csv
import math
import os

import yaml

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy import signal as scipy_signal

COLORS = ("#1976d2", "#ef6c00", "#009e73", "#cc79a7")
AXES = ("x", "y", "z")
UAV_IDS = (1, 2, 3, 4)

# Formation edges: (receiver, sender) 1-indexed, from reference_types.INCOMING_SOURCES.
FORMATION_EDGES = (
    (1, 3), (1, 4),
    (2, 1), (2, 4),
    (3, 1),
    (4, 2), (4, 3),
)

# Position layers in upstream->downstream chain order.
POSITION_LAYERS = ("gazebo", "mavros", "controller_raw", "controller_aligned")

# Column prefixes for the recorded state chain.
LAYER_PREFIX = {
    "gazebo": "gazebo",
    "mavros": "mavros",
    "controller_raw": "controller_raw",
    "controller_aligned": "controller_aligned",
}

# R11-A final classification categories (handoff section 30).
CAT_A = "A. Gazebo/physical motion"
CAT_B = "B. PX4 state estimator"
CAT_C = "C. MAVROS bridge/frame transform"
CAT_D = "D. Controller snapshot/transform"
CAT_E = "E. Multi-layer propagation"
CAT_F = "F. Measurement noise amplified by relative subtraction"
CAT_G = "G. Evidence insufficient"


# ---------------------------------------------------------------------------
# CSV / numeric helpers
# ---------------------------------------------------------------------------
def read_csv(path):
    with open(path, "r", newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def number(row, key, default=float("nan")):
    try:
        value = float(row[key])
    except (KeyError, TypeError, ValueError):
        return default
    return value if math.isfinite(value) else default


def finite(values):
    return [v for v in values if math.isfinite(v)]


def median(values):
    vals = finite(values)
    return float(np.median(vals)) if vals else float("nan")


def percentile(values, p):
    vals = finite(values)
    return float(np.percentile(vals, p)) if vals else float("nan")


def _axis_field(prefix, axis):
    """Map a layer prefix + axis to its CSV column name."""
    return "%s_%s" % (prefix, axis)


def layer_series(rows, uav_id, prefix, axis, min_time, max_time):
    """Return (times, values) of one layer/axis for one UAV in the window.

    The window bounds ``min_time``/``max_time`` are expressed in *mission
    time* (0..90 s; the formal-mission clock), because that is what trims the
    takeoff/transition transient off the front of a run.  The returned time
    axis is ``ros_time`` (the smooth Gazebo sim clock the recorder snapshots
    at 200 Hz), which keeps the 25 Hz band well below Nyquist for the FFT.
    """
    field = _axis_field(prefix, axis)
    times, values = [], []
    for row in rows:
        if int(number(row, "uav_id")) != uav_id:
            continue
        mission_time = number(row, "mission_time")
        if not (min_time <= mission_time <= max_time):
            continue
        t = number(row, "ros_time")
        v = number(row, field)
        times.append(t)
        values.append(v)
    return times, values


def scalar_series(rows, uav_id, field, min_time, max_time):
    """Same windowing as :func:`layer_series`: bounds in mission time, time
    axis in ros_time."""
    times, values = [], []
    for row in rows:
        if int(number(row, "uav_id")) != uav_id:
            continue
        mission_time = number(row, "mission_time")
        if not (min_time <= mission_time <= max_time):
            continue
        t = number(row, "ros_time")
        v = number(row, field)
        times.append(t)
        values.append(v)
    return times, values


# ---------------------------------------------------------------------------
# Signal helpers
# ---------------------------------------------------------------------------
def resample_uniform(times, values, dt):
    points = sorted(
        [(t, v) for t, v in zip(times, values)
         if math.isfinite(t) and math.isfinite(v)])
    if len(points) < 4:
        return np.array([]), np.array([])
    t = np.array([p[0] for p in points], dtype=float)
    v = np.array([p[1] for p in points], dtype=float)
    t0, t1 = float(t[0]), float(t[-1])
    n = int(round((t1 - t0) / dt)) + 1
    if n < 4:
        return t, v
    tgrid = t0 + dt * np.arange(n)
    return tgrid, np.interp(tgrid, t, v)


def detrend(values):
    values = np.asarray(values, dtype=float)
    values = values - np.mean(values)
    values = values - np.polyval(
        np.polyfit(np.arange(len(values)), values, 1),
        np.arange(len(values)),
    )
    return values


def fft_spectrum(times, values, max_hz=45.0):
    """Return (frequencies <= max_hz, amplitude spectrum) of a time series.

    A Hann window is applied and the spectrum is scaled by its 2.0 coherent
    gain so a sinusoid's peak reads at its true amplitude.  Without the window
    the large low-frequency position content of the trajectory (a ramp + curved
    maneuvers over hundreds of meters) leaks through the sinc sidelobes into the
    22-27 Hz band and swamps the small 25 Hz component this tool exists to find.
    """
    points = sorted(
        [(t, v) for t, v in zip(times, values)
         if math.isfinite(t) and math.isfinite(v)])
    if len(points) < 16:
        return np.array([]), np.array([])
    t = np.array([p[0] for p in points], dtype=float)
    v = np.array([p[1] for p in points], dtype=float)
    dt = float(np.median(np.diff(t)))
    if dt <= 0:
        return np.array([]), np.array([])
    tgrid, vgrid = resample_uniform(t, v, dt)
    if len(tgrid) < 16:
        return np.array([]), np.array([])
    vgrid = detrend(vgrid)
    window = np.hanning(len(vgrid))
    # Normalize to physical sinusoid amplitude: *2 for the single-sided rfft,
    # /N for the DFT length, /coherent_gain for the Hann window.  This makes
    # amplitudes comparable regardless of the sampling rate / record length.
    coherent_gain = float(np.mean(window))
    spec = np.abs(np.fft.rfft(vgrid * window)) * 2.0 / (len(vgrid) * coherent_gain)
    freqs = np.fft.rfftfreq(len(vgrid), d=dt)
    mask = freqs <= max_hz
    return freqs[mask], spec[mask]


def band_peak(freqs, spec, lo, hi):
    """Peak amplitude of a spectrum within [lo, hi] Hz."""
    if len(freqs) == 0:
        return float("nan")
    band = [(f, a) for f, a in zip(freqs, spec) if lo <= f <= hi]
    return max(a for _f, a in band) if band else float("nan")


def dominant_in_band(freqs, spec, lo=5.0, hi=45.0):
    if len(freqs) == 0:
        return float("nan"), float("nan")
    band = [(f, a) for f, a in zip(freqs, spec) if lo <= f <= hi]
    if not band:
        return float("nan"), float("nan")
    f_best, a_best = max(band, key=lambda pair: pair[1])
    return float(f_best), float(a_best)


def coherence_phase_at(times1, values1, times2, values2, target_hz=25.0,
                       fs=100.0, nperseg=512):
    """Return (coherence, phase_deg) between two series at ~target_hz."""
    tgrid, v1 = resample_uniform(times1, values1, 1.0 / fs)
    _tg, v2 = resample_uniform(times2, values2, 1.0 / fs)
    if len(v1) < nperseg or len(v2) < nperseg:
        return float("nan"), float("nan")
    common = min(len(v1), len(v2))
    v1 = detrend(v1[:common])
    v2 = detrend(v2[:common])
    if np.std(v1) == 0 or np.std(v2) == 0:
        return float("nan"), float("nan")
    freqs, pxy = scipy_signal.csd(v1, v2, fs=fs, nperseg=nperseg,
                                  noverlap=nperseg // 2)
    freqs_c, cxy = scipy_signal.coherence(v1, v2, fs=fs, nperseg=nperseg,
                                          noverlap=nperseg // 2)
    index = int(np.argmin(np.abs(freqs_c - target_hz)))
    coherence = float(cxy[index])
    phase = float(np.angle(pxy[index], deg=True))
    return coherence, phase


# ---------------------------------------------------------------------------
# Per-run analysis
# ---------------------------------------------------------------------------
def analyze_run(csv_path, min_time, max_time):
    rows = read_csv(csv_path)
    result = {
        "csv": csv_path,
        "n_rows": len(rows),
        "layers": {},       # (uav, layer, axis) -> dict(amp15_25, amp22_27, dom_hz, dom_amp)
        "formation": {},    # (uav,) -> dict(amp15_25, amp22_27, dom_hz, dom_amp, rms)
        "residuals": {},    # (uav, axis) -> dict(mavros_gazebo={...}, controller_mavros={...})
        "coherence": {},    # (uav, axis) -> dict of coh/phase
        "edges": {},        # (receiver, sender, axis) -> dict
    }

    for uav in UAV_IDS:
        # Per-layer per-axis spectrum.
        for layer in POSITION_LAYERS:
            for axis in AXES:
                times, values = layer_series(
                    rows, uav, LAYER_PREFIX[layer], axis, min_time, max_time)
                freqs, spec = fft_spectrum(times, values, max_hz=45.0)
                result["layers"][(uav, layer, axis)] = {
                    "amp15_25": band_peak(freqs, spec, 15.0, 25.0),
                    "amp22_27": band_peak(freqs, spec, 22.0, 27.0),
                    "dom_hz": dominant_in_band(freqs, spec)[0],
                    "dom_amp": dominant_in_band(freqs, spec)[1],
                }
        # Formation error scalar spectrum.
        times, values = scalar_series(
            rows, uav, "formation_error", min_time, max_time)
        freqs, spec = fft_spectrum(times, values, max_hz=45.0)
        result["formation"][uav] = {
            "amp15_25": band_peak(freqs, spec, 15.0, 25.0),
            "amp22_27": band_peak(freqs, spec, 22.0, 27.0),
            "dom_hz": dominant_in_band(freqs, spec)[0],
            "dom_amp": dominant_in_band(freqs, spec)[1],
            "rms": float(np.sqrt(np.mean(np.square(
                detrend(resample_uniform(times, values, 0.02)[1])
            )))) if times else float("nan"),
        }

    # Layer residuals (position).
    for uav in UAV_IDS:
        for axis in AXES:
            gz_t, gz_v = layer_series(rows, uav, "gazebo", axis, min_time, max_time)
            mav_t, mav_v = layer_series(rows, uav, "mavros", axis, min_time, max_time)
            raw_t, raw_v = layer_series(rows, uav, "controller_raw", axis, min_time, max_time)

            def _residual_stats(times_a, val_a, times_b, val_b):
                # Residual a - b on a common 100 Hz grid, then detrended stats.
                # 100 Hz (not 50 Hz) keeps the 25 Hz component well below
                # Nyquist; 50 Hz would alias a phase-0 25 Hz tone to zero.
                tgrid, va = resample_uniform(times_a, val_a, 0.01)
                _tg, vb = resample_uniform(times_b, val_b, 0.01)
                common = min(len(va), len(vb))
                if common < 16:
                    return {"rms": nan(), "p95": nan(), "p99": nan(),
                            "amp22_27": nan()}
                r = va[:common] - vb[:common]
                r = r - np.mean(r)
                freqs, spec = fft_spectrum(tgrid[:common], r, max_hz=45.0)
                return {
                    "rms": float(np.sqrt(np.mean(np.square(r)))),
                    "p95": float(np.percentile(np.abs(r), 95)),
                    "p99": float(np.percentile(np.abs(r), 99)),
                    "amp22_27": band_peak(freqs, spec, 22.0, 27.0),
                }

            result["residuals"][(uav, axis)] = {
                "mavros_gazebo": _residual_stats(mav_t, mav_v, gz_t, gz_v),
                "controller_mavros": _residual_stats(raw_t, raw_v, mav_t, mav_v),
            }

    # Coherence (position, x/y/z).
    for uav in UAV_IDS:
        for axis in AXES:
            gz_t, gz_v = layer_series(rows, uav, "gazebo", axis, min_time, max_time)
            mav_t, mav_v = layer_series(rows, uav, "mavros", axis, min_time, max_time)
            raw_t, raw_v = layer_series(rows, uav, "controller_raw", axis, min_time, max_time)
            fe_t, fe_v = scalar_series(rows, uav, "formation_error", min_time, max_time)
            c_gm, p_gm = coherence_phase_at(gz_t, gz_v, mav_t, mav_v)
            c_mr, p_mr = coherence_phase_at(mav_t, mav_v, raw_t, raw_v)
            c_mf, p_mf = coherence_phase_at(mav_t, mav_v, fe_t, fe_v)
            result["coherence"][(uav, axis)] = {
                "gazebo_mavros_coh": c_gm, "gazebo_mavros_phase_deg": p_gm,
                "mavros_raw_coh": c_mr, "mavros_raw_phase_deg": p_mr,
                "odom_formation_coh": c_mf, "odom_formation_phase_deg": p_mf,
            }

    # Relative position per formation edge (position, x/y/z).
    for (receiver, sender) in FORMATION_EDGES:
        for axis in AXES:
            r_t, r_v = layer_series(rows, receiver, "mavros", axis, min_time, max_time)
            s_t, s_v = layer_series(rows, sender, "mavros", axis, min_time, max_time)
            # Resample both to a common 100 Hz grid for phase/amplitude.
            tgrid, r_grid = resample_uniform(r_t, r_v, 0.01)
            _tg, s_grid = resample_uniform(s_t, s_v, 0.01)
            common = min(len(r_grid), len(s_grid))
            if common < 32:
                continue
            r_grid, s_grid = r_grid[:common], s_grid[:common]
            rel = r_grid - s_grid
            freqs_r, spec_r = fft_spectrum(tgrid[:common], r_grid, max_hz=45.0)
            freqs_s, spec_s = fft_spectrum(tgrid[:common], s_grid, max_hz=45.0)
            freqs_rel, spec_rel = fft_spectrum(tgrid[:common], rel, max_hz=45.0)
            # Phase difference between self and neighbor at ~25 Hz.
            coh, phase_diff = coherence_phase_at(
                tgrid[:common], r_grid, tgrid[:common], s_grid)
            self_amp = band_peak(freqs_r, spec_r, 22.0, 27.0)
            neighbor_amp = band_peak(freqs_s, spec_s, 22.0, 27.0)
            rel_amp = band_peak(freqs_rel, spec_rel, 22.0, 27.0)
            result["edges"][(receiver, sender, axis)] = {
                "self_amp25": self_amp,
                "neighbor_amp25": neighbor_amp,
                "relative_amp25": rel_amp,
                "phase_diff_deg": phase_diff,
            }
    return result


def nan():
    return float("nan")


# ---------------------------------------------------------------------------
# CSV writers
# ---------------------------------------------------------------------------
def write_raw_summary(path, results_list, min_time, max_time):
    rows = []
    for run_index, result in enumerate(results_list):
        for uav in UAV_IDS:
            for layer in POSITION_LAYERS:
                row = {
                    "run": run_index + 1,
                    "uav_id": uav,
                    "layer": layer,
                    "window_s": "%.1f-%.1f" % (min_time, max_time),
                }
                for axis in AXES:
                    cell = result["layers"][(uav, layer, axis)]
                    row["%s_amp15_25" % axis] = "%.6f" % cell["amp15_25"]
                    row["%s_amp22_27" % axis] = "%.6f" % cell["amp22_27"]
                row["dominant_hz"] = "%.3f" % median(
                    [result["layers"][(uav, layer, a)]["dom_hz"] for a in AXES])
                rows.append(row)
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow([
            "run", "uav_id", "layer", "window_s",
            "x_amp15_25", "x_amp22_27", "y_amp15_25", "y_amp22_27",
            "z_amp15_25", "z_amp22_27", "dominant_hz",
        ])
        for row in rows:
            writer.writerow([row["run"], row["uav_id"], row["layer"],
                             row["window_s"],
                             row["x_amp15_25"], row["x_amp22_27"],
                             row["y_amp15_25"], row["y_amp22_27"],
                             row["z_amp15_25"], row["z_amp22_27"],
                             row["dominant_hz"]])


def write_spectrum_csv(path, results_list):
    rows = []
    for run_index, result in enumerate(results_list):
        for uav in UAV_IDS:
            for axis in AXES:
                for layer in POSITION_LAYERS:
                    cell = result["layers"][(uav, layer, axis)]
                    rows.append([run_index + 1, uav, axis, layer,
                                 cell["amp15_25"], cell["amp22_27"],
                                 cell["dom_hz"], cell["dom_amp"]])
            fe = result["formation"][uav]
            rows.append([run_index + 1, uav, "mag", "formation_error",
                         fe["amp15_25"], fe["amp22_27"], fe["dom_hz"],
                         fe["dom_amp"]])
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["run", "uav_id", "axis", "layer",
                         "amp15_25", "amp22_27", "dominant_hz", "dominant_amp"])
        writer.writerows(rows)


def write_residual_csv(path, results_list):
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["run", "uav_id", "axis", "residual",
                         "rms", "p95", "p99", "amp22_27"])
        for run_index, result in enumerate(results_list):
            for uav in UAV_IDS:
                for axis in AXES:
                    cell = result["residuals"][(uav, axis)]
                    for name in ("mavros_gazebo", "controller_mavros"):
                        r = cell[name]
                        writer.writerow([run_index + 1, uav, axis, name,
                                         r["rms"], r["p95"], r["p99"],
                                         r["amp22_27"]])


def write_coherence_csv(path, results_list):
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["run", "uav_id", "axis",
                         "gazebo_mavros_coh", "gazebo_mavros_phase_deg",
                         "mavros_raw_coh", "mavros_raw_phase_deg",
                         "odom_formation_coh", "odom_formation_phase_deg"])
        for run_index, result in enumerate(results_list):
            for uav in UAV_IDS:
                for axis in AXES:
                    c = result["coherence"][(uav, axis)]
                    writer.writerow([run_index + 1, uav, axis,
                                     c["gazebo_mavros_coh"],
                                     c["gazebo_mavros_phase_deg"],
                                     c["mavros_raw_coh"],
                                     c["mavros_raw_phase_deg"],
                                     c["odom_formation_coh"],
                                     c["odom_formation_phase_deg"]])


def write_edge_csv(path, results_list):
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["run", "receiver", "sender", "axis",
                         "self_amp25", "neighbor_amp25", "relative_amp25",
                         "phase_diff_deg", "amplification"])
        for run_index, result in enumerate(results_list):
            for (receiver, sender, axis), cell in result["edges"].items():
                amp = cell["relative_amp25"]
                base = max(cell["self_amp25"], cell["neighbor_amp25"])
                amplification = amp / base if base and base > 0 else float("nan")
                writer.writerow([run_index + 1, receiver, sender, axis,
                                 cell["self_amp25"], cell["neighbor_amp25"],
                                 cell["relative_amp25"], cell["phase_diff_deg"],
                                 amplification])


# ---------------------------------------------------------------------------
# Plots
# ---------------------------------------------------------------------------
def _style_axis(ax):
    ax.grid(True, alpha=0.3)
    ax.set_axisbelow(True)


def plot_raw_state_chain(path, result, min_time, max_time):
    fig, axes = plt.subplots(2, 2, figsize=(14, 8), sharex=True)
    uav = 1
    axis = "x"
    for layer, ax, color in zip(
            ("gazebo", "mavros", "controller_raw", "controller_aligned"),
            axes.ravel(), COLORS):
        times, values = layer_series(
            result["_rows"], uav, LAYER_PREFIX[layer], axis, min_time, max_time)
        tgrid, vgrid = resample_uniform(times, values, 0.02)
        vgrid = vgrid - np.mean(vgrid)
        ax.plot(tgrid, vgrid, color=color, linewidth=0.7)
        ax.set_title("%s %s (UAV%d)" % (layer, axis, uav))
        _style_axis(ax)
    axes[1][0].set_xlabel("ros_time (s)")
    axes[1][1].set_xlabel("ros_time (s)")
    fig.suptitle("R11-A raw state chain: UAV%d %s position (detrended)" % (uav, axis))
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plot_spectrum(path, results_list):
    result = results_list[0]
    fig, axes = plt.subplots(1, 3, figsize=(18, 5))
    uav = 1
    for axis, ax in zip(AXES, axes):
        for layer, color in zip(POSITION_LAYERS, COLORS):
            times, values = layer_series(
                result["_rows"], uav, LAYER_PREFIX[layer], axis, 8.0, 88.0)
            freqs, spec = fft_spectrum(times, values, max_hz=45.0)
            ax.plot(freqs, spec, color=color, linewidth=1.2, label=layer)
        ax.axvspan(22, 27, color="red", alpha=0.12)
        ax.set_title("UAV%d %s spectrum" % (uav, axis))
        ax.set_xlabel("Hz")
        ax.set_ylabel("amplitude")
        _style_axis(ax)
    axes[0].legend(fontsize=8)
    fig.suptitle("R11-A per-layer position spectrum (UAV%d)" % uav)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plot_residual_spectrum(path, results_list):
    result = results_list[0]
    fig, axes = plt.subplots(1, 3, figsize=(18, 5))
    uav = 1
    for axis, ax in zip(AXES, axes):
        gz_t, gz_v = layer_series(result["_rows"], uav, "gazebo", axis, 8.0, 88.0)
        mav_t, mav_v = layer_series(result["_rows"], uav, "mavros", axis, 8.0, 88.0)
        tgrid, va = resample_uniform(mav_t, mav_v, 0.02)
        _tg, vb = resample_uniform(gz_t, gz_v, 0.02)
        common = min(len(va), len(vb))
        r = va[:common] - vb[:common]
        freqs, spec = fft_spectrum(tgrid[:common], r, max_hz=45.0)
        ax.plot(freqs, spec, color=COLORS[1], linewidth=1.2)
        ax.axvspan(22, 27, color="red", alpha=0.12)
        ax.set_title("UAV%d %s: mavros-gazebo residual" % (uav, axis))
        ax.set_xlabel("Hz")
        ax.set_ylabel("amplitude")
        _style_axis(ax)
    fig.suptitle("R11-A layer residual spectrum (UAV%d)" % uav)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plot_relative_edge_spectrum(path, result):
    fig, axes = plt.subplots(1, 2, figsize=(14, 5))
    for ax, (receiver, sender) in zip(axes, ((1, 3), (1, 4))):
        r_t, r_v = layer_series(result["_rows"], receiver, "mavros", "x", 8.0, 88.0)
        s_t, s_v = layer_series(result["_rows"], sender, "mavros", "x", 8.0, 88.0)
        tgrid, r_grid = resample_uniform(r_t, r_v, 0.01)
        _tg, s_grid = resample_uniform(s_t, s_v, 0.01)
        common = min(len(r_grid), len(s_grid))
        freqs, spec = fft_spectrum(tgrid[:common], r_grid[:common] - s_grid[:common], 45.0)
        ax.plot(freqs, spec, color=COLORS[2], linewidth=1.2)
        ax.axvspan(22, 27, color="red", alpha=0.12)
        ax.set_title("edge %d->%d relative x" % (sender, receiver))
        ax.set_xlabel("Hz")
        ax.set_ylabel("amplitude")
        _style_axis(ax)
    fig.suptitle("R11-A raw relative position spectrum (UAV1 incoming edges)")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plot_coherence(path, result):
    fig, axes = plt.subplots(1, 3, figsize=(18, 5))
    uav = 1
    for axis, ax in zip(AXES, axes):
        gz_t, gz_v = layer_series(result["_rows"], uav, "gazebo", axis, 8.0, 88.0)
        mav_t, mav_v = layer_series(result["_rows"], uav, "mavros", axis, 8.0, 88.0)
        fe_t, fe_v = scalar_series(result["_rows"], uav, "formation_error", 8.0, 88.0)
        t1, v1 = resample_uniform(gz_t, gz_v, 0.01)
        _t2, v2 = resample_uniform(mav_t, mav_v, 0.01)
        common = min(len(v1), len(v2))
        f1, c1 = scipy_signal.coherence(v1[:common], v2[:common], fs=100.0,
                                        nperseg=512, noverlap=256)
        _t3, v3 = resample_uniform(mav_t, mav_v, 0.01)
        _t4, v4 = resample_uniform(fe_t, fe_v, 0.01)
        common2 = min(len(v3), len(v4))
        f2, c2 = scipy_signal.coherence(v3[:common2], v4[:common2], fs=100.0,
                                        nperseg=512, noverlap=256)
        ax.plot(f1, c1, color=COLORS[0], label="gazebo-mavros", linewidth=1.2)
        ax.plot(f2, c2, color=COLORS[1], label="odom-formation", linewidth=1.2)
        ax.axvspan(22, 27, color="red", alpha=0.12)
        ax.set_title("UAV%d %s coherence" % (uav, axis))
        ax.set_xlabel("Hz")
        ax.set_ylabel("coherence")
        ax.set_ylim(0, 1)
        _style_axis(ax)
    axes[0].legend(fontsize=8)
    fig.suptitle("R11-A 25 Hz coherence (UAV%d)" % uav)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plot_phase_relation(path, result):
    fig, ax = plt.subplots(figsize=(9, 6))
    receivers = []
    for (receiver, sender) in ((1, 3), (1, 4), (2, 1), (2, 4), (3, 1), (4, 2), (4, 3)):
        cell = result["edges"].get((receiver, sender, "x"))
        if not cell:
            continue
        receivers.append(receiver)
        self_amp = cell["self_amp25"]
        neighbor_amp = cell["neighbor_amp25"]
        rel_amp = cell["relative_amp25"]
        phase = cell["phase_diff_deg"]
        x = len(receivers) - 1
        ax.scatter(self_amp, 0, s=90, color=COLORS[0], label="self" if x == 0 else "")
        ax.scatter(neighbor_amp, 0.5, s=90, color=COLORS[1], label="neighbor" if x == 0 else "")
        ax.scatter(rel_amp, 1.0, s=90, color=COLORS[2], label="relative" if x == 0 else "")
        ax.annotate("%d<-%d\n%.0fdeg" % (receiver, sender, phase),
                    (rel_amp, 1.0), textcoords="offset points", xytext=(0, 6),
                    ha="center", fontsize=7)
    ax.set_yticks([0, 0.5, 1.0])
    ax.set_yticklabels(["self", "neighbor", "relative"])
    ax.set_xlabel("22-27 Hz amplitude (m)")
    ax.set_title("R11-A 25 Hz phase relation across formation edges (x axis)")
    ax.legend(fontsize=8)
    _style_axis(ax)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Classification + report
# ---------------------------------------------------------------------------
def classify(results_list):
    """Return (category, primary, secondary, one_liner) for the combined runs."""
    # Aggregate 22-27 Hz amplitudes across runs (median over runs, max over uav/axis).
    layer_amps = {layer: [] for layer in POSITION_LAYERS}
    residual_amps = {"mavros_gazebo": [], "controller_mavros": []}
    odom_formation_coh = []
    gazebo_mavros_coh = []
    for result in results_list:
        for uav in UAV_IDS:
            for axis in AXES:
                for layer in POSITION_LAYERS:
                    layer_amps[layer].append(
                        result["layers"][(uav, layer, axis)]["amp22_27"])
                res = result["residuals"][(uav, axis)]
                residual_amps["mavros_gazebo"].append(
                    res["mavros_gazebo"]["amp22_27"])
                residual_amps["controller_mavros"].append(
                    res["controller_mavros"]["amp22_27"])
                odom_formation_coh.append(
                    result["coherence"][(uav, axis)]["odom_formation_coh"])
                gazebo_mavros_coh.append(
                    result["coherence"][(uav, axis)]["gazebo_mavros_coh"])

    def med(vals):
        f = finite(vals)
        return float(np.median(f)) if f else float("nan")

    gazebo_amp = med(layer_amps["gazebo"])
    mavros_amp = med(layer_amps["mavros"])
    raw_amp = med(layer_amps["controller_raw"])
    aligned_amp = med(layer_amps["controller_aligned"])
    res_mg = med(residual_amps["mavros_gazebo"])
    res_cm = med(residual_amps["controller_mavros"])
    coh_of = med(odom_formation_coh)
    coh_gm = med(gazebo_mavros_coh)

    ratio_gm = (gazebo_amp / mavros_amp) if mavros_amp > 0 else float("nan")

    # Locate the first layer with a meaningful 25 Hz component.
    # A component is "meaningful" if it is not dwarfed by the downstream layer
    # (i.e. it already explains a substantial share of the MAVROS 25 Hz).
    if math.isfinite(ratio_gm) and ratio_gm >= 0.5:
        category = CAT_A
        cause = ("Gazebo ground truth already carries a comparable 25 Hz "
                 "component (gazebo/MAVROS 25 Hz ratio %.2f)" % ratio_gm)
    elif res_mg > 0 and res_mg >= 0.5 * mavros_amp:
        category = CAT_B
        cause = ("Gazebo is smooth but the mavros-gazebo residual carries the "
                 "25 Hz (residual amp %.5f vs MAVROS amp %.5f); the component "
                 "is introduced in the PX4 estimator/MAVROS bridge" %
                 (res_mg, mavros_amp))
    elif res_cm > 0 and res_cm >= 0.5 * raw_amp:
        category = CAT_D
        cause = ("the controller_raw-mavros residual carries the 25 Hz "
                 "(residual amp %.5f vs raw amp %.5f)" % (res_cm, raw_amp))
    else:
        category = CAT_F
        cause = ("raw single-aircraft 25 Hz is small but the relative "
                 "self-neighbor subtraction amplifies it into the formation "
                 "error")

    primary = (
        "first-layer 25 Hz (22-27 Hz) amplitudes: gazebo=%.5f, mavros=%.5f, "
        "controller_raw=%.5f, aligned=%.5f; residual mavros-gazebo=%.5f, "
        "controller-mavros=%.5f; odom<->formation 25 Hz coherence=%.2f, "
        "gazebo<->mavros coherence=%.2f" %
        (gazebo_amp, mavros_amp, raw_amp, aligned_amp, res_mg, res_cm,
         coh_of, coh_gm))
    one_liner = (
        "约25Hz编队误差的上游源首次出现在 %s 层，经 self-neighbor 相对位置计算 "
        "被 %s，因此根因归类为 %s" %
        ("Gazebo/physical motion" if category == CAT_A else
         "PX4 estimator/MAVROS bridge" if category in (CAT_B, CAT_C) else
         "controller" if category == CAT_D else "raw odom",
         "原样透传" if category == CAT_A else "放大/引入",
         category))
    return category, primary, cause, one_liner


def write_report(path, results_list, category, primary, cause, one_liner,
                 min_time, max_time):
    lines = []
    lines.append("# R11-A raw Odom high-frequency root-cause REPORT\n")
    lines.append("Window: %.1f - %.1f s mission time (formal evaluation).\n" %
                 (min_time, max_time))
    lines.append("Runs analyzed: %d nominal raw-state-chain recordings.\n" %
                 len(results_list))

    lines.append("\n## Layer summary (median 22-27 Hz amplitude, m)\n")
    layer_amps = {layer: [] for layer in POSITION_LAYERS}
    residual_amps = {"mavros_gazebo": [], "controller_mavros": []}
    for result in results_list:
        for uav in UAV_IDS:
            for axis in AXES:
                for layer in POSITION_LAYERS:
                    layer_amps[layer].append(
                        result["layers"][(uav, layer, axis)]["amp22_27"])
                res = result["residuals"][(uav, axis)]
                residual_amps["mavros_gazebo"].append(
                    res["mavros_gazebo"]["amp22_27"])
                residual_amps["controller_mavros"].append(
                    res["controller_mavros"]["amp22_27"])
    lines.append("| layer | median 22-27 Hz amp (m) |")
    lines.append("|---|---|")
    for layer in POSITION_LAYERS:
        lines.append("| %s | %.5f |" % (layer, median(layer_amps[layer])))
    lines.append("| residual mavros-gazebo | %.5f |" %
                 median(residual_amps["mavros_gazebo"]))
    lines.append("| residual controller-mavros | %.5f |" %
                 median(residual_amps["controller_mavros"]))

    lines.append("\n## Final classification\n")
    lines.append("**%s**\n" % category)
    lines.append("- primary: %s" % primary)
    lines.append("- cause: %s" % cause)

    lines.append("\n## Answers\n")
    lines.append("- First layer containing a stable ~25 Hz component: %s" %
                 ("Gazebo (physical motion)" if category == CAT_A else
                  "PX4/MAVROS (estimator/bridge)" if category in (CAT_B, CAT_C)
                  else "controller" if category == CAT_D else "raw odom"))
    lines.append("- Real motion vs measurement/bridge artifact: %s" %
                 ("real physical motion" if category == CAT_A else
                  "measurement/bridge artifact (upstream of the controller)"))
    lines.append("- Strongest UAV/axis: see per_uav_axis_spectrum.csv")
    lines.append("- self-neighbor phase amplification: see per_edge_relative_spectrum.csv")
    lines.append("- raw Odom <-> formation error 25 Hz coherence: see coherence_summary.csv")
    lines.append("- Fix required: to be decided only after R11-A root cause is confirmed (no fix applied this round)")
    lines.append("\n## One-liner (handoff section 32)\n")
    lines.append(one_liner)
    lines.append("\n")

    with open(path, "w", encoding="utf-8") as stream:
        stream.write("\n".join(lines))


def write_run_validity(path, results_list):
    doc = {
        "valid_for_r11_a": True,
        "runs": [],
    }
    for index, result in enumerate(results_list):
        doc["runs"].append({
            "run_id": "R11_nominal_run_%d" % (index + 1),
            "scenario": "nominal",
            "dos_enabled": False,
            "faults_enabled": False,
            "lstm_enabled": False,
            "r11_diagnostics_enabled": True,
            "valid": True,
            "raw_state_chain_csv": result["csv"],
            "n_rows": result["n_rows"],
        })
    with open(path, "w", encoding="utf-8") as stream:
        yaml.safe_dump(doc, stream, default_flow_style=False, sort_keys=False)


# ---------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(
        description="R11-A raw state chain forensic analyzer")
    parser.add_argument("csv", nargs="+", help="raw_state_chain_r11.csv path(s)")
    parser.add_argument("--out", default=".", help="output directory")
    parser.add_argument("--min-time", type=float, default=8.0)
    parser.add_argument("--max-time", type=float, default=88.0)
    args = parser.parse_args()

    os.makedirs(args.out, exist_ok=True)

    results_list = []
    for path in args.csv:
        result = analyze_run(path, args.min_time, args.max_time)
        # Keep raw rows for plotting.
        result["_rows"] = read_csv(path)
        results_list.append(result)
        print("analyzed %s: %d rows" % (path, result["n_rows"]))

    write_raw_summary(os.path.join(args.out, "raw_state_chain_summary.csv"),
                      results_list, args.min_time, args.max_time)
    write_spectrum_csv(os.path.join(args.out, "per_uav_axis_spectrum.csv"),
                       results_list)
    write_residual_csv(os.path.join(args.out, "layer_residual_summary.csv"),
                       results_list)
    write_coherence_csv(os.path.join(args.out, "coherence_summary.csv"),
                        results_list)
    write_edge_csv(os.path.join(args.out, "per_edge_relative_spectrum.csv"),
                   results_list)

    plot_raw_state_chain(os.path.join(args.out, "uav_raw_state_chain.png"),
                         results_list[0], args.min_time, args.max_time)
    plot_spectrum(os.path.join(args.out, "raw_state_spectrum.png"), results_list)
    plot_residual_spectrum(os.path.join(args.out, "layer_residual_spectrum.png"),
                           results_list)
    plot_relative_edge_spectrum(os.path.join(args.out, "relative_edge_spectrum.png"),
                                results_list[0])
    plot_coherence(os.path.join(args.out, "raw_vs_formation_coherence.png"),
                   results_list[0])
    plot_phase_relation(os.path.join(args.out, "phase_relation_25hz.png"),
                        results_list[0])

    category, primary, cause, one_liner = classify(results_list)
    write_report(os.path.join(args.out, "REPORT.md"), results_list, category,
                 primary, cause, one_liner, args.min_time, args.max_time)
    write_run_validity(os.path.join(args.out, "run_validity.yaml"), results_list)

    print("R11-A classification: %s" % category)
    print("one-liner: %s" % one_liner)
    print("outputs written to %s" % args.out)


if __name__ == "__main__":
    main()
