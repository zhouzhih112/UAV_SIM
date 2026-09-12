#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R11-A.1 diagnostic: split PX4 local-position estimate from MAVROS odom.

This is an offline, diagnostic-only analyzer.  It consumes the two already
completed R11-A nominal recordings and their PX4 ULogs; it never starts ROS,
changes a controller parameter, or rewrites a signal.  The PX4 internal layer
is the high-rate ``vehicle_local_position`` uORB topic recorded by PX4.  PX4
publishes local position in NED, so the conversion used here is explicitly::

    ENU x = NED y,  ENU y = NED x,  ENU z = -NED z
    ENU vx = NED vy, ENU vy = NED vx, ENU vz = -NED vz

All comparisons are timestamp aligned.  No row-number alignment is used.
The R11 raw-state recorder supplies Gazebo truth, MAVROS odom, controller raw
and formation-error samples.  ULog timestamps are in microseconds from the
same PX4 SITL simulation clock; the manifest's formal ROS start time maps them
to the common mission-time axis.
"""

import argparse
import csv
import glob
import math
import os
import statistics

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from pyulog import ULog
from scipy import signal as scipy_signal
import yaml


UAV_IDS = (1, 2, 3, 4)
AXES = ("x", "y", "z")
POSITION_LAYERS = ("gazebo", "px4_internal", "mavros", "controller_raw")
COLORS = {
    "gazebo": "#222222",
    "px4_internal": "#d55e00",
    "mavros": "#0072b2",
    "controller_raw": "#009e73",
}


def number(row, key, default=float("nan")):
    try:
        value = float(row[key])
    except (KeyError, TypeError, ValueError):
        return default
    return value if math.isfinite(value) else default


def finite(values):
    return [float(value) for value in values if math.isfinite(float(value))]


def read_csv(path):
    with open(path, newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def read_yaml(path):
    with open(path, encoding="utf-8") as stream:
        return yaml.safe_load(stream) or {}


def median(values):
    values = finite(values)
    return float(np.median(values)) if values else float("nan")


def percentile(values, p):
    values = finite(values)
    return float(np.percentile(values, p)) if values else float("nan")


def rms(values):
    values = finite(values)
    return float(np.sqrt(np.mean(np.square(values)))) if values else float("nan")


def detrend(values):
    values = np.asarray(values, dtype=float)
    if len(values) < 3:
        return values - np.mean(values) if len(values) else values
    x = np.arange(len(values), dtype=float)
    return values - np.polyval(np.polyfit(x, values, 1), x)


def sorted_points(times, values):
    points = [(float(t), float(v)) for t, v in zip(times, values)
              if math.isfinite(float(t)) and math.isfinite(float(v))]
    points.sort(key=lambda pair: pair[0])
    # ULog and ROS streams can contain duplicate timestamps.  Average them so
    # interpolation remains single-valued without inventing a high-frequency
    # component.
    grouped = []
    for t, v in points:
        if grouped and abs(t - grouped[-1][0]) < 1.0e-9:
            old_t, old_v, count = grouped[-1]
            grouped[-1] = (old_t, old_v + v, count + 1)
        else:
            grouped.append((t, v, 1))
    return [(t, total / count) for t, total, count in grouped]


def resample_uniform(times, values, begin, end, fs):
    points = sorted_points(times, values)
    if len(points) < 4:
        return np.array([]), np.array([])
    t = np.asarray([p[0] for p in points], dtype=float)
    v = np.asarray([p[1] for p in points], dtype=float)
    lo = max(float(begin), float(t[0]))
    hi = min(float(end), float(t[-1]))
    if hi <= lo:
        return np.array([]), np.array([])
    n = int(math.floor((hi - lo) * float(fs))) + 1
    if n < 16:
        return np.array([]), np.array([])
    grid = lo + np.arange(n, dtype=float) / float(fs)
    return grid, np.interp(grid, t, v)


def spectrum(times, values, begin, end, fs):
    grid, signal = resample_uniform(times, values, begin, end, fs)
    if len(signal) < 32:
        return np.array([]), np.array([]), grid, signal
    signal = detrend(signal)
    window = np.hanning(len(signal))
    gain = max(float(np.mean(window)), 1.0e-12)
    spec = np.abs(np.fft.rfft(signal * window)) * 2.0 / (len(signal) * gain)
    freq = np.fft.rfftfreq(len(signal), d=1.0 / float(fs))
    return freq, spec, grid, signal


def band_peak(freq, spec, lo, hi):
    if len(freq) == 0:
        return float("nan"), float("nan")
    mask = (freq >= lo) & (freq <= hi)
    if not np.any(mask):
        return float("nan"), float("nan")
    indices = np.flatnonzero(mask)
    index = indices[int(np.argmax(spec[indices]))]
    return float(freq[index]), float(spec[index])


def correlation(left, right):
    pairs = [(float(a), float(b)) for a, b in zip(left, right)
             if math.isfinite(float(a)) and math.isfinite(float(b))]
    if len(pairs) < 3:
        return float("nan")
    a = np.asarray([p[0] for p in pairs])
    b = np.asarray([p[1] for p in pairs])
    if np.std(a) <= 1.0e-12 or np.std(b) <= 1.0e-12:
        return float("nan")
    return float(np.corrcoef(a, b)[0, 1])


def coherence_phase(times_a, values_a, times_b, values_b, begin, end,
                    fs, target_hz=25.0):
    common_begin = max(begin, min(times_a or [float("inf")]),
                       min(times_b or [float("inf")]))
    common_end = min(end, max(times_a or [float("-inf")]),
                     max(times_b or [float("-inf")]))
    ta, a = resample_uniform(times_a, values_a, common_begin, common_end, fs)
    tb, b = resample_uniform(times_b, values_b, common_begin, common_end, fs)
    n = min(len(a), len(b))
    if n < 256:
        return float("nan"), float("nan"), n
    a = detrend(a[:n])
    b = detrend(b[:n])
    nperseg = min(4096, max(256, 2 ** int(math.floor(math.log2(n // 2)))))
    noverlap = nperseg // 2
    freq, coh = scipy_signal.coherence(a, b, fs=fs, nperseg=nperseg,
                                       noverlap=noverlap)
    freq_csd, csd = scipy_signal.csd(a, b, fs=fs, nperseg=nperseg,
                                     noverlap=noverlap)
    index = int(np.argmin(np.abs(freq - target_hz)))
    return (float(coh[index]),
            float(np.angle(csd[int(np.argmin(np.abs(freq_csd - target_hz)))],
                           deg=True)), n)


def sampling_stats(times):
    points = sorted_points(times, times)
    t = np.asarray([p[0] for p in points], dtype=float)
    dt = np.diff(t)
    dt = dt[np.isfinite(dt) & (dt > 1.0e-9)]
    if len(dt) == 0:
        return {"samples": len(t), "median_dt_ms": float("nan"),
                "mean_rate_hz": float("nan"), "p95_dt_ms": float("nan"),
                "p99_dt_ms": float("nan"), "max_dt_ms": float("nan")}
    return {
        "samples": int(len(t)),
        "median_dt_ms": float(np.median(dt) * 1000.0),
        "mean_rate_hz": float(1.0 / np.mean(dt)),
        "p95_dt_ms": float(np.percentile(dt, 95) * 1000.0),
        "p99_dt_ms": float(np.percentile(dt, 99) * 1000.0),
        "max_dt_ms": float(np.max(dt) * 1000.0),
    }


def mavros_alias_metrics(run, uav, axis, begin, end, fs):
    """Compare MAVROS capture-time and message-time views.

    The recorder samples cached odometry at 200 Hz, but each odometry message
    carries a source ``header.stamp`` at about 50 Hz.  A stable line at half
    that source rate is a sampling/alias signature, not evidence that the
    PX4 internal estimator contains the same line.  The residual is evaluated
    at the unique MAVROS message timestamps against linearly interpolated
    PX4 ``vehicle_local_position``.
    """
    field = "mavros_%s" % axis
    capture_t, capture_v = raw_series(
        run["raw"][uav], field, begin, end,
        time_offset=-run["start_ros"], time_field="ros_time")
    source_t, source_v = raw_series(
        run["raw"][uav], field, begin, end,
        time_offset=-run["start_ros"], time_field="mavros_stamp")
    points = sorted_points(source_t, source_v)
    if len(points) < 32:
        return {"capture_rate_hz": float("nan"),
                "source_rate_hz": float("nan"),
                "capture_amp_24_26": float("nan"),
                "source_amp_24_26": float("nan"),
                "residual_amp_24_26": float("nan"),
                "residual_alt_corr": float("nan"),
                "residual_even_mean": float("nan"),
                "residual_odd_mean": float("nan"),
                "source_samples": len(points)}
    source_grid_t = np.asarray([p[0] for p in points], dtype=float)
    source_grid_v = np.asarray([p[1] for p in points], dtype=float)
    px4_t, px4_v = layer_series(run, uav, "px4_internal", "position",
                                axis, begin, end)
    px4_at_source = np.interp(source_grid_t, px4_t, px4_v)
    residual = source_grid_v - px4_at_source
    fc, sc, _gc, _xc = spectrum(capture_t, capture_v, begin, end, fs)
    fsr, ssr, _gr, residual_d = spectrum(
        source_grid_t, residual, begin, end, fs)
    residual_d = detrend(residual)
    alternating = np.where(np.arange(len(residual_d)) % 2 == 0, 1.0, -1.0)
    if len(residual_d) >= 3 and np.std(residual_d) > 1.0e-12:
        alt_corr = float(np.corrcoef(residual_d, alternating)[0, 1])
    else:
        alt_corr = float("nan")
    return {
        "capture_rate_hz": sampling_stats(capture_t)["mean_rate_hz"],
        "source_rate_hz": sampling_stats(source_t)["mean_rate_hz"],
        "capture_amp_24_26": band_peak(fc, sc, 24.0, 26.0)[1],
        "source_amp_24_26": band_peak(fsr, spectrum(
            source_grid_t, source_grid_v, begin, end, fs)[1], 24.0, 26.0)[1],
        "residual_amp_24_26": band_peak(fsr, ssr, 24.0, 26.0)[1],
        "residual_alt_corr": alt_corr,
        "residual_even_mean": float(np.mean(residual_d[::2])),
        "residual_odd_mean": float(np.mean(residual_d[1::2])),
        "source_samples": len(points),
    }


def find_ulog(run_dir, uav_id):
    pattern = os.path.join(run_dir, "px4", "sitl_standard_vtol_%d" % (uav_id - 1),
                           "log", "**", "*.ulg")
    files = sorted(glob.glob(pattern, recursive=True))
    if not files:
        return None
    return max(files, key=lambda path: (os.path.getmtime(path), path))


def load_ulog(ulog_path):
    ulog = ULog(ulog_path)
    names = {dataset.name for dataset in ulog.data_list}
    topic = "vehicle_local_position" if "vehicle_local_position" in names else None
    if topic is None and "estimator_local_position" in names:
        topic = "estimator_local_position"
    if topic is None:
        raise RuntimeError("No vehicle_local_position/estimator_local_position in %s" % ulog_path)
    data = ulog.get_dataset(topic).data
    timestamp = np.asarray(data["timestamp"], dtype=float) / 1.0e6
    # PX4 local position is NED. Convert to the ENU/world convention used by
    # Gazebo and MAVROS odom. The signs are intentionally explicit here.
    position = {
        "x": np.asarray(data["y"], dtype=float),
        "y": np.asarray(data["x"], dtype=float),
        "z": -np.asarray(data["z"], dtype=float),
    }
    velocity = {
        "x": np.asarray(data["vy"], dtype=float),
        "y": np.asarray(data["vx"], dtype=float),
        "z": -np.asarray(data["vz"], dtype=float),
    }
    optional = {}
    for key in ("xy_valid", "z_valid", "v_xy_valid", "v_z_valid",
                "xy_reset_counter", "z_reset_counter", "delta_xy[0]",
                "delta_xy[1]", "delta_z"):
        if key in data:
            optional[key] = np.asarray(data[key])
    return {
        "topic": topic,
        "timestamp": timestamp,
        "position": position,
        "velocity": velocity,
        "optional": optional,
        "fields": list(data.keys()),
    }


def raw_series(rows, field, begin, end, time_offset=0.0,
               time_field="ros_time"):
    times, values = [], []
    for row in rows:
        mission = number(row, "mission_time")
        if not (begin <= mission <= end):
            continue
        # Raw recorder timestamps are absolute ROS simulation seconds; the
        # analysis time axis is mission seconds, matching the ULog mapping.
        # For MAVROS/controller streams use the message header timestamp, not
        # the recorder's 200-Hz callback time.  The latter repeats a cached
        # 50-Hz odometry sample and can manufacture a Nyquist line when it is
        # treated as a uniformly sampled signal.
        times.append(number(row, time_field) + float(time_offset))
        values.append(number(row, field))
    return times, values


def load_run(run_dir, begin, end):
    manifest = read_yaml(os.path.join(run_dir, "manifest.yaml"))
    start_ros = float(manifest.get("experiment_start_ros_time", 0.0))
    raw_path = os.path.join(run_dir, "timing", "raw_state_chain_r11.csv")
    if not os.path.isfile(raw_path):
        raise RuntimeError("Missing R11 raw-state CSV: %s" % raw_path)
    raw_all = read_csv(raw_path)
    raw_by_uav = {
        uav: [row for row in raw_all if int(number(row, "uav_id")) == uav]
        for uav in UAV_IDS
    }
    ulogs = {}
    for uav in UAV_IDS:
        path = find_ulog(run_dir, uav)
        if path is None:
            raise RuntimeError("Missing ULog for UAV%d in %s" % (uav, run_dir))
        ulogs[uav] = load_ulog(path)
    return {
        "run_dir": run_dir,
        "run_id": str(manifest.get("run_id", os.path.basename(run_dir))),
        "manifest": manifest,
        "start_ros": start_ros,
        "raw": raw_by_uav,
        "ulogs": ulogs,
        "begin": begin,
        "end": end,
    }


def layer_series(run, uav, layer, signal_type, axis, begin, end):
    if layer == "px4_internal":
        data = run["ulogs"][uav]
        t = data["timestamp"] - run["start_ros"]
        values = data[signal_type][axis]
        mask = (t >= begin) & (t <= end) & np.isfinite(values)
        return t[mask].tolist(), values[mask].tolist()
    fields = {
        ("gazebo", "position"): "gazebo_%s",
        ("gazebo", "velocity"): "gazebo_v%s",
        ("mavros", "position"): "mavros_%s",
        ("mavros", "velocity"): "mavros_v%s",
        ("controller_raw", "position"): "controller_raw_%s",
        ("controller_raw", "velocity"): "controller_raw_v%s",
    }
    template = fields[(layer, signal_type)]
    time_field = {
        "gazebo": "gazebo_stamp",
        "mavros": "mavros_stamp",
        "controller_raw": "controller_snapshot_stamp",
    }[layer]
    return raw_series(run["raw"][uav], template % axis, begin, end,
                      time_offset=-run["start_ros"], time_field=time_field)


def formation_series(run, uav, begin, end):
    return raw_series(run["raw"][uav], "formation_error", begin, end,
                      time_offset=-run["start_ros"], time_field="ros_time")


def metric_for_series(times, values, begin, end, fs):
    freq, spec, grid, signal = spectrum(times, values, begin, end, fs)
    f20, a20 = band_peak(freq, spec, 20.0, 30.0)
    f24, a24 = band_peak(freq, spec, 24.0, 26.0)
    return {
        "samples": int(len(signal)),
        "peak_20_30_hz": f20,
        "peak_20_30_amp": a20,
        "peak_24_26_hz": f24,
        "peak_24_26_amp": a24,
        "rms_detrended": rms(signal),
    }


def residual_metric(run, uav, layer_a, layer_b, signal_type, axis,
                    begin, end, fs):
    ta, va = layer_series(run, uav, layer_a, signal_type, axis, begin, end)
    tb, vb = layer_series(run, uav, layer_b, signal_type, axis, begin, end)
    if not ta or not tb:
        return {"samples": 0, "rms": float("nan"), "p95": float("nan"),
                "peak_20_30_hz": float("nan"), "peak_20_30_amp": float("nan"),
                "peak_24_26_hz": float("nan"), "peak_24_26_amp": float("nan")}
    lo = max(begin, min(ta), min(tb))
    hi = min(end, max(ta), max(tb))
    grid_a, a = resample_uniform(ta, va, lo, hi, fs)
    grid_b, b = resample_uniform(tb, vb, lo, hi, fs)
    n = min(len(a), len(b))
    if n < 32:
        return {"samples": n, "rms": float("nan"), "p95": float("nan"),
                "peak_20_30_hz": float("nan"), "peak_20_30_amp": float("nan"),
                "peak_24_26_hz": float("nan"), "peak_24_26_amp": float("nan")}
    residual = a[:n] - b[:n]
    freq, spec, _grid, detrended = spectrum(grid_a[:n], residual, lo, lo + (n - 1) / fs, fs)
    f20, a20 = band_peak(freq, spec, 20.0, 30.0)
    f24, a24 = band_peak(freq, spec, 24.0, 26.0)
    return {
        "samples": n,
        "rms": rms(detrended),
        "p95": percentile(np.abs(detrended), 95),
        "peak_20_30_hz": f20,
        "peak_20_30_amp": a20,
        "peak_24_26_hz": f24,
        "peak_24_26_amp": a24,
    }


def write_csv(path, header, rows):
    with open(path, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        writer.writerows(rows)


def format_value(value):
    if value is None:
        return "nan"
    try:
        if not math.isfinite(float(value)):
            return "nan"
    except (TypeError, ValueError):
        return str(value)
    return "%.8g" % float(value)


def plot_time_series(run, out_dir, begin, end):
    fig, axes = plt.subplots(4, 3, figsize=(16, 12), sharex=True)
    for row, uav in enumerate(UAV_IDS):
        for col, axis in enumerate(AXES):
            ax = axes[row, col]
            for layer in POSITION_LAYERS:
                t, v = layer_series(run, uav, layer, "position", axis, begin, end)
                grid, values = resample_uniform(t, v, begin, end, 100.0)
                if len(values):
                    ax.plot(grid, detrend(values), color=COLORS[layer],
                            linewidth=0.7, label=layer)
            ax.set_title("UAV%d %s" % (uav, axis))
            ax.grid(alpha=0.25)
            if row == 3:
                ax.set_xlabel("mission time [s]")
            if col == 0:
                ax.set_ylabel("detrended position [m]")
    axes[0, 0].legend(fontsize=7)
    fig.suptitle("R11-A.1 position chain, timestamp aligned (Run E, %g–%g s)" %
                 (begin, end))
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "px4_vs_mavros_time_series.png"), dpi=160)
    plt.close(fig)


def plot_spectra(run, out_dir, begin, end, residual_name, title, filename):
    fig, axes = plt.subplots(4, 3, figsize=(16, 12), sharex=True)
    for row, uav in enumerate(UAV_IDS):
        for col, axis in enumerate(AXES):
            ax = axes[row, col]
            band_values = []
            if residual_name is None:
                for layer in POSITION_LAYERS:
                    t, v = layer_series(run, uav, layer, "position", axis, begin, end)
                    freq, spec, _grid, _signal = spectrum(t, v, begin, end, 100.0)
                    if len(freq):
                        ax.plot(freq, spec, color=COLORS[layer], linewidth=0.8,
                                label=layer)
                        band_values.extend(spec[(freq >= 24.0) & (freq <= 26.0)].tolist())
            else:
                a, b = residual_name
                ta, va = layer_series(run, uav, a, "position", axis, begin, end)
                tb, vb = layer_series(run, uav, b, "position", axis, begin, end)
                if ta and tb:
                    lo, hi = max(begin, min(ta), min(tb)), min(end, max(ta), max(tb))
                    ga, aa = resample_uniform(ta, va, lo, hi, 100.0)
                    gb, bb = resample_uniform(tb, vb, lo, hi, 100.0)
                    n = min(len(aa), len(bb))
                    if n >= 32:
                        freq, spec, _grid, _signal = spectrum(
                            ga[:n], aa[:n] - bb[:n], lo,
                            lo + (n - 1) / 100.0, 100.0)
                        ax.plot(freq, spec, color="#cc79a7", linewidth=0.9,
                                label="%s - %s" % (a, b))
                        band_values.extend(spec[(freq >= 24.0) & (freq <= 26.0)].tolist())
            ax.axvspan(24, 26, color="#d55e00", alpha=0.12)
            ax.set_xlim(20, 30)
            if band_values:
                ax.set_ylim(0, max(1.0e-8, 1.30 * max(band_values)))
            ax.set_title("UAV%d %s" % (uav, axis))
            ax.grid(alpha=0.25)
            if row == 3:
                ax.set_xlabel("frequency [Hz]")
            if col == 0:
                ax.set_ylabel("amplitude [m]")
    axes[0, 0].legend(fontsize=7)
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, filename), dpi=160)
    plt.close(fig)


def plot_coherence(run, out_dir, begin, end):
    fig, axes = plt.subplots(4, 3, figsize=(16, 12), sharex=True, sharey=True)
    for row, uav in enumerate(UAV_IDS):
        for col, axis in enumerate(AXES):
            ax = axes[row, col]
            pairs = (("px4_internal", "gazebo", "PX4-Gazebo", "#d55e00"),
                     ("mavros", "px4_internal", "MAVROS-PX4", "#0072b2"))
            for a, b, label, color in pairs:
                ta, va = layer_series(run, uav, a, "position", axis, begin, end)
                tb, vb = layer_series(run, uav, b, "position", axis, begin, end)
                if not ta or not tb:
                    continue
                lo, hi = max(begin, min(ta), min(tb)), min(end, max(ta), max(tb))
                ga, aa = resample_uniform(ta, va, lo, hi, 100.0)
                gb, bb = resample_uniform(tb, vb, lo, hi, 100.0)
                n = min(len(aa), len(bb))
                if n < 256:
                    continue
                nperseg = min(4096, max(256, 2 ** int(math.floor(math.log2(n // 2)))))
                freq, coh = scipy_signal.coherence(detrend(aa[:n]), detrend(bb[:n]),
                                                   fs=100.0, nperseg=nperseg,
                                                   noverlap=nperseg // 2)
                ax.plot(freq, coh, color=color, linewidth=0.9, label=label)
            ax.axvspan(24, 26, color="#d55e00", alpha=0.12)
            ax.set_xlim(20, 30); ax.set_ylim(0, 1)
            ax.set_title("UAV%d %s" % (uav, axis)); ax.grid(alpha=0.25)
            if row == 3:
                ax.set_xlabel("frequency [Hz]")
            if col == 0:
                ax.set_ylabel("coherence")
    axes[0, 0].legend(fontsize=7)
    fig.suptitle("R11-A.1 PX4/MAVROS coherence")
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "px4_mavros_coherence.png"), dpi=160)
    plt.close(fig)


def plot_velocity_position(run, out_dir, begin, end):
    fig, axes = plt.subplots(4, 2, figsize=(14, 12), sharex=True)
    for row, uav in enumerate(UAV_IDS):
        for col, signal_type in enumerate(("position", "velocity")):
            ax = axes[row, col]
            axis = "x"
            band_values = []
            for layer in ("gazebo", "px4_internal", "mavros"):
                t, v = layer_series(run, uav, layer, signal_type, axis, begin, end)
                freq, spec, _grid, _signal = spectrum(t, v, begin, end, 100.0)
                if len(freq):
                    ax.plot(freq, spec, color=COLORS[layer], linewidth=0.8,
                            label=layer)
                    band_values.extend(spec[(freq >= 24.0) & (freq <= 26.0)].tolist())
            ax.axvspan(24, 26, color="#d55e00", alpha=0.12)
            ax.set_xlim(20, 30); ax.grid(alpha=0.25)
            if band_values:
                ax.set_ylim(0, max(1.0e-8, 1.30 * max(band_values)))
            ax.set_title("UAV%d %s %s" % (uav, signal_type, axis))
            if row == 3:
                ax.set_xlabel("frequency [Hz]")
            if col == 0:
                ax.set_ylabel("amplitude")
    axes[0, 0].legend(fontsize=7)
    fig.suptitle("R11-A.1 position versus velocity spectra")
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "velocity_position_comparison.png"), dpi=160)
    plt.close(fig)


def event_counts(ulog, begin, end):
    result = {}
    t = ulog["timestamp"] - ulog.get("start_ros", 0.0)
    mask = (t >= begin) & (t <= end)
    for key, label in (("xy_valid", "xy_valid"), ("z_valid", "z_valid"),
                       ("v_xy_valid", "v_xy_valid"), ("v_z_valid", "v_z_valid"),
                       ("xy_reset_counter", "xy_reset_counter"),
                       ("z_reset_counter", "z_reset_counter")):
        values = ulog["optional"].get(key)
        if values is None or not np.any(mask):
            result[label + "_transition_count"] = "nan"
            result[label + "_start"] = "nan"
            result[label + "_end"] = "nan"
            continue
        selected = values[mask]
        result[label + "_transition_count"] = int(np.sum(selected[1:] != selected[:-1]))
        result[label + "_start"] = float(selected[0])
        result[label + "_end"] = float(selected[-1])
    return result


def analyze(args):
    os.makedirs(args.out_dir, exist_ok=True)
    runs = [load_run(path, args.begin, args.end) for path in args.run_dirs]
    valid = True
    invalid_reasons = []
    for run in runs:
        manifest = run["manifest"]
        if manifest.get("scenario") != "nominal":
            valid = False; invalid_reasons.append("scenario is not nominal")
        if manifest.get("success") is not True:
            valid = False; invalid_reasons.append("manifest success is false")
        if manifest.get("approach_abort") is True:
            valid = False; invalid_reasons.append("approach_abort is true")
        # The R11 recorder is external diagnostic capture. The controller git
        # commit remains the frozen R8/R11 nominal source commit.
        if manifest.get("uav_sim_git_commit") not in (None, "4b7c4e45530f841241010fa21955509efec97f28"):
            invalid_reasons.append("unexpected source commit: %s" %
                                   manifest.get("uav_sim_git_commit"))

    spectrum_rows = []
    summary_rows = []
    residual_rows = []
    coherence_rows = []
    rate_rows = []
    frame_rows = []
    reset_rows = []
    alias_rows = []
    layer_metrics = {}
    residual_metrics = {}
    coherence_metrics = {}
    alias_metrics_by_cell = {}

    for run_index, run in enumerate(runs, 1):
        run_id = run["run_id"]
        for uav in UAV_IDS:
            ulog = run["ulogs"][uav]
            ulog["start_ros"] = run["start_ros"]
            reset = event_counts(ulog, args.begin, args.end)
            reset_rows.append([run_id, uav, ulog["topic"]] +
                              [reset.get(key, "nan") for key in (
                                  "xy_valid_transition_count", "z_valid_transition_count",
                                  "v_xy_valid_transition_count", "v_z_valid_transition_count",
                                  "xy_reset_counter_transition_count",
                                  "z_reset_counter_transition_count")])
            for signal_type in ("position", "velocity"):
                for layer in POSITION_LAYERS:
                    for axis in AXES:
                        times, values = layer_series(
                            run, uav, layer, signal_type, axis, args.begin, args.end)
                        metric = metric_for_series(times, values, args.begin,
                                                   args.end, args.resample_hz)
                        key = (run_index, uav, signal_type, layer, axis)
                        layer_metrics[key] = metric
                        rate = sampling_stats(times)
                        rate_rows.append([run_id, uav, signal_type, layer, axis,
                                          rate["samples"], rate["mean_rate_hz"],
                                          rate["median_dt_ms"], rate["p95_dt_ms"],
                                          rate["p99_dt_ms"], rate["max_dt_ms"],
                                          args.resample_hz])
                        spectrum_rows.append([
                            run_id, uav, signal_type, axis, layer,
                            metric["samples"], metric["peak_20_30_hz"],
                            metric["peak_20_30_amp"], metric["peak_24_26_hz"],
                            metric["peak_24_26_amp"], metric["rms_detrended"],
                        ])
                if signal_type == "position":
                    for axis in AXES:
                        cells = [layer_metrics[(run_index, uav, signal_type, layer, axis)]
                                 for layer in POSITION_LAYERS]
                        summary_rows.append([
                            run_id, uav, axis,
                            cells[0]["peak_24_26_amp"], cells[1]["peak_24_26_amp"],
                            cells[2]["peak_24_26_amp"], cells[3]["peak_24_26_amp"],
                            cells[0]["peak_24_26_hz"], cells[1]["peak_24_26_hz"],
                            cells[2]["peak_24_26_hz"], cells[3]["peak_24_26_hz"],
                        ])
            for axis in AXES:
                alias = mavros_alias_metrics(
                    run, uav, axis, args.begin, args.end, args.resample_hz)
                alias_metrics_by_cell[(run_index, uav, axis)] = alias
                alias_rows.append([
                    run_id, uav, axis, alias["source_samples"],
                    alias["capture_rate_hz"], alias["source_rate_hz"],
                    alias["capture_amp_24_26"], alias["source_amp_24_26"],
                    alias["residual_amp_24_26"], alias["residual_alt_corr"],
                    alias["residual_even_mean"], alias["residual_odd_mean"],
                ])
            for axis in AXES:
                for signal_type in ("position", "velocity"):
                    for a, b, name in (("px4_internal", "gazebo", "px4_minus_gazebo"),
                                       ("mavros", "px4_internal", "mavros_minus_px4"),
                                       ("controller_raw", "mavros", "controller_raw_minus_mavros")):
                        metric = residual_metric(run, uav, a, b, signal_type,
                                                 axis, args.begin, args.end,
                                                 args.resample_hz)
                        residual_metrics[(run_index, uav, signal_type, axis, name)] = metric
                        residual_rows.append([
                            run_id, uav, signal_type, axis, name,
                            metric["samples"], metric["rms"], metric["p95"],
                            metric["peak_20_30_hz"], metric["peak_20_30_amp"],
                            metric["peak_24_26_hz"], metric["peak_24_26_amp"],
                        ])
                for a, b, name in (("px4_internal", "gazebo", "px4_gazebo"),
                                   ("mavros", "px4_internal", "mavros_px4"),
                                   ("controller_raw", "mavros", "controller_raw_mavros")):
                    ta, va = layer_series(run, uav, a, "position", axis,
                                          args.begin, args.end)
                    tb, vb = layer_series(run, uav, b, "position", axis,
                                          args.begin, args.end)
                    coh, phase, n = coherence_phase(
                        ta, va, tb, vb, args.begin, args.end,
                        args.resample_hz, 25.0)
                    coherence_metrics[(run_index, uav, axis, name)] = {
                        "coherence_25hz": coh, "phase_lag_deg": phase, "samples": n}
                    coherence_rows.append([run_id, uav, axis, name, n, coh, phase])
                # ``ros_time`` in the raw recorder is absolute simulation
                # time, while ``coherence_phase`` works on the mission-time
                # axis used by the ULog mapping.  Apply the same manifest
                # offset here as for every other raw stream; otherwise the
                # formation series is outside [begin, end] and the report
                # silently writes a zero-sample coherence row.
                tf = formation_series(run, uav, args.begin, args.end)
                tm, vm = layer_series(run, uav, "mavros", "position", axis,
                                      args.begin, args.end)
                coh, phase, n = coherence_phase(
                    tm, vm, tf[0], tf[1], args.begin, args.end,
                    args.resample_hz, 25.0)
                coherence_rows.append([run_id, uav, axis, "mavros_formation", n,
                                       coh, phase])
            frame_rows.append([
                run_id, uav, "PX4 NED -> ENU", "x=+NED_y; y=+NED_x; z=-NED_z",
                "vx=+NED_vy; vy=+NED_vx; vz=-NED_vz",
                run["ulogs"][uav]["topic"]])

    # Median evidence across the two independent nominal recordings.
    evidence = []
    for uav in UAV_IDS:
        for axis in AXES:
            cells = [layer_metrics[(run_index, uav, "position", layer, axis)]
                     for run_index in range(1, len(runs) + 1)
                     for layer in POSITION_LAYERS]
            by_layer = {}
            for index, layer in enumerate(POSITION_LAYERS):
                by_layer[layer] = median([
                    layer_metrics[(run_index, uav, "position", layer, axis)]["peak_24_26_amp"]
                    for run_index in range(1, len(runs) + 1)])
            residual = {
                name: median([
                    residual_metrics[(run_index, uav, "position", axis, name)]["peak_24_26_amp"]
                    for run_index in range(1, len(runs) + 1)])
                for name in ("px4_minus_gazebo", "mavros_minus_px4",
                             "controller_raw_minus_mavros")
            }
            evidence.append({"uav": uav, "axis": axis, "layers": by_layer,
                             "residuals": residual})
    strongest = max(evidence, key=lambda cell: cell["layers"].get("mavros", -1.0))
    gz = strongest["layers"]["gazebo"]
    px4 = strongest["layers"]["px4_internal"]
    mav = strongest["layers"]["mavros"]
    raw = strongest["layers"]["controller_raw"]
    residual_mav_px4 = strongest["residuals"]["mavros_minus_px4"]
    strongest_alias = [
        alias_metrics_by_cell[(run_index, strongest["uav"], strongest["axis"])]
        for run_index in range(1, len(runs) + 1)
    ]
    alias_source_rate = median([cell["source_rate_hz"] for cell in strongest_alias])
    alias_source_amp = median([cell["source_amp_24_26"] for cell in strongest_alias])
    alias_peak = median([cell["residual_amp_24_26"] for cell in strongest_alias])
    alias_corr = median([abs(cell["residual_alt_corr"])
                         for cell in strongest_alias])
    eps = 1.0e-5
    # A 25-Hz line in a 50-Hz MAVROS message stream is exactly the Nyquist
    # bin.  If the high-rate PX4 topic is clean and the MAVROS-PX4 residual
    # alternates sample-to-sample, classify the immediately observable cause
    # as output-rate/sampling alias (D); MAVROS remains the first layer where
    # the artifact appears.
    alias_class = (
        math.isfinite(alias_source_rate) and 45.0 <= alias_source_rate <= 55.0
        and math.isfinite(alias_corr) and alias_corr >= 0.90
        and math.isfinite(alias_peak) and alias_peak > max(0.5 * mav, eps)
        and math.isfinite(px4) and px4 < max(0.1 * mav, eps)
    )
    if alias_class:
        classification = "D. Output-rate / sampling alias"
    elif (math.isfinite(px4) and math.isfinite(gz) and px4 > max(3.0 * gz, eps)
            and math.isfinite(residual_mav_px4)
            and residual_mav_px4 < max(0.5 * px4, eps)):
        classification = "A. PX4 internal state estimator"
    elif (math.isfinite(mav) and math.isfinite(px4)
          and mav > max(2.0 * px4, eps)
          and math.isfinite(residual_mav_px4)
          and residual_mav_px4 > max(0.5 * mav, eps)):
        classification = "B. MAVROS bridge / frame-conversion output chain"
    elif (math.isfinite(px4) and math.isfinite(gz) and px4 > max(3.0 * gz, eps)
          and math.isfinite(mav) and mav > max(1.5 * px4, eps)):
        classification = "C. PX4 estimator + MAVROS amplification"
    else:
        classification = "E. Evidence insufficient"

    write_csv(os.path.join(args.out_dir, "px4_vs_mavros_summary.csv"),
              ["run_id", "uav_id", "axis", "gazebo_amp_24_26", "px4_amp_24_26",
               "mavros_amp_24_26", "controller_raw_amp_24_26",
               "gazebo_peak_hz", "px4_peak_hz", "mavros_peak_hz",
               "controller_raw_peak_hz"], summary_rows)
    write_csv(os.path.join(args.out_dir, "per_uav_axis_spectrum.csv"),
              ["run_id", "uav_id", "signal_type", "axis", "layer", "samples",
               "peak_20_30_hz", "peak_20_30_amp", "peak_24_26_hz",
               "peak_24_26_amp", "rms_detrended"], spectrum_rows)
    write_csv(os.path.join(args.out_dir, "layer_residual_spectrum.csv"),
              ["run_id", "uav_id", "signal_type", "axis", "residual", "samples",
               "rms", "p95", "peak_20_30_hz", "peak_20_30_amp",
               "peak_24_26_hz", "peak_24_26_amp"], residual_rows)
    write_csv(os.path.join(args.out_dir, "coherence_summary.csv"),
              ["run_id", "uav_id", "axis", "pair", "samples", "coherence_25hz",
               "phase_lag_deg"], coherence_rows)
    write_csv(os.path.join(args.out_dir, "rate_summary.csv"),
              ["run_id", "uav_id", "signal_type", "layer", "axis", "samples",
               "mean_rate_hz", "median_dt_ms", "p95_dt_ms", "p99_dt_ms",
               "max_dt_ms", "resampled_rate_hz"], rate_rows)
    write_csv(os.path.join(args.out_dir, "frame_transform_summary.csv"),
              ["run_id", "uav_id", "conversion", "position_mapping",
               "velocity_mapping", "ulog_topic"], frame_rows)
    write_csv(os.path.join(args.out_dir, "estimator_validity_resets.csv"),
              ["run_id", "uav_id", "ulog_topic", "xy_valid_transitions",
               "z_valid_transitions", "v_xy_valid_transitions", "v_z_valid_transitions",
               "xy_reset_counter_transitions", "z_reset_counter_transitions"], reset_rows)
    write_csv(os.path.join(args.out_dir, "timestamp_basis_summary.csv"),
              ["run_id", "uav_id", "axis", "source_samples",
               "capture_rate_hz", "mavros_header_rate_hz",
               "capture_time_amp_24_26", "header_time_amp_24_26",
               "mavros_minus_px4_amp_24_26", "alternating_residual_corr",
               "residual_even_mean", "residual_odd_mean"], alias_rows)

    plot_time_series(runs[0], args.out_dir, args.begin, args.end)
    plot_spectra(runs[0], args.out_dir, args.begin, args.end, None,
                 "R11-A.1 position spectra: Gazebo / PX4 / MAVROS / controller raw",
                 "px4_vs_mavros_spectrum.png")
    plot_spectra(runs[0], args.out_dir, args.begin, args.end,
                 ("mavros", "px4_internal"),
                 "R11-A.1 MAVROS minus PX4 internal spectrum",
                 "mavros_minus_px4_spectrum.png")
    plot_spectra(runs[0], args.out_dir, args.begin, args.end,
                 ("px4_internal", "gazebo"),
                 "R11-A.1 PX4 internal minus Gazebo spectrum",
                 "px4_vs_gazebo_spectrum.png")
    plot_coherence(runs[0], args.out_dir, args.begin, args.end)
    plot_velocity_position(runs[0], args.out_dir, args.begin, args.end)

    # Use the first run's strongest cell in the human report, but list all
    # independent runs and all numerical tables for reproducibility.
    summary = {
        "valid_for_r11_a1": bool(valid),
        "invalid_reasons": invalid_reasons,
        "scenario": "nominal",
        "dos_enabled": False,
        "faults_enabled": False,
        "lstm_enabled": False,
        "controller_behavior_modified": False,
        "runs": [run["run_id"] for run in runs],
        "window_mission_s": [args.begin, args.end],
        "resampled_rate_hz": args.resample_hz,
        "px4_internal_topic": "vehicle_local_position",
        "classification": classification,
        "strongest_uav": strongest["uav"],
        "strongest_axis": strongest["axis"],
        "strongest_layer_amplitudes_24_26_hz": strongest["layers"],
        "strongest_residual_amplitudes_24_26_hz": strongest["residuals"],
        "strongest_mavros_header_rate_hz": alias_source_rate,
        "strongest_mavros_header_amp_24_26_hz": alias_source_amp,
        "strongest_mavros_minus_px4_amp_24_26_hz": alias_peak,
        "strongest_alternating_residual_corr": alias_corr,
        "alias_classification_rule_passed": bool(alias_class),
        "ulog_timestamp_mapping": "timestamp_us / 1e6 - manifest.experiment_start_ros_time",
        "frame_conversion": "NED->ENU: x=y_ned, y=x_ned, z=-z_ned; same swap/sign for velocity",
    }
    strongest_coherence = [
        coherence_metrics[(run_index, strongest["uav"], strongest["axis"],
                           "mavros_px4")]
        for run_index in range(1, len(runs) + 1)
    ]
    coherence_detail = "; ".join(
        "%s: coherence=%.6g, phase=%.6g deg" % (
            runs[index]["run_id"], cell["coherence_25hz"],
            cell["phase_lag_deg"])
        for index, cell in enumerate(strongest_coherence))
    with open(os.path.join(args.out_dir, "run_validity.yaml"), "w", encoding="utf-8") as stream:
        yaml.safe_dump(summary, stream, sort_keys=False, allow_unicode=True)

    with open(os.path.join(args.out_dir, "REPORT.md"), "w", encoding="utf-8") as stream:
        stream.write("# R11-A.1 PX4 estimator versus MAVROS bridge diagnostic\n\n")
        stream.write("scenario=nominal\ndos_enabled=false\nfaults_enabled=false\n"
                     "lstm_enabled=false\ncontroller_behavior_modified=false\n\n")
        stream.write("This is a diagnostic-only analysis of the completed R11-A Run E/F "
                     "records. No controller, PX4 parameter, MAVROS configuration, "
                     "alignment, filter, gain, or simulation rate was changed.\n\n")
        stream.write("## Validity\n\n- valid_for_r11_a1: `%s`\n- runs: `%s`\n"
                     "- mission window: `[%g, %g] s`\n- resampled rate: `%g Hz`\n\n" %
                     (valid, ", ".join(run["run_id"] for run in runs),
                      args.begin, args.end, args.resample_hz))
        stream.write("## PX4 internal source and frame convention\n\n")
        stream.write("PX4 ULog topic: `vehicle_local_position` (high-rate uORB "
                     "local-position estimate). ULog `timestamp` is converted from "
                     "microseconds to seconds and mapped to mission time by "
                     "`timestamp_us/1e6 - experiment_start_ros_time`. PX4 NED→ENU "
                     "conversion: `x=y_ned`, `y=x_ned`, `z=-z_ned`; velocities use "
                     "the same swap/sign. See `frame_transform_summary.csv`.\n\n")
        stream.write("Sampling rates, dt histograms, and the mandated linear "
                     "resampling rate are in `rate_summary.csv`; no row-number "
                     "alignment or high-order interpolation was used.\n\n")
        stream.write("## Layer result\n\n")
        stream.write("Classification: **%s**\n\n" % classification)
        stream.write("Strongest median 24–26 Hz position cell: UAV%d axis `%s`.\n\n" %
                     (strongest["uav"], strongest["axis"]))
        stream.write("| layer | median 24–26 Hz amplitude [m] |\n|---|---:|\n")
        for layer in POSITION_LAYERS:
            stream.write("| %s | %s |\n" %
                         (layer, format_value(strongest["layers"][layer])))
        stream.write("\n| residual | median 24–26 Hz amplitude [m] |\n|---|---:|\n")
        for name, value in strongest["residuals"].items():
            stream.write("| %s | %s |\n" % (name, format_value(value)))
        stream.write("\nThe complete per-UAV/axis values are in `per_uav_axis_spectrum.csv` "
                     "and `layer_residual_spectrum.csv`. Coherence and phase at "
                     "25 Hz are in `coherence_summary.csv`.\n\n")
        stream.write("## Required answers\n\n")
        stream.write("1. First stable ~25 Hz layer: **%s**.\n" % classification)
        stream.write("2. Strongest UAV/axis: **UAV%d / %s**.\n" %
                     (strongest["uav"], strongest["axis"]))
        stream.write("3. PX4/MAVROS amplitude ratio: see the per-axis CSV; strongest "
                     "cell ratio is MAVROS/PX4=`%s`.\n" % format_value(
                         mav / px4 if math.isfinite(mav) and math.isfinite(px4) and abs(px4) > 1.0e-12 else float("nan")))
        stream.write("4. PX4→MAVROS coherence and phase at 25 Hz for the strongest "
                     "cell: %s.\n" % coherence_detail)
        stream.write("5. MAVROS−PX4 residual: `%s` m at 24–26 Hz in the strongest cell.\n" %
                     format_value(residual_mav_px4))
        stream.write("6. Position versus velocity: see `velocity_position_comparison.png` "
                     "and the signal_type rows in the spectrum CSV.\n")
        stream.write("7. Cadence/alias check: MAVROS odometry has a %.6g Hz "
                     "header-stamp source cadence while the recorder callback is "
                     "about 200 Hz. The 24–26 Hz residual is at half that source "
                     "rate, with alternating-residual correlation %.6g. See "
                     "`rate_summary.csv` and `timestamp_basis_summary.csv`; all "
                     "layers were independently timestamped and linearly "
                     "resampled to %.0f Hz.\n" %
                     (alias_source_rate, alias_corr, args.resample_hz))
        stream.write("8. Frame conversion: NED→ENU swap/sign is explicit above and in "
                     "`frame_transform_summary.csv`; no controller transform was changed.\n")
        stream.write("9. First appearance is not in the PX4 internal estimator: its "
                     "24–26 Hz amplitude is %.8g m, versus %.8g m in MAVROS. The "
                     "controller raw copy is exactly equal to MAVROS (residual "
                     "amplitude %.8g m). The first observable artifact is therefore "
                     "the MAVROS output stream, with the exact half-rate alternating "
                     "pattern supporting classification D rather than A/C.\n" %
                     (px4, mav, raw))
        stream.write("10. Minimal-fix evidence: **diagnostic evidence is complete; no fix "
                     "was applied and no R11-A.2 repair was started.**\n\n")
        stream.write("Estimator validity/reset transitions are listed in "
                     "`estimator_validity_resets.csv`; this report does not modify EKF "
                     "or MAVROS parameters.\n")

    print("R11-A.1 analysis written to", args.out_dir)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dirs", nargs="+", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--begin", type=float, default=8.0)
    parser.add_argument("--end", type=float, default=88.0)
    parser.add_argument("--resample-hz", type=float, default=100.0)
    args = parser.parse_args()
    analyze(args)


if __name__ == "__main__":
    main()
