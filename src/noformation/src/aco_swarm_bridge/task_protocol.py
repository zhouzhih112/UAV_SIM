"""Validation and normalization for newline-delimited task JSON."""

import math


class TaskProtocolError(ValueError):
    """Raised when an inbound task violates the wire protocol."""


def _as_finite_float(value, field_name):
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise TaskProtocolError("{} must be numeric".format(field_name))
    if not math.isfinite(number):
        raise TaskProtocolError("{} must be finite".format(field_name))
    return number


def normalize_task(payload, uav_count, max_waypoints=10000,
                   default_frame="map"):
    if not isinstance(payload, dict):
        raise TaskProtocolError("task must be a JSON object")

    raw_uav_id = payload.get("uav_id")
    if isinstance(raw_uav_id, bool):
        raise TaskProtocolError("uav_id must be an integer")
    if isinstance(raw_uav_id, float) and not raw_uav_id.is_integer():
        raise TaskProtocolError("uav_id must be an integer")
    try:
        uav_id = int(raw_uav_id)
    except (KeyError, TypeError, ValueError):
        raise TaskProtocolError("uav_id must be an integer")
    if uav_id < 0 or uav_id >= uav_count:
        raise TaskProtocolError(
            "uav_id {} outside 0..{}".format(uav_id, uav_count - 1))

    waypoints = payload.get("waypoints")
    if not isinstance(waypoints, list) or not waypoints:
        raise TaskProtocolError("waypoints must be a non-empty list")
    if len(waypoints) > max_waypoints:
        raise TaskProtocolError(
            "waypoint count {} exceeds limit {}".format(
                len(waypoints), max_waypoints))

    normalized = []
    for index, waypoint in enumerate(waypoints):
        if not isinstance(waypoint, (list, tuple)) or len(waypoint) != 3:
            raise TaskProtocolError(
                "waypoints[{}] must be [x,y,z]".format(index))
        normalized.append([
            _as_finite_float(waypoint[0], "waypoints[{}].x".format(index)),
            _as_finite_float(waypoint[1], "waypoints[{}].y".format(index)),
            _as_finite_float(waypoint[2], "waypoints[{}].z".format(index)),
        ])

    frame_id = payload.get("frame_id", default_frame)
    if not isinstance(frame_id, str) or not frame_id.strip():
        raise TaskProtocolError("frame_id must be a non-empty string")

    return {
        "uav_id": uav_id,
        "frame_id": frame_id.strip(),
        "waypoints": normalized,
    }


def normalize_message(payload, uav_count, max_waypoints=10000,
                      default_frame="map"):
    """Accept one task or {"paths": [task, ...]} and return task list."""
    if isinstance(payload, dict) and "paths" in payload:
        paths = payload["paths"]
        if not isinstance(paths, list) or not paths:
            raise TaskProtocolError("paths must be a non-empty list")
        tasks = [normalize_task(task, uav_count, max_waypoints, default_frame)
                 for task in paths]
        ids = [task["uav_id"] for task in tasks]
        if len(ids) != len(set(ids)):
            raise TaskProtocolError("paths contains duplicate uav_id values")
        return tasks
    return [normalize_task(payload, uav_count, max_waypoints, default_frame)]
