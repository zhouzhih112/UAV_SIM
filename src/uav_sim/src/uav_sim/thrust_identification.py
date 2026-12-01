"""Validation and causal schedule lookup for normalized-thrust identification."""


def validate_thrust_identification(config):
    if not isinstance(config, dict):
        raise ValueError("thrust identification config must be a mapping")
    output = dict(config)
    output["target_uav_id"] = int(output.get("target_uav_id", 1))
    if output["target_uav_id"] not in (1, 2, 3, 4):
        raise ValueError("target_uav_id must be 1..4")
    output["trim"] = float(output.get("trim", 0.369))
    lower, upper = (float(x) for x in output.get("safe_thrust_bounds", (0.30, 0.45)))
    if not lower < output["trim"] < upper:
        raise ValueError("trim must be inside safe_thrust_bounds")
    output["safe_thrust_bounds"] = (lower, upper)
    segments = []
    previous_end = 0.0
    for index, raw in enumerate(output.get("segments", ())):
        segment = dict(raw)
        segment["id"] = str(segment.get("id", "segment_%02d" % index))
        segment["kind"] = str(segment.get("kind", "hold"))
        segment["start"] = float(segment["start"])
        segment["end"] = float(segment["end"])
        segment["thrust"] = float(segment["thrust"])
        if segment["start"] < previous_end - 1e-9 or segment["end"] <= segment["start"]:
            raise ValueError("identification segments must be ordered, non-overlapping half-open intervals")
        if not lower <= segment["thrust"] <= upper:
            raise ValueError("segment thrust is outside safe bounds")
        previous_end = segment["end"]
        segments.append(segment)
    if not segments:
        raise ValueError("at least one identification segment is required")
    output["segments"] = tuple(segments)
    safety = dict(output.get("safety", {}))
    defaults = {"maximum_abs_roll": 0.18, "maximum_abs_pitch": 0.18,
                "maximum_abs_gamma": 0.12, "minimum_speed": 14.0,
                "maximum_speed": 22.0, "maximum_altitude_deviation": 6.0}
    for key, default in defaults.items():
        safety[key] = float(safety.get(key, default))
    output["safety"] = safety
    output["fixed_bank"] = float(output.get("fixed_bank", 0.0))
    return output


def scheduled_thrust(config, time_value):
    time_value = float(time_value)
    for index, segment in enumerate(config["segments"]):
        if segment["start"] <= time_value < segment["end"]:
            return segment["thrust"], segment["id"], segment["kind"], index
    return config["trim"], "trim_unscheduled", "trim", -1
