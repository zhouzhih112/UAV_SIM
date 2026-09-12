"""Longitudinal actuation mappings prepared by Phase 3.9.

The identified inverse and command governor are opt-in building blocks.  The
runtime configuration remains on the legacy linear adapter until a bounded
confirmation flight explicitly selects otherwise.
"""


MODES = ("legacy_linear", "identified_inverse", "refined_identified")


def clamp(value, lower, upper):
    return min(max(float(value), float(lower)), float(upper))


def interpolate_map(value, points):
    """Bounded piecewise-linear interpolation with no extrapolation."""
    if not points:
        raise ValueError("piecewise map requires at least one point")
    ordered = sorted((float(point[0]), float(point[1])) for point in points)
    x = float(value)
    if x <= ordered[0][0]:
        return ordered[0][1]
    if x >= ordered[-1][0]:
        return ordered[-1][1]
    for left, right in zip(ordered[:-1], ordered[1:]):
        if left[0] <= x <= right[0]:
            fraction = (x - left[0]) / (right[0] - left[0])
            return left[1] + fraction * (right[1] - left[1])
    raise RuntimeError("unreachable interpolation interval")


def trim_from_model(speed, model):
    points = model.get("u_trim_points")
    if points:
        return interpolate_map(speed, points)
    coefficients = model.get("u_trim_coefficients_high_to_low")
    if coefficients:
        result = 0.0
        for coefficient in coefficients:
            result = result * float(speed) + float(coefficient)
        return result
    return float(model["T_trim"])


def thrust_gain_from_model(speed, model):
    points = model.get("b_u_points")
    return (interpolate_map(speed, points) if points
            else float(model["b_u"]))


def legacy_linear(acceleration_command, trim, k_t, limits):
    """Map acceleration-equivalent effective input using the frozen adapter."""
    raw = float(trim) + float(k_t) * float(acceleration_command)
    limited = clamp(raw, limits[0], limits[1])
    return {"raw_thrust": raw, "thrust": limited,
            "limited": limited != raw}


def identified_inverse(acceleration_command, speed, pitch, gamma, model,
                       limits):
    """Invert the local coupled normalized-thrust acceleration model."""
    # Phase 3.12 adds a speed-dependent steady trim.  Older Phase-3.9 model
    # dictionaries do not contain this field and retain the historical
    # constant ``T_trim`` behavior below.
    trim = trim_from_model(speed, model)
    numerator = (float(acceleration_command) - float(model["a0"])
                 - float(model["b_V"]) * (float(speed) - float(model["V_trim"]))
                 - float(model["b_pitch"]) * (float(pitch) - float(model["pitch_trim"]))
                 - float(model["b_gamma"]) * (float(gamma) - float(model["gamma_trim"])))
    b_u = float(model["b_u"])
    if abs(b_u) < 1e-9:
        raise ValueError("identified b_u must be nonzero")
    raw = trim + numerator / b_u
    limited = clamp(raw, limits[0], limits[1])
    # The return fields make saturation explicit to callers and diagnostics;
    # existing callers using only ``thrust`` remain backward compatible.
    return {"raw_thrust": raw, "thrust": limited,
            "limited": limited != raw,
            "u_trim": trim,
            "requested_acceleration": float(acceleration_command),
            "achievable_acceleration": float(acceleration_command)
            if limited == raw else None,
            "limit_reason": "none" if limited == raw else "thrust_envelope"}


def refined_identified(acceleration_command, desired_speed, actual_speed,
                       pitch, gamma, model, limits, previous_thrust=None,
                       dt=0.02):
    """Phase-3.13 inverse: trim feedforward plus dynamic acceleration.

    ``u_trim(Vd)`` accounts for steady speed-dependent drag.  Consequently
    the old affine model's ``b_V * (V-V_trim)`` term is intentionally not
    applied again.  Pitch/gamma terms remain explicit and interpretable.
    """
    trim = trim_from_model(desired_speed, model)
    b_u = thrust_gain_from_model(actual_speed, model)
    if abs(b_u) < 1.0e-9:
        raise ValueError("identified b_u must be nonzero")
    coupling = (float(model.get("b_pitch", 0.0))
                * (float(pitch) - float(model.get("pitch_trim", 0.0)))
                + float(model.get("b_gamma", 0.0))
                * (float(gamma) - float(model.get("gamma_trim", 0.0))))
    dynamic_acceleration = float(acceleration_command) - coupling
    u_dynamic = dynamic_acceleration / b_u
    residual = (float(model.get("K_res", 0.0))
                * (float(desired_speed) - float(actual_speed)))
    raw = trim + u_dynamic + residual
    envelope_limited = clamp(raw, limits[0], limits[1])
    reason = "none"
    tolerance = 1.0e-12
    if raw < float(limits[0]) - tolerance:
        reason = "model_envelope_negative"
    elif raw > float(limits[1]) + tolerance:
        reason = "model_envelope_positive"
    else:
        envelope_limited = raw
    final = envelope_limited
    rate_limit = float(model.get("thrust_rate_limit_per_s", 0.0))
    rate_limited = False
    if previous_thrust is not None and rate_limit > 0.0:
        maximum_change = rate_limit * max(0.0, float(dt))
        rate_value = clamp(final, float(previous_thrust) - maximum_change,
                           float(previous_thrust) + maximum_change)
        rate_limited = rate_value != final
        if rate_limited:
            reason = ("rate_limit_positive" if rate_value < final
                      else "rate_limit_negative")
        final = rate_value
    achievable = coupling + b_u * (final - trim - residual)
    return {
        "raw_thrust": raw, "thrust": final, "limited": final != raw,
        "u_trim": trim, "u_dynamic": u_dynamic, "u_residual": residual,
        "b_u": b_u, "requested_acceleration": float(acceleration_command),
        "achievable_acceleration": achievable,
        "commanded_acceleration": achievable,
        "model_envelope_limited": abs(envelope_limited - raw) > tolerance,
        "rate_limited": rate_limited, "limit_reason": reason,
    }


def govern_acceleration(requested, previous, dt, lower, upper, rate_limit):
    """Stateless governor step for a future saturation-aware speed loop."""
    bounded = clamp(requested, lower, upper)
    maximum_change = max(0.0, float(rate_limit) * float(dt))
    governed = clamp(bounded, float(previous) - maximum_change,
                     float(previous) + maximum_change)
    return {"requested": float(requested), "achievable": governed,
            "authority_ratio": (governed / float(requested)
                                if abs(float(requested)) > 1e-9 else 1.0),
            "limited": governed != float(requested)}
