"""Bounded Excel-based pretransition settings (PX4 v1.14 SITL).

Excel V is a kinematic speed; the request gate is measured horizontal ground
speed, NOT measured airspeed. This does not change VT_ARSP_TRANS or any stall,
timeout, or formal tracking-start gate. Only row zero determines transition
settings; a later peak in a 90-second reference is not a takeoff target.
"""

import math


PX4_MC_SPEED_METADATA_MAX = 20.0


def resolve_transition_speed_profile(
        handoff_speeds, *, mode="excel", speed_lead=3.0,
        cruise_floor=12.0, velocity_floor=18.0, speed_margin=1.0,
        maximum_handoff=27.0):
    speeds = tuple(float(value) for value in handoff_speeds)
    mode = str(mode).strip().lower()
    lead, cruise, limit, margin, maximum = map(
        float, (speed_lead, cruise_floor, velocity_floor,
                speed_margin, maximum_handoff))
    if mode not in ("excel", "manual"):
        raise ValueError("pretransition_speed_mode must be excel or manual")
    if not speeds or not all(math.isfinite(value) for value in
                             speeds + (lead, cruise, limit, margin, maximum)):
        raise ValueError("transition speeds/settings must be finite and nonempty")
    if lead < 0.0 or margin <= 0.0:
        raise ValueError("speed lead must be nonnegative and margin positive")
    if not all(10.0 < speed <= maximum for speed in speeds):
        raise ValueError("Excel initial V must be above 10 m/s and at or below "
                         "maximum_handoff_speed")
    requests = tuple(speed - lead for speed in speeds)
    if not all(10.0 < request <= speed
               for request, speed in zip(requests, speeds)):
        raise ValueError("Excel initial V minus speed lead must remain above 10 m/s")
    if cruise <= 0.0 or limit <= 0.0:
        raise ValueError("pretransition cruise and velocity limit must be positive")
    if mode == "excel":
        cruise = max(cruise, max(requests) + margin)
        limit = max(limit, cruise)
    if not max(requests) <= cruise <= limit <= PX4_MC_SPEED_METADATA_MAX:
        raise ValueError(
            "Unreachable pretransition profile: request=%.3f, cruise=%.3f, "
            "limit=%.3f m/s. Require request <= cruise <= limit <= 20 m/s; "
            "do not raise the MC metadata ceiling to match a later Excel speed peak."
            % (max(requests), cruise, limit))
    return {"mode": mode, "request_speeds": requests,
            "cruise_speed": cruise, "velocity_limit": limit,
            "handoff_speeds": speeds}


def px4_param_matches(requested, observed, *, integer=False):
    """Check the ParamGet value, including zero-valued integer parameters."""
    if integer:
        return observed.integer == requested.integer
    expected, actual = float(requested.real), float(observed.real)
    return (math.isfinite(expected) and math.isfinite(actual)
            and math.isclose(expected, actual, rel_tol=1e-5, abs_tol=1e-4))
