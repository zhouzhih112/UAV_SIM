"""Position-layer velocity correction to scalar/directional X2 commands."""

import math


VECTOR_NORM = "vector_norm"
TANGENT_SPEED = "tangent_speed"
VALID_MODES = (VECTOR_NORM, TANGENT_SPEED)


def _norm(vector):
    return math.sqrt(sum(float(value) ** 2 for value in vector))


def _unit(vector, name):
    magnitude = _norm(vector)
    if magnitude <= 1.0e-12:
        raise ValueError("%s cannot be a zero vector" % name)
    return tuple(float(value) / magnitude for value in vector)


def trajectory_frame(chi_ref, gamma_ref):
    """Return the orthonormal tangent/cross/normal trajectory frame."""
    chi_ref = float(chi_ref)
    gamma_ref = float(gamma_ref)
    e_t = _unit((
        math.cos(gamma_ref) * math.cos(chi_ref),
        math.cos(gamma_ref) * math.sin(chi_ref),
        math.sin(gamma_ref),
    ), "trajectory tangent")
    e_cross = _unit(
        (-math.sin(chi_ref), math.cos(chi_ref), 0.0),
        "trajectory cross direction",
    )
    e_normal = _unit((
        e_t[1] * e_cross[2] - e_t[2] * e_cross[1],
        e_t[2] * e_cross[0] - e_t[0] * e_cross[2],
        e_t[0] * e_cross[1] - e_t[1] * e_cross[0],
    ), "trajectory normal direction")
    return e_t, e_cross, e_normal


def decompose_correction(correction_xyz, chi_ref, gamma_ref):
    """Resolve a Cartesian correction in the orthonormal trajectory frame."""
    correction = tuple(float(value) for value in correction_xyz)
    if len(correction) != 3:
        raise ValueError("correction_xyz must contain three values")
    frame = trajectory_frame(chi_ref, gamma_ref)
    components = tuple(
        sum(value * basis_value for value, basis_value in zip(correction, basis))
        for basis in frame
    )
    reconstructed = tuple(
        sum(components[axis] * frame[axis][component] for axis in range(3))
        for component in range(3)
    )
    return {
        "c_along": components[0],
        "c_cross": components[1],
        "c_normal": components[2],
        "reconstructed": reconstructed,
        "e_t": frame[0],
        "e_cross": frame[1],
        "e_normal": frame[2],
    }


def position_to_x2(
        v_ref, chi_ref, gamma_ref, correction_xyz,
        mode=VECTOR_NORM, speed_bounds=None,
        max_along_speed_correction=None):
    """Map the full correction to ``[Vd, chid, gammad]``.

    Direction always comes from the full corrected vector. In tangent mode,
    only the along-track component changes scalar speed.
    """
    mode = str(mode).strip().lower()
    if mode not in VALID_MODES:
        raise ValueError("position_to_x2 mode must be one of %s" % (VALID_MODES,))
    decomposition = decompose_correction(
        correction_xyz, chi_ref, gamma_ref
    )
    e_t = decomposition["e_t"]
    v0xyz = tuple(float(v_ref) * value for value in e_t)
    v_full = tuple(
        base + float(correction)
        for base, correction in zip(v0xyz, correction_xyz)
    )
    horizontal = math.hypot(v_full[0], v_full[1])
    chid = math.atan2(v_full[1], v_full[0])
    gammad = math.atan2(v_full[2], max(horizontal, 1.0e-12))
    along = decomposition["c_along"]
    if max_along_speed_correction is not None:
        authority = abs(float(max_along_speed_correction))
        along = max(-authority, min(authority, along))
    tangent_speed_raw = float(v_ref) + along
    if mode == VECTOR_NORM:
        desired_speed = _norm(v_full)
    else:
        desired_speed = tangent_speed_raw
        if speed_bounds is not None:
            lower, upper = (float(value) for value in speed_bounds)
            if lower > upper:
                raise ValueError("speed lower bound exceeds upper bound")
            desired_speed = max(lower, min(upper, desired_speed))
    return dict(decomposition, **{
        "desired_x2": (desired_speed, chid, gammad),
        "v0xyz": v0xyz,
        "v_full": v_full,
        "tangent_speed_raw": tangent_speed_raw,
        "c_along_used": along,
    })
