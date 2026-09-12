"""Dependency-free math used by the cooperative fault-tolerant controller."""

import math


MODE_FEEDFORWARD = 0
MODE_COOPERATIVE = 1
MODE_RESILIENT = 2
MODE_THRUST_IDENTIFICATION = 3

MODE_NAMES = {
    MODE_FEEDFORWARD: "feedforward",
    MODE_COOPERATIVE: "cooperative",
    MODE_RESILIENT: "resilient",
    MODE_THRUST_IDENTIFICATION: "thrust_identification",
}

# Authoritative effective-control-channel loss-of-effectiveness and additive
# bias. Each row is [T_effective, psi2, psi3]. In Convention A, T_effective is
# longitudinal acceleration command (m/s^2), not normalized PX4 thrust.
FAULT_RHO = (
    (0.85, 0.75, 0.80),
    (0.75, 0.85, 0.70),
    (0.80, 0.85, 0.75),
    (0.70, 0.80, 0.90),
)

FAULT_BIAS = (
    (-0.15, -0.05, -0.20),
    (-0.25, -0.10, -0.20),
    (-0.20, -0.15, -0.15),
    (-0.30, -0.20, -0.25),
)


def clamp(value, lower, upper):
    return max(float(lower), min(float(upper), float(value)))


def wrap_angle(angle):
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def guidance_bank_to_px4_roll(bank):
    """Convert the workbook guidance-bank sign to MAVROS/PX4 roll.

    The workbook uses an ENU course angle: positive ``chi`` turns
    counter-clockwise.  Its generated ``mu`` is therefore positive for a
    left turn.  MAVROS/PX4 uses the aircraft roll convention, where positive
    roll is right-wing-down and produces a clockwise turn.  Only the final
    actuator-to-attitude boundary changes sign; the MATLAB control vector and
    fault model keep their documented convention.
    """
    return -float(bank)


def vector_norm(vector):
    return math.sqrt(sum(float(value) ** 2 for value in vector))


def axis_gains(value):
    """Expand a scalar gain or validate an xyz gain vector."""
    if isinstance(value, (tuple, list)):
        if len(value) != 3:
            raise ValueError("axis gain vectors must contain exactly three values")
        return tuple(float(item) for item in value)
    scalar = float(value)
    return scalar, scalar, scalar


def smooth_deadband(value, inner, outer):
    """Continuously suppress small errors while preserving their sign.

    The output is zero inside ``inner``, transitions with a cubic smoothstep
    between ``inner`` and ``outer``, and equals the input outside ``outer``.
    This is intentionally scalar so callers can apply it independently to
    horizontal formation-error axes.
    """
    value = float(value)
    inner = float(inner)
    outer = float(outer)
    if inner < 0.0 or outer <= inner:
        raise ValueError("deadband requires 0 <= inner < outer")
    magnitude = abs(value)
    if magnitude <= inner:
        return 0.0
    if magnitude >= outer:
        return value
    u = (magnitude - inner) / (outer - inner)
    scale = u * u * (3.0 - 2.0 * u)
    return math.copysign(scale * magnitude, value)


def limited_acceleration_preview(
    velocity,
    acceleration,
    preview_time,
    maximum_acceleration,
):
    """Return ``v + a*dt`` with a bounded acceleration feed-forward term."""
    velocity = tuple(float(value) for value in velocity)
    acceleration = tuple(float(value) for value in acceleration)
    acceleration_norm = vector_norm(acceleration)
    limit = max(0.0, float(maximum_acceleration))
    if acceleration_norm > limit and acceleration_norm > 1e-12:
        scale = limit / acceleration_norm
        acceleration = tuple(value * scale for value in acceleration)
    preview = max(0.0, float(preview_time))
    return (
        tuple(
            value + preview * derivative
            for value, derivative in zip(velocity, acceleration)
        ),
        acceleration,
    )


def coordinated_bank_from_acceleration(velocity, acceleration, gravity=9.80665):
    """Estimate ENU guidance bank from horizontal velocity and acceleration."""
    vx, vy = (float(value) for value in velocity[:2])
    ax, ay = (float(value) for value in acceleration[:2])
    horizontal_speed_squared = vx * vx + vy * vy
    if horizontal_speed_squared < 1e-6:
        return 0.0
    heading_rate = (vx * ay - vy * ax) / horizontal_speed_squared
    horizontal_speed = math.sqrt(horizontal_speed_squared)
    return math.atan2(horizontal_speed * heading_rate, max(float(gravity), 1e-6))


def apply_actuator_fault(command, rho, bias, active):
    """Apply ``u_fault = rho .* u + bias`` to a three-channel command."""
    command = tuple(float(value) for value in command)
    if not active:
        return command
    return tuple(
        float(effectiveness) * value + float(offset)
        for value, effectiveness, offset in zip(command, rho, bias)
    )


def effective_channel_command(
    thrust_command, reference_thrust, psi2, psi3, convention_a
):
    """Return [T_effective, psi2, psi3] at the theoretical fault boundary.

    In refined Convention A the longitudinal adapter consumes acceleration
    correction in m/s^2, so the Excel/replay trim-like T feed-forward is
    removed before applying rho and bias. Legacy modes retain their original
    T-channel definition for historical comparisons.
    """
    longitudinal = float(thrust_command)
    if convention_a:
        longitudinal -= float(reference_thrust)
    return longitudinal, float(psi2), float(psi3)


def effective_lateral_to_alpha_bank(psi2, psi3, alpha_limit=0.35):
    """Map an effective (psi2, psi3) vector without losing its quadrant.

    The identity is ``psi2 = alpha*sin(bank)`` and
    ``psi3 = alpha*cos(bank)``. When psi3 is negative, using only a positive
    hypot(alpha) forces bank toward +/-pi and the PX4 bank limiter destroys the
    requested vector. The equivalent signed-alpha representation keeps bank
    in [-pi/2, pi/2] and preserves both channel signs.
    """
    second = float(psi2)
    third = float(psi3)
    magnitude = math.hypot(second, third)
    if magnitude <= 1.0e-12:
        return 0.0, 0.0
    bank = math.atan2(second, third)
    alpha = magnitude
    if bank > math.pi / 2.0:
        bank -= math.pi
        alpha = -alpha
    elif bank < -math.pi / 2.0:
        bank += math.pi
        alpha = -alpha
    return clamp(alpha, -abs(float(alpha_limit)), abs(float(alpha_limit))), bank


def compensate_known_fault(command, rho, bias, active, minimum_rho=0.1):
    """Pre-compensate a diagnosed actuator fault before the faulty actuator."""
    command = tuple(float(value) for value in command)
    if not active:
        return command
    return tuple(
        (value - float(offset)) / max(float(effectiveness), minimum_rho)
        for value, effectiveness, offset in zip(command, rho, bias)
    )


def limit_effective_command(command, longitudinal_limits=(1.0, 80.0),
                            alpha_limit=0.35, bank_limit=0.45):
    """Apply existing physical bounds at the effective-command boundary."""
    raw = tuple(float(value) for value in command)
    if len(raw) != 3:
        raise ValueError("effective command must contain exactly three values")
    lower, upper = (float(value) for value in longitudinal_limits)
    if lower > upper:
        raise ValueError("longitudinal lower limit exceeds upper limit")
    limited_t = clamp(raw[0], lower, upper)
    alpha, bank = effective_lateral_to_alpha_bank(
        raw[1], raw[2], alpha_limit=alpha_limit
    )
    bank = clamp(bank, -abs(float(bank_limit)), abs(float(bank_limit)))
    limited = (
        limited_t,
        alpha * math.sin(bank),
        alpha * math.cos(bank),
    )
    saturated = tuple(
        abs(after - before) > 1.0e-12
        for before, after in zip(raw, limited)
    )
    return limited, saturated


def predict_position(position, velocity, age, use_predictor, prediction_limit=5.0):
    """Return zero-order hold or constant-velocity prediction for a stale link."""
    position = tuple(float(value) for value in position)
    if not use_predictor:
        return position
    horizon = clamp(age, 0.0, prediction_limit)
    return tuple(
        value + float(rate) * horizon
        for value, rate in zip(position, velocity)
    )


def cooperative_velocity_command(
    reference_position,
    reference_velocity,
    actual_position,
    actual_velocity,
    neighbors,
    position_gain,
    velocity_gain,
    formation_gain,
    minimum_speed,
    maximum_speed,
    formation_scale=1.0,
    formation_error_override=None,
):
    """Compute a world-frame velocity command from tracking/formation errors.

    ``neighbors`` contains ``(actual_neighbor, reference_neighbor, weight)``.
    The tracking error convention is actual minus reference, so the negative
    feedback signs below make an aircraft that is behind accelerate forward.
    """
    reference_position = tuple(float(value) for value in reference_position)
    reference_velocity = tuple(float(value) for value in reference_velocity)
    actual_position = tuple(float(value) for value in actual_position)
    actual_velocity = tuple(float(value) for value in actual_velocity)
    position_gains = axis_gains(position_gain)
    velocity_gains = axis_gains(velocity_gain)
    formation_gains = axis_gains(formation_gain)

    tracking_error = tuple(
        actual - reference
        for actual, reference in zip(actual_position, reference_position)
    )
    formation_sum = [0.0, 0.0, 0.0]
    total_weight = 0.0
    for neighbor_actual, neighbor_reference, weight in neighbors:
        weight = max(0.0, float(weight))
        if weight <= 0.0:
            continue
        for axis in range(3):
            formation_sum[axis] += weight * (
                (actual_position[axis] - float(neighbor_actual[axis]))
                - (reference_position[axis] - float(neighbor_reference[axis]))
            )
        total_weight += weight

    if total_weight > 0.0:
        formation_error = tuple(value / total_weight for value in formation_sum)
    else:
        formation_error = (0.0, 0.0, 0.0)

    if formation_error_override is not None:
        if len(formation_error_override) != 3:
            raise ValueError("formation_error_override must contain xyz values")
        formation_error_for_command = tuple(
            float(value) for value in formation_error_override
        )
    else:
        formation_error_for_command = formation_error

    scale_formation = clamp(formation_scale, 0.0, 1.0)
    combined_error = tuple(
        tracking + scale_formation * formation_gains[axis]
        * formation_error_for_command[axis]
        for axis, tracking in enumerate(tracking_error)
    )
    command = [
        reference_velocity[axis]
        - position_gains[axis] * combined_error[axis]
        - velocity_gains[axis]
        * (actual_velocity[axis] - reference_velocity[axis])
        for axis in range(3)
    ]

    horizontal_speed = math.hypot(command[0], command[1])
    if horizontal_speed > 1e-9:
        limited_speed = clamp(horizontal_speed, minimum_speed, maximum_speed)
        scale = limited_speed / horizontal_speed
        command[0] *= scale
        command[1] *= scale

    return (
        tuple(command),
        vector_norm(tracking_error),
        vector_norm(formation_error),
    )
