"""Shared fixed-wing trajectory and takeoff helpers."""

import math


def _matrix_multiply(left, right):
    return tuple(
        tuple(sum(left[row][k] * right[k][column] for k in range(3)) for column in range(3))
        for row in range(3)
    )


def _rotation_x(angle):
    cosine, sine = math.cos(angle), math.sin(angle)
    return ((1.0, 0.0, 0.0), (0.0, cosine, -sine), (0.0, sine, cosine))


def _rotation_y(angle):
    cosine, sine = math.cos(angle), math.sin(angle)
    return ((cosine, 0.0, sine), (0.0, 1.0, 0.0), (-sine, 0.0, cosine))


def _rotation_z(angle):
    cosine, sine = math.cos(angle), math.sin(angle)
    return ((cosine, -sine, 0.0), (sine, cosine, 0.0), (0.0, 0.0, 1.0))


def _matrix_to_rpy(matrix):
    """Return ROS fixed-axis roll, pitch and yaw from a rotation matrix."""
    sine_pitch = max(-1.0, min(1.0, -matrix[2][0]))
    pitch = math.asin(sine_pitch)
    if abs(math.cos(pitch)) > 1e-9:
        roll = math.atan2(matrix[2][1], matrix[2][2])
        yaw = math.atan2(matrix[1][0], matrix[0][0])
    else:
        # The workbook stays far from this singularity, but retaining a
        # deterministic fallback makes the conversion safe for other files.
        roll = math.atan2(-matrix[1][2], matrix[1][1])
        yaw = 0.0
    return roll, pitch, yaw


def row_to_rpy(row):
    """Convert flight-path/aerodynamic angles to Gazebo FLU roll/pitch/yaw.

    The workbook uses the standard fixed-wing flight-path angles
    ``chi/gamma/mu`` and aerodynamic angles ``alpha/beta``.  Gazebo's Plane
    model uses x-forward, y-left, z-up (FLU), so its body-to-world rotation is

      Rz(chi) * Ry(-gamma) * Rx(mu) * Rz(beta) * Ry(-alpha).

    This uses all five angular states.  In coordinated flight (mu=beta=0),
    the result reduces to roll=0, pitch=-(gamma+alpha), yaw=chi; the minus
    sign is required because positive ROS/Gazebo pitch points +x toward -z.
    """
    chi = float(row["chi"])
    gamma = float(row["gamma"])
    bank = float(row["mu"])
    alpha = float(row["alpha"])
    beta = float(row["beta"])
    flight_path = _matrix_multiply(
        _matrix_multiply(_rotation_z(chi), _rotation_y(-gamma)),
        _rotation_x(bank),
    )
    wind_to_body = _matrix_multiply(_rotation_z(beta), _rotation_y(-alpha))
    return _matrix_to_rpy(_matrix_multiply(flight_path, wind_to_body))


def row_to_body_velocity(row):
    """Return air-relative velocity in the Gazebo FLU child frame."""
    speed = float(row["V"])
    alpha = float(row["alpha"])
    beta = float(row["beta"])
    return (
        speed * math.cos(alpha) * math.cos(beta),
        -speed * math.sin(beta),
        -speed * math.sin(alpha) * math.cos(beta),
    )


def row_to_body_rates(row):
    """Convert aerospace FRD p/q/r rates to Gazebo FLU axes."""
    return float(row["p"]), -float(row["q"]), -float(row["r"])


def mission_frame_offset(local_position, reference_position):
    """Map a physical PX4-local handoff position to the Excel mission origin."""
    if len(local_position) != 3 or len(reference_position) != 3:
        raise ValueError("local and reference positions must have three axes")
    return tuple(
        float(reference) - float(local)
        for local, reference in zip(local_position, reference_position)
    )


def causal_align_position(
    position, velocity, sample_time, target_time, maximum_age
):
    """Project a stamped position to a common, current control timestamp.

    MAVROS pose streams can be slower than the controller timer.  Reusing the
    latest pose verbatim creates a sample-and-hold staircase and a beat
    frequency in multi-vehicle relative positions.  This bounded constant-
    velocity projection is causal: it uses only the latest received position,
    velocity and timestamp, and never projects farther than ``maximum_age``.
    """
    if len(position) != 3 or len(velocity) != 3:
        raise ValueError("position and velocity must have three axes")
    maximum_age = float(maximum_age)
    if maximum_age < 0.0:
        raise ValueError("maximum_age cannot be negative")
    age = max(0.0, float(target_time) - float(sample_time))
    age = min(age, maximum_age)
    return tuple(
        float(value) + age * float(rate)
        for value, rate in zip(position, velocity)
    )


def _low_pass(previous, current, time_step, time_constant):
    """Apply a causal first-order low-pass filter to a vector."""
    current = tuple(float(value) for value in current)
    if previous is None or float(time_constant) <= 0.0:
        return current
    blend = 1.0 - math.exp(-float(time_step) / float(time_constant))
    return tuple(
        old + blend * (new - old)
        for old, new in zip(previous, current)
    )


def _unwrap_angles(previous, current):
    """Unwrap RPY angles relative to the preceding sample."""
    if previous is None:
        return tuple(float(value) for value in current)
    return tuple(
        old + (float(new) - old + math.pi) % (2.0 * math.pi) - math.pi
        for old, new in zip(previous, current)
    )


class SmoothedTrajectoryDifferentiator:
    """Causally derive smooth translational and angular reference motion.

    Position and unwrapped roll/pitch/yaw are differentiated once and twice.
    Each derivative is then passed through a first-order low-pass filter, so
    adjoining Excel samples form one continuous command stream instead of a
    sequence of noisy finite-difference steps.  A long/non-monotonic sample
    gap resets the differentiator to avoid a derivative impulse after DoS.
    """

    def __init__(
        self,
        velocity_time_constant=0.06,
        acceleration_time_constant=0.16,
        angular_rate_time_constant=0.08,
        angular_acceleration_time_constant=0.18,
        maximum_gap=0.25,
    ):
        constants = (
            velocity_time_constant,
            acceleration_time_constant,
            angular_rate_time_constant,
            angular_acceleration_time_constant,
        )
        if any(float(value) < 0.0 for value in constants):
            raise ValueError("smoothing time constants cannot be negative")
        if float(maximum_gap) <= 0.0:
            raise ValueError("maximum_gap must be positive")
        self.velocity_time_constant = float(velocity_time_constant)
        self.acceleration_time_constant = float(acceleration_time_constant)
        self.angular_rate_time_constant = float(angular_rate_time_constant)
        self.angular_acceleration_time_constant = float(
            angular_acceleration_time_constant
        )
        self.maximum_gap = float(maximum_gap)
        self.reset()

    @staticmethod
    def _fallback_velocity(row):
        speed = float(row["V"])
        gamma = float(row["gamma"])
        chi = float(row["chi"])
        return (
            speed * math.cos(gamma) * math.cos(chi),
            speed * math.cos(gamma) * math.sin(chi),
            speed * math.sin(gamma),
        )

    def reset(self):
        self.last_time = None
        self.last_position = None
        self.last_angles = None
        self.last_raw_velocity = None
        self.last_raw_angular_rate = None
        self.filtered_velocity = None
        self.filtered_acceleration = None
        self.filtered_angular_rate = None
        self.filtered_angular_acceleration = None

    def _initial_sample(self, row, time_value, position, angles):
        velocity = self._fallback_velocity(row)
        zero = (0.0, 0.0, 0.0)
        self.last_time = time_value
        self.last_position = position
        self.last_angles = angles
        self.last_raw_velocity = None
        self.last_raw_angular_rate = None
        self.filtered_velocity = velocity
        self.filtered_acceleration = zero
        self.filtered_angular_rate = zero
        self.filtered_angular_acceleration = zero
        return {
            "Time": time_value,
            "velocity": velocity,
            "acceleration": zero,
            "attitude": angles,
            "angular_rate": zero,
            "angular_acceleration": zero,
        }

    def update(self, row):
        """Consume one Excel row and return its causal smoothed kinematics."""
        time_value = float(row["Time"])
        position = (float(row["x"]), float(row["y"]), float(row["h"]))
        wrapped_angles = row_to_rpy(row)

        if self.last_time is None:
            return self._initial_sample(
                row, time_value, position, tuple(wrapped_angles)
            )

        time_step = time_value - self.last_time
        if time_step <= 0.0 or time_step > self.maximum_gap:
            self.reset()
            return self._initial_sample(
                row, time_value, position, tuple(wrapped_angles)
            )

        angles = _unwrap_angles(self.last_angles, wrapped_angles)
        raw_velocity = tuple(
            (value - previous) / time_step
            for value, previous in zip(position, self.last_position)
        )
        raw_angular_rate = tuple(
            (value - previous) / time_step
            for value, previous in zip(angles, self.last_angles)
        )
        if self.last_raw_velocity is None:
            raw_acceleration = (0.0, 0.0, 0.0)
        else:
            raw_acceleration = tuple(
                (value - previous) / time_step
                for value, previous in zip(
                    raw_velocity, self.last_raw_velocity
                )
            )
        if self.last_raw_angular_rate is None:
            raw_angular_acceleration = (0.0, 0.0, 0.0)
        else:
            raw_angular_acceleration = tuple(
                (value - previous) / time_step
                for value, previous in zip(
                    raw_angular_rate, self.last_raw_angular_rate
                )
            )

        self.filtered_velocity = _low_pass(
            self.filtered_velocity,
            raw_velocity,
            time_step,
            self.velocity_time_constant,
        )
        self.filtered_acceleration = _low_pass(
            self.filtered_acceleration,
            raw_acceleration,
            time_step,
            self.acceleration_time_constant,
        )
        self.filtered_angular_rate = _low_pass(
            self.filtered_angular_rate,
            raw_angular_rate,
            time_step,
            self.angular_rate_time_constant,
        )
        self.filtered_angular_acceleration = _low_pass(
            self.filtered_angular_acceleration,
            raw_angular_acceleration,
            time_step,
            self.angular_acceleration_time_constant,
        )

        self.last_time = time_value
        self.last_position = position
        self.last_angles = angles
        self.last_raw_velocity = raw_velocity
        self.last_raw_angular_rate = raw_angular_rate
        return {
            "Time": time_value,
            "velocity": self.filtered_velocity,
            "acceleration": self.filtered_acceleration,
            "attitude": angles,
            "angular_rate": self.filtered_angular_rate,
            "angular_acceleration": self.filtered_angular_acceleration,
        }


def make_vtol_takeoff_profile(row, ground_z, target_h, duration):
    """Build a vertical takeoff profile at the first Excel x/y position."""
    yaw = float(row["chi"])
    x = float(row["x"])
    y = float(row["y"])
    return {
        "x0": x,
        "y0": y,
        "z0": float(ground_z),
        "x1": x,
        "y1": y,
        "z1": float(target_h),
        "yaw": yaw,
        "duration": float(duration),
    }


def sample_takeoff(profile, progress):
    """Sample a level VTOL climb at ``0 <= progress <= 1``."""
    progress = max(0.0, min(1.0, float(progress)))
    climb = progress * progress * (3.0 - 2.0 * progress)
    x = profile["x0"]
    y = profile["y0"]
    z = profile["z0"] + (profile["z1"] - profile["z0"]) * climb
    return x, y, z, 0.0, 0.0, profile["yaw"]
