"""Wire format for one time-aligned four-aircraft HIL state frame.

The frame is transported as ``std_msgs/Float64MultiArray`` so it can be
deployed to the existing ROS1 boards without generating a new message package.
All records share one target timestamp and epoch.  Missing neighbor records
represent a communication loss; the receiver may retain its previous packet
for the existing DT/predictor path.
"""

import math


MAGIC = 41050.0
VERSION = 1.0
UAV_COUNT = 4
HEADER_SIZE = 4
RECORD_SIZE = 13
FRAME_SIZE = HEADER_SIZE + UAV_COUNT * RECORD_SIZE


def causal_align(position, velocity, source_stamp, target_stamp, maximum_age):
    """Project a complete state to a common target time without future data."""
    age = max(0.0, float(target_stamp) - float(source_stamp))
    age = min(age, max(0.0, float(maximum_age)))
    return tuple(
        float(value) + age * float(rate)
        for value, rate in zip(position, velocity)
    )


def body_to_local_velocity(velocity, quaternion):
    """Rotate a child/body-frame vector by an ``(x,y,z,w)`` quaternion."""
    x, y, z, w = (float(value) for value in quaternion)
    vx, vy, vz = (float(value) for value in velocity)
    # Unit-quaternion rotation matrix. MAVROS odometry quaternions are unit
    # length, but normalise here so malformed scaling cannot alter velocity.
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1.0e-12:
        raise ValueError("quaternion norm must be positive")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return (
        (1.0 - 2.0 * (y * y + z * z)) * vx
        + 2.0 * (x * y - z * w) * vy
        + 2.0 * (x * z + y * w) * vz,
        2.0 * (x * y + z * w) * vx
        + (1.0 - 2.0 * (x * x + z * z)) * vy
        + 2.0 * (y * z - x * w) * vz,
        2.0 * (x * z - y * w) * vx
        + 2.0 * (y * z + x * w) * vy
        + (1.0 - 2.0 * (x * x + y * y)) * vz,
    )


def encode(epoch, target_stamp, records):
    """Encode four optional state dictionaries into the fixed wire format."""
    if len(records) != UAV_COUNT:
        raise ValueError("atomic frame requires exactly four records")
    values = [MAGIC, VERSION, float(epoch), float(target_stamp)]
    for record in records:
        if record is None:
            values.extend([0.0] * RECORD_SIZE)
            continue
        position = tuple(float(value) for value in record["position"])
        velocity = tuple(float(value) for value in record["velocity"])
        quaternion = tuple(float(value) for value in record["quaternion"])
        if len(position) != 3 or len(velocity) != 3 or len(quaternion) != 4:
            raise ValueError("invalid atomic-frame state dimensions")
        values.extend([
            1.0, float(record["source_stamp"]), float(record["source_seq"]),
            *position, *velocity, *quaternion,
        ])
    return values


def decode(values):
    """Decode and validate one fixed-size HIL atomic frame."""
    values = [float(value) for value in values]
    if len(values) != FRAME_SIZE:
        raise ValueError(
            "atomic frame has %d values; expected %d" %
            (len(values), FRAME_SIZE))
    if values[0] != MAGIC or values[1] != VERSION:
        raise ValueError("unsupported atomic-frame magic/version")
    epoch = int(round(values[2]))
    target_stamp = values[3]
    if epoch < 0 or not math.isfinite(target_stamp):
        raise ValueError("invalid atomic-frame header")
    records = []
    offset = HEADER_SIZE
    for _index in range(UAV_COUNT):
        row = values[offset:offset + RECORD_SIZE]
        offset += RECORD_SIZE
        if row[0] < 0.5:
            records.append(None)
            continue
        if not all(math.isfinite(value) for value in row[1:]):
            raise ValueError("atomic-frame state contains non-finite values")
        records.append({
            "source_stamp": row[1],
            "source_seq": int(round(row[2])),
            "position": tuple(row[3:6]),
            "velocity": tuple(row[6:9]),
            "quaternion": tuple(row[9:13]),
        })
    return {"epoch": epoch, "target_stamp": target_stamp,
            "records": records}
