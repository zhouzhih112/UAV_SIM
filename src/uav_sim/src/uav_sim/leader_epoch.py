"""Causal epoch/sequence gate for delayed leader-reference packets."""

PRETRACK_EPOCH = 0
FORMAL_EPOCH = 1


class LeaderPacketGate(object):
    """Reject delayed pretrack and out-of-order formal packets.

    The gate is deliberately ROS-independent so the stale-packet boundary can
    be tested without starting Gazebo.  A formal packet may arrive between the
    interpolated crossing event and the latched ``EXPERIMENT_ACTIVE`` flag; it
    is accepted only when its source timestamp is already in the formal epoch.
    """

    REASONS = ("STALE_EPOCH", "OLD_TIMESTAMP", "OUT_OF_ORDER")

    def __init__(self, timestamp_tolerance=1.0e-6):
        self.timestamp_tolerance = float(timestamp_tolerance)
        if self.timestamp_tolerance < 0.0:
            raise ValueError("timestamp_tolerance must be non-negative")
        self.start_time = None
        self.active = False
        self.last_sequence = -1
        self.accepted = 0
        self.dropped = {reason: 0 for reason in self.REASONS}

    def set_start_time(self, value):
        self.start_time = float(value)

    def set_active(self, value):
        self.active = bool(value)

    def validate(self, epoch, source_timestamp, sequence):
        epoch = int(epoch)
        source_timestamp = float(source_timestamp)
        sequence = int(sequence)
        formal_packet = epoch == FORMAL_EPOCH
        formal_time = (
            self.start_time is not None
            and source_timestamp >= self.start_time - self.timestamp_tolerance
        )
        # Once the crossing timestamp is known, a packet generated before the
        # boundary is stale even if EXPERIMENT_ACTIVE has not reached this
        # receiver yet.  This closes the small cross-topic race between the
        # latched crossing event and the active flag.
        if self.start_time is not None and not formal_time:
            return False, ("OLD_TIMESTAMP" if formal_packet else "STALE_EPOCH")
        formal_boundary = self.active or (formal_packet and formal_time)
        if formal_boundary:
            if epoch != FORMAL_EPOCH:
                return False, "STALE_EPOCH"
            if self.start_time is not None and not formal_time:
                return False, "OLD_TIMESTAMP"
        elif epoch != PRETRACK_EPOCH:
            return False, "STALE_EPOCH"
        if sequence >= 0 and sequence <= self.last_sequence:
            return False, "OUT_OF_ORDER"
        if sequence >= 0:
            self.last_sequence = sequence
        self.accepted += 1
        return True, None

    def record_drop(self, reason):
        if reason not in self.dropped:
            raise ValueError("unknown leader packet drop reason: %s" % reason)
        self.dropped[reason] += 1
