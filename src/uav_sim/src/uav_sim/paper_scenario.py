"""Pure helpers for reproducible paper experiment schedules.

This module intentionally has no ROS dependency.  The runtime node, command-line
validator and unit tests all use the same validation and half-open interval
semantics, so an event cannot silently mean different things in different tools.
"""

import copy
import re

from uav_sim.excel_workbook import UAV_NAMES


CONTROLLER_MODES = {
    "feedforward": 0,
    "cooperative": 1,
    "resilient": 2,
}

MODE_NAMES = {value: key for key, value in CONTROLLER_MODES.items()}

SCENARIO_NAMES = (
    "nominal",
    "dos_only",
    "fault_only",
    "combined",
)

_UAV_PATTERN = re.compile(r"^uav([1-4])$")


# ----------------------------------------------------------------------
# Fixed directed communication topology
#
# a12 : UAV1 -> UAV2
# a13 : UAV1 -> UAV3
# a24 : UAV2 -> UAV4
# a31 : UAV3 -> UAV1
# a34 : UAV3 -> UAV4
# a41 : UAV4 -> UAV1
# a42 : UAV4 -> UAV2
#
# Nonexistent links:
# a14, a21, a23, a32, a43
#
# Row = sender
# Col = receiver
# ----------------------------------------------------------------------

BASE_LINK_MATRIX = (
    (False, True,  True,  False),  # UAV1 -> UAV1,UAV2,UAV3,UAV4
    (False, False, False, True ),  # UAV2 -> UAV1,UAV2,UAV3,UAV4
    (True,  False, False, True ),  # UAV3 -> UAV1,UAV2,UAV3,UAV4
    (True,  True,  False, False),  # UAV4 -> UAV1,UAV2,UAV3,UAV4
)


def _finite_number(value, label):
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise ValueError("%s must be numeric" % label)

    if number != number or number in (
        float("inf"),
        float("-inf"),
    ):
        raise ValueError("%s must be finite" % label)

    return number


def parse_controller_mode(value):
    """Return controller mode 0/1/2 from either an integer or a name."""

    if isinstance(value, str):
        normalized = value.strip().lower()

        if normalized in CONTROLLER_MODES:
            return CONTROLLER_MODES[normalized]

        try:
            value = int(normalized)

        except ValueError:
            raise ValueError(
                "controller_mode must be 0/1/2 "
                "or feedforward/cooperative/resilient"
            )

    mode = int(value)

    if mode not in MODE_NAMES:
        raise ValueError(
            "controller_mode must be 0, 1, or 2"
        )

    return mode


def uav_index(name, label="uav"):
    match = _UAV_PATTERN.match(
        str(name).strip().lower()
    )

    if match is None:
        raise ValueError(
            "%s must be one of uav1, uav2, uav3, uav4"
            % label
        )

    return int(match.group(1)) - 1


def _physical_link_exists(sender_index, receiver_index):
    """Return True only if this directed physical UAV link exists."""

    if sender_index == receiver_index:
        return False

    return bool(
        BASE_LINK_MATRIX[sender_index][receiver_index]
    )


def validate_scenario_config(config):
    """Validate and return a deep copy of a paper scenario configuration."""

    if not isinstance(config, dict):
        raise ValueError(
            "scenario configuration must be a mapping"
        )

    normalized = copy.deepcopy(config)

    experiment = normalized.get("experiment")

    if not isinstance(experiment, dict):
        raise ValueError(
            "experiment section is required"
        )

    duration = _finite_number(
        experiment.get("duration"),
        "experiment.duration",
    )

    if duration <= 0.0:
        raise ValueError(
            "experiment.duration must be positive"
        )

    publish_rate = _finite_number(
        experiment.get("publish_rate"),
        "experiment.publish_rate",
    )

    if publish_rate <= 2.0:
        raise ValueError(
            "experiment.publish_rate must exceed PX4's 2 Hz minimum"
        )

    takeoff_height = _finite_number(
        experiment.get("takeoff_height"),
        "experiment.takeoff_height",
    )

    if abs(takeoff_height - 50.0) > 1e-9:
        raise ValueError(
            "paper experiments require a 50 m takeoff height"
        )

    evaluation_start_time = _finite_number(
        experiment.get(
            "evaluation_start_time",
            0.0,
        ),
        "experiment.evaluation_start_time",
    )

    if not (
        0.0
        <= evaluation_start_time
        < duration
    ):
        raise ValueError(
            "experiment.evaluation_start_time "
            "must satisfy 0 <= value < duration"
        )

    scenarios = normalized.get("scenarios")

    if not isinstance(scenarios, dict):
        raise ValueError(
            "scenarios section is required"
        )

    for name in SCENARIO_NAMES:
        scenario = scenarios.get(name)

        if not isinstance(scenario, dict):
            raise ValueError(
                "missing scenario: %s" % name
            )

        for key in (
            "dos_enabled",
            "faults_enabled",
        ):
            if not isinstance(
                scenario.get(key),
                bool,
            ):
                raise ValueError(
                    "scenarios.%s.%s must be boolean"
                    % (name, key)
                )

    leader_receivers = normalized.get(
        "leader_receivers",
        [],
    )

    if not isinstance(
        leader_receivers,
        list,
    ):
        raise ValueError(
            "leader_receivers must be a list"
        )

    leader_indices = []

    for receiver in leader_receivers:
        index = uav_index(
            receiver,
            "leader receiver",
        )

        if index in leader_indices:
            raise ValueError(
                "duplicate leader receiver: %s"
                % receiver
            )

        leader_indices.append(index)

    event_ids = set()

    for event in normalized.get(
        "dos_events",
        [],
    ):
        if not isinstance(event, dict):
            raise ValueError(
                "each dos_events item must be a mapping"
            )

        event_id = str(
            event.get("id", "")
        ).strip()

        if (
            not event_id
            or event_id in event_ids
        ):
            raise ValueError(
                "DoS event ids must be non-empty and unique"
            )

        event_ids.add(event_id)

        source = str(
            event.get("source", "")
        ).strip().lower()

        receiver = str(
            event.get("receiver", "")
        ).strip().lower()

        receiver_index = uav_index(
            receiver,
            "%s.receiver" % event_id,
        )

        if source == "leader":

            if receiver_index not in leader_indices:
                raise ValueError(
                    "%s targets a receiver "
                    "without a configured Leader link"
                    % event_id
                )

        else:

            sender_index = uav_index(
                source,
                "%s.source" % event_id,
            )

            if sender_index == receiver_index:
                raise ValueError(
                    "%s cannot block a self-link"
                    % event_id
                )

            # ----------------------------------------------------------
            # Important:
            # Reject DoS events on nonexistent physical links.
            # ----------------------------------------------------------

            if not _physical_link_exists(
                sender_index,
                receiver_index,
            ):
                raise ValueError(
                    "%s targets nonexistent physical link "
                    "uav%d -> uav%d"
                    % (
                        event_id,
                        sender_index + 1,
                        receiver_index + 1,
                    )
                )

        start = _finite_number(
            event.get("start"),
            "%s.start" % event_id,
        )

        end = _finite_number(
            event.get("end"),
            "%s.end" % event_id,
        )

        if not (
            0.0
            <= start
            < end
            <= duration
        ):
            raise ValueError(
                "%s must satisfy "
                "0 <= start < end <= %.3f"
                % (
                    event_id,
                    duration,
                )
            )

    faulted_uavs = set()

    for event in normalized.get(
        "fault_events",
        [],
    ):
        if not isinstance(event, dict):
            raise ValueError(
                "each fault_events item "
                "must be a mapping"
            )

        name = str(
            event.get("uav", "")
        ).strip().lower()

        index = uav_index(
            name,
            "fault uav",
        )

        if index in faulted_uavs:
            raise ValueError(
                "only one fault profile "
                "is allowed per UAV: %s"
                % name
            )

        faulted_uavs.add(index)

        start = _finite_number(
            event.get("start"),
            "%s.start" % name,
        )

        end = _finite_number(
            event.get("end"),
            "%s.end" % name,
        )

        if not (
            0.0
            <= start
            < end
            <= duration
        ):
            raise ValueError(
                "%s fault must satisfy "
                "0 <= start < end <= %.3f"
                % (
                    name,
                    duration,
                )
            )

        for key in (
            "rho",
            "bias",
        ):
            values = event.get(key)

            if (
                not isinstance(values, list)
                or len(values) != 3
            ):
                raise ValueError(
                    "%s.%s must contain "
                    "[T, psi2, psi3]"
                    % (
                        name,
                        key,
                    )
                )

            values[:] = [
                _finite_number(
                    value,
                    "%s.%s"
                    % (
                        name,
                        key,
                    ),
                )
                for value in values
            ]

        if any(
            value <= 0.0
            or value > 1.0
            for value in event["rho"]
        ):
            raise ValueError(
                "%s.rho values must be in (0, 1]"
                % name
            )

    normalized["experiment"]["duration"] = duration
    normalized["experiment"]["publish_rate"] = publish_rate
    normalized["experiment"]["takeoff_height"] = takeoff_height
    normalized["experiment"][
        "evaluation_start_time"
    ] = evaluation_start_time

    return normalized


def scenario_options(
    config,
    scenario_name,
):
    name = str(
        scenario_name
    ).strip().lower()

    if name not in SCENARIO_NAMES:
        raise ValueError(
            "scenario must be one of: %s"
            % ", ".join(SCENARIO_NAMES)
        )

    return config["scenarios"][name]


def event_active(
    event,
    sim_time,
):
    """Return true for the documented half-open interval [start, end)."""

    value = float(sim_time)

    return (
        float(event["start"])
        <= value
        < float(event["end"])
    )


def fault_profiles(config):
    """Return four rho/bias rows; undocumented aircraft remain healthy."""

    rho = [
        [1.0, 1.0, 1.0]
        for _ in UAV_NAMES
    ]

    bias = [
        [0.0, 0.0, 0.0]
        for _ in UAV_NAMES
    ]

    for event in config.get(
        "fault_events",
        [],
    ):
        index = uav_index(
            event["uav"]
        )

        rho[index] = [
            float(value)
            for value in event["rho"]
        ]

        bias[index] = [
            float(value)
            for value in event["bias"]
        ]

    return (
        tuple(
            tuple(row)
            for row in rho
        ),
        tuple(
            tuple(row)
            for row in bias
        ),
    )


def schedule_state(
    config,
    scenario_name,
    sim_time,
):
    """Resolve faults and directed communication links at one Excel time."""

    options = scenario_options(
        config,
        scenario_name,
    )

    vehicle_count = len(
        UAV_NAMES
    )

    # --------------------------------------------------------------
    # Fixed communication topology.
    #
    # IMPORTANT:
    # Start from the structural topology instead of full connectivity.
    #
    # Existing links:
    #
    # a12, a13,
    # a24,
    # a31, a34,
    # a41, a42
    #
    # Nonexistent links always remain False:
    #
    # a14, a21, a23, a32, a43
    # --------------------------------------------------------------

    links = [
        list(row)
        for row in BASE_LINK_MATRIX
    ]

    leader_receivers = {
        uav_index(name)
        for name in config.get(
            "leader_receivers",
            [],
        )
    }

    leader_links = [
        index in leader_receivers
        for index in range(
            vehicle_count
        )
    ]

    fault_flags = [
        False
    ] * vehicle_count

    dos_flags = [
        False
    ] * vehicle_count

    active_dos = []
    active_faults = []

    if options["dos_enabled"]:

        for event in config.get(
            "dos_events",
            [],
        ):

            if not event_active(
                event,
                sim_time,
            ):
                continue

            source = str(
                event["source"]
            ).lower()

            receiver = uav_index(
                event["receiver"]
            )

            if source == "leader":

                leader_links[
                    receiver
                ] = False

            else:

                sender = uav_index(
                    source
                )

                # DoS can only disable an existing link.
                # It can never create a new link.

                if links[
                    sender
                ][
                    receiver
                ]:

                    links[
                        sender
                    ][
                        receiver
                    ] = False

            dos_flags[
                receiver
            ] = True

            active_dos.append(
                str(event["id"])
            )

    if options[
        "faults_enabled"
    ]:

        for event in config.get(
            "fault_events",
            [],
        ):

            if event_active(
                event,
                sim_time,
            ):

                index = uav_index(
                    event["uav"]
                )

                fault_flags[
                    index
                ] = True

                active_faults.append(
                    str(
                        event["uav"]
                    ).lower()
                )

    return {
        "links": links,
        "leader_links": leader_links,
        "fault_flags": fault_flags,
        "dos_flags": dos_flags,
        "active_dos": tuple(
            active_dos
        ),
        "active_faults": tuple(
            active_faults
        ),
    }
