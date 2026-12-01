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
    "thrust_identification": 3,
}

MODE_NAMES = {value: key for key, value in CONTROLLER_MODES.items()}

SCENARIO_NAMES = (
    "nominal",
    "dos_only",
    "fault_only",
    "combined",
    "actuator_fault_source_exact",
    "actuator_fault_recoverable_demo",
)

PERSISTENT_FAULT_SCENARIOS = (
    "actuator_fault_source_exact",
    "actuator_fault_recoverable_demo",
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
    """Return a controller mode from either an integer or a name."""

    if isinstance(value, str):
        normalized = value.strip().lower()

        if normalized in CONTROLLER_MODES:
            return CONTROLLER_MODES[normalized]

        try:
            value = int(normalized)

        except ValueError:
            raise ValueError(
                "controller_mode must be 0/1/2/3 or a supported name"
            )

    mode = int(value)

    if mode not in MODE_NAMES:
        raise ValueError(
            "controller_mode must be 0, 1, 2, or 3"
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

    fault_events = normalized.get("fault_events", [])
    if not isinstance(fault_events, list):
        raise ValueError("fault_events must be a list")
    fault_uavs = set()
    fault_intervals = []
    for event in fault_events:
        if not isinstance(event, dict):
            raise ValueError("each fault_events item must be a mapping")
        event_id = str(event.get("id", "")).strip()
        if not event_id or event_id in event_ids:
            raise ValueError("fault event ids must be non-empty and unique")
        event_ids.add(event_id)
        index = uav_index(event.get("uav", ""), "%s.uav" % event_id)
        if index in fault_uavs:
            raise ValueError("fault_events must contain at most one event per UAV")
        fault_uavs.add(index)
        start = _finite_number(event.get("start"), "%s.start" % event_id)
        end = _finite_number(event.get("end"), "%s.end" % event_id)
        if not (0.0 <= start < end <= duration):
            raise ValueError(
                "%s must satisfy 0 <= start < end <= %.3f" %
                (event_id, duration)
            )
        rho = event.get("rho")
        bias = event.get("bias")
        if not isinstance(rho, list) or len(rho) != 3:
            raise ValueError("%s.rho must contain [T, psi2, psi3]" % event_id)
        if not isinstance(bias, list) or len(bias) != 3:
            raise ValueError("%s.bias must contain [T, psi2, psi3]" % event_id)
        rho = [_finite_number(value, "%s.rho" % event_id) for value in rho]
        bias = [_finite_number(value, "%s.bias" % event_id) for value in bias]
        if any(value <= 0.0 or value > 1.0 for value in rho):
            raise ValueError("%s.rho values must be in (0, 1]" % event_id)
        event.update({
            "uav": "uav%d" % (index + 1), "start": start, "end": end,
            "rho": rho, "bias": bias,
        })
        fault_intervals.append((start, end, event_id))
    for first, second in zip(
            sorted(fault_intervals), sorted(fault_intervals)[1:]):
        if second[0] < first[1]:
            raise ValueError(
                "fault events %s and %s overlap" % (first[2], second[2])
            )

    # Phase 3.16C source-defined persistent actuator faults.  This is kept
    # separate from the historical half-open ``fault_events`` schedule so the
    # exact source semantics (t <= onset healthy, t > onset faulty) cannot be
    # silently converted into a four-second window.
    for profile_name in PERSISTENT_FAULT_SCENARIOS:
        exact_faults = normalized.get(profile_name)
        if exact_faults is None:
            continue
        if not isinstance(exact_faults, dict):
            raise ValueError("%s must be a mapping" % profile_name)
        if exact_faults.get("persistent") is not True:
            raise ValueError("%s.persistent must be true" % profile_name)
        for name in UAV_NAMES:
            entry = exact_faults.get(name.lower())
            if not isinstance(entry, dict):
                raise ValueError("missing %s.%s" % (profile_name, name.lower()))
            if name == "UAV4" and entry.get("enabled") is False:
                continue
            onset = _finite_number(entry.get("onset_s"),
                                   "%s.%s.onset_s" % (profile_name, name.lower()))
            if not (0.0 <= onset < duration):
                raise ValueError("exact actuator fault onset must be in [0,duration)")
            rho = entry.get("rho")
            bias = entry.get("bias")
            if not isinstance(rho, list) or len(rho) != 3:
                raise ValueError("exact actuator fault rho must contain three values")
            if not isinstance(bias, list) or len(bias) != 3:
                raise ValueError("exact actuator fault bias must contain three values")
            rho = [_finite_number(value, "exact actuator fault rho") for value in rho]
            bias = [_finite_number(value, "exact actuator fault bias") for value in bias]
            if any(value <= 0.0 or value > 1.0 for value in rho):
                raise ValueError("exact actuator fault rho values must be in (0,1]")
            entry.update({"onset_s": onset, "rho": rho, "bias": bias})
    fault = normalized.get("fault")
    if not isinstance(fault, dict):
        raise ValueError("fault section is required")
    if not isinstance(fault.get("enabled"), bool):
        raise ValueError("fault.enabled must be boolean")
    if not fault["enabled"]:
        # An unspecified disabled fault is intentional in Shadow mode. Do not
        # force a fabricated UAV/channel/window merely to satisfy validation.
        fault.update({
            "uav_id": None,
            "channel": None,
            "start_time": None,
            "end_time": None,
            "mode": "disabled",
            "effectiveness": None,
            "bias": None,
        })
        normalized["experiment"]["duration"] = duration
        normalized["experiment"]["publish_rate"] = publish_rate
        normalized["experiment"]["takeoff_height"] = takeoff_height
        normalized["experiment"]["evaluation_start_time"] = evaluation_start_time
        return normalized
    try:
        fault_uav_id = int(fault.get("uav_id"))
        fault_channel = int(fault.get("channel"))
    except (TypeError, ValueError):
        raise ValueError("fault.uav_id and fault.channel must be integers")
    if fault_uav_id not in range(1, len(UAV_NAMES) + 1):
        raise ValueError("fault.uav_id must be in [1, 4]")
    if fault_channel not in (1, 2, 3):
        raise ValueError("fault.channel must be in [1, 3]")
    start = _finite_number(fault.get("start_time"), "fault.start_time")
    end = _finite_number(fault.get("end_time"), "fault.end_time")
    if not (0.0 <= start < end <= duration):
        raise ValueError(
            "fault window must satisfy 0 <= start_time < end_time <= %.3f"
            % duration
        )
    mode = str(fault.get("mode", "")).strip().lower()
    if mode != "effectiveness_loss":
        raise ValueError("fault.mode must be effectiveness_loss")
    effectiveness = _finite_number(
        fault.get("effectiveness"), "fault.effectiveness")
    bias = _finite_number(fault.get("bias", 0.0), "fault.bias")
    if not (0.0 < effectiveness <= 1.0):
        raise ValueError("fault.effectiveness must be in (0, 1]")
    fault.update({
        "uav_id": fault_uav_id,
        "channel": fault_channel,
        "start_time": start,
        "end_time": end,
        "mode": mode,
        "effectiveness": effectiveness,
        "bias": bias,
    })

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


def fault_profiles(config, scenario_name=None):
    """Return the per-UAV [T, psi2, psi3] effective fault profiles."""

    rho = [
        [1.0, 1.0, 1.0]
        for _ in UAV_NAMES
    ]

    bias = [
        [0.0, 0.0, 0.0]
        for _ in UAV_NAMES
    ]

    scenario_key = str(scenario_name or "").strip().lower()
    exact = config.get(scenario_key)
    if scenario_key in PERSISTENT_FAULT_SCENARIOS and exact is not None:
        for index, name in enumerate(UAV_NAMES):
            entry = exact[name.lower()]
            if entry.get("enabled", True) is False:
                continue
            rho[index] = list(entry["rho"])
            bias[index] = list(entry["bias"])
        return tuple(tuple(row) for row in rho), tuple(tuple(row) for row in bias)

    events = config.get("fault_events", [])
    for event in events:
        index = uav_index(event["uav"])
        rho[index] = list(event["rho"])
        bias[index] = list(event["bias"])

    fault = config["fault"]
    if fault["enabled"] and not events:
        index = int(fault["uav_id"]) - 1
        channel = int(fault["channel"]) - 1
        rho[index][channel] = float(fault["effectiveness"])
        bias[index][channel] = float(fault["bias"])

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

    fault = config["fault"]
    if options["faults_enabled"]:
        scenario_key = str(scenario_name).strip().lower()
        if (scenario_key in PERSISTENT_FAULT_SCENARIOS
                and config.get(scenario_key) is not None):
            # Source semantics are deliberately strict: the exact onset
            # sample remains healthy; fault activation is t > onset_s and
            # persists through the end of the formal experiment.
            exact = config[scenario_key]
            for name in UAV_NAMES:
                entry = exact[name.lower()]
                if entry.get("enabled", True) is False:
                    continue
                if float(sim_time) > float(entry["onset_s"]):
                    index = uav_index(name.lower())
                    fault_flags[index] = True
                    active_faults.append("exact_%s" % name.lower())
        else:
            for event in config.get("fault_events", []):
                if event_active(event, sim_time):
                    index = uav_index(event["uav"])
                    fault_flags[index] = True
                    active_faults.append(str(event["id"]))
            if (not config.get("fault_events") and fault["enabled"]
                    and float(fault["start_time"]) <= float(sim_time)
                    < float(fault["end_time"])):
                index = int(fault["uav_id"]) - 1
                fault_flags[index] = True
                active_faults.append("uav%d/channel%d" % (
                    int(fault["uav_id"]), int(fault["channel"])))

    active_count = sum(bool(value) for value in fault_flags)
    if (active_count > 1
            and str(scenario_name).strip().lower()
            not in PERSISTENT_FAULT_SCENARIOS):
        raise AssertionError("multiple simultaneous actuator faults are forbidden")
    if fault["enabled"] and not config.get("fault_events") and any(
            value for index, value in enumerate(fault_flags)
            if index != int(fault["uav_id"]) - 1):
        raise AssertionError("Fault_Flag appeared on a non-configured UAV")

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
