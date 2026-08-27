#!/usr/bin/env python3
"""Mirror the MATLAB fault/DoS model into the default four-aircraft XLSX."""

import argparse
import math
from pathlib import Path
from xml.sax.saxutils import escape
from zipfile import ZIP_DEFLATED, ZipFile

try:
    import rospkg
except ImportError:
    rospkg = None


COLUMNS = (
    "Time", "x", "y", "h", "V", "chi", "gamma", "mu", "alpha",
    "beta", "p", "q", "r", "T", "psi2", "psi3", "Fault_Flag",
    "DoS_Flag",
)

AIRCRAFT = (
    {
        "name": "UAV1", "x0": 0.0, "y0": -40.0,
        "fault": (30.0, 34.0),
        "dos": ((10.0, 17.0), (40.0, 48.0)),
        "rho": (0.85, 0.75, 0.80), "bias": (-0.15, -0.05, -0.20),
    },
    {
        "name": "UAV2", "x0": -12.0, "y0": 0.0,
        "fault": (45.0, 49.0),
        "dos": ((15.0, 22.0), (50.0, 57.0)),
        "rho": (0.75, 0.85, 0.70), "bias": (-0.25, -0.10, -0.20),
    },
    {
        "name": "UAV3", "x0": -24.0, "y0": 40.0,
        "fault": (60.0, 64.0),
        "dos": ((20.0, 28.0), (65.0, 71.0), (80.0, 86.0)),
        "rho": (0.80, 0.85, 0.75), "bias": (-0.20, -0.15, -0.15),
    },
    {
        "name": "UAV4", "x0": -36.0, "y0": 80.0,
        "fault": (75.0, 79.0),
        "dos": ((35.0, 42.0), (75.0, 82.0)),
        "rho": (0.70, 0.80, 0.90), "bias": (-0.30, -0.20, -0.25),
    },
)

DOS_LINKS = (
    (4, 1, 10.0, 17.0),
    (1, 3, 20.0, 28.0),
    (2, 4, 35.0, 42.0),
    (3, 1, 40.0, 48.0),
    (4, 2, 50.0, 57.0),
    (1, 4, 75.0, 82.0),
    (2, 3, 80.0, 86.0),
)
LINK_COLUMNS = tuple(
    "a%d%d" % (sender, receiver)
    for sender in range(1, len(AIRCRAFT) + 1)
    for receiver in range(1, len(AIRCRAFT) + 1)
    if sender != receiver
)


def _in_window(value, window):
    return int(window[0] <= value < window[1])


def _in_windows(value, windows):
    """Return a receiver-level DoS label for a union of link windows."""
    return int(any(_in_window(value, window) for window in windows))


def _gradient(values, sample_period):
    if len(values) < 2:
        return [0.0] * len(values)
    result = [0.0] * len(values)
    result[0] = (values[1] - values[0]) / sample_period
    result[-1] = (values[-1] - values[-2]) / sample_period
    denominator = 2.0 * sample_period
    for index in range(1, len(values) - 1):
        result[index] = (values[index + 1] - values[index - 1]) / denominator
    return result


def _cumulative_trapezoid(times, values):
    result = [0.0] * len(times)
    for index in range(1, len(times)):
        result[index] = result[index - 1] + 0.5 * (
            values[index - 1] + values[index]
        ) * (times[index] - times[index - 1])
    return result


def generate_smooth_reference_rows(duration=90.0, sample_period=0.005):
    """Generate the nominal C2 handoff reference used by the PX4 flight run.

    This is the headless equivalent of
    ``generate_UAV_dataset_4uav_ros_vtol_reference.m``.  Keeping this path
    available lets CI and machines with a broken MATLAB desktop service
    reproduce the workbook without changing its mathematical definition.
    """
    if duration <= 0.0 or sample_period <= 0.0:
        raise ValueError("duration and sample period must be positive")

    sample_count = int(round(duration / sample_period)) + 1
    times = [index * sample_period for index in range(sample_count)]
    blend_duration = 8.0
    # The measured four-aircraft fixed-wing handoff is 17.38--17.50 m/s.
    # Match it here so coordinate alignment does not immediately accumulate
    # an along-track error from a 14 m/s workbook command.
    handoff_speed = 17.4
    # Mirrored from the MATLAB source.  Two physical four-aircraft PX4 runs
    # found the controller's safe lower bound gives the smallest height bias
    # for standard_vtol and avoids an artificial nose-up excitation.
    handoff_alpha = 0.010
    trim_alpha = 0.010
    alpha_excitation = 0.000
    gravity = 9.80665
    speed_omega = 2.0 * math.pi / 30.0
    heading_omega = 2.0 * math.pi / 60.0
    altitude_omega = 2.0 * math.pi / 45.0

    blend = []
    for value in times:
        scaled = min(max(value / blend_duration, 0.0), 1.0)
        blend.append(
            10.0 * scaled ** 3 - 15.0 * scaled ** 4 + 6.0 * scaled ** 5
        )
    periodic_speed = [
        20.0 + 1.2 * math.sin(speed_omega * value) for value in times
    ]
    periodic_heading = [
        0.16 * math.sin(heading_omega * value) for value in times
    ]
    periodic_altitude = [
        50.0 + 1.5 * math.sin(altitude_omega * value) for value in times
    ]
    speed = [
        handoff_speed + blend[index] * (periodic_speed[index] - handoff_speed)
        for index in range(sample_count)
    ]
    heading = [
        blend[index] * periodic_heading[index]
        for index in range(sample_count)
    ]
    altitude = [
        50.0 + blend[index] * (periodic_altitude[index] - 50.0)
        for index in range(sample_count)
    ]
    altitude_rate = _gradient(altitude, sample_period)
    horizontal_speed = [
        math.sqrt(max(speed[index] ** 2 - altitude_rate[index] ** 2, 0.0))
        for index in range(sample_count)
    ]
    flight_path = [
        math.atan2(altitude_rate[index], max(horizontal_speed[index], 1e-9))
        for index in range(sample_count)
    ]
    heading_rate = _gradient(heading, sample_period)
    bank = [
        math.atan2(speed[index] * heading_rate[index], gravity)
        for index in range(sample_count)
    ]
    velocity_x = [
        horizontal_speed[index] * math.cos(heading[index])
        for index in range(sample_count)
    ]
    velocity_y = [
        horizontal_speed[index] * math.sin(heading[index])
        for index in range(sample_count)
    ]
    displacement_x = _cumulative_trapezoid(times, velocity_x)
    displacement_y = _cumulative_trapezoid(times, velocity_y)

    result = {}
    for aircraft_index, aircraft in enumerate(AIRCRAFT):
        phase = aircraft_index * 0.7
        periodic_alpha = [
            trim_alpha
            + alpha_excitation
            * math.sin(2.0 * math.pi * value / 18.0 + phase)
            for value in times
        ]
        periodic_beta = [
            0.004 * math.sin(2.0 * math.pi * value / 22.0 + phase)
            for value in times
        ]
        alpha = [
            handoff_alpha
            + blend[index] * (periodic_alpha[index] - handoff_alpha)
            for index in range(sample_count)
        ]
        beta = [
            blend[index] * periodic_beta[index]
            for index in range(sample_count)
        ]
        roll_rate = _gradient(bank, sample_period)
        pitch_rate = _gradient(
            [
                flight_path[index] + alpha[index]
                for index in range(sample_count)
            ],
            sample_period,
        )
        yaw_rate = [
            heading_rate[index] * math.cos(flight_path[index])
            for index in range(sample_count)
        ]
        rows = []
        for index, value in enumerate(times):
            fault_flag = _in_window(value, aircraft["fault"])
            dos_flag = _in_windows(value, aircraft["dos"])
            thrust = (
                28.0
                + 2.5 * math.sin(speed_omega * value)
                + 0.4 * aircraft_index
            )
            rows.append(
                (
                    value,
                    aircraft["x0"] + displacement_x[index],
                    aircraft["y0"] + displacement_y[index],
                    altitude[index],
                    speed[index],
                    heading[index],
                    flight_path[index],
                    bank[index],
                    alpha[index],
                    beta[index],
                    roll_rate[index],
                    pitch_rate[index],
                    yaw_rate[index],
                    thrust,
                    alpha[index] * math.sin(bank[index]),
                    alpha[index] * math.cos(bank[index]),
                    fault_flag,
                    dos_flag,
                )
            )
        result[aircraft["name"]] = rows

    communication_rows = []
    for value in times:
        statuses = {name: 1 for name in LINK_COLUMNS}
        for sender, receiver, start, end in DOS_LINKS:
            if start <= value < end:
                statuses["a%d%d" % (sender, receiver)] = 0
        communication_rows.append(
            (value,) + tuple(statuses[name] for name in LINK_COLUMNS)
        )
    return result, communication_rows


def generate_rows(duration=90.0, sample_period=0.005):
    """Generate the same disturbed state response as the MATLAB source."""
    if duration <= 0.0 or sample_period <= 0.0:
        raise ValueError("duration and sample period must be positive")

    sample_count = int(round(duration / sample_period)) + 1
    times = [index * sample_period for index in range(sample_count)]
    speed_omega = 2.0 * math.pi / 30.0
    heading_omega = 2.0 * math.pi / 60.0
    altitude_omega = 2.0 * math.pi / 45.0
    speed_reference = [
        20.0 + 1.2 * math.sin(speed_omega * value) for value in times
    ]
    heading_reference = [
        0.16 * math.sin(heading_omega * value) for value in times
    ]
    altitude_reference = [
        50.0 + 1.5 * math.sin(altitude_omega * value) for value in times
    ]

    result = {}
    for aircraft_index, aircraft in enumerate(AIRCRAFT):
        phase = aircraft_index * 0.7
        direction = 1.0 if aircraft_index % 2 == 0 else -1.0
        fault_flags = [_in_window(value, aircraft["fault"]) for value in times]
        dos_flags = [_in_windows(value, aircraft["dos"]) for value in times]
        thrust_command = [
            28.0 + 2.5 * math.sin(speed_omega * value) + 0.4 * aircraft_index
            for value in times
        ]
        psi2_command = [
            0.015 * math.sin(2.0 * math.pi * value / 20.0 + phase)
            for value in times
        ]
        psi3_command = [
            0.020 * math.cos(2.0 * math.pi * value / 25.0 + phase)
            for value in times
        ]

        response = [[0.0, 0.0, 0.0, 0.0] for _ in times]
        applied_control = [[0.0, 0.0, 0.0] for _ in times]
        for index in range(sample_count):
            command = (
                thrust_command[index],
                psi2_command[index],
                psi3_command[index],
            )
            if fault_flags[index]:
                actual = tuple(
                    aircraft["rho"][channel] * command[channel]
                    + aircraft["bias"][channel]
                    for channel in range(3)
                )
            else:
                actual = command
            applied_control[index][:] = actual
            if index + 1 >= sample_count:
                continue

            mismatch = tuple(
                actual[channel] - command[channel] for channel in range(3)
            )
            oscillation = math.sin(
                2.0 * math.pi * 0.75 * times[index] + phase
            )
            dos_active = dos_flags[index]
            dos_speed = dos_active * (
                0.35 * direction + 0.65 * oscillation
            )
            dos_heading = dos_active * (
                0.12 * direction + 0.08 * oscillation
            )
            dos_altitude = dos_active * (
                0.45 * direction + 0.25 * oscillation
            )
            delta_speed, delta_heading, delta_altitude, delta_altitude_rate = (
                response[index]
            )
            derivatives = (
                -0.70 * delta_speed + 0.22 * mismatch[0] + dos_speed,
                -0.90 * delta_heading + 1.80 * mismatch[1] + dos_heading,
                delta_altitude_rate,
                -0.60 * delta_altitude
                - 1.10 * delta_altitude_rate
                + 5.00 * mismatch[2]
                + dos_altitude,
            )
            response[index + 1] = [
                response[index][state_index]
                + sample_period * derivatives[state_index]
                for state_index in range(4)
            ]

        speed = [
            max(12.0, speed_reference[index] + response[index][0])
            for index in range(sample_count)
        ]
        heading = [
            heading_reference[index] + response[index][1]
            for index in range(sample_count)
        ]
        altitude = [
            altitude_reference[index] + response[index][2]
            for index in range(sample_count)
        ]
        altitude_rate = _gradient(altitude, sample_period)
        heading_rate = _gradient(heading, sample_period)
        flight_path = [
            math.atan2(altitude_rate[index], speed[index])
            for index in range(sample_count)
        ]
        bank = [
            math.atan2(speed[index] * heading_rate[index], 9.80665)
            for index in range(sample_count)
        ]
        alpha = [
            0.075
            + 0.006 * math.sin(
                2.0 * math.pi * times[index] / 18.0 + phase
            )
            + 0.012 * fault_flags[index]
            + 0.004 * abs(response[index][0])
            for index in range(sample_count)
        ]
        beta = [
            0.004 * math.sin(2.0 * math.pi * times[index] / 22.0 + phase)
            + 0.15 * response[index][1]
            + 0.012
            * dos_flags[index]
            * math.sin(2.0 * math.pi * 0.75 * times[index] + phase)
            for index in range(sample_count)
        ]
        roll_rate = _gradient(bank, sample_period)
        pitch_rate = _gradient(
            [
                flight_path[index] + alpha[index]
                for index in range(sample_count)
            ],
            sample_period,
        )
        yaw_rate = [
            heading_rate[index] * math.cos(flight_path[index])
            for index in range(sample_count)
        ]
        velocity_x = [
            speed[index]
            * math.cos(flight_path[index])
            * math.cos(heading[index])
            for index in range(sample_count)
        ]
        velocity_y = [
            speed[index]
            * math.cos(flight_path[index])
            * math.sin(heading[index])
            for index in range(sample_count)
        ]
        displacement_x = _cumulative_trapezoid(times, velocity_x)
        displacement_y = _cumulative_trapezoid(times, velocity_y)

        rows = [
            (
                times[index],
                aircraft["x0"] + displacement_x[index],
                aircraft["y0"] + displacement_y[index],
                altitude[index],
                speed[index],
                heading[index],
                flight_path[index],
                bank[index],
                alpha[index],
                beta[index],
                roll_rate[index],
                pitch_rate[index],
                yaw_rate[index],
                applied_control[index][0],
                applied_control[index][1],
                applied_control[index][2],
                fault_flags[index],
                dos_flags[index],
            )
            for index in range(sample_count)
        ]
        result[aircraft["name"]] = rows

    communication_rows = []
    for value in times:
        statuses = {
            name: 1
            for name in LINK_COLUMNS
        }
        for sender, receiver, start, end in DOS_LINKS:
            if start <= value < end:
                statuses["a%d%d" % (sender, receiver)] = 0
        communication_rows.append(
            (value,) + tuple(statuses[name] for name in LINK_COLUMNS)
        )
    return result, communication_rows


def validate_rows(data, duration, sample_period):
    expected_count = int(round(duration / sample_period)) + 1
    for aircraft in AIRCRAFT:
        name = aircraft["name"]
        rows = data[name]
        if len(rows) != expected_count:
            raise ValueError("%s has an unexpected row count" % name)
        if rows[0][0] != 0.0 or abs(rows[-1][0] - duration) > 1e-9:
            raise ValueError("%s has an invalid time range" % name)
        if abs(rows[0][1] - aircraft["x0"]) > 1e-9:
            raise ValueError("%s has an invalid initial x" % name)
        if abs(rows[0][2] - aircraft["y0"]) > 1e-9:
            raise ValueError("%s has an invalid initial y" % name)
        if not all(42.0 <= row[3] <= 58.0 for row in rows):
            raise ValueError("%s altitude left the expected envelope" % name)
        if not all(12.0 <= row[4] <= 28.0 for row in rows):
            raise ValueError("%s airspeed left the expected envelope" % name)
        if not all(row[16] in (0, 1) and row[17] in (0, 1) for row in rows):
            raise ValueError("%s contains a non-binary flag" % name)


def _column_name(index):
    name = ""
    while index:
        index, remainder = divmod(index - 1, 26)
        name = chr(ord("A") + remainder) + name
    return name


def _number(value, is_flag=False):
    if is_flag:
        return str(int(value))
    if abs(value) < 5e-13:
        value = 0.0
    return ("%.9f" % value).rstrip("0").rstrip(".")


def _worksheet_xml(rows, columns):
    row_count = len(rows) + 1
    last_column = _column_name(len(columns))
    parts = [
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>',
        '<worksheet xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main">',
        '<dimension ref="A1:%s%d"/>' % (last_column, row_count),
        '<sheetViews><sheetView workbookViewId="0"/></sheetViews>',
        '<sheetFormatPr defaultRowHeight="15"/>',
        '<cols><col min="1" max="%d" width="14" customWidth="1"/></cols>'
        % len(columns),
        '<sheetData>',
        '<row r="1">',
    ]
    for column_index, header in enumerate(columns, start=1):
        reference = "%s1" % _column_name(column_index)
        parts.append(
            '<c r="%s" t="inlineStr"><is><t>%s</t></is></c>'
            % (reference, escape(header))
        )
    parts.append('</row>')

    for excel_row, row in enumerate(rows, start=2):
        parts.append('<row r="%d">' % excel_row)
        for column_index, value in enumerate(row, start=1):
            reference = "%s%d" % (_column_name(column_index), excel_row)
            parts.append(
                '<c r="%s"><v>%s</v></c>'
                % (
                    reference,
                    _number(
                        value,
                        columns[column_index - 1] in (
                            "Fault_Flag",
                            "DoS_Flag",
                        )
                        or columns[column_index - 1] in LINK_COLUMNS,
                    ),
                )
            )
        parts.append('</row>')
    parts.extend(('</sheetData>', '</worksheet>'))
    return "".join(parts)


def write_xlsx(output_path, data, communication_rows):
    output_path.parent.mkdir(parents=True, exist_ok=True)
    sheets = [
        (aircraft["name"], COLUMNS, data[aircraft["name"]])
        for aircraft in AIRCRAFT
    ]
    sheets.append(
        ("Communication_Links", ("Time",) + LINK_COLUMNS, communication_rows)
    )
    content_types = [
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>',
        '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">',
        '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>',
        '<Default Extension="xml" ContentType="application/xml"/>',
        '<Override PartName="/xl/workbook.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml"/>',
    ]
    for sheet_index in range(1, len(sheets) + 1):
        content_types.append(
            '<Override PartName="/xl/worksheets/sheet%d.xml" '
            'ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/>'
            % sheet_index
        )
    content_types.append('</Types>')

    root_relationships = (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
        '<Relationship Id="rId1" '
        'Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" '
        'Target="xl/workbook.xml"/>'
        '</Relationships>'
    )

    workbook_parts = [
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>',
        '<workbook xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main" '
        'xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships">',
        '<sheets>',
    ]
    workbook_relationships = [
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>',
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">',
    ]
    for sheet_index, (sheet_name, _columns, _rows) in enumerate(
        sheets, start=1
    ):
        workbook_parts.append(
            '<sheet name="%s" sheetId="%d" r:id="rId%d"/>'
            % (sheet_name, sheet_index, sheet_index)
        )
        workbook_relationships.append(
            '<Relationship Id="rId%d" '
            'Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet" '
            'Target="worksheets/sheet%d.xml"/>' % (sheet_index, sheet_index)
        )
    workbook_parts.extend(('</sheets>', '<calcPr fullCalcOnLoad="1"/>', '</workbook>'))
    workbook_relationships.append('</Relationships>')

    temporary_path = output_path.with_suffix(output_path.suffix + ".tmp")
    with ZipFile(temporary_path, "w", ZIP_DEFLATED, compresslevel=6) as archive:
        archive.writestr("[Content_Types].xml", "".join(content_types))
        archive.writestr("_rels/.rels", root_relationships)
        archive.writestr("xl/workbook.xml", "".join(workbook_parts))
        archive.writestr(
            "xl/_rels/workbook.xml.rels", "".join(workbook_relationships)
        )
        for sheet_index, (_sheet_name, columns, rows) in enumerate(
            sheets, start=1
        ):
            archive.writestr(
                "xl/worksheets/sheet%d.xml" % sheet_index,
                _worksheet_xml(rows, columns),
            )
    temporary_path.replace(output_path)


def main():
    if rospkg is not None:
        try:
            package_root = Path(rospkg.RosPack().get_path("uav_sim"))
        except rospkg.ResourceNotFound:
            package_root = Path(__file__).resolve().parent.parent
    else:
        package_root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--duration", type=float, default=90.0)
    parser.add_argument("--sample-period", type=float, default=0.005)
    parser.add_argument(
        "--profile",
        choices=("disturbed", "smooth-reference"),
        default="disturbed",
    )
    args = parser.parse_args()

    if args.output is None:
        filename = (
            "UAV_dataset_4uav_ros_vtol_combined.xlsx"
            if args.profile == "smooth-reference"
            else "UAV_dataset_4uav_ros_vtol_combined_disturbed.xlsx"
        )
        args.output = package_root / "data" / filename
    generator = (
        generate_smooth_reference_rows
        if args.profile == "smooth-reference"
        else generate_rows
    )
    data, communication_rows = generator(args.duration, args.sample_period)
    validate_rows(data, args.duration, args.sample_period)
    write_xlsx(args.output.resolve(), data, communication_rows)
    print("Created %s" % args.output.resolve())
    for aircraft in AIRCRAFT:
        first = data[aircraft["name"]][0]
        print(
            "%s: %d rows, t=%.2f..%.2f s, start=(%.1f, %.1f, %.1f)"
            % (
                aircraft["name"], len(data[aircraft["name"]]),
                data[aircraft["name"]][0][0], data[aircraft["name"]][-1][0],
                first[1], first[2], first[3],
            )
        )


if __name__ == "__main__":
    main()
