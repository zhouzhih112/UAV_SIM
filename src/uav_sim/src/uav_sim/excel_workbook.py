"""Dependency-free reader for the UAV simulation XLSX workbook format."""

import math
import os
import re
import xml.etree.ElementTree as ET
from xml.sax.saxutils import escape
from zipfile import BadZipFile, ZIP_DEFLATED, ZipFile


UAV_NAMES = ("UAV1", "UAV2", "UAV3", "UAV4")
DEFAULT_WORKBOOK = "UAV_dataset_4uav_ros_vtol_combined.xlsx"
COMMUNICATION_SHEET = "Communication_Links"
LINK_NAMES = tuple(
    "a%d%d" % (sender, receiver)
    for sender in range(1, len(UAV_NAMES) + 1)
    for receiver in range(1, len(UAV_NAMES) + 1)
    if sender != receiver
)
COLUMNS = (
    "Time", "x", "y", "h", "V", "chi", "gamma", "mu", "alpha",
    "beta", "p", "q", "r", "T", "psi2", "psi3", "Fault_Flag",
    "DoS_Flag",
)
NS_MAIN = "http://schemas.openxmlformats.org/spreadsheetml/2006/main"
NS_REL = "http://schemas.openxmlformats.org/officeDocument/2006/relationships"
NS_PACKAGE_REL = "http://schemas.openxmlformats.org/package/2006/relationships"


def _excel_column_name(index):
    name = ""
    while index:
        index, remainder = divmod(index - 1, 26)
        name = chr(ord("A") + remainder) + name
    return name


def _numeric_worksheet_xml(rows, columns):
    last_column = _excel_column_name(len(columns))
    parts = [
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>',
        '<worksheet xmlns="%s">' % NS_MAIN,
        '<dimension ref="A1:%s%d"/>' % (last_column, len(rows) + 1),
        '<sheetViews><sheetView workbookViewId="0"/></sheetViews>',
        '<sheetFormatPr defaultRowHeight="15"/>',
        '<cols><col min="1" max="%d" width="14" customWidth="1"/></cols>'
        % len(columns),
        '<sheetData><row r="1">',
    ]
    for column_index, header in enumerate(columns, start=1):
        reference = "%s1" % _excel_column_name(column_index)
        parts.append(
            '<c r="%s" t="inlineStr"><is><t>%s</t></is></c>'
            % (reference, escape(str(header)))
        )
    parts.append("</row>")
    for excel_row, row in enumerate(rows, start=2):
        if len(row) != len(columns):
            raise ValueError(
                "worksheet row %d has %d values; expected %d"
                % (excel_row, len(row), len(columns))
            )
        parts.append('<row r="%d">' % excel_row)
        for column_index, value in enumerate(row, start=1):
            numeric = float(value)
            if not math.isfinite(numeric):
                raise ValueError(
                    "worksheet row %d column %d is not finite"
                    % (excel_row, column_index)
                )
            if abs(numeric) < 5e-13:
                numeric = 0.0
            text = "%.12g" % numeric
            reference = "%s%d" % (
                _excel_column_name(column_index),
                excel_row,
            )
            parts.append('<c r="%s"><v>%s</v></c>' % (reference, text))
        parts.append("</row>")
    parts.extend(("</sheetData>", "</worksheet>"))
    return "".join(parts)


def write_numeric_workbook(output_path, sheets):
    """Write finite numeric worksheets without pandas or openpyxl."""
    sheets = list(sheets)
    if not sheets:
        raise ValueError("at least one worksheet is required")
    output_path = os.path.abspath(os.path.expanduser(str(output_path)))
    os.makedirs(os.path.dirname(output_path), exist_ok=True)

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
    content_types.append("</Types>")

    root_relationships = (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
        '<Relationship Id="rId1" '
        'Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" '
        'Target="xl/workbook.xml"/></Relationships>'
    )
    workbook = [
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>',
        '<workbook xmlns="%s" xmlns:r="%s"><sheets>' % (NS_MAIN, NS_REL),
    ]
    relationships = [
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>',
        '<Relationships xmlns="%s">' % NS_PACKAGE_REL,
    ]
    for sheet_index, (sheet_name, _columns, _rows) in enumerate(
        sheets, start=1
    ):
        workbook.append(
            '<sheet name="%s" sheetId="%d" r:id="rId%d"/>'
            % (escape(str(sheet_name)), sheet_index, sheet_index)
        )
        relationships.append(
            '<Relationship Id="rId%d" '
            'Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet" '
            'Target="worksheets/sheet%d.xml"/>'
            % (sheet_index, sheet_index)
        )
    workbook.extend(("</sheets>", '<calcPr fullCalcOnLoad="1"/>', "</workbook>"))
    relationships.append("</Relationships>")

    temporary_path = output_path + ".tmp"
    try:
        with ZipFile(
            temporary_path, "w", ZIP_DEFLATED, compresslevel=6
        ) as archive:
            archive.writestr("[Content_Types].xml", "".join(content_types))
            archive.writestr("_rels/.rels", root_relationships)
            archive.writestr("xl/workbook.xml", "".join(workbook))
            archive.writestr(
                "xl/_rels/workbook.xml.rels", "".join(relationships)
            )
            for sheet_index, (_name, columns, rows) in enumerate(
                sheets, start=1
            ):
                archive.writestr(
                    "xl/worksheets/sheet%d.xml" % sheet_index,
                    _numeric_worksheet_xml(rows, columns),
                )
        os.replace(temporary_path, output_path)
    except Exception:
        try:
            os.remove(temporary_path)
        except OSError:
            pass
        raise
    return output_path


def _column_number(cell_reference):
    match = re.match(r"[A-Z]+", cell_reference)
    if match is None:
        raise ValueError("Invalid Excel cell reference: %s" % cell_reference)
    number = 0
    for char in match.group(0):
        number = number * 26 + ord(char) - ord("A") + 1
    return number - 1


def _cell_value(cell, shared_strings):
    cell_type = cell.attrib.get("t")
    value_element = cell.find("{%s}v" % NS_MAIN)
    if cell_type == "inlineStr":
        return "".join(
            element.text or "" for element in cell.iter("{%s}t" % NS_MAIN)
        )
    if value_element is None:
        return None
    value = value_element.text
    if cell_type == "s":
        return shared_strings[int(value)]
    if cell_type in ("str", "b"):
        return value
    try:
        return float(value)
    except (TypeError, ValueError):
        return value


def _read_shared_strings(archive):
    if "xl/sharedStrings.xml" not in archive.namelist():
        return []
    root = ET.fromstring(archive.read("xl/sharedStrings.xml"))
    return [
        "".join(element.text or "" for element in item.iter("{%s}t" % NS_MAIN))
        for item in root.findall("{%s}si" % NS_MAIN)
    ]


def _sheet_paths(archive):
    workbook = ET.fromstring(archive.read("xl/workbook.xml"))
    relationships = ET.fromstring(archive.read("xl/_rels/workbook.xml.rels"))
    targets = {
        item.attrib["Id"]: item.attrib["Target"]
        for item in relationships.findall("{%s}Relationship" % NS_PACKAGE_REL)
    }
    result = {}
    sheets = workbook.find("{%s}sheets" % NS_MAIN)
    if sheets is None:
        raise ValueError("The workbook contains no worksheets")
    for sheet in sheets:
        relation_id = sheet.attrib["{%s}id" % NS_REL]
        target = targets[relation_id].lstrip("/")
        if not target.startswith("xl/"):
            target = "xl/" + target
        result[sheet.attrib["name"]] = target
    return result


def _read_numeric_sheet(archive, sheet_path, shared_strings, sheet_name="worksheet"):
    column_indices = None
    rows = []
    row_tag = "{%s}row" % NS_MAIN
    cell_tag = "{%s}c" % NS_MAIN

    with archive.open(sheet_path) as sheet_file:
        for _event, element in ET.iterparse(sheet_file, events=("end",)):
            if element.tag != row_tag:
                continue
            indexed_values = {
                _column_number(cell.attrib["r"]): _cell_value(cell, shared_strings)
                for cell in element.findall(cell_tag)
            }

            if column_indices is None:
                last_index = max(indexed_values) if indexed_values else -1
                header = [indexed_values.get(index, "") for index in range(last_index + 1)]
                if tuple(header) != COLUMNS:
                    raise ValueError(
                        "%s header must be exactly: %s"
                        % (sheet_name, ", ".join(COLUMNS))
                    )
                column_indices = {name: index for index, name in enumerate(COLUMNS)}
            else:
                if not indexed_values:
                    element.clear()
                    continue
                row = {}
                for name, index in column_indices.items():
                    value = indexed_values.get(index)
                    try:
                        row[name] = float(value)
                    except (TypeError, ValueError):
                        raise ValueError(
                            "%s row %s has a non-numeric or missing %s value"
                            % (sheet_name, element.attrib.get("r", "?"), name)
                        )
                rows.append(row)
            element.clear()

    if not rows:
        raise ValueError("%s contains no data rows" % sheet_name)
    for row_index, row in enumerate(rows, start=2):
        for name, value in row.items():
            if not math.isfinite(value):
                raise ValueError(
                    "%s row %d has a non-finite %s value" % (sheet_name, row_index, name)
                )
        if row_index > 2 and row["Time"] <= rows[row_index - 3]["Time"]:
            raise ValueError("%s Time must be strictly increasing" % sheet_name)
        for flag in ("Fault_Flag", "DoS_Flag"):
            if row[flag] not in (0.0, 1.0):
                raise ValueError("%s row %d has a non-binary %s" % (sheet_name, row_index, flag))
    return rows


def _read_numeric_sheet_first_row(
        archive, sheet_path, shared_strings, sheet_name="worksheet"):
    """Read and validate only the header and first numeric data row.

    A HIL board receives the live reference stream from the host and needs the
    workbook only for the row-zero frame binding.  Parsing every 200 Hz row on
    four resource-limited boards adds tens of seconds to controller startup
    without changing the control result.
    """
    column_indices = None
    row_tag = "{%s}row" % NS_MAIN
    cell_tag = "{%s}c" % NS_MAIN
    with archive.open(sheet_path) as sheet_file:
        for _event, element in ET.iterparse(sheet_file, events=("end",)):
            if element.tag != row_tag:
                continue
            indexed_values = {
                _column_number(cell.attrib["r"]): _cell_value(cell, shared_strings)
                for cell in element.findall(cell_tag)
            }
            if column_indices is None:
                last_index = max(indexed_values) if indexed_values else -1
                header = [indexed_values.get(index, "")
                          for index in range(last_index + 1)]
                if tuple(header) != COLUMNS:
                    raise ValueError(
                        "%s header must be exactly: %s"
                        % (sheet_name, ", ".join(COLUMNS))
                    )
                column_indices = {name: index for index, name in enumerate(COLUMNS)}
            elif indexed_values:
                row = {}
                for name, index in column_indices.items():
                    value = indexed_values.get(index)
                    try:
                        row[name] = float(value)
                    except (TypeError, ValueError):
                        raise ValueError(
                            "%s first row has a non-numeric or missing %s value"
                            % (sheet_name, name)
                        )
                if not all(math.isfinite(value) for value in row.values()):
                    raise ValueError("%s first row contains NaN or Inf" % sheet_name)
                for flag in ("Fault_Flag", "DoS_Flag"):
                    if row[flag] not in (0.0, 1.0):
                        raise ValueError(
                            "%s first row has a non-binary %s" % (sheet_name, flag)
                        )
                return row
            element.clear()
    raise ValueError("%s contains no data rows" % sheet_name)


def _read_communication_sheet(archive, sheet_path, shared_strings):
    expected_columns = ("Time",) + LINK_NAMES
    column_indices = None
    rows = []
    row_tag = "{%s}row" % NS_MAIN
    cell_tag = "{%s}c" % NS_MAIN

    with archive.open(sheet_path) as sheet_file:
        for _event, element in ET.iterparse(sheet_file, events=("end",)):
            if element.tag != row_tag:
                continue
            indexed_values = {
                _column_number(cell.attrib["r"]): _cell_value(cell, shared_strings)
                for cell in element.findall(cell_tag)
            }
            if column_indices is None:
                last_index = max(indexed_values) if indexed_values else -1
                header = tuple(
                    indexed_values.get(index, "") for index in range(last_index + 1)
                )
                if header != expected_columns:
                    raise ValueError(
                        "%s header must be exactly: %s"
                        % (COMMUNICATION_SHEET, ", ".join(expected_columns))
                    )
                column_indices = {
                    name: index for index, name in enumerate(expected_columns)
                }
            elif indexed_values:
                row = {}
                for name, index in column_indices.items():
                    value = indexed_values.get(index)
                    try:
                        row[name] = float(value)
                    except (TypeError, ValueError):
                        raise ValueError(
                            "%s row %s has a non-numeric or missing %s value"
                            % (COMMUNICATION_SHEET, element.attrib.get("r", "?"), name)
                        )
                rows.append(row)
            element.clear()

    if not rows:
        raise ValueError("%s contains no data rows" % COMMUNICATION_SHEET)
    for row_index, row in enumerate(rows, start=2):
        if not all(math.isfinite(value) for value in row.values()):
            raise ValueError(
                "%s row %d contains NaN or Inf" % (COMMUNICATION_SHEET, row_index)
            )
        if row_index > 2 and row["Time"] <= rows[row_index - 3]["Time"]:
            raise ValueError("%s Time must be strictly increasing" % COMMUNICATION_SHEET)
        for link_name in LINK_NAMES:
            if row[link_name] not in (0.0, 1.0):
                raise ValueError(
                    "%s row %d has a non-binary %s"
                    % (COMMUNICATION_SHEET, row_index, link_name)
                )
    return rows


def load_workbook(excel_path):
    if not excel_path.lower().endswith(".xlsx"):
        raise ValueError("Only .xlsx is supported; please convert legacy .xls files")
    try:
        with ZipFile(excel_path) as archive:
            shared_strings = _read_shared_strings(archive)
            paths = _sheet_paths(archive)
            missing_sheets = [name for name in UAV_NAMES if name not in paths]
            if missing_sheets:
                raise ValueError("Missing worksheets: %s" % ", ".join(missing_sheets))
            result = {
                name: _read_numeric_sheet(
                    archive, paths[name], shared_strings, sheet_name=name
                )
                for name in UAV_NAMES
            }
            reference_name = UAV_NAMES[0]
            reference_rows = result[reference_name]
            for name in UAV_NAMES[1:]:
                rows = result[name]
                if len(rows) != len(reference_rows):
                    raise ValueError(
                        "%s and %s must have the same number of samples"
                        % (reference_name, name)
                    )
                if any(
                    abs(left["Time"] - right["Time"]) > 1e-9
                    for left, right in zip(reference_rows, rows)
                ):
                    raise ValueError(
                        "%s and %s must use the same Time samples"
                        % (reference_name, name)
                    )
            return result
    except (BadZipFile, KeyError, ET.ParseError):
        raise ValueError("The selected file is not a valid .xlsx workbook")


def load_workbook_first_rows(excel_path):
    """Return the first validated data row from each UAV worksheet."""
    if not excel_path.lower().endswith(".xlsx"):
        raise ValueError("Only .xlsx is supported; please convert legacy .xls files")
    try:
        with ZipFile(excel_path) as archive:
            shared_strings = _read_shared_strings(archive)
            paths = _sheet_paths(archive)
            missing_sheets = [name for name in UAV_NAMES if name not in paths]
            if missing_sheets:
                raise ValueError("Missing worksheets: %s" % ", ".join(missing_sheets))
            result = {
                name: _read_numeric_sheet_first_row(
                    archive, paths[name], shared_strings, sheet_name=name
                )
                for name in UAV_NAMES
            }
            reference_time = result[UAV_NAMES[0]]["Time"]
            if any(abs(result[name]["Time"] - reference_time) > 1e-9
                   for name in UAV_NAMES[1:]):
                raise ValueError("UAV sheets must use the same first Time sample")
            return result
    except (BadZipFile, KeyError, ET.ParseError):
        raise ValueError("The selected file is not a valid .xlsx workbook")



def load_communication_links(excel_path):
    """Return Communication_Links rows, or an empty list if the sheet is absent."""
    if not excel_path.lower().endswith(".xlsx"):
        raise ValueError("Only .xlsx is supported; please convert legacy .xls files")
    try:
        with ZipFile(excel_path) as archive:
            shared_strings = _read_shared_strings(archive)
            paths = _sheet_paths(archive)
            if COMMUNICATION_SHEET not in paths:
                return []
            return _read_communication_sheet(
                archive, paths[COMMUNICATION_SHEET], shared_strings
            )
    except (BadZipFile, KeyError, ET.ParseError):
        raise ValueError("The selected file is not a valid .xlsx workbook")
