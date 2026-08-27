"""Python port of the existing MATLAB multi-colony ACO search planner.

The search, probability-map, staged look-ahead, observation, cost and
pheromone-update structure follows ``matlab/aco/ysACOmain.m``.  ROS/TCP and
file export remain an interface layer around the planner.
"""

from __future__ import print_function

import json
import math
import os
import random
import socket
import zipfile
from dataclasses import asdict, dataclass
from xml.sax.saxutils import escape

import numpy as np


STARTS = np.asarray(
    [[6, 6, 1], [6, 7, 1], [6, 5, 1], [5, 7, 1],
     [5, 6, 1], [5, 5, 1], [4, 6, 1], [4, 7, 1]],
    dtype=int,
)
TARGETS = np.asarray(
    [[18, 21], [28, 24], [24, 31], [33, 36],
     [14, 15], [31, 17], [20, 35], [36, 29]],
    dtype=float,
)
OBSTACLE_RECTS = ((20, 22, 20, 22), (30, 33, 22, 26),
                  (22, 26, 32, 36), (34, 38, 34, 38))
SPAWN_OFFSETS = np.asarray(
    [[0, 0], [0, 1], [0, -1], [-1, 1],
     [-1, 0], [-1, -1], [-2, 0], [-2, 1]],
    dtype=float,
)

# Three allowed moves for each incoming direction (dx, dy, new_direction).
DIRECTION_MOVES = np.asarray(
    [[[-1, 1, 2], [0, 1, 1], [1, 1, 8]],
     [[-1, 1, 2], [0, 1, 1], [-1, 0, 3]],
     [[-1, 1, 2], [-1, -1, 4], [-1, 0, 3]],
     [[0, -1, 5], [-1, -1, 4], [-1, 0, 3]],
     [[0, -1, 5], [-1, -1, 4], [1, -1, 6]],
     [[0, -1, 5], [1, 0, 7], [1, -1, 6]],
     [[1, 1, 8], [1, 0, 7], [1, -1, 6]],
     [[1, 1, 8], [1, 0, 7], [0, 1, 1]]],
    dtype=int,
)


@dataclass
class AcoConfig:
    uav_count: int = 8
    ant_count: int = 6
    iterations: int = 12
    stage_iterations: tuple = (3, 6, 9, 12)
    path_steps: tuple = (6, 8, 10, 12)
    min_lookahead: int = 1
    max_lookahead: int = 3
    lookahead_gain: float = 1.5
    goal_cluster_size: int = 6
    guide_point_threshold: float = 2.0
    random_seed: int = 42
    map_name: str = "village_recon_5km"
    map_origin_m: tuple = (-625.0, -625.0)
    meters_per_cell: float = 125.0
    flight_altitude_m: float = 30.0
    spawn_spacing_m: float = 10.0
    frame_id: str = "map"
    dispatcher_host: str = "127.0.0.1"
    dispatcher_port: int = 15000
    tcp_timeout_s: float = 10.0
    publish_tcp: bool = True
    output_dir: str = ""

    def validate(self):
        if not 1 <= int(self.uav_count) <= 8:
            raise ValueError("uav_count must be within 1..8")
        if self.ant_count < 1 or self.iterations < 1:
            raise ValueError("ant_count and iterations must be positive")
        if len(self.stage_iterations) != len(self.path_steps) or not self.path_steps:
            raise ValueError("stage_iterations and path_steps must have equal length")
        if any(b <= a for a, b in zip(self.stage_iterations, self.stage_iterations[1:])):
            raise ValueError("stage_iterations must be strictly increasing")
        if self.stage_iterations[-1] < self.iterations:
            raise ValueError("stage_iterations must cover all iterations")
        if self.min_lookahead < 1 or self.max_lookahead < self.min_lookahead:
            raise ValueError("invalid look-ahead range")
        if self.goal_cluster_size < 1 or self.goal_cluster_size > 40:
            raise ValueError("goal_cluster_size must be within 1..40")
        if min(self.meters_per_cell, self.flight_altitude_m,
               self.spawn_spacing_m, self.tcp_timeout_s) <= 0:
            raise ValueError("scale, altitude, spacing and timeout must be positive")
        if not 1 <= int(self.dispatcher_port) <= 65535:
            raise ValueError("dispatcher_port must be within 1..65535")


def _obstacle_map(size=40):
    obstacle = np.zeros((size, size), dtype=np.uint8)
    points = []
    for x1, x2, y1, y2 in OBSTACLE_RECTS:
        for x_value in range(x1, x2 + 1):
            for y_value in range(y1, y2 + 1):
                obstacle[y_value - 1, x_value - 1] = 1
                points.append((x_value, y_value))
    return obstacle, set(points)


def _probability_map(size=40):
    # MATLAB GL.m evaluates the GMM at half-cell centres and normalizes to
    # [0.1, 0.9].  All map-4 covariance matrices are diag([16, 16]).
    coordinates = np.arange(0.5, size, 1.0)
    x_grid, y_grid = np.meshgrid(coordinates, coordinates)
    probability = np.zeros((size, size), dtype=float)
    covariance = 16.0
    normalizer = 1.0 / (2.0 * math.pi * covariance)
    for mean_x, mean_y in TARGETS:
        squared = (x_grid - mean_x) ** 2 + (y_grid - mean_y) ** 2
        probability += (1.0 / len(TARGETS)) * normalizer * np.exp(
            -0.5 * squared / covariance
        )
    maximum = float(probability.max())
    if maximum <= 0.0:
        raise RuntimeError("probability map normalization failed")
    return probability / maximum * 0.8 + 0.1


def _unique_rows(rows):
    seen = set()
    result = []
    for row in np.asarray(rows):
        key = tuple(int(value) for value in row)
        if key not in seen:
            seen.add(key)
            result.append(row)
    if not result:
        return np.empty((0, np.asarray(rows).shape[1]), dtype=int)
    return np.asarray(result, dtype=int)


def _indices(path):
    points = np.asarray(path, dtype=int)
    return points[:, 1] - 1, points[:, 0] - 1


def generate_all_feasible_paths(start, length, obstacle, size):
    current = [np.asarray([start], dtype=int)]
    for _step in range(length):
        following = []
        for path in current:
            x_value, y_value, direction = path[-1]
            for dx, dy, new_direction in DIRECTION_MOVES[direction - 1]:
                nx, ny = x_value + dx, y_value + dy
                if nx < 1 or nx > size or ny < 1 or ny > size:
                    continue
                if obstacle[ny - 1, nx - 1] == 1:
                    continue
                following.append(
                    np.vstack((path, np.asarray([nx, ny, new_direction], dtype=int)))
                )
        current = following
        if not current:
            break
    return current


def _pass_rate(position, obstacle, size, radius):
    direction = int(position[2]) - 1
    ranges = ((-radius, radius, 0, radius), (0, radius, 0, radius),
              (0, radius, -radius, radius), (0, radius, -radius, 0),
              (-radius, radius, -radius, 0), (-radius, 0, -radius, 0),
              (-radius, 0, -radius, radius), (-radius, 0, 0, radius))
    dx1, dx2, dy1, dy2 = ranges[direction]
    x1 = max(1, int(position[0]) + dx1)
    x2 = min(size, int(position[0]) + dx2)
    y1 = max(1, int(position[1]) + dy1)
    y2 = min(size, int(position[1]) + dy2)
    free = np.count_nonzero(obstacle[y1 - 1:y2, x1 - 1:x2] == 0)
    return float(free) / float((2 * radius) ** 2)


def _guide_points(probability, positions, cluster_size, obstacle_points):
    block_count = probability.shape[0] // cluster_size
    candidates = []
    for row in range(block_count):
        for column in range(block_count):
            y1, y2 = row * cluster_size, (row + 1) * cluster_size
            x1, x2 = column * cluster_size, (column + 1) * cluster_size
            center_x = cluster_size * (column + 1) - cluster_size // 2
            center_y = cluster_size * (row + 1) - cluster_size // 2
            if (center_x, center_y) not in obstacle_points:
                candidates.append(
                    [center_x, center_y, float(probability[y1:y2, x1:x2].sum())]
                )
    result = []
    for position in positions:
        if not candidates:
            result.append([int(position[0]), int(position[1])])
            continue
        utility = []
        for candidate in candidates:
            distance = math.hypot(candidate[0] - position[0], candidate[1] - position[1])
            if distance <= 2.0:
                distance = -1.0
            utility.append(candidate[2] / distance)
        selected = int(np.argmax(utility))
        result.append(candidates[selected][:2])
        candidates.pop(selected)
    return np.asarray(result, dtype=float)


def _choose_path(paths, probability, pheromone, colony, guide, guided, rng):
    log_weights = []
    for path in paths:
        rows, columns = _indices(path)
        own = max(float(pheromone[colony][rows, columns].sum()), 1e-300)
        heuristic = max(float(probability[rows, columns].sum()), 1e-300)
        if len(pheromone) == 1:
            other = 1.0
        else:
            other_values = np.vstack(
                [field[rows, columns] for index, field in enumerate(pheromone)
                 if index != colony]
            )
            other = max(float(other_values.max(axis=0).sum()), 1e-300)
        value = math.log(own) + 2.0 * math.log(heuristic) - 5.0 * math.log(other)
        if guided:
            distance = float(np.linalg.norm(path[-1, :2] - guide))
            value += math.log(1.0 if distance == 0.0 else 1.0 / distance)
        log_weights.append(value)
    shifted = np.exp(np.asarray(log_weights) - max(log_weights))
    total = float(shifted.sum())
    if not math.isfinite(total) or total <= 0.0:
        selected = rng.randrange(len(paths))
    else:
        threshold = rng.random() * total
        selected = int(np.searchsorted(np.cumsum(shifted), threshold, side="left"))
        selected = min(selected, len(paths) - 1)
    return paths[selected][1:].copy()


def _observe(targets, uav_positions, radius, detection, false_alarm,
             prior, rng):
    posterior = []
    detected_targets = set()
    rows, columns = _indices(uav_positions)
    for index, point in enumerate(np.asarray(uav_positions)):
        distances = np.linalg.norm(targets - point[:2], axis=1)
        nearby = np.flatnonzero(distances <= radius)
        if nearby.size:
            observed = rng.random() <= detection
            likelihood = detection if observed else 1.0 - detection
            if observed:
                detected_targets.update(int(item) for item in nearby)
        else:
            observed = rng.random() <= false_alarm
            likelihood = false_alarm if observed else 1.0 - false_alarm
        belief = float(prior[rows[index], columns[index]])
        if observed:
            numerator = detection * belief
            denominator = numerator + false_alarm * (1.0 - belief)
        else:
            numerator = (1.0 - detection) * belief
            denominator = numerator + (1.0 - false_alarm) * (1.0 - belief)
        posterior.append(numerator / denominator)
    return np.asarray(posterior), len(detected_targets), (rows, columns)


def _cost(paths, grid_size, found_count, target_count):
    combined = np.vstack(paths)
    covered = len(_unique_rows(combined)) / float(grid_size ** 2)
    return covered + found_count / float(target_count)


def _update_pheromone(cells, probability, pheromone, evaporation):
    colony_count, ant_count = len(cells), len(cells[0])
    own_sums = np.zeros((colony_count, ant_count), dtype=float)
    same_sums = np.zeros_like(own_sums)
    other_means = np.zeros_like(own_sums)
    for colony in range(colony_count):
        field = pheromone[colony]
        for ant in range(ant_count):
            path = _unique_rows(cells[colony][ant][:, :2])
            rows, columns = _indices(path)
            own_sums[colony, ant] = probability[rows, columns].sum()
            current_indices = set(zip(rows.tolist(), columns.tolist()))
            for other_ant in range(ant_count):
                if other_ant == ant:
                    continue
                other_path = _unique_rows(cells[colony][other_ant][:, :2])
                o_rows, o_columns = _indices(other_path)
                overlap = current_indices.intersection(zip(o_rows.tolist(), o_columns.tolist()))
                same_sums[colony, ant] += sum(field[row, column] for row, column in overlap)
            values = []
            for other_colony in range(colony_count):
                if other_colony == colony:
                    continue
                # Preserve detPath.m semantics: each other ant contributes the
                # other-colony pheromone sum on the current path.
                value = pheromone[other_colony][rows, columns].sum()
                values.extend([value] * ant_count)
            other_means[colony, ant] = float(np.mean(values)) if values else 0.0

    all_points = _unique_rows(np.vstack([path for row in cells for path in row])[:, :2])
    for x_value, y_value in all_points:
        row, column = int(y_value) - 1, int(x_value) - 1
        for colony in range(colony_count):
            delta = 0.0
            for ant in range(ant_count):
                visited = np.any(
                    np.all(cells[colony][ant][:, :2] == [x_value, y_value], axis=1)
                )
                denominator = other_means[colony, ant]
                if visited and denominator > 1e-15:
                    delta += 0.5 * own_sums[colony, ant] * same_sums[colony, ant] / denominator
            old = pheromone[colony][row, column]
            pheromone[colony][row, column] = (1.0 - evaporation) * old + old * delta
    for field in pheromone:
        np.clip(field, 1e-4, 1.0, out=field)


def run_aco(config, progress=None):
    """Run the Python ACO port and return grid paths plus metrics."""
    config.validate()
    rng = random.Random(config.random_seed)
    grid_size = 40
    obstacle, obstacle_points = _obstacle_map(grid_size)
    probability = _probability_map(grid_size)
    probability[obstacle.astype(bool)] = 0.0
    original_probability = probability.copy()
    positions = STARTS[:config.uav_count].copy()
    pheromone = [probability.copy() for _ in range(config.uav_count)]
    best_paths = None
    best_score = -math.inf
    history = []
    stage = 0

    for iteration in range(1, config.iterations + 1):
        while (stage < len(config.stage_iterations) - 1
               and iteration > config.stage_iterations[stage]):
            stage += 1
        target_steps = int(config.path_steps[stage])
        ant_paths = [[None] * config.ant_count for _ in range(config.uav_count)]
        iteration_best_score = -math.inf
        iteration_best = None
        iteration_posterior = None
        iteration_indices = None

        for ant in range(config.ant_count):
            combined_paths = []
            guides = _guide_points(
                probability, positions, config.goal_cluster_size, obstacle_points
            )
            for colony in range(config.uav_count):
                current = np.asarray([positions[colony]], dtype=int)
                previous_candidates = []
                previous_length = 1
                step_count = 1
                local_probability = probability.copy()
                while step_count < target_steps:
                    pass_rate = _pass_rate(
                        current[-1], obstacle, grid_size, config.max_lookahead
                    )
                    lookahead = config.min_lookahead + round(
                        (config.max_lookahead - config.min_lookahead)
                        * (pass_rate ** config.lookahead_gain)
                    )
                    candidates = generate_all_feasible_paths(
                        current[-1], lookahead, obstacle, grid_size
                    )
                    if not candidates:
                        candidates = [
                            path for path in previous_candidates
                            if not np.array_equal(path[-1], current[-1])
                        ]
                        if not candidates:
                            break
                        lookahead = previous_length
                        if len(current) > lookahead:
                            current = current[:-lookahead]
                        step_count = max(1, step_count - lookahead)
                    selected = _choose_path(
                        candidates, probability, pheromone, colony,
                        guides[colony], True, rng,
                    )
                    current = np.vstack((current, selected))
                    rows, columns = _indices(selected)
                    local_probability[rows, columns] = 0.0
                    if np.linalg.norm(selected[-1, :2] - guides[colony]) <= config.guide_point_threshold:
                        guides[colony] = _guide_points(
                            local_probability, selected[-1:],
                            config.goal_cluster_size, obstacle_points,
                        )[0]
                    previous_candidates = candidates
                    previous_length = lookahead
                    step_count += lookahead
                planned = current[:min(target_steps, len(current))].copy()
                combined_paths.append(planned)
                ant_paths[colony][ant] = current[:, :2].copy()

            posterior, found, indices = _observe(
                TARGETS, np.vstack(combined_paths), 1.0, 0.95, 0.05,
                probability, rng,
            )
            score = _cost(combined_paths, grid_size, found, len(TARGETS))
            if score > iteration_best_score:
                iteration_best_score = score
                iteration_best = [path.copy() for path in combined_paths]
                iteration_posterior = posterior.copy()
                iteration_indices = indices

        _update_pheromone(ant_paths, probability, pheromone, 0.1)
        probability[iteration_indices] = iteration_posterior
        if iteration_best_score > best_score:
            best_score = iteration_best_score
            best_paths = [path.copy() for path in iteration_best]
        history.append(best_score)
        if progress:
            progress(iteration, config.iterations, best_score)

    combined = _unique_rows(np.vstack(best_paths))
    coverage = len(combined) / float(grid_size ** 2)
    discovered = 0
    for target in TARGETS:
        if np.any(np.linalg.norm(combined[:, :2] - target, axis=1) <= 1.0):
            discovered += 1
    return {
        "grid_paths": best_paths,
        "best_score": float(best_score),
        "coverage": float(coverage),
        "discovered_targets": int(discovered),
        "history": history,
        "initial_probability": original_probability,
    }


def _xlsx_column(index):
    value = index + 1
    result = ""
    while value:
        value, remainder = divmod(value - 1, 26)
        result = chr(65 + remainder) + result
    return result


def _write_xlsx(path, rows):
    """Write a small standards-compliant XLSX without optional dependencies."""
    sheet_rows = []
    for row_index, row in enumerate(rows, 1):
        cells = []
        for column_index, value in enumerate(row):
            reference = "%s%d" % (_xlsx_column(column_index), row_index)
            if isinstance(value, str):
                cells.append('<c r="%s" t="inlineStr"><is><t>%s</t></is></c>' %
                             (reference, escape(value)))
            else:
                cells.append('<c r="%s"><v>%s</v></c>' % (reference, value))
        sheet_rows.append('<row r="%d">%s</row>' % (row_index, "".join(cells)))
    files = {
        "[Content_Types].xml": '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
            '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
            '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
            '<Default Extension="xml" ContentType="application/xml"/>'
            '<Override PartName="/xl/workbook.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml"/>'
            '<Override PartName="/xl/worksheets/sheet1.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/>'
            '</Types>',
        "_rels/.rels": '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
            '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
            '<Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" Target="xl/workbook.xml"/>'
            '</Relationships>',
        "xl/workbook.xml": '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
            '<workbook xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main" '
            'xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships">'
            '<sheets><sheet name="waypoints" sheetId="1" r:id="rId1"/></sheets></workbook>',
        "xl/_rels/workbook.xml.rels": '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
            '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
            '<Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet" Target="worksheets/sheet1.xml"/>'
            '</Relationships>',
        "xl/worksheets/sheet1.xml": '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
            '<worksheet xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main"><sheetData>%s</sheetData></worksheet>'
            % "".join(sheet_rows),
    }
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as archive:
        for name, content in files.items():
            archive.writestr(name, content.encode("utf-8"))


def export_result(result, config):
    config.validate()
    output_dir = config.output_dir or os.path.join(os.getcwd(), "output")
    os.makedirs(output_dir, exist_ok=True)
    paths = []
    xlsx_rows = [["uav_id", "sequence", "x_m", "y_m", "z_m"]]
    for uav_id, grid_path in enumerate(result["grid_paths"]):
        grid_xy = _unique_rows(np.asarray(grid_path)[:, :2])
        world_xy = ((grid_xy.astype(float) - 1.0) * config.meters_per_cell
                    + np.asarray(config.map_origin_m, dtype=float))
        world_xy[0] = SPAWN_OFFSETS[uav_id] * config.spawn_spacing_m
        waypoints = [
            [float(point[0]), float(point[1]), float(config.flight_altitude_m)]
            for point in world_xy
        ]
        paths.append({"uav_id": uav_id, "frame_id": config.frame_id,
                      "waypoints": waypoints})
        for sequence, point in enumerate(waypoints):
            xlsx_rows.append([uav_id, sequence, point[0], point[1], point[2]])
    payload = {
        "planner": "python_aco_port",
        "map_name": config.map_name,
        "area_size_m": 40 * config.meters_per_cell,
        "meters_per_cell": config.meters_per_cell,
        "map_origin_m": list(config.map_origin_m),
        "uav_count": config.uav_count,
        "spawn_spacing_m": config.spawn_spacing_m,
        "parameters": asdict(config),
        "metrics": {
            "best_score": result["best_score"],
            "coverage": result["coverage"],
            "discovered_targets": result["discovered_targets"],
        },
        "paths": paths,
    }
    json_path = os.path.join(output_dir, "aco_paths_python.json")
    xlsx_path = os.path.join(output_dir, "aco_paths_python.xlsx")
    with open(json_path, "w", encoding="utf-8") as stream:
        json.dump(payload, stream, ensure_ascii=False, indent=2)
    _write_xlsx(xlsx_path, xlsx_rows)
    return payload, json_path, xlsx_path


def publish_payload(payload, config):
    wire = (json.dumps(payload, ensure_ascii=False, separators=(",", ":")) + "\n").encode("utf-8")
    with socket.create_connection(
        (config.dispatcher_host, config.dispatcher_port), config.tcp_timeout_s
    ) as connection:
        connection.sendall(wire)
        reply = connection.makefile("rb").readline()
    if not reply:
        raise RuntimeError("dispatcher returned no ACK")
    decoded = json.loads(reply.decode("utf-8"))
    if not decoded.get("ok"):
        raise RuntimeError(decoded.get("error", "dispatcher rejected task"))
    return decoded
