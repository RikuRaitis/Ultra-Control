"""Place a drawing in robot space and build a pen track with lifts and joint targets."""
from __future__ import annotations

from dataclasses import dataclass, asdict
import math

import numpy as np
from scipy.spatial.transform import Rotation

DRAW_STEP_MM = 2.0     # Waypoint spacing along drawn lines.
TRAVEL_STEP_MM = 10.0  # Waypoint spacing for pen-up moves.
MAX_JOINT_STEP_DEG = 15.0  # A larger change between neighbouring waypoints is a configuration jump.
MAX_FAILURES = 20  # Unreachable waypoints are slow to solve; stop checking after this many.
SIMPLIFY_MM = 0.2  # Lines may deviate this much from the drawing to save robot moves.
# Linear moves are straight for the J6 flange; if the tool turns during a move the pen
# tip leaves the straight line. Larger deviations are reported as problems.
MAX_PEN_DEVIATION_MM = 0.3
MIN_MOVE_DEG = 0.02  # Robot moves smaller than this on every joint are left out.
# Continuous motion blends into the next move only along a line, at direction changes
# up to this angle; sharper corners, pen down/up and travel still stop exactly.
MAX_BLEND_CORNER_DEG = 40.0
POSE_TOLERANCE_M = 0.00002  # Pen tip within 0.02 mm of each waypoint.
POSE_TOLERANCE_DEG = 0.05   # Tool orientation within this of the track's fixed orientation.
POSE_ITERATIONS = 100  # Near singular poses converge slowly; reachable ones stop early.


@dataclass
class Placement:
    """Drawing centre in robot coordinates (mm), XYZ rotation (degrees) and scale (1 = 100%)."""
    x: float = 300.0
    y: float = 0.0
    z: float = 50.0
    rx: float = 0.0
    ry: float = 0.0
    rz: float = 0.0
    scale: float = 1.0

    def rotation(self):
        return Rotation.from_euler("xyz", [self.rx, self.ry, self.rz], degrees=True).as_matrix()

    def normal(self):
        """Unit normal of the drawing plane; the pen lifts along it."""
        return self.rotation()[:, 2]

    def as_dict(self):
        return asdict(self)


def place(strokes, center, placement):
    """Drawing strokes (mm, 2D) to robot coordinates (mm, 3D), centred on the placement."""
    rotation = placement.rotation()
    origin = np.array([placement.x, placement.y, placement.z])
    result = []
    for stroke in strokes:
        local = np.column_stack(((np.asarray(stroke) - center) * placement.scale, np.zeros(len(stroke))))
        result.append(local @ rotation.T + origin)
    return result


def outline(size, placement):
    """Closed rectangle (5, 3) around the placed drawing."""
    w, h = np.asarray(size) * placement.scale / 2.0
    corners = np.array([[-w, -h, 0], [w, -h, 0], [w, h, 0], [-w, h, 0], [-w, -h, 0]])
    return corners @ placement.rotation().T + np.array([placement.x, placement.y, placement.z])


def order_strokes(strokes, start=None):
    """Greedy nearest-neighbour order (strokes may be reversed) to shorten pen-up travel."""
    remaining = list(range(len(strokes)))
    starts = np.array([s[0] for s in strokes])
    ends = np.array([s[-1] for s in strokes])
    position = starts[0] if start is None else np.asarray(start, dtype=float)
    ordered = []
    while remaining:
        index = np.array(remaining)
        to_start = np.linalg.norm(starts[index] - position, axis=1)
        to_end = np.linalg.norm(ends[index] - position, axis=1)
        best = int(np.argmin(np.minimum(to_start, to_end)))
        stroke = strokes[remaining.pop(best)]
        if to_end[best] < to_start[best]:
            stroke = stroke[::-1]
        ordered.append(stroke)
        position = stroke[-1]
    return ordered


def simplify(points, tolerance=SIMPLIFY_MM):
    """Douglas-Peucker: drop points closer than `tolerance` (mm) to the simplified line."""
    points = np.asarray(points, dtype=float)
    if len(points) < 3 or tolerance <= 0:
        return points
    keep = np.zeros(len(points), dtype=bool)
    keep[[0, -1]] = True
    stack = [(0, len(points) - 1)]
    while stack:
        first, last = stack.pop()
        if last - first < 2:
            continue
        a, b = points[first], points[last]
        inner = points[first + 1:last]
        chord = b - a
        length = np.linalg.norm(chord)
        if length < 1e-12:
            distances = np.linalg.norm(inner - a, axis=1)
        else:
            distances = np.linalg.norm(np.cross(inner - a, chord / length), axis=1)
        index = int(np.argmax(distances))
        if distances[index] > tolerance:
            middle = first + 1 + index
            keep[middle] = True
            stack += [(first, middle), (middle, last)]
    return points[keep]


def _subdivide(a, b, step):
    count = max(1, math.ceil(np.linalg.norm(b - a) / step))
    return a + (b - a) * np.linspace(0.0, 1.0, count + 1)[1:, None]


@dataclass
class Track:
    points: np.ndarray  # (M, 3) pen-tip positions, mm.
    down: np.ndarray    # (M,) True when the segment ending at this point draws.
    stroke_count: int
    key: np.ndarray = None     # (M,) True for robot move targets (corners and lift points).
    stroke: np.ndarray = None  # (M,) 1-based line number each waypoint belongs to.

    @property
    def draw_length_mm(self):
        steps = np.linalg.norm(np.diff(self.points, axis=0), axis=1)
        return float(steps[self.down[1:]].sum())

    @property
    def travel_length_mm(self):
        steps = np.linalg.norm(np.diff(self.points, axis=0), axis=1)
        return float(steps[~self.down[1:]].sum())


def build_track(strokes3d, normal, start_lift_mm, travel_lift_mm,
                draw_step=DRAW_STEP_MM, travel_step=TRAVEL_STEP_MM, tolerance=SIMPLIFY_MM):
    """Pen track: approach from `start_lift_mm` above the first point, draw each stroke,
    lift `travel_lift_mm` between strokes and retreat `start_lift_mm` at the end.

    Strokes are simplified to `tolerance` mm first. Every straight piece ends at a key
    waypoint (a robot move target); the waypoints between keys are only for checking
    reachability and for the simulation.
    """
    normal = np.asarray(normal, dtype=float) / np.linalg.norm(normal)
    strokes = order_strokes([simplify(s, tolerance) for s in strokes3d])
    points = [strokes[0][0] + normal * start_lift_mm]
    down, key, number = [False], [True], [1]

    def go(target, step, drawing, line):
        pieces = _subdivide(points[-1], target, step)
        for index, p in enumerate(pieces):
            points.append(p)
            down.append(drawing)
            key.append(index == len(pieces) - 1)
            number.append(line)

    for index, stroke in enumerate(strokes):
        line = index + 1
        lift = start_lift_mm if index == 0 else travel_lift_mm
        if index:
            go(stroke[0] + normal * lift, travel_step, False, line)
        go(stroke[0], travel_step, False, line)
        for p in stroke[1:]:
            go(p, draw_step, True, line)
        last = index == len(strokes) - 1
        go(stroke[-1] + normal * (start_lift_mm if last else travel_lift_mm), travel_step, False, line)
    return Track(np.array(points), np.array(down), len(strokes), np.array(key), np.array(number))


@dataclass
class TrackSolution:
    joints: np.ndarray  # (M, 6) degrees; NaN rows where no solution.
    ok: np.ndarray      # (M,) bool: solved and checked.
    failed: np.ndarray  # (M,) bool: checked and not reachable (unchecked rows are neither).
    problems: list      # Human-readable issues (first few).

    @property
    def reachable(self):
        return bool(self.ok.all())


def _align_axis(rotation, axis, direction):
    """`rotation` turned the least amount so its column `axis` points along `direction`."""
    current = rotation[:, axis] / np.linalg.norm(rotation[:, axis])
    direction = np.asarray(direction, dtype=float) / np.linalg.norm(direction)
    cross = np.cross(current, direction)
    angle = math.atan2(np.linalg.norm(cross), float(current @ direction))
    if np.linalg.norm(cross) < 1e-12:
        return rotation
    return Rotation.from_rotvec(cross / np.linalg.norm(cross) * angle).as_matrix() @ rotation


def solve_track(model, track, seed_deg, tool_offset_m, pen_axis, pen_direction, joint_limits,
                cancelled=lambda: False, progress=lambda percent: None):
    """Joint targets for every waypoint, each seeded from the previous solution.

    The tool keeps one orientation for the whole track: the first waypoint is solved
    with the pen axis along `pen_direction` (seeded from `seed_deg`), and every
    waypoint is then solved to that exact flange orientation. The J6 flange then moves
    parallel to the pen tip, so the controller's linear moves keep the pen on the line.
    Each linear move between key waypoints is still checked: the pen tip must stay
    within MAX_PEN_DEVIATION_MM of the straight line.
    """
    count = len(track.points)
    joints = np.full((count, 6), np.nan)
    ok = np.zeros(count, dtype=bool)
    failed = np.zeros(count, dtype=bool)
    problems = []
    names = [f"joint{i}" for i in range(1, 7)]
    offset = np.zeros(3) if tool_offset_m is None else np.asarray(tool_offset_m, dtype=float)
    seed = np.asarray(seed_deg[:6], dtype=float)
    limits = [joint_limits[f"J{i}"] for i in range(1, 7)]
    rotation = None
    previous = None
    last_percent = -1
    for index, point in enumerate(track.points):
        if cancelled():
            return None
        problem = None
        if rotation is None:
            first = model.solve_tcp_ik(point / 1000.0, dict(zip(names, seed)), down_axis=pen_axis,
                                       tool_offset=offset, down_vector=pen_direction)
            if first.converged:
                start = np.array([first.joint_deg[n] for n in names])
                flange = model.tcp_pose(dict(zip(names, start)))[:3, :3]
                rotation = _align_axis(flange, pen_axis, pen_direction)
                seed = start
            else:
                problem = (f"waypoint {index + 1} at {np.round(point, 1).tolist()} mm is not reachable "
                           f"({first.position_error * 1000:.1f} mm, {first.orientation_error_deg:.1f}° off)")
        if problem is None:
            values, position_error, rotation_error = model.solve_flange_pose(
                seed, point / 1000.0 - rotation @ offset, rotation, POSE_ITERATIONS)
            if position_error > POSE_TOLERANCE_M or rotation_error > POSE_TOLERANCE_DEG:
                problem = (f"waypoint {index + 1} at {np.round(point, 1).tolist()} mm is not reachable "
                           f"with the pen at the same angle ({position_error * 1000:.1f} mm, "
                           f"{rotation_error:.1f}° off)")
            else:
                outside = [i for i, (v, (low, high)) in enumerate(zip(values, limits)) if not low <= v <= high]
                if outside:
                    problem = (f"waypoint {index + 1} needs J{outside[0] + 1} = {values[outside[0]]:.1f}° "
                               "outside limits")
                elif previous is not None and np.abs(values - previous).max() > MAX_JOINT_STEP_DEG:
                    problem = (f"arm configuration changes at waypoint {index + 1} "
                               f"(J{int(np.argmax(np.abs(values - previous))) + 1} jumps "
                               f"{np.abs(values - previous).max():.0f}°)")
        if problem is None:
            joints[index], ok[index] = values, True
            seed = previous = values
        else:
            failed[index] = True
            if len(problems) < 5:
                problems.append(problem)
            if failed.sum() >= MAX_FAILURES and index + 1 < count:
                problems.append(f"checking stopped after {MAX_FAILURES} problem waypoints "
                                f"({count - index - 1} not checked)")
                break
        percent = (index + 1) * 100 // count
        if percent != last_percent:
            progress(percent)
            last_percent = percent
    if ok.all() and track.key is not None:
        _check_linear_moves(model, track, joints, tool_offset_m, ok, failed, problems)
    return TrackSolution(joints, ok, failed, problems)


def _check_linear_moves(model, track, joints, tool_offset_m, ok, failed, problems):
    from ..ui.point_paths import tool_path_mm

    keys = np.flatnonzero(track.key)
    for a, b in zip(keys, keys[1:]):
        path = tool_path_mm(model, joints[a], joints[b], tool_offset_m, "linear")
        start, end = track.points[a], track.points[b]
        chord = end - start
        length = np.linalg.norm(chord)
        offset = path - start
        if length < 1e-9:
            deviation = np.linalg.norm(offset, axis=1).max()
        else:
            along = np.clip(offset @ chord / length, 0.0, length)
            deviation = np.linalg.norm(offset - np.outer(along, chord / length), axis=1).max()
        if deviation > MAX_PEN_DEVIATION_MM:
            ok[b], failed[b] = False, True
            if len(problems) < 5:
                problems.append(f"the pen leaves the straight line by {deviation:.1f} mm before waypoint "
                                f"{b + 1} (the tool turns during the linear move)")


@dataclass
class RobotMove:
    joints: list      # Joint target, degrees.
    path: str         # "joint" or "linear".
    label: str        # Shown in the run status.
    point_index: int  # Track waypoint this move ends at.
    blend: bool = False  # Continuous motion: pass through the end point into the next move.


def _mark_blends(track, moves, max_corner_deg):
    for previous, move, following in zip(moves, moves[1:], moves[2:]):
        a, b, c = previous.point_index, move.point_index, following.point_index
        if not (track.down[b] and track.down[c] and track.stroke[b] == track.stroke[c]):
            continue
        incoming, outgoing = track.points[b] - track.points[a], track.points[c] - track.points[b]
        lengths = np.linalg.norm(incoming) * np.linalg.norm(outgoing)
        if lengths <= 0:
            continue
        corner = math.degrees(math.acos(np.clip(float(incoming @ outgoing) / lengths, -1.0, 1.0)))
        move.blend = corner <= max_corner_deg


def robot_moves(track, solution, continuous=False, max_corner_deg=MAX_BLEND_CORNER_DEG):
    """Robot moves for a solved track: a joint move to the start position above the
    first line, then linear moves between key waypoints (pen down, along the lines,
    pen up, travel and the final lift). With `continuous`, moves along a line are
    marked to blend into the next one at gentle direction changes."""
    keys = np.flatnonzero(track.key)
    moves = [RobotMove(solution.joints[keys[0]].tolist(), "joint", "start position", int(keys[0]))]
    last = len(track.points) - 1
    for index in keys[1:]:
        line = f"line {int(track.stroke[index])}/{track.stroke_count}"
        if track.down[index]:
            label = line
        elif index == last:
            label = "end position"
        elif track.down[index + 1]:
            label = f"pen down, {line}"
        else:
            label = f"pen up, {line}"
        joints = solution.joints[index]
        if np.abs(joints - np.asarray(moves[-1].joints)).max() < MIN_MOVE_DEG:
            continue  # The controller rejects moves to the current position.
        moves.append(RobotMove(joints.tolist(), "linear", label, int(index)))
    if continuous:
        _mark_blends(track, moves, max_corner_deg)
    return moves
