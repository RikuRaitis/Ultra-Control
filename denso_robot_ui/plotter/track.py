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


MAX_ARC_SWEEP_DEG = 180.0  # Longer arcs are split; one Move C stays well defined.
MIN_ARC_RADIUS_MM = 0.5    # Tighter curves stay line pieces.
MIN_ARC_POINTS = 4         # An arc must follow at least this many drawing points.
MIN_ARC_SAGITTA_MM = 0.02  # Flatter arcs are nearly straight; Move C through them is ill-defined.


def _circle(a, b, c):
    """Centre, radius and unit normal of the circle through three 3D points (None if collinear).
    The normal points so that a -> b -> c runs counter-clockwise around it."""
    ab, ac = b - a, c - a
    normal = np.cross(ab, ac)
    area = float(normal @ normal)
    if area < 1e-18:
        return None
    center = a + (np.cross(normal, ab) * float(ac @ ac) + np.cross(ac, normal) * float(ab @ ab)) / (2 * area)
    return center, float(np.linalg.norm(a - center)), normal / math.sqrt(area)


def _arc_angles(points, center, normal, start):
    """Angles (radians, 0..2π) of points around `center`, measured from `start`."""
    u = (start - center) / np.linalg.norm(start - center)
    v = np.cross(normal, u)
    offset = points - center
    return np.mod(np.arctan2(offset @ v, offset @ u), 2 * math.pi)


def arc_point(start, via, end, fraction):
    """Point at `fraction` (0..1) of the way along the circular arc start -> via -> end."""
    center, radius, normal = _circle(start, via, end)
    sweep = float(_arc_angles(end[None], center, normal, start)[0])
    u = (start - center) / radius
    angle = sweep * fraction
    return center + radius * (math.cos(angle) * u + math.sin(angle) * np.cross(normal, u))


def arc_tangents(start, via, end):
    """Unit directions of travel at the start and at the end of the arc start -> via -> end."""
    center, _, normal = _circle(start, via, end)
    tangents = [np.cross(normal, p - center) for p in (start, end)]
    return [t / np.linalg.norm(t) for t in tangents]


def _fit_arc(points, i, j, tolerance):
    """Arc (via point at mid sweep, sagitta in mm) through points i..j within tolerance, or None."""
    if j - i < MIN_ARC_POINTS - 1:
        return None
    a, c = points[i], points[j]
    circle = _circle(a, points[(i + j) // 2], c)
    if circle is None:
        return None
    center, radius, normal = circle
    if radius < MIN_ARC_RADIUS_MM:
        return None
    inner = points[i + 1:j]
    offset = inner - center
    height = offset @ normal
    in_plane = np.linalg.norm(offset - np.outer(height, normal), axis=1)
    if np.any(np.hypot(height, in_plane - radius) > tolerance):
        return None
    sweep = float(_arc_angles(c[None], center, normal, a)[0])
    if sweep > math.radians(MAX_ARC_SWEEP_DEG):
        return None
    # The drawing must run along the arc in one direction, not back and forth.
    angles = np.concatenate(([0.0], _arc_angles(inner, center, normal, a), [sweep]))
    steps = np.diff(angles)
    if np.any(steps < -tolerance / radius):
        return None
    # Between two drawing points the drawing is straight; the arc bulges from that piece
    # by its sagitta. Sparse points (a long straight side) must not hide a bulge.
    if np.any(radius * (1 - np.cos(np.clip(steps, 0.0, math.pi) / 2)) > tolerance):
        return None
    u = (a - center) / radius
    half = sweep / 2
    via = center + radius * (math.cos(half) * u + math.sin(half) * np.cross(normal, u))
    return via, radius * (1 - math.cos(half))


def _fits_line(points, i, j, tolerance):
    a, b = points[i], points[j]
    inner = points[i + 1:j]
    if not len(inner):
        return True
    chord = b - a
    length = float(np.linalg.norm(chord))
    if length < 1e-12:
        return bool(np.all(np.linalg.norm(inner - a, axis=1) <= tolerance))
    along = np.clip((inner - a) @ chord / length, 0.0, length)
    return bool(np.all(np.linalg.norm(inner - a - np.outer(along, chord / length), axis=1) <= tolerance))


def _furthest(fits, first, last):
    """Largest j in first..last with fits(j), assuming fits holds up to some j and then fails.
    None when fits(first) fails. Doubling steps, then bisection."""
    if first > last or not fits(first):
        return None
    good, step = first, 1
    while good < last:
        probe = min(good + step, last)
        if not fits(probe):
            bad = probe
            while bad - good > 1:
                middle = (good + bad) // 2
                if fits(middle):
                    good = middle
                else:
                    bad = middle
            return good
        good, step = probe, step * 2
    return good


def fit_segments(points, tolerance=SIMPLIFY_MM, arcs=True):
    """Lines and circular arcs through a stroke, every drawing point within `tolerance` mm.

    Returns [(end, via)]: via is None for a line, else the arc's point at mid sweep. Greedy
    from the start: each segment reaches as far along the stroke as a line or an arc can,
    preferring a line when it reaches as far. Without `arcs`, the stroke is only
    simplified to lines (Douglas-Peucker), as before arcs existed.
    """
    points = np.asarray(points, dtype=float)
    if not arcs:
        return [(p, None) for p in simplify(points, tolerance)[1:]]
    keep = np.ones(len(points), dtype=bool)
    keep[1:] = np.linalg.norm(np.diff(points, axis=0), axis=1) > 1e-9
    points = points[keep]
    last = len(points) - 1
    segments, i = [], 0
    while i < last:
        line_end = _furthest(lambda j: _fits_line(points, i, j, tolerance), i + 1, last)
        arc_end = _furthest(lambda j: _fit_arc(points, i, j, tolerance) is not None,
                            i + MIN_ARC_POINTS - 1, last)
        arc = _fit_arc(points, i, arc_end, tolerance) if arc_end is not None and arc_end > line_end else None
        if arc is not None and arc[1] >= MIN_ARC_SAGITTA_MM:
            segments.append((points[arc_end], arc[0]))
            i = arc_end
        else:
            segments.append((points[line_end], None))
            i = line_end
    return segments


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
    # (M,) For a key waypoint reached by an arc (Move C): index of the arc's via waypoint
    # (at mid sweep); -1 for straight moves and non-key waypoints.
    via: np.ndarray = None

    @property
    def draw_length_mm(self):
        steps = np.linalg.norm(np.diff(self.points, axis=0), axis=1)
        return float(steps[self.down[1:]].sum())

    @property
    def travel_length_mm(self):
        steps = np.linalg.norm(np.diff(self.points, axis=0), axis=1)
        return float(steps[~self.down[1:]].sum())


def build_track(strokes3d, normal, start_lift_mm, travel_lift_mm,
                draw_step=DRAW_STEP_MM, travel_step=TRAVEL_STEP_MM, tolerance=SIMPLIFY_MM, arcs=False):
    """Pen track: approach from `start_lift_mm` above the first point, draw each stroke,
    lift `travel_lift_mm` between strokes and retreat `start_lift_mm` at the end.

    Each stroke becomes straight pieces within `tolerance` mm, or with `arcs` lines and
    circular arcs (see fit_segments). Every piece ends at a key waypoint (a robot move
    target); an arc also marks its via waypoint at mid sweep. The waypoints between keys
    are for checking reachability and self-collision and for the simulation.
    """
    normal = np.asarray(normal, dtype=float) / np.linalg.norm(normal)
    ordered = order_strokes([np.asarray(s, dtype=float) for s in strokes3d])
    points = [ordered[0][0] + normal * start_lift_mm]
    down, key, number, via = [False], [True], [1], [-1]

    def add(p, drawing, line, is_key):
        points.append(p)
        down.append(drawing)
        key.append(is_key)
        number.append(line)
        via.append(-1)

    def go(target, step, drawing, line):
        pieces = _subdivide(points[-1], target, step)
        for index, p in enumerate(pieces):
            add(p, drawing, line, index == len(pieces) - 1)

    def arc(middle, end, line):
        start = points[-1]
        center, radius, plane = _circle(start, middle, end)
        sweep = float(_arc_angles(end[None], center, plane, start)[0])
        count = max(2, math.ceil(radius * sweep / draw_step))
        count += count % 2  # Even, so the via point at mid sweep is a waypoint.
        for k in range(1, count + 1):
            add(end if k == count else arc_point(start, middle, end, k / count), True, line, k == count)
        via[-1] = len(points) - 1 - count // 2

    for index, stroke in enumerate(ordered):
        line = index + 1
        lift = start_lift_mm if index == 0 else travel_lift_mm
        if index:
            go(stroke[0] + normal * lift, travel_step, False, line)
        go(stroke[0], travel_step, False, line)
        for end, middle in fit_segments(stroke, tolerance, arcs):
            if middle is None:
                go(end, draw_step, True, line)
            else:
                arc(middle, end, line)
        last = index == len(ordered) - 1
        go(stroke[-1] + normal * (start_lift_mm if last else travel_lift_mm), travel_step, False, line)
    return Track(np.array(points), np.array(down), len(ordered), np.array(key), np.array(number),
                 np.array(via))


@dataclass
class TrackSolution:
    joints: np.ndarray  # (M, 6) degrees; NaN rows where no solution.
    ok: np.ndarray      # (M,) bool: solved and checked.
    failed: np.ndarray  # (M,) bool: checked and not reachable (unchecked rows are neither).
    problems: list      # Human-readable issues (first few).
    collision_checked: bool = False  # The whole track passed the self-collision check.

    @property
    def reachable(self):
        return bool(self.ok.all())


COLLISION_STEP_DEG = 1.0  # Joint interpolation step between waypoints, as the live guard uses.


def check_track_collisions(checker, track, solution, cancelled=lambda: False, progress=lambda percent: None):
    """Self-collision check of a solved track, once, instead of before every move.

    Every waypoint and the joint interpolation between consecutive waypoints (at most
    COLLISION_STEP_DEG apart) are checked. Waypoints are dense and solved at one tool
    orientation, so this follows the linear moves closely; like the live guard it is a
    model estimate, not the controller's exact trajectory. Problem waypoints are marked
    failed. Returns False when cancelled.
    """
    joints = solution.joints
    count = len(joints)
    last_percent = -1
    reported = set()
    for index in range(count):
        if cancelled():
            return False
        start = joints[max(index - 1, 0)]
        end = joints[index]
        steps = max(1, int(np.ceil(np.abs(end - start).max() / COLLISION_STEP_DEG))) if index else 1
        for step in range(1, steps + 1):
            pairs = checker.collisions(start + (end - start) * step / steps)
            if pairs:
                solution.failed[index] = True
                solution.ok[index] = False
                line = int(track.stroke[index]) if track.stroke is not None else 0
                key = (line, pairs)
                if key not in reported and len(solution.problems) < 5:
                    reported.add(key)
                    where = f"line {line}" if line else f"waypoint {index + 1}"
                    solution.problems.append(
                        f"self-collision guard: {', '.join(f'{a} / {b}' for a, b in pairs)} overlap on {where} "
                        f"(J5 {end[4]:.0f}°); move or turn the drawing, or switch the guard off")
                break
        percent = (index + 1) * 100 // count
        if percent != last_percent:
            progress(percent)
            last_percent = percent
    solution.collision_checked = solution.reachable
    return True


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
        if track.via is not None and track.via[b] >= 0:
            # Move C: the controller moves the flange on the circle through the three
            # solved flange positions. The tool keeps one orientation, so the pen tip
            # follows the same circle shifted by the tool offset: no deviation to check.
            continue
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
    path: str         # "joint", "linear" or "arc" (Move C through `via`).
    label: str        # Shown in the run status.
    point_index: int  # Track waypoint this move ends at.
    blend: bool = False  # Continuous motion: pass through the end point into the next move.
    via: list = None  # Arc: joint position at the arc's mid sweep, degrees.
    via_index: int = -1  # Arc: track waypoint of the via point.


def _directions(track, start, move):
    """Directions of travel at the start and end of `move`, which begins at waypoint `start`."""
    a, b = track.points[start], track.points[move.point_index]
    if move.via_index >= 0:
        return arc_tangents(a, track.points[move.via_index], b)
    return b - a, b - a


def _mark_blends(track, moves, max_corner_deg):
    for previous, move, following in zip(moves, moves[1:], moves[2:]):
        b, c = move.point_index, following.point_index
        if not (track.down[b] and track.down[c] and track.stroke[b] == track.stroke[c]):
            continue
        incoming = _directions(track, previous.point_index, move)[1]
        outgoing = _directions(track, b, following)[0]
        lengths = np.linalg.norm(incoming) * np.linalg.norm(outgoing)
        if lengths <= 0:
            continue
        corner = math.degrees(math.acos(np.clip(float(incoming @ outgoing) / lengths, -1.0, 1.0)))
        move.blend = corner <= max_corner_deg


def robot_moves(track, solution, continuous=False, max_corner_deg=MAX_BLEND_CORNER_DEG):
    """Robot moves for a solved track: a joint move to the start position above the
    first line, then linear moves between key waypoints (pen down, along the lines,
    pen up, travel and the final lift), and arc moves (Move C) where the track has arcs.
    With `continuous`, moves along a line are marked to blend into the next one at gentle
    direction changes (between arcs and lines, the tangents' angle counts)."""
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
        via = int(track.via[index]) if track.via is not None else -1
        if via >= 0:
            moves.append(RobotMove(joints.tolist(), "arc", label, int(index),
                                   via=solution.joints[via].tolist(), via_index=via))
        else:
            moves.append(RobotMove(joints.tolist(), "linear", label, int(index)))
    if continuous:
        _mark_blends(track, moves, max_corner_deg)
    return moves
