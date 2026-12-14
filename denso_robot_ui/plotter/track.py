"""Place a drawing in robot space and build a pen track with lifts and joint targets."""
from __future__ import annotations

from dataclasses import dataclass, asdict
import math

import numpy as np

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
# The pen comes down in two steps: the travel blends into a move to this height above the
# paper, where the arm stops, then it goes straight down. So it never lands moving sideways.
PEN_APPROACH_MM = 1.0
POSE_TOLERANCE_M = 0.00002  # Pen tip within 0.02 mm of each waypoint.
POSE_TOLERANCE_DEG = 0.05   # Tool orientation within this of the track's fixed orientation.
POSE_ITERATIONS = 100  # Near singular poses converge slowly; reachable ones stop early.
SCREEN_STRIDE = 8  # Quick reachability screening solves every 8th waypoint plus the move targets.
START_ITERATIONS = 200  # The first waypoint is solved from a fixed posture, further away.
# RC7 free curve (Move S): at most 200 pass points per curve; point 201 raises controller
# error 26714 "Free curve pass point overflow" (measured 2026-12-03).
MAX_SPLINE_POINTS = 200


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
        from scipy.spatial.transform import Rotation  # Imported here: scipy is slow to load.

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


def _order(starts, ends, start=None):
    """Greedy nearest-neighbour order: [(index, reversed)] to shorten pen-up travel."""
    starts, ends = np.asarray(starts, dtype=float), np.asarray(ends, dtype=float)
    remaining = list(range(len(starts)))
    position = starts[0] if start is None else np.asarray(start, dtype=float)
    ordered = []
    while remaining:
        index = np.array(remaining)
        to_start = np.linalg.norm(starts[index] - position, axis=1)
        to_end = np.linalg.norm(ends[index] - position, axis=1)
        best = int(np.argmin(np.minimum(to_start, to_end)))
        chosen = remaining.pop(best)
        flipped = bool(to_end[best] < to_start[best])
        ordered.append((chosen, flipped))
        position = starts[chosen] if flipped else ends[chosen]
    return ordered


def order_strokes(strokes, start=None):
    """Greedy nearest-neighbour order (strokes may be reversed) to shorten pen-up travel."""
    order = _order([s[0] for s in strokes], [s[-1] for s in strokes], start)
    return [strokes[i][::-1] if flipped else strokes[i] for i, flipped in order]


def place_paths(paths, center, placement):
    """Drawing paths (lists of drawing Pieces) to robot coordinates: [[(kind, (K, 3) mm)]]."""
    return [[(piece.kind, placed) for piece, placed in zip(path, place([q.points for q in path], center, placement))]
            for path in paths]


def _reverse_path(path):
    return [(kind, points[::-1]) for kind, points in reversed(path)]


def _direction(points, at_end, reach=0.05):
    """Unit direction of travel at the start or end of a sampled piece, over `reach` mm."""
    points = points[::-1] if at_end else points
    for far in points[1:]:
        if np.linalg.norm(far - points[0]) >= reach:
            break
    vector = (points[0] - far) if at_end else (far - points[0])
    length = np.linalg.norm(vector)
    return vector / length if length > 0 else vector


def _angle_deg(cosine):
    """Angle in degrees for a cosine (scalar or array); rounding noise beyond ±1 is clipped."""
    return np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0)))


def stretches(path, corner_deg):
    """Groups of consecutive pieces between the path's sharp corners: where one piece ends
    and the next starts with a turn of more than `corner_deg` (exact, from the segments)."""
    groups = [[path[0]]]
    for previous, piece in zip(path, path[1:]):
        incoming, outgoing = _direction(previous[1], True), _direction(piece[1], False)
        turn = float(_angle_deg(incoming @ outgoing))
        if turn > corner_deg:
            groups.append([piece])
        else:
            groups[-1].append(piece)
    return groups


def runs(group, arcs=True, lines=True):
    """A stretch split by segment type: every straight line and every circular arc on its
    own (exact as Move L and Move C), consecutive other curves together (one Move S).
    Without `arcs`, circular arcs count as curves (part of the free curve); without
    `lines`, straight lines do too."""
    result = []
    for kind, points in group:
        if (kind == "arc" and not arcs) or (kind == "line" and not lines):
            kind = "curve"
        if kind == "curve" and result and result[-1][0][0] == "curve":
            result[-1].append((kind, points))
        else:
            result.append([(kind, points)])
    return result


SPLINE_MAX_STEP_MM = 40.0  # Free-curve points at most this far apart...
SPLINE_TURN_DEG = 45.0     # ...and at most this much turn of the line apart, to start with;
SPLINE_TOLERANCE_MM = 0.05  # then more points only where the curve would leave the drawing by more.
SPLINE_MIN_STEP_MM = 0.05
SPLINE_GROWTH = 3.0        # Neighbouring gaps differ at most this much (no overshoot at tight bends).
# The controller takes about 10 ms per point, so fewer points keep fast plots from waiting for
# the next curve. Measured on the Suunto logo at 300% against the SVG, each Move S as the preview
# draws it (stand_in_curve): 514 pass points, max 0.048 mm, 99% 0.041 mm (2026-12-07; the earlier
# one-sided check over one spline per stretch let the preview curve leave the drawing by 0.42 mm).
_TRUTH_STEP_MM = 0.02  # Spacing of the drawing's and the curve's points compared in the check.


def curve_bounds(count):
    """Where a free curve through `count` points is split into Move S moves of at most
    MAX_SPLINE_POINTS points: indexes of the first and last point of each (shared ends)."""
    pieces = max(1, math.ceil((count - 1) / (MAX_SPLINE_POINTS - 1)))
    return np.round(np.linspace(0, count - 1, pieces + 1)).astype(int)


def stand_in_curve(points):
    """The app's stand-in for the controller's free curve through `points`: a cubic spline
    by chord length, "not-a-knot" ends, periodic when it ends where it starts.
    Returns (spline, u, kept): u is the parameter of each kept point (repeats dropped);
    None when fewer than 3 distinct points."""
    from scipy.interpolate import CubicSpline
    points = np.asarray(points, dtype=float)
    kept = np.flatnonzero(np.r_[True, np.linalg.norm(np.diff(points, axis=0), axis=1) > 1e-9])
    unique = points[kept]
    if len(unique) < 3:
        return None
    u = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(unique, axis=0), axis=1))]
    closed = np.linalg.norm(unique[-1] - unique[0]) < 1e-6 and len(unique) > 3
    if closed:
        unique = unique.copy()
        unique[-1] = unique[0]
    return CubicSpline(u, unique, axis=0, bc_type="periodic" if closed else "not-a-knot"), u, kept


def _gap_errors(points, truth, ends):
    """Two-sided distance (mm) between the stand-in curve and the drawing on every gap of
    `points`: the curve between two points against the drawing between the same two points
    (`truth[ends[k]:ends[k + 1] + 1]`), both ways, so the curve may neither leave the
    drawing nor cut a piece of it off. Each Move S piece (curve_bounds) is its own curve."""
    from scipy.spatial.distance import directed_hausdorff
    errors = np.zeros(len(points) - 1)
    bounds = curve_bounds(len(points))
    for first, last in zip(bounds, bounds[1:]):
        fitted = stand_in_curve(points[first:last + 1])
        if fitted is None or len(fitted[2]) != last - first + 1:
            errors[first:last] = np.inf  # Repeated points: no curve; the caller stops refining.
            continue
        spline, u, _ = fitted
        for k in range(last - first):
            count = max(8, math.ceil((u[k + 1] - u[k]) / _TRUTH_STEP_MM))
            curve = spline(np.linspace(u[k], u[k + 1], count + 1))
            drawing = truth[ends[first + k]:ends[first + k + 1] + 1]
            errors[first + k] = max(directed_hausdorff(curve, drawing)[0], directed_hausdorff(drawing, curve)[0])
    return errors


def _grade(keep, distance):
    """Insert points where neighbouring gaps differ more than SPLINE_GROWTH times."""
    changed = True
    while changed:
        changed = False
        gaps = np.diff(distance[keep])
        for k in range(len(gaps) - 1, -1, -1):
            neighbours = [gaps[j] for j in (k - 1, k + 1) if 0 <= j < len(gaps)]
            if neighbours and gaps[k] > SPLINE_GROWTH * min(neighbours) + 1e-9:
                a, b = keep[k], keep[k + 1]
                middle = int(np.searchsorted(distance, (distance[a] + distance[b]) / 2))
                if a < middle < b:
                    keep.insert(k + 1, middle)
                    changed = True
    return keep


def _spaced(keep, dense, min_step):
    """Drop curve points closer than `min_step` to the point before (segment ends included);
    the first and last point always stay. Two pass points a few hundredths of a millimetre
    apart are a near-zero step the robot refuses (an 0.04 mm gap stopped a plot)."""
    result = [keep[0]]
    for index in keep[1:]:
        if np.linalg.norm(dense[index] - dense[result[-1]]) >= min_step:
            result.append(index)
        elif index == keep[-1]:
            if len(result) > 1:
                result[-1] = index  # The end stays; the point just before it goes.
            else:
                result.append(index)
    return result


def curve_points(pieces, max_step=None, turn_deg=None, min_step=None, tolerance=None):
    """Points on the pieces themselves for a free curve: every piece's ends, and between
    them a point at least every `max_step` mm and every `turn_deg` of turn, with gaps
    graded so neighbours differ at most SPLINE_GROWTH times (a smooth curve through
    unevenly spaced points overshoots where long gaps meet short ones). Then, while the
    stand-in curve (stand_in_curve, also drawn in the preview, one per Move S piece when
    split at MAX_SPLINE_POINTS) and the drawing between two points are more than
    `tolerance` mm apart either way (_gap_errors), a point is added halfway between them."""
    max_step = SPLINE_MAX_STEP_MM if max_step is None else max_step
    turn_deg = SPLINE_TURN_DEG if turn_deg is None else turn_deg
    min_step = SPLINE_MIN_STEP_MM if min_step is None else min_step
    tolerance = SPLINE_TOLERANCE_MM if tolerance is None else tolerance
    dense, boundaries = [pieces[0][1][:1]], set()
    for kind, points in pieces:
        if kind == "line" or len(points) == 2:  # Straight (also a line counted as curve): candidates along it.
            points = np.vstack([points[:1], _subdivide(points[0], points[-1], min(max_step / 4, 0.5))])
        dense.append(points[1:])
        boundaries.add(sum(len(d) for d in dense) - 1)
    dense = np.vstack(dense)
    steps = np.diff(dense, axis=0)
    lengths = np.linalg.norm(steps, axis=1)
    # Turn at each step: the angle to the previous step of non-zero length (0 for the first
    # and for zero-length steps).
    moving = np.flatnonzero(lengths > 1e-12)
    directions = steps[moving] / lengths[moving][:, None]
    turn = np.zeros(len(lengths))
    turn[moving[1:]] = _angle_deg((directions[:-1] * directions[1:]).sum(1))
    keep, travelled, turned = [0], 0.0, 0.0
    for i in range(1, len(dense)):
        travelled += lengths[i - 1]
        turned += turn[i - 1]
        if (i in boundaries and travelled > 1e-9) or i == len(dense) - 1 or travelled >= max_step                 or (turned >= turn_deg and travelled >= min_step):
            keep.append(i)
            travelled = turned = 0.0
    distance = np.concatenate([[0.0], np.cumsum(lengths)])
    keep = _spaced(_grade(keep, distance), dense, min_step)
    if tolerance <= 0 or len(keep) < 3:
        return dense[keep]
    # `truth`: the drawing sampled at most _TRUTH_STEP_MM apart; ends[i] is the index of dense[i] in it.
    counts = np.maximum(1, np.ceil(lengths / _TRUTH_STEP_MM)).astype(int)
    ends = np.concatenate([[0], np.cumsum(counts)])
    segment = np.repeat(np.arange(len(counts)), counts)
    fraction = (np.arange(1, ends[-1] + 1) - ends[segment]) / counts[segment]
    truth = np.vstack([dense[:1], dense[:-1][segment] + steps[segment] * fraction[:, None]])
    while True:
        errors = _gap_errors(dense[keep], truth, ends[keep])
        if np.isinf(errors).any():
            return dense[keep]
        before = list(keep)
        for k in np.flatnonzero(errors > tolerance)[::-1]:
            a, b = keep[k], keep[k + 1]
            middle = int(np.searchsorted(distance, (distance[a] + distance[b]) / 2))
            middle = min(max(middle, a + 1), b - 1)
            if a < middle < b:
                keep.insert(k + 1, middle)
        if keep == before:
            return dense[keep]
        keep = _spaced(_grade(keep, distance), dense, min_step)
        if keep == before:  # The added points were too close to keep; nothing changed.
            return dense[keep]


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
    # (M,) True for a key waypoint reached by a free curve (Move S) through every waypoint
    # since the previous key.
    curve: np.ndarray = None

    @property
    def draw_length_mm(self):
        steps = np.linalg.norm(np.diff(self.points, axis=0), axis=1)
        return float(steps[self.down[1:]].sum())

    @property
    def travel_length_mm(self):
        steps = np.linalg.norm(np.diff(self.points, axis=0), axis=1)
        return float(steps[~self.down[1:]].sum())


CORNER_WINDOW_MM = 1.0  # A corner is a turn over at most this much of the line on each side.


def corners(stroke, corner_deg, window=CORNER_WINDOW_MM):
    """Indexes of the stroke's vertices at its sharp corners: where the line turns by
    more than `corner_deg` within `window` mm on either side (a corner drawn as a few
    short segments counts once, at its sharpest vertex; gentle curves never count)."""
    stroke = np.asarray(stroke, dtype=float)
    if len(stroke) < 3:
        return []
    steps = np.linalg.norm(np.diff(stroke, axis=0), axis=1)
    distance = np.concatenate([[0.0], np.cumsum(steps)])

    def at(s):
        k = int(np.clip(np.searchsorted(distance, s), 1, len(stroke) - 1))
        span = distance[k] - distance[k - 1]
        f = 0.0 if span <= 0 else (s - distance[k - 1]) / span
        return stroke[k - 1] + (stroke[k] - stroke[k - 1]) * f

    turns = np.zeros(len(stroke))
    for i in range(1, len(stroke) - 1):
        incoming = stroke[i] - at(max(distance[i] - window, 0.0))
        outgoing = at(min(distance[i] + window, distance[-1])) - stroke[i]
        lengths = np.linalg.norm(incoming) * np.linalg.norm(outgoing)
        if lengths > 1e-12:
            turns[i] = float(_angle_deg(float(incoming @ outgoing) / lengths))
    found = []
    for i in np.argsort(-turns):
        if turns[i] <= corner_deg:
            break
        if all(abs(distance[i] - distance[j]) > window for j in found):
            found.append(int(i))
    return sorted(found)


def build_track(strokes3d, normal, start_lift_mm, travel_lift_mm,
                draw_step=DRAW_STEP_MM, travel_step=TRAVEL_STEP_MM, tolerance=SIMPLIFY_MM, arcs=False,
                splines=False, corner_deg=MAX_BLEND_CORNER_DEG, paths3d=None, arc_moves=True,
                line_moves=True):
    """Pen track: approach from `start_lift_mm` above the first point, draw each stroke,
    lift `travel_lift_mm` between strokes and retreat `start_lift_mm` at the end.

    Each stroke becomes straight pieces within `tolerance` mm, or with `arcs` lines and
    circular arcs (see fit_segments). Every piece ends at a key waypoint (a robot move
    target); an arc also marks its via waypoint at mid sweep. The waypoints between keys
    are for checking reachability and self-collision and for the simulation.

    With `splines` (free curves, Move S), key waypoints are only at the drawing's own
    sharp corners (turns over `corner_deg`, found on the drawing before simplifying, so
    tight curves are not mistaken for corners), pen down and pen up. Each stretch between
    them is simplified within `tolerance`; if it is not straight, its key is marked in
    `curve` and the robot draws it as one free curve through its waypoints.

    With `splines` and `paths3d` (place_paths: the drawing's own segments), the track
    follows the drawing exactly instead: corners are where segments meet at more than
    `corner_deg`. Every straight line is a line (Move L) and every circular arc is drawn as
    arcs (Move C), also where they join their neighbours smoothly; consecutive other curves
    are one free curve (Move S) through points on the segments themselves (curve_points).
    Without `arc_moves`, circular arcs are part of the free curve too, and without
    `line_moves` straight lines on the paper (pen down, pen up and travel stay Move L).
    `tolerance` is not used.
    """
    normal = np.asarray(normal, dtype=float) / np.linalg.norm(normal)
    exact = splines and paths3d is not None and len(paths3d) > 0
    if exact:
        order = _order([p[0][1][0] for p in paths3d], [p[-1][1][-1] for p in paths3d])
        ordered_paths = [_reverse_path(paths3d[i]) if flipped else paths3d[i] for i, flipped in order]
        ordered = [np.vstack([points for _, points in path]) for path in ordered_paths]
    else:
        ordered = order_strokes([np.asarray(s, dtype=float) for s in strokes3d])
    points = [ordered[0][0] + normal * start_lift_mm]
    down, key, number, via, curve = [False], [True], [1], [-1], [False]

    def add(p, drawing, line, is_key):
        points.append(p)
        down.append(drawing)
        key.append(is_key)
        number.append(line)
        via.append(-1)
        curve.append(False)

    def go(target, step, drawing, line, last_key=True):
        pieces = _subdivide(points[-1], target, step)
        for index, p in enumerate(pieces):
            add(p, drawing, line, last_key and index == len(pieces) - 1)

    def arc(middle, end, line):
        start = points[-1]
        circle = _circle(start, middle, end)
        if circle is None:  # Collinear: no circle, so draw the straight line.
            go(end, draw_step, True, line)
            return
        center, radius, plane = circle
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
        if lift > PEN_APPROACH_MM + 1e-6:
            go(stroke[0] + normal * PEN_APPROACH_MM, travel_step, False, line)
        go(stroke[0], travel_step, False, line)
        if exact:
            groups = (run for stretch in stretches(ordered_paths[index], corner_deg)
                      for run in runs(stretch, arc_moves, line_moves))
            for group in groups:
                kind, piece = group[0]
                if len(group) == 1 and kind == "line":
                    go(piece[-1], draw_step, True, line)
                elif len(group) == 1 and kind == "arc":
                    steps = np.diff(piece, axis=0)
                    directions = steps / np.maximum(np.linalg.norm(steps, axis=1), 1e-12)[:, None]
                    sweep = float(_angle_deg((directions[:-1] * directions[1:]).sum(1)).sum())
                    parts = max(1, math.ceil(sweep / (MAX_ARC_SWEEP_DEG - 10)))
                    bounds = np.round(np.linspace(0, len(piece) - 1, parts + 1)).astype(int)
                    for a, b in zip(bounds, bounds[1:]):
                        arc(piece[(a + b) // 2], piece[b], line)
                else:
                    sampled = curve_points(group)
                    for q in sampled[1:]:
                        add(q, True, line, False)
                    key[-1] = curve[-1] = True
        elif splines:
            bounds = [0] + corners(stroke, corner_deg) + [len(stroke) - 1]
            for a, b in zip(bounds, bounds[1:]):
                segments = fit_segments(stroke[a:b + 1], tolerance, False)
                for number_in, (end, _) in enumerate(segments):
                    go(end, draw_step, True, line, last_key=number_in == len(segments) - 1)
                curve[-1] = len(segments) > 1
        else:
            for end, middle in fit_segments(stroke, tolerance, arcs):
                if middle is None:
                    go(end, draw_step, True, line)
                else:
                    arc(middle, end, line)
        last = index == len(ordered) - 1
        go(stroke[-1] + normal * (start_lift_mm if last else travel_lift_mm), travel_step, False, line)
    return Track(np.array(points), np.array(down), len(ordered), np.array(key), np.array(number),
                 np.array(via), np.array(curve))


LINE_END_MM = 0.05  # Skip unreachable lines: a line is matched by its ends within this distance.


def line_ends(track, lines):
    """(start, end) of the drawn part of each given line (track line numbers), mm. They
    identify the line in the drawing's line lists, whose order the track does not keep."""
    ends = []
    for line in lines:
        drawn = np.flatnonzero((track.stroke == line) & track.down)
        if len(drawn):
            ends.append((track.points[drawn[0] - 1].copy(), track.points[drawn[-1]].copy()))
    return ends


def matches_ends(first, last, ends, tolerance=LINE_END_MM):
    """True when a line from `first` to `last` (either way round) is one of `ends`."""
    first, last = np.asarray(first, float), np.asarray(last, float)
    close = lambda a, b: float(np.linalg.norm(a - np.asarray(b, float))) <= tolerance
    return any((close(first, s) and close(last, e)) or (close(first, e) and close(last, s)) for s, e in ends)


def stroke_ends(stroke):
    return stroke[0], stroke[-1]


def path_ends(path):
    """First and last point of a placed path (place_paths: [(kind, points), ...])."""
    return path[0][1][0], path[-1][1][-1]


def without_lines(items, ends, ends_of):
    """`items` (strokes or placed paths) without the lines in `ends`."""
    return [item for item in items if not matches_ends(*ends_of(item), ends)]


@dataclass
class TrackSolution:
    joints: np.ndarray  # (M, 6) degrees; NaN rows where no solution.
    ok: np.ndarray      # (M,) bool: solved and checked.
    failed: np.ndarray  # (M,) bool: checked and not reachable (unchecked rows are neither).
    problems: list      # Human-readable issues (first few).
    collision_checked: bool = False  # The whole track passed the self-collision check.
    pen_angle_deg: float | None = None  # Pen turn about its own axis (pen_orientation), if chosen.
    wrist_travel_deg: float | None = None  # Total J4 + J5 + J6 travel over the track.
    # Let the pen angle change: solved on the lines-only track (Move L only), the pen angle
    # turning by this much in all along the drawing.
    lines_only: bool = False
    pen_angle_change_deg: float | None = None
    # Waypoints that end a robot move besides track.key: where the pen turns, every waypoint
    # (a Move L that turns the tool over a long way would take the pen off the line).
    extra_keys: np.ndarray | None = None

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
                    from ..robot.collision import pairs_text
                    solution.problems.append(
                        f"self-collision guard: {pairs_text(pairs)} overlap on {where} "
                        f"(J5 {end[4]:.0f}°); move or turn the drawing, or switch the guard off")
                break
        percent = (index + 1) * 100 // count
        if percent != last_percent:
            progress(percent)
            last_percent = percent
    solution.collision_checked = solution.reachable
    return True


PEN_TURN_ITERATIONS = 100  # Solving with the pen angle free (Let the pen angle change).


def _solve_pen_axis(model, seed_deg, tip_m, offset, pen_axis, pen_direction, iterations=PEN_TURN_ITERATIONS):
    """Joints that put the pen tip at `tip_m` with tool axis `pen_axis` along `pen_direction`,
    the pen angle about that axis free: damped least squares from `seed_deg`, so the angle
    turns as little as it must. Returns (joints, position error m, pen axis error degrees)."""
    q = np.asarray(seed_deg, dtype=float)[:6].copy()
    direction = np.asarray(pen_direction, dtype=float)
    direction = direction / np.linalg.norm(direction)
    steps = np.eye(6) * 1e-3

    def residuals(rows):
        poses = model.kinematics.forward(np.radians(rows))
        tips = poses[:, :3, 3] + poses[:, :3, :3] @ offset
        return np.concatenate((tip_m - tips, np.cross(poses[:, :3, pen_axis], direction)), axis=1)

    for _ in range(iterations):
        rows = residuals(np.vstack((q, q + steps)))
        error = rows[0]
        if np.linalg.norm(error[:3]) < POSE_TOLERANCE_M / 2 and np.linalg.norm(error[3:]) < math.radians(
                POSE_TOLERANCE_DEG) / 2:
            break
        jacobian = ((rows[1:] - error) / -1e-3).T
        q += jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + 1e-6 * np.eye(6), error)
    pose = model.kinematics.forward(np.radians(q)[None, :])[0]
    position_error = float(np.linalg.norm(tip_m - pose[:3, 3] - pose[:3, :3] @ offset))
    axis_error = math.degrees(math.acos(float(np.clip(pose[:3, pen_axis] @ direction, -1.0, 1.0))))
    return q, position_error, axis_error


def pen_angle_deg(rotation, pen_axis, pen_direction):
    """The pen angle (see pen_orientation) of flange rotation `rotation`, 0-360°."""
    zero = pen_orientation(pen_axis, pen_direction, 0.0)
    down = zero[:, pen_axis]
    reference, side = zero[:, (pen_axis + 1) % 3], zero[:, (pen_axis + 2) % 3]
    turned = rotation[:, (pen_axis + 1) % 3]
    turned = turned - down * (turned @ down)
    return math.degrees(math.atan2(turned @ side, turned @ reference)) % 360.0


PEN_TURN_SHOWN_DEG = 0.05  # A smaller change of the pen angle between waypoints is not shown.


def pen_turn_indices(model, joints, pen_axis, pen_direction, min_deg=PEN_TURN_SHOWN_DEG):
    """Waypoints whose pen angle differs from the waypoint before by more than `min_deg`."""
    rows = np.asarray(joints, dtype=float)
    if len(rows) < 2 or np.isnan(rows).any():
        return np.zeros(0, dtype=int)
    poses = model.kinematics.forward(np.radians(rows))
    angles = np.unwrap(np.radians([pen_angle_deg(pose[:3, :3], pen_axis, pen_direction) for pose in poses]))
    return np.flatnonzero(np.abs(np.degrees(np.diff(angles))) > min_deg) + 1


def pen_angle_change_deg(model, joints, pen_axis, pen_direction):
    """Largest minus smallest pen angle along the solved rows (unwrapped)."""
    rows = joints[~np.isnan(joints).any(axis=1)]
    if not len(rows):
        return 0.0
    poses = model.kinematics.forward(np.radians(rows))
    angles = np.unwrap(np.radians([pen_angle_deg(pose[:3, :3], pen_axis, pen_direction) for pose in poses]))
    return float(np.degrees(angles.max() - angles.min()))


def solve_track(model, track, seed_deg, tool_offset_m, pen_axis, pen_direction, joint_limits,
                cancelled=lambda: False, progress=lambda percent: None, orientation=None, screen=False,
                fail_fast=False, watch=None, turn_pen=False):
    """Joint targets for every waypoint, each seeded from the previous solution.

    The tool keeps one orientation for the whole track: `orientation`, a flange rotation
    (see pen_orientation; required). The first waypoint is solved from `seed_deg` and every
    waypoint is then solved to that exact flange orientation. The J6 flange then moves
    parallel to the pen tip, so the controller's linear moves keep the pen on the line.
    Each linear move between key waypoints is still checked: the pen tip must stay
    within MAX_PEN_DEVIATION_MM of the straight line.

    `screen`: a quick reachability check of the move targets (key and via waypoints) only,
    without the joint-jump and straight-line checks; the result is not a usable solution.
    `fail_fast`: stop at the first problem waypoint (screening always does).
    `watch(index, joints, problem)`: called for every waypoint solved (joints) or failed
    (joints None, problem text), to show the search in the 3D view.
    `turn_pen` (Let the pen angle change): a waypoint the pen cannot reach at the angle of
    the one before is solved with the pen angle free (it turns as little as it must), and
    the next waypoints keep the new angle. Only for a lines-only track: Move C and Move S
    keep the pen on the line only at one orientation.
    """
    count = len(track.points)
    if screen and track.key is not None:
        wanted = track.key.copy()
        wanted[::SCREEN_STRIDE] = True  # Nearby seeds keep each solve short.
        if track.via is not None:
            wanted[track.via[track.via >= 0]] = True
    else:
        wanted = np.ones(count, dtype=bool)
    joints = np.full((count, 6), np.nan)
    ok = np.zeros(count, dtype=bool)
    failed = np.zeros(count, dtype=bool)
    problems = []
    offset = np.zeros(3) if tool_offset_m is None else np.asarray(tool_offset_m, dtype=float)
    seed = np.asarray(seed_deg[:6], dtype=float)
    limits = [joint_limits[f"J{i}"] for i in range(1, 7)]
    rotation = None if orientation is None else np.asarray(orientation, dtype=float)
    if rotation is None:
        raise ValueError("solve_track needs the tool orientation (see pen_orientation)")
    first_done = False
    previous = None
    last_percent = -1
    turned_at = []  # turn_pen: waypoints where the pen angle changed.
    for index, point in enumerate(track.points):
        if cancelled():
            return None
        if not wanted[index]:
            ok[index] = True  # Screening: only the move targets are solved.
            continue
        problem = None
        if not first_done:
            first_done = True
            start, _, _ = model.solve_flange_pose(seed, point / 1000.0 - rotation @ offset, rotation,
                                                  START_ITERATIONS)
            seed = _wrap_wrist(start)  # Checked below like every waypoint.
        if problem is None:
            values, position_error, rotation_error = model.solve_flange_pose(
                seed, point / 1000.0 - rotation @ offset, rotation, POSE_ITERATIONS)
            problem = _waypoint_problem(index, point, values, position_error, rotation_error, limits,
                                        None if screen else previous, "with the pen at the same angle")
            if problem is not None and turn_pen and index > 0:
                turned = _turn_pen(model, seed, point, offset, rotation, pen_axis, pen_direction, limits,
                                   None if screen else previous, index)
                if turned is not None:
                    values, rotation, problem = turned[0], turned[1], None
                    turned_at.append(index)
        if watch is not None:
            watch(index, None if problem is not None else values, problem)
        if problem is None:
            joints[index], ok[index] = values, True
            seed = previous = values
        else:
            failed[index] = True
            if len(problems) < 5:
                problems.append(problem)
            if screen or fail_fast:
                break  # One unreachable waypoint rules this pen angle out.
            if failed.sum() >= MAX_FAILURES and index + 1 < count:
                problems.append(f"checking stopped after {MAX_FAILURES} problem waypoints "
                                f"({count - index - 1} not checked)")
                break
        percent = (index + 1) * 100 // count
        if percent != last_percent:
            progress(percent)
            last_percent = percent
    extra = None
    if turned_at and track.key is not None:
        extra = np.unique(np.clip(np.concatenate((np.array(turned_at) - 1, turned_at)), 0, count - 1))
        extra = extra[~track.key[extra]]
    if ok.all() and track.key is not None and not screen:
        keys = track.key.copy()
        if extra is not None:
            keys[extra] = True
        _check_linear_moves(model, track, joints, tool_offset_m, ok, failed, problems, keys)
    return TrackSolution(joints, ok, failed, problems, extra_keys=extra)


PEN_TURN_STEPS_DEG = tuple(sign * step for step in range(2, 16, 2) for sign in (1, -1))


def _turn_pen(model, seed, point, offset, rotation, pen_axis, pen_direction, limits, previous, index):
    """Let the pen angle change at waypoint `index`: (joints, flange rotation) with the pen
    turned as little as it must from `rotation`, within the joint limits and without a jump
    from `previous`; None if no turn up to the largest PEN_TURN_STEPS_DEG works. The
    least-turn solve comes first; when it breaks a limit, whole pen angles nearby are tried."""
    values, position_error, axis_error = _solve_pen_axis(model, seed, point / 1000.0, offset, pen_axis, pen_direction)
    if _waypoint_problem(index, point, values, position_error, axis_error, limits, previous, "") is None:
        return values, model.kinematics.forward(np.radians(values)[None, :])[0, :3, :3]
    angle = pen_angle_deg(rotation, pen_axis, pen_direction)
    for step in PEN_TURN_STEPS_DEG:
        turned = pen_orientation(pen_axis, pen_direction, angle + step)
        values, position_error, rotation_error = model.solve_flange_pose(
            seed, point / 1000.0 - turned @ offset, turned, POSE_ITERATIONS)
        if _waypoint_problem(index, point, values, position_error, rotation_error, limits, previous, "") is None:
            return values, turned
    return None


def _waypoint_problem(index, point, values, position_error, angle_error, limits, previous, how):
    """Why the solved `values` do not draw waypoint `index`, or None: not reached, a joint
    outside its limits, or (with `previous`) a jump of the arm configuration."""
    if position_error > POSE_TOLERANCE_M or angle_error > POSE_TOLERANCE_DEG:
        return (f"waypoint {index + 1} at {np.round(point, 1).tolist()} mm is not reachable "
                f"{how} ({position_error * 1000:.1f} mm, {angle_error:.1f}° off)")
    outside = [i for i, (v, (low, high)) in enumerate(zip(values, limits)) if not low <= v <= high]
    if outside:
        return f"waypoint {index + 1} needs J{outside[0] + 1} = {values[outside[0]]:.1f}° outside limits"
    if previous is not None and np.abs(values - previous).max() > MAX_JOINT_STEP_DEG:
        return (f"arm configuration changes at waypoint {index + 1} "
                f"(J{int(np.argmax(np.abs(values - previous))) + 1} jumps {np.abs(values - previous).max():.0f}°)")
    return None


# The pen angles (turn about the pen's own axis) and wrist postures (J5 sign of the
# fixed start seed) Generate compares. The arm's current pose plays no part.
PEN_ANGLES_DEG = tuple(float(a) for a in range(0, 360, 15))
WRIST_SEEDS_DEG = (60.0, -60.0)
SEED_SHOULDER_DEG, SEED_ELBOW_DEG = 45.0, 90.0


def pen_orientation(pen_axis, pen_direction, angle_deg):
    """Flange rotation with tool axis `pen_axis` along `pen_direction`, turned `angle_deg`
    about it. At 0° the next tool axis points along robot X (Y if the pen points along X)."""
    down = np.asarray(pen_direction, dtype=float)
    down = down / np.linalg.norm(down)
    reference = np.array([1.0, 0.0, 0.0])
    if abs(reference @ down) > 0.9:
        reference = np.array([0.0, 1.0, 0.0])
    reference = reference - down * (reference @ down)
    from scipy.spatial.transform import Rotation  # Imported here: scipy is slow to load.

    reference = Rotation.from_rotvec(down * math.radians(angle_deg)).apply(reference / np.linalg.norm(reference))
    rotation = np.empty((3, 3))
    rotation[:, pen_axis] = down
    rotation[:, (pen_axis + 1) % 3] = reference
    rotation[:, (pen_axis + 2) % 3] = np.cross(down, reference)
    return rotation


def _wrap_wrist(values):
    """J4 and J6 turned by whole turns to the nearest 0°: the same pose, more room to the limits."""
    values = np.array(values, dtype=float)
    for joint in (3, 5):
        values[joint] -= 360.0 * round(values[joint] / 360.0)
    return values


def _start_pose(model, point, orientation, tool_offset_m, joint_limits, seed):
    """Joints for the first waypoint at `orientation`, solved from the fixed `seed`; None if
    not reachable within the joint limits."""
    offset = np.zeros(3) if tool_offset_m is None else np.asarray(tool_offset_m, dtype=float)
    values, position_error, rotation_error = model.solve_flange_pose(
        seed, np.asarray(point) / 1000.0 - orientation @ offset, orientation, START_ITERATIONS)
    values = _wrap_wrist(values)
    if position_error > POSE_TOLERANCE_M or rotation_error > POSE_TOLERANCE_DEG:
        return None
    if any(not low <= v <= high for v, (low, high) in zip(values, (joint_limits[f"J{i}"] for i in range(1, 7)))):
        return None
    return values


def wrist_travel_deg(joints):
    """Total J4 + J5 + J6 travel along the solved rows; the wrist limits speed at high override."""
    rows = joints[~np.isnan(joints).any(axis=1)]
    return float(np.abs(np.diff(rows[:, 3:6], axis=0)).sum()) if len(rows) > 1 else 0.0


def solve_track_best(model, track, tool_offset_m, pen_axis, pen_direction, joint_limits,
                     cancelled=lambda: False, progress=lambda percent: None, check=None,
                     trying=lambda angle: None, angles=PEN_ANGLES_DEG, wrists=WRIST_SEEDS_DEG, watch=None,
                     turn_track=None):
    """The pen angle and wrist posture with the least wrist travel that draws the whole track.

    Independent of the arm's current pose: angles from `angles` are tried from a fixed
    start posture per entry of `wrists`, every other angle first and then the neighbours
    of those that work. Each is screened on the move targets (fast) and scored by wrist
    travel; the best are then solved in full, and `check(solution)` (the self-collision
    check) marks problems and returns False when cancelled. Returns the best solution
    that passes, else the best one only the check failed, else a full report of the first
    angle; None when cancelled. `trying(angle)` reports each angle screened.

    `watch(event, **info)` follows the search step by step (the 3D view shows it):
    "start" (stage "screen" or "solve", angle, wrist, joints of the start pose),
    "point" (stage, angle, wrist, index, joints or None, problem), "result" (stage, angle, wrist, ok, travel,
    problem) and "no_start" (angle, wrist: the first waypoint is out of reach, or the
    other wrist seed found the same posture: `same`).

    `turn_track` (Let the pen angle change): the same drawing as lines only. When no single
    pen angle draws `track`, it is solved with the pen angle free to turn (solve_track
    turn_pen), from the start poses whose quick check got furthest; that solution has
    `lines_only` set and belongs to `turn_track`.
    """
    arguments = (model, track)
    notify = watch or (lambda event, **info: None)

    def points(stage, angle, wrist):
        if watch is None:
            return None
        return lambda index, joints, problem: watch("point", stage=stage, angle=angle, wrist=wrist,
                                                     index=index, joints=joints, problem=problem)

    def finished(stage, angle, wrist, solution):
        problem = solution.problems[0] if solution.problems else None
        notify("result", stage=stage, angle=angle, wrist=wrist, ok=bool(solution.reachable),
               travel=wrist_travel_deg(solution.joints), problem=problem)
    common = (tool_offset_m, pen_axis, pen_direction, joint_limits)
    first = track.points[0]
    base = math.degrees(math.atan2(first[1], first[0]))
    candidates, starts, tried, partial = [], [], set(), []

    def screen(angle):
        tried.add(angle)
        trying(angle)
        orientation = pen_orientation(pen_axis, pen_direction, angle)
        for wrist in wrists:
            if cancelled():
                return False
            start = _start_pose(model, first, orientation, tool_offset_m, joint_limits,
                                [base, SEED_SHOULDER_DEG, SEED_ELBOW_DEG, 0.0, wrist, 0.0])
            same = start is not None and any(np.abs(start - other).max() < 1.0 for other in starts)
            if start is None or same:
                notify("no_start", angle=angle, wrist=wrist, same=same)
                continue  # Not reachable, or the other wrist seed found the same posture.
            starts.append(start)
            notify("start", stage="screen", angle=angle, wrist=wrist, joints=start)
            screened = solve_track(*arguments, start, *common, cancelled=cancelled, orientation=orientation,
                                   screen=True, watch=points("screen", angle, wrist))
            if screened is None:
                return False
            finished("screen", angle, wrist, screened)
            if screened.reachable:
                candidates.append((wrist_travel_deg(screened.joints), angle, wrist, start, orientation))
            else:  # How far the quick check got: the most promising starts to let the pen turn from.
                reached = int(np.argmax(screened.failed)) if screened.failed.any() else len(screened.failed)
                partial.append((-reached / max(1, len(screened.failed)), angle, wrist, start, orientation))
        return True

    for angle in angles[::2]:
        if not screen(angle):
            return None
    working = {candidate[1] for candidate in candidates}
    for index, angle in enumerate(angles):
        neighbours = (angles[index - 1], angles[(index + 1) % len(angles)])
        if angle not in tried and working.intersection(neighbours) and not screen(angle):
            return None
    candidates.sort(key=lambda candidate: candidate[:2])
    collision_failure = None  # The best solution that only the check failed: the most useful report.
    for travel, angle, wrist, start, orientation in candidates:
        if cancelled():
            return None
        notify("start", stage="solve", angle=angle, wrist=wrist, joints=start)
        solution = solve_track(*arguments, start, *common, cancelled=cancelled, progress=progress,
                               orientation=orientation, fail_fast=True, watch=points("solve", angle, wrist))
        if solution is None:
            return None
        finished("solve", angle, wrist, solution)
        solution.pen_angle_deg = angle
        solution.wrist_travel_deg = wrist_travel_deg(solution.joints)
        if solution.reachable and check is not None and not check(solution):
            return None
        if solution.reachable:
            return solution
        if collision_failure is None and not np.isnan(solution.joints).any():
            collision_failure = solution
    if collision_failure is not None:
        return collision_failure
    if turn_track is not None:
        turned = _solve_turning(model, turn_track, partial, common, cancelled, progress, check, trying, notify,
                                points, finished)
        if turned is not False:
            return turned
    # Nothing works: the first angle's full report (every problem waypoint, up to MAX_FAILURES).
    seed = [base, SEED_SHOULDER_DEG, SEED_ELBOW_DEG, 0.0, wrists[0], 0.0]
    solution = solve_track(*arguments, seed, *common, cancelled=cancelled, progress=progress,
                           orientation=pen_orientation(pen_axis, pen_direction, angles[0]))
    if solution is not None:
        solution.pen_angle_deg = angles[0]
    return solution


TURN_STARTS = 4  # Let the pen angle change: start poses tried, most promising first.


def _solve_turning(model, track, partial, common, cancelled, progress, check, trying, notify, points, finished):
    """Solve the lines-only `track` with the pen angle free to turn, from the starts in
    `partial` that got furthest. Returns the first solution that draws everything (after
    `check`), else the one that got furthest; None when cancelled; False when there was no
    start to try."""
    tool_offset_m, pen_axis, pen_direction, joint_limits = common
    best = None
    for _, angle, wrist, _, orientation in sorted(partial, key=lambda item: item[:2])[:TURN_STARTS]:
        if cancelled():
            return None
        trying(angle)
        start = _start_pose(model, track.points[0], orientation, tool_offset_m, joint_limits,
                            [math.degrees(math.atan2(track.points[0][1], track.points[0][0])),
                             SEED_SHOULDER_DEG, SEED_ELBOW_DEG, 0.0, wrist, 0.0])
        if start is None:
            continue
        notify("start", stage="turn", angle=angle, wrist=wrist, joints=start)
        solution = solve_track(model, track, start, *common, cancelled=cancelled, progress=progress,
                               orientation=orientation, watch=points("turn", angle, wrist), turn_pen=True)
        if solution is None:
            return None
        finished("turn", angle, wrist, solution)
        solution.pen_angle_deg = angle
        solution.lines_only = True
        solution.wrist_travel_deg = wrist_travel_deg(solution.joints)
        solution.pen_angle_change_deg = pen_angle_change_deg(model, solution.joints, pen_axis, pen_direction)
        if solution.reachable and check is not None and not check(solution):
            return None
        if solution.reachable:
            return solution
        if best is None or solution.ok.sum() > best.ok.sum():
            best = solution
    return False if best is None else best


def _check_linear_moves(model, track, joints, tool_offset_m, ok, failed, problems, keys=None):
    from ..ui.point_paths import tool_path_mm

    keys = np.flatnonzero(track.key if keys is None else keys)
    for a, b in zip(keys, keys[1:]):
        if track.via is not None and track.via[b] >= 0:
            # Move C: the controller moves the flange on the circle through the three
            # solved flange positions. The tool keeps one orientation, so the pen tip
            # follows the same circle shifted by the tool offset: no deviation to check.
            continue
        if track.curve is not None and track.curve[b]:
            continue  # Move S: the controller's free curve through the solved waypoints.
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
    drawing: bool = False  # Along a line or the pen-down move: runs at the drawing speed.
    # Stops at its target (no blend), but the next move is sent while this one runs, so the
    # arm starts it without waiting for the app (pen down / pen up stops).
    ahead: bool = False
    # Free curve (Move S): joint poses it passes through, from its start (the previous
    # move's target) to its end; spline_start is the track waypoint where it starts.
    points: list = None
    spline_start: int = -1


def _directions(track, start, move):
    """Directions of travel at the start and end of `move`, which begins at waypoint `start`."""
    a, b = track.points[start], track.points[move.point_index]
    if move.via_index >= 0:
        return arc_tangents(a, track.points[move.via_index], b)
    if move.path == "spline":
        first, end = move.spline_start, move.point_index
        return track.points[first + 1] - track.points[first], track.points[end] - track.points[end - 1]
    return b - a, b - a


def _corner_deg(incoming, outgoing):
    lengths = np.linalg.norm(incoming) * np.linalg.norm(outgoing)
    if lengths <= 0:
        return 0.0
    return float(_angle_deg(float(incoming @ outgoing) / lengths))


MIN_PASS_POINT_STEP_DEG = 0.02  # The robot refuses a pass point within 0.01° of the one before.


def _distinct_joints(rows):
    """Free-curve pass points (joint rows) without any closer than MIN_PASS_POINT_STEP_DEG
    in every joint to the point before; the first and last stay (the last replaces the
    point before it). Such points are a near-zero step the robot refuses."""
    rows = [np.asarray(row, dtype=float) for row in rows]
    kept = [rows[0]]
    for row in rows[1:-1]:
        if np.abs(row - kept[-1]).max() >= MIN_PASS_POINT_STEP_DEG:
            kept.append(row)
    if len(kept) > 1 and np.abs(rows[-1] - kept[-1]).max() < MIN_PASS_POINT_STEP_DEG:
        kept.pop()
    kept.append(rows[-1])
    return [row.tolist() for row in kept]


def _spline_moves(solution, start, end, label):
    """Free curve moves through waypoints start..end, split evenly when longer than
    MAX_SPLINE_POINTS waypoints."""
    waypoints = np.arange(start, end + 1)
    bounds = curve_bounds(len(waypoints))  # As checked in curve_points.
    return [RobotMove(solution.joints[waypoints[b]].tolist(), "spline", label, int(waypoints[b]), drawing=True,
                      points=_distinct_joints(solution.joints[waypoints[a:b + 1]]), spline_start=int(waypoints[a]))
            for a, b in zip(bounds, bounds[1:])]


def _mark_blends(track, moves, max_corner_deg, corner_pass=None, pass_all=False):
    """Joins on the paper: gentle ones blend (@P), sharp ones (over max_corner_deg) stop (@0),
    or with corner_pass n use numeric pass @n (Corner rounding): at sharp corners only, or at
    every join with pass_all."""
    for previous, move, following in zip(moves, moves[1:], moves[2:]):
        b, c = move.point_index, following.point_index
        if not (track.down[b] and track.down[c] and track.stroke[b] == track.stroke[c]):
            continue
        incoming = _directions(track, previous.point_index, move)[1]
        outgoing = _directions(track, b, following)[0]
        if np.linalg.norm(incoming) * np.linalg.norm(outgoing) <= 0:
            continue
        sharp = _corner_deg(incoming, outgoing) > max_corner_deg
        if corner_pass is None:
            move.blend = not sharp
        else:
            move.blend = int(corner_pass) if sharp or pass_all else True


def robot_moves(track, solution, continuous=False, max_corner_deg=MAX_BLEND_CORNER_DEG, corner_pass=None,
                pass_all=False):
    """Robot moves for a solved track: a joint move to the start position above the
    first line, then linear moves between key waypoints (pen down, along the lines,
    pen up, travel and the final lift), arc moves (Move C) where the track has arcs and
    free curves (Move S) where it has curves (see build_track). With `continuous`, moves
    along a line are marked to blend into the next one at gentle direction changes (the
    tangents' angle counts); split free curves always flow into each other. corner_pass n
    (Corner rounding) sends numeric pass @n at sharp corners instead of a stop, or at every
    join on the paper with pass_all (move.blend is then the int n)."""
    keys = np.flatnonzero(track.key)
    moves = [RobotMove(solution.joints[keys[0]].tolist(), "joint", "start position", int(keys[0]))]
    last = len(track.points) - 1
    for index in keys[1:]:
        line = f"line {int(track.stroke[index])}/{track.stroke_count}"
        drawing = True
        if track.down[index]:
            label = line
        elif index == last:
            label, drawing = "end position", False
        elif track.down[index + 1]:
            label = f"pen down, {line}"
        else:
            drawing = False
            following = keys[keys > index]
            landing = len(following) and following[0] + 1 <= last and track.down[following[0] + 1]
            label = f"{'approach' if landing and index > 0 and not track.down[index] else 'pen up'}, {line}"
        joints = solution.joints[index]
        closed_curve = track.curve is not None and track.curve[index]  # May end where it starts.
        if not closed_curve and np.abs(joints - np.asarray(moves[-1].joints)).max() < MIN_MOVE_DEG:
            continue  # The controller rejects moves to the current position.
        via = int(track.via[index]) if track.via is not None else -1
        if closed_curve:
            pieces = _spline_moves(solution, moves[-1].point_index, int(index), label)
            for piece in pieces[:-1]:
                piece.blend = True  # Split free curves flow into each other.
            moves.extend(pieces)
        elif via >= 0:
            moves.append(RobotMove(joints.tolist(), "arc", label, int(index),
                                   via=solution.joints[via].tolist(), via_index=via, drawing=drawing))
        else:
            moves.append(RobotMove(joints.tolist(), "linear", label, int(index), drawing=drawing))
    if continuous:
        _mark_blends(track, moves, max_corner_deg, corner_pass, pass_all)
    _mark_pen_changes(track, moves)
    return moves


def _on_paper(track, move):
    return bool(track.down[move.point_index])


def _mark_pen_changes(track, moves):
    """Pen up and travel moves pass into the next move in the air (the approach above the
    paper still stops, so the pen lands straight down). Every other stop except sharp
    corners on the paper sends the next move ahead: the arm stops exactly and starts the
    next move without waiting for the app. Corners keep the app's wait, since a move sent
    ahead may round the join slightly (measured with free curves)."""
    for number, (move, following) in enumerate(zip(moves, moves[1:])):
        if number == 0:
            continue  # The start position (joint move from the live pose) stops as before.
        if not move.drawing and not following.drawing and move.path == "linear":
            move.blend = True
        elif not move.blend and not (_on_paper(track, move) and _on_paper(track, following)):
            move.ahead = True


DISPLAY_STEP_MM = 0.5  # Sample spacing of the curves drawn for free curves and arcs.


def smooth_points(path, points, step=DISPLAY_STEP_MM):
    """What the robot draws through a move's waypoints, for display and simulation:
    `(dense points, waypoint index of each)`. Move S: a cubic spline through the points
    (a stand-in; DENSO does not document its free curve), closed if it ends where it starts.
    Move C: the circle through its start, via and end. Anything else: straight lines."""
    points = np.asarray(points, dtype=float)
    count = len(points)
    index = np.arange(count, dtype=float)
    if count < 3 or path not in ("spline", "arc"):
        return points, index
    if path == "arc":
        circle = _circle(points[0], points[count // 2], points[-1])
        if circle is None:
            return points, index
        centre, radius, normal = circle
        u = (points[0] - centre) / radius
        v = np.cross(normal, u)
        angles = np.unwrap([math.atan2((p - centre) @ v, (p - centre) @ u) for p in points])
        if angles[-1] < angles[0]:
            angles = -angles  # Measure along the direction of travel.
            v = -v
        samples = max(2, int(math.ceil(abs(angles[-1] - angles[0]) * radius / step)) + 1)
        sweep = np.union1d(np.linspace(angles[0], angles[-1], samples), angles)
        dense = centre + radius * (np.cos(sweep)[:, None] * u + np.sin(sweep)[:, None] * v)
        return dense, np.interp(sweep, angles, index)
    fitted = stand_in_curve(points)
    if fitted is None:
        return points, index
    spline, u, kept = fitted
    samples = np.union1d(np.linspace(0.0, u[-1], max(2, int(math.ceil(u[-1] / step)) + 1)), u)
    return spline(samples), np.interp(samples, u, index[kept])


def display_path(track, moves):
    """The whole track as drawn (curves sampled, see smooth_points): `(points, index)`,
    where `index` is the fractional track waypoint index of each point (increasing)."""
    points, index = [track.points[:1]], [np.zeros(1)]
    for previous, move in zip(moves, moves[1:]):
        a, b = previous.point_index, move.point_index
        if b <= a:
            continue
        dense, at = smooth_points(move.path, track.points[a:b + 1])
        points.append(dense[1:])
        index.append(a + at[1:])
    last = moves[-1].point_index if moves else 0
    if last < len(track.points) - 1:  # Anything after the last move (not expected).
        points.append(track.points[last + 1:])
        index.append(np.arange(last + 1, len(track.points), dtype=float))
    return np.vstack(points), np.concatenate(index)
