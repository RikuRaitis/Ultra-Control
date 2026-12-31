"""Place a drawing in robot space and build a pen track with lifts and joint targets."""
from __future__ import annotations

from dataclasses import dataclass, asdict
import math

import numpy as np

from .timing import SPLINE_SLOTS

DRAW_STEP_MM = 2.0     # Waypoint spacing along drawn lines.
TRAVEL_STEP_MM = 10.0  # Waypoint spacing for pen-up moves.
SIMPLIFY_MM = 0.2  # Lines may deviate this much from the drawing to save robot moves.
MIN_MOVE_DEG = 0.02  # Robot moves smaller than this on every joint are left out.
# Continuous motion blends into the next move only along a line, at direction changes
# up to this angle; sharper corners, pen down/up and travel still stop exactly.
MAX_BLEND_CORNER_DEG = 40.0
# The pen comes down in two steps: the travel blends into a move to this height above the
# paper, where the arm stops, then it goes straight down. So it never lands moving sideways.
PEN_APPROACH_MM = 1.0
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


def _grouped_order(starts, ends, groups=None):
    """_order within each group (a workspace object), the groups one after another in their
    number's order (the workspace list); one group without `groups`."""
    if groups is None or len(set(groups)) < 2:
        return _order(starts, ends)
    groups = np.asarray(groups)
    starts, ends = np.asarray(starts, dtype=float), np.asarray(ends, dtype=float)
    ordered, position = [], None
    for group in sorted(set(groups.tolist())):
        members = np.flatnonzero(groups == group)
        for index, flipped in _order(starts[members], ends[members], position):
            ordered.append((int(members[index]), flipped))
        last, flipped = ordered[-1]
        position = starts[last] if flipped else ends[last]
    return ordered


def order_strokes(strokes, start=None, groups=None):
    """Greedy nearest-neighbour order (strokes may be reversed) to shorten pen-up travel; with
    `groups`, group by group (_grouped_order)."""
    if groups is not None and start is None:
        order = _grouped_order([s[0] for s in strokes], [s[-1] for s in strokes], groups)
        return [strokes[i][::-1] if flipped else strokes[i] for i, flipped in order]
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


# Short lines into free curves (robot, 2026-12-15, 10.1 #19): a DXF gear of 412 lines of 0.46 mm
# went out as 412 Move L, one every 64 ms, so the pen crawled at about 8 mm/s whatever the speed.
# At least SHORT_LINE_RUN consecutive lines, each shorter than SHORT_LINE_MM and turning less than
# Sharp corner (inside one stretch), are refitted with arcs (Move C) and lines within SHORT_LINE_FIT_MM.
# Not free curves: the gear as free curves needed 41-79 of them, more than the 20 the RC7 keeps, and
# defining the rest during the plot stopped the arm 53 times (robot, 2026-12-15 14:30).
SHORT_LINE_MM = 2.0
SHORT_LINE_RUN = 3
SHORT_LINE_FIT_MM = 0.05


def _short_line_run(group):
    """True for each piece of `group` that is a short line in a run of SHORT_LINE_RUN or more."""
    short = [kind == "line" and points is not None
             and float(np.linalg.norm(np.asarray(points[-1]) - points[0])) < SHORT_LINE_MM
             for kind, points in group]
    marked, start = [False] * len(group), None
    for index, flag in enumerate(short + [False]):
        if flag and start is None:
            start = index
        elif not flag and start is not None:
            if index - start >= SHORT_LINE_RUN:
                marked[start:index] = [True] * (index - start)
            start = None
    return marked


# The RC7 keeps 20 free curves; the rest are defined during the plot, and where they are short
# the arm waits for them (gear with Lines off: 79 curves, 53 waits, 30.7 s instead of 8.7 s; robot
# 2026-12-15 14:30, 10.1 #23). So in a drawing with more than 20, the shortest curves under
# SMALL_CURVE_MM are fitted with arcs (Move C) and lines within SHORT_LINE_FIT_MM until 20 are left.
# Longer curves stay: there is time to define one while another runs (T24, 25 curves, no wait).
SMALL_CURVE_MM = 20.0


def _joined(group):
    """The points of a run's pieces as one line."""
    return np.vstack([group[0][1]] + [piece[1:] for _, piece in group[1:]])


def _refit_small_curves(groups):
    """Mark the shortest small free curves in `groups` (runs) "short" (see SMALL_CURVE_MM)."""
    curves = [group for group in groups if not (len(group) == 1 and group[0][0] in ("line", "arc"))
              and group[0][0] != "short"]
    lengths = [float(np.linalg.norm(np.diff(_joined(group), axis=0), axis=1).sum()) for group in curves]
    for index in np.argsort(lengths, kind="stable")[:max(0, len(curves) - SPLINE_SLOTS)]:
        if lengths[index] < SMALL_CURVE_MM:
            curves[index][:] = [("short", points) for _, points in curves[index]]


def runs(group, arcs=True, lines=True):
    """A stretch split by segment type: every straight line and every circular arc on its
    own (exact as Move L and Move C), consecutive other curves together (one Move S).
    Without `arcs`, circular arcs count as curves (part of the free curve); without
    `lines`, straight lines do too. Runs of short lines (_short_line_run) are one "short"
    run, refitted with arcs and lines (build_track)."""
    result = []
    for (kind, points), short in zip(group, _short_line_run(group)):
        if (kind == "arc" and not arcs) or (kind == "line" and not lines):
            kind = "curve"
        elif short:
            kind = "short"
        if kind in ("curve", "short") and result and result[-1][0][0] == kind:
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
_TRUTH_STEP_MM = 0.02  # Spacing of the drawing's points for the check...
_CHECK_STEP_MM = 0.1   # ...and of those compared: 0.1 mm chords leave a curve of radius 1 mm by 0.001 mm.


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


def _furthest_apart(points, gap, line, line_gap, count):
    """(count,) the largest distance (mm) from `points` to the polyline of the same gap in `line`;
    `gap` and `line_gap` give each row's gap (0..count-1), in order."""
    from scipy.spatial import cKDTree
    # The gap number as a fourth coordinate, far apart: one search for all gaps, each in its own.
    far = 10.0 * (np.ptp(np.vstack([points, line]), axis=0).max() + 1.0)
    nearest = cKDTree(np.column_stack([line, line_gap * far])).query(np.column_stack([points, gap * far]))[1]
    best = np.linalg.norm(points - line[nearest], axis=1)
    for step in (-1, 1):  # The segments on both sides of the nearest point.
        other = np.clip(nearest + step, 0, len(line) - 1)
        start, along = line[nearest], line[other] - line[nearest]
        square = (along ** 2).sum(axis=1)
        beside = (line_gap[other] == line_gap[nearest]) & (square > 0)
        part = np.clip(((points - start) * along).sum(axis=1) / np.where(square > 0, square, 1.0), 0.0, 1.0)
        apart = np.linalg.norm(points - start - part[:, None] * along, axis=1)
        best = np.where(beside, np.minimum(best, apart), best)
    return np.maximum.reduceat(best, np.searchsorted(gap, np.arange(count)))


def _gap_errors(points, truth, ends):
    """Two-sided distance (mm) between the stand-in curve and the drawing on every gap of
    `points`: the curve between two points against the drawing between the same two points
    (`truth[ends[k]:ends[k + 1] + 1]`), both ways, so the curve may neither leave the
    drawing nor cut a piece of it off. Each Move S piece (curve_bounds) is its own curve.
    Both are sampled every _CHECK_STEP_MM and measured to the straight line between samples, all
    gaps at once (2026-12-31: a drawing of 17 000 curves took minutes gap by gap at 0.02 mm)."""
    errors = np.zeros(len(points) - 1)
    bounds = curve_bounds(len(points))
    for first, last in zip(bounds, bounds[1:]):
        fitted = stand_in_curve(points[first:last + 1])
        if fitted is None or len(fitted[2]) != last - first + 1:
            errors[first:last] = np.inf  # Repeated points: no curve; the caller stops refining.
            continue
        spline, u, _ = fitted
        gaps = last - first
        counts = np.maximum(8, np.ceil(np.diff(u) / _CHECK_STEP_MM)).astype(int)
        gap, part = _samples(counts)
        curve = spline(u[gap] + (u[gap + 1] - u[gap]) * part)
        low, high = ends[first:last], ends[first + 1:last + 1]
        drawn_gap, part = _samples(np.minimum(counts, np.maximum(high - low, 1)))
        drawing = truth[np.round(low[drawn_gap] + (high - low)[drawn_gap] * part).astype(int)]
        errors[first:last] = np.maximum(_furthest_apart(curve, gap, drawing, drawn_gap, gaps),
                                        _furthest_apart(drawing, drawn_gap, curve, gap, gaps))
    return errors


def _samples(counts):
    """(gap, part): for every gap k its samples 0..counts[k], `part` from 0 to 1 along it."""
    gap = np.repeat(np.arange(len(counts)), counts + 1)
    start = np.concatenate([[0], np.cumsum(counts + 1)[:-1]])
    return gap, (np.arange(len(gap)) - start[gap]) / counts[gap]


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
    for i, (length, turning) in enumerate(zip(lengths.tolist(), turn.tolist()), 1):  # Plain floats: 3x faster.
        travelled += length
        turned += turning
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
    # (M,) Rotate pen along line: the line's direction at each waypoint as a pen angle
    # (solve.pen_orientation, degrees, unwrapped); None when the pen keeps one angle.
    pen_angle: np.ndarray = None
    # Lift pen to change arm configuration: (M,) True for a waypoint reached by a joint move
    # (Move P) through the air, at the pen-up height; `seed` (M, 6) the plan's joints for it (NaN
    # elsewhere): the arm configuration it lands in. None when there are none.
    joint: np.ndarray = None
    seed: np.ndarray = None
    paper: tuple = None  # (unit normal, height along it, mm) of the paper: the pen's clearance.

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
                line_moves=True, pieces=None, end_lift_mm=None, groups=None):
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
    `tolerance` is not used. With more than SPLINE_SLOTS free curves, the shortest small ones
    become arcs and lines, whatever the move types.

    `pieces` (Skip unreachable lines, reach.py: the plan's pieces, one per stroke): the strokes
    are drawn in the given order and direction, with the pen-up way and the pen angles of the
    plan (the track's `pen_angle`). A piece along which the pen turns is drawn as lines only,
    with a waypoint at least every millimetre. `end_lift_mm`: the last lift, if not the start's. A piece with "joint" (Lift pen to change
    arm configuration) is reached by one joint move (Move P) to above its start, in the arm
    configuration of its "seed" joints, as high as each side rises straight ("rise"), and coming down.

    `groups` (Workspace): the object index of each stroke (of each path with `paths3d`); the objects
    are drawn one after another in index order, each in its own short order. Not with `pieces`.
    """
    normal = np.asarray(normal, dtype=float) / np.linalg.norm(normal)
    exact = splines and paths3d is not None and len(paths3d) > 0
    if pieces is not None:
        ordered_paths = paths3d
        ordered = [np.asarray(s, dtype=float) for s in strokes3d]
    elif exact:
        order = _grouped_order([p[0][1][0] for p in paths3d], [p[-1][1][-1] for p in paths3d], groups)
        ordered_paths = [_reverse_path(paths3d[i]) if flipped else paths3d[i] for i, flipped in order]
        ordered = [np.vstack([points for _, points in path]) for path in ordered_paths]
    else:
        ordered = order_strokes([np.asarray(s, dtype=float) for s in strokes3d], groups=groups)
    turning = [piece is not None and len({angle for _, angle in piece["angles"]}) > 1
               for piece in (pieces or [None] * len(ordered))]
    if exact:
        line_groups = [[] if turns else [run for stretch in stretches(path, corner_deg)
                                         for run in runs(stretch, arc_moves, line_moves)]
                       for path, turns in zip(ordered_paths, turning)]
        _refit_small_curves([group for groups in line_groups for group in groups])
    points = [ordered[0][0] + normal * start_lift_mm]
    down, key, number, via, curve = [False], [True], [1], [-1], [False]
    pen_angles = []  # With `pieces`.
    joint_at, seeds = [], {}  # Joint moves: their waypoints and the plan's joints for them.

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
        travel = pieces[index]["travel"] if pieces is not None and index else None
        if pieces is not None and index and pieces[index].get("joint"):
            # Up as far as the old configuration rises straight, across with one joint move, down
            # in the new one ("rise": the heights on either side, the safe or the pen-up height).
            rise = pieces[index].get("rise") or [travel_lift_mm, travel_lift_mm]
            if rise[0] > travel_lift_mm + 1e-6:
                go(ordered[index - 1][-1] + normal * rise[0], travel_step, False, line)
                pen_angles += [pen_angles[-1]] * (len(points) - len(pen_angles))
            add(stroke[0] + normal * rise[1], False, line, True)
            lift = rise[1]
            joint_at.append(len(points) - 1)
            seeds[len(points) - 1] = pieces[index]["seed"]
        elif travel:
            for x, y, z, angle in travel:
                add(np.array([x, y, z]), False, line, True)
                pen_angles.append(angle)
        elif index:
            go(stroke[0] + normal * lift, travel_step, False, line)
        if lift > PEN_APPROACH_MM + 1e-6:
            go(stroke[0] + normal * PEN_APPROACH_MM, travel_step, False, line)
        go(stroke[0], travel_step, False, line)
        landed = len(points)
        if turning[index]:
            for end, _ in fit_segments(stroke, tolerance, False):
                go(end, draw_step / 2, True, line)
        elif exact:
            for group in line_groups[index]:
                kind, piece = group[0]
                if kind == "short":  # Runs of tiny lines, small curves: arcs and lines within SHORT_LINE_FIT_MM.
                    for end, middle in fit_segments(_joined(group), SHORT_LINE_FIT_MM, arc_moves):
                        if middle is None:
                            go(end, draw_step, True, line)
                        else:
                            arc(middle, end, line)
                elif len(group) == 1 and kind == "line":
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
        if pieces is not None:
            at, angles = np.array(pieces[index]["angles"], dtype=float).T
            drawn = np.linalg.norm(np.diff(np.array(points[landed - 1:]), axis=0), axis=1).cumsum()
            pen_angles += [angles[0]] * (landed - len(pen_angles))
            pen_angles += np.interp(drawn / max(drawn[-1], 1e-12) * at[-1], at, angles).tolist()
        last = index == len(ordered) - 1
        end_lift = start_lift_mm if end_lift_mm is None else end_lift_mm
        go(stroke[-1] + normal * (end_lift if last else travel_lift_mm), travel_step, False, line)
        if pieces is not None:
            pen_angles += [angles[-1]] * (len(points) - len(pen_angles))
    joint = seed = None
    if joint_at:
        joint, seed = np.zeros(len(points), bool), np.full((len(points), 6), np.nan)
        joint[joint_at] = True
        for at, joints in seeds.items():
            seed[at] = np.asarray(joints, float)[:6]
    paper = (normal, float(np.asarray(ordered[0][0], float) @ normal))
    return Track(np.array(points), np.array(down), len(ordered), np.array(key), np.array(number),
                 np.array(via), np.array(curve), np.array(pen_angles) if pieces is not None else None,
                 joint, seed, paper)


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


def _move_poses(move):
    """Every joint pose a move sends: its target, an arc's via, a free curve's points."""
    yield move.joints
    if move.via is not None:
        yield move.via
    yield from move.points or ()


def nearest_wrist(moves, arm_joints, joint_limits, allow_flip=True):
    """(flip, j4_offset, j6_offset): the same poses with the wrist that starts nearest the arm.
    J6 can turn by whole turns, and the wrist can flip (J4 ± 180°, J5 → −J5, J6 ± 180°: the
    same flange pose, the wrist on its other side). Every pose must stay within the limits.
    The plan wraps J6 to the nearest 0° and picks its wrist without knowing where the arm is;
    on the robot (2026-12-15) that turned the pen a full circle (12.7 s) or flipped the wrist
    (8.2 s) on the way to the start."""
    poses = np.array([pose[:6] for move in moves for pose in _move_poses(move)], dtype=float)
    start, arm = np.asarray(moves[0].joints[:6], float), np.asarray(arm_joints[:6], float)
    limits = [joint_limits[f"J{i}"] for i in (4, 5, 6)]
    best, best_distance = (False, 0.0, 0.0), None
    for flip in ((False, True) if allow_flip else (False,)):
        j5 = -poses[:, 4] if flip else poses[:, 4]
        if not (limits[1][0] <= j5.min() and j5.max() <= limits[1][1]):
            continue
        for j4_offset in ((-180.0, 180.0) if flip else (0.0,)):
            if not (limits[0][0] <= poses[:, 3].min() + j4_offset and poses[:, 3].max() + j4_offset <= limits[0][1]):
                continue
            for j6_offset in ((-540.0, -180.0, 180.0, 540.0) if flip else (-360.0, 0.0, 360.0)):
                if not (limits[2][0] <= poses[:, 5].min() + j6_offset and poses[:, 5].max() + j6_offset <= limits[2][1]):
                    continue
                wrist = np.array([start[3] + j4_offset, -start[4] if flip else start[4], start[5] + j6_offset])
                distance = float(np.abs(wrist - arm[3:6]).sum())
                if best_distance is None or distance < best_distance - 1e-9:
                    best, best_distance = (flip, j4_offset, j6_offset), distance
    return best


def shift_wrist(moves, flip, j4_offset, j6_offset):
    """Apply nearest_wrist's choice to every pose of `moves` (in place)."""
    def moved(pose):
        pose = list(pose)
        pose[3] += j4_offset
        pose[4] = -pose[4] if flip else pose[4]
        pose[5] += j6_offset
        return pose
    for move in moves:
        move.joints = moved(move.joints)
        if move.via is not None:
            move.via = moved(move.via)
        if move.points:
            move.points = [moved(point) for point in move.points]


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


def _tiny_arc(start, via, end):
    """An arc whose via joints are within MIN_MOVE_DEG of its start or end in every joint: the
    robot refuses a via at its start ("Target is already at the current position"; robot plot
    2026-12-30 stopped at a 33% frog's tiny arc). It goes as a line: so short an arc is straight
    to far under the pen's width."""
    via = np.asarray(via, float)
    return bool(np.abs(via - np.asarray(start, float)).max() < MIN_MOVE_DEG
                or np.abs(np.asarray(end, float) - via).max() < MIN_MOVE_DEG)


def _spline_moves(solution, start, end, label):
    """Free curve moves through waypoints start..end, split evenly when longer than
    MAX_SPLINE_POINTS waypoints."""
    waypoints = np.arange(start, end + 1)
    bounds = curve_bounds(len(waypoints))  # As checked in curve_points.
    return [RobotMove(solution.joints[waypoints[b]].tolist(), "spline", label, int(waypoints[b]), drawing=True,
                      points=_distinct_joints(solution.joints[waypoints[a:b + 1]]), spline_start=int(waypoints[a]))
            for a, b in zip(bounds, bounds[1:])]


def _turns_on_the_spot(track, previous, move, following, tolerance=1e-6):
    """`move` and `following` both turn the pen without moving its tip (Rotate pen along
    line: the steps of a turn on the spot at a sharp corner)."""
    points = track.points[[previous.point_index, move.point_index, following.point_index]]
    return bool(np.abs(points - points[1]).max() <= tolerance)


def _mark_blends(track, moves, max_corner_deg, corner_pass=None, pass_all=False):
    """Joins on the paper: gentle ones blend (@P), sharp ones (over max_corner_deg) stop (@0),
    or with corner_pass n use numeric pass @n (Corner rounding): at sharp corners only, or at
    every join with pass_all."""
    for previous, move, following in zip(moves, moves[1:], moves[2:]):
        b, c = move.point_index, following.point_index
        if not (track.down[b] and track.down[c] and track.stroke[b] == track.stroke[c]):
            continue
        if _turns_on_the_spot(track, previous, move, following):
            # Rotate pen along line, a sharp corner: its turn steps flow into each other
            # (robot, 2026-12-15: each 10° step stopped, 19 standstills on T14). The corner
            # itself still stops before and after the turn, so it stays crisp.
            move.blend = True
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
                pass_all=False, pen_pass=None):
    """Robot moves for a solved track: a joint move to the start position above the
    first line, then linear moves between key waypoints (pen down, along the lines,
    pen up, travel and the final lift), arc moves (Move C) where the track has arcs and
    free curves (Move S) where it has curves (see build_track). With `continuous`, moves
    along a line are marked to blend into the next one at gentle direction changes (the
    tangents' angle counts); split free curves always flow into each other. corner_pass n
    (Corner rounding) sends numeric pass @n at sharp corners instead of a stop, or at every
    join on the paper with pass_all (move.blend is then the int n). pen_pass n (Blend pen down
    and up) lands and lifts the pen with numeric pass @n instead of a stop."""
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
        if track.joint is not None and track.joint[index]:
            moves.append(RobotMove(joints.tolist(), "joint", f"change arm configuration, {line}", int(index),
                                   drawing=False))
        elif closed_curve:
            pieces = _spline_moves(solution, moves[-1].point_index, int(index), label)
            for piece in pieces[:-1]:
                piece.blend = True  # Split free curves flow into each other.
            moves.extend(pieces)
        elif via >= 0 and not _tiny_arc(moves[-1].joints, solution.joints[via], joints):
            moves.append(RobotMove(joints.tolist(), "arc", label, int(index),
                                   via=solution.joints[via].tolist(), via_index=via, drawing=drawing))
        else:
            moves.append(RobotMove(joints.tolist(), "linear", label, int(index), drawing=drawing))
    if continuous:
        _mark_blends(track, moves, max_corner_deg, corner_pass, pass_all)
    _mark_pen_changes(track, moves, pen_pass)
    return moves


def _on_paper(track, move):
    return bool(track.down[move.point_index])


def _mark_pen_changes(track, moves, pen_pass=None):
    """Pen up and travel moves pass into the next move in the air (the approach above the
    paper still stops, so the pen lands straight down). Every other stop except sharp
    corners on the paper sends the next move ahead: the arm stops exactly and starts the
    next move without waiting for the app. Corners keep the app's wait, since a move sent
    ahead may round the join slightly (measured with free curves). With pen_pass n the pen
    lands (pen down into the first line) and lifts (last line into pen up) with numeric
    pass @n, without stopping: a pen resting on the paper while the arm stops left an ink
    dot at every pen down and pen up (logo, robot 2026-12-15)."""
    for number, (move, following) in enumerate(zip(moves, moves[1:])):
        if number == 0:
            continue  # The start position (joint move from the live pose) stops as before.
        b = move.point_index
        lands = not track.down[b] and b + 1 < len(track.down) and track.down[b + 1] and _on_paper(track, following)
        lifts = _on_paper(track, move) and not _on_paper(track, following)
        if pen_pass and (lands or lifts) and move.path != "joint":
            move.blend, move.ahead = int(pen_pass), False
            continue
        if not move.drawing and not following.drawing and move.path == "linear" and following.path == "linear":
            move.blend = True  # Not into or out of a joint move: the arm stops before and after it.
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
