"""Fill patterns inside outline-font letters (Text plotting tab, user, 2026-12-29).

A letter's fill is a pattern of pen strokes cut to the letter's outline by the nonzero rule (holes
such as the inside of an O stay empty). Each fill stroke ends `margin` (the user's Inset)
inside the outline, measured straight out from it; the default is 0 (user, 2026-12-30: a 0.15 mm
inset left visible gaps where lines meet the outline at a shallow angle). The outline is drawn
after the fill and covers the fill's ends. Fill strokes are never joined to each other: parallel lines are all drawn in the same
direction, one by one with the pen lifted between them (user, 2026-12-29: joins made a zigzag inside
some letters).

Everything is in mm with y up. Curved patterns are polylines with segments under 1.5 mm: the
Plotter refits such runs of short lines with arcs and lines (track.SHORT_LINE_MM).
"""
from __future__ import annotations

import math

import numpy as np

FILLS = ("none", "hatch", "cross-hatch", "wave", "circles", "solid")
FILL_NAMES = {"none": "None", "hatch": "Hatch", "cross-hatch": "Cross-hatch", "wave": "Wave",
              "circles": "Circles", "solid": "Solid"}
FILL_INSET_MM = 0.0  # Default fill inset (Text plotting tab: Inset, per letter): 0 ends on the outline.
MAX_INSET_MM = 2.0
SOLID_SPACING_MM = 0.3  # Solid: hatch one pen line apart.
MIN_SPACING_MM = 0.3
CURVE_STEP_MM = 1.5  # Longest segment of a wave or circle.
CIRCLE_TOLERANCE_MM = 0.01  # Chord error of the circles.
MIN_STROKE_MM = 0.1  # Shorter fill pieces are left out.
ON_OUTLINE_MM = 1e-6  # A fill line this close to the outline lies on it.
INSET_SAMPLES = 33  # Samples per step of the inset search.


def _edges(polygons):
    """(starts, ends) of every outline edge, each (E, 2)."""
    starts, ends = [], []
    for polygon in polygons:
        points = np.asarray(polygon, float)
        if len(points) < 3:
            continue
        if np.allclose(points[0], points[-1]):
            points = points[:-1]
        starts.append(points)
        ends.append(np.roll(points, -1, axis=0))
    if not starts:
        return np.zeros((0, 2)), np.zeros((0, 2))
    return np.vstack(starts), np.vstack(ends)


def winding(points, edges):
    """Winding number of each point (M, 2) about the outline: nonzero is inside."""
    points = np.atleast_2d(points)
    q0, q1 = edges
    px, py = points[:, :1], points[:, 1:]
    x0, y0, x1, y1 = q0[:, 0], q0[:, 1], q1[:, 0], q1[:, 1]
    side = (x1 - x0) * (py - y0) - (px - x0) * (y1 - y0)  # > 0: the point is left of the edge.
    up = (y0 <= py) & (y1 > py) & (side > 0)
    down = (y1 <= py) & (y0 > py) & (side < 0)
    return up.sum(axis=1) - down.sum(axis=1)


def distance(points, edges):
    """Distance from each point (M, 2) to the nearest outline edge."""
    points = np.atleast_2d(points)
    q0, q1 = edges
    if not len(q0):
        return np.full(len(points), np.inf)
    d = q1 - q0
    length2 = np.maximum((d * d).sum(axis=1), 1e-18)
    t = np.clip(((points[:, None, :] - q0) * d).sum(axis=2) / length2, 0.0, 1.0)
    nearest = q0 + t[..., None] * d
    return np.sqrt(((points[:, None, :] - nearest) ** 2).sum(axis=2)).min(axis=1)


def _crossings(line, edges):
    """Parameters k + t where segment k of the polyline crosses an outline edge, sorted."""
    p0, p1 = line[:-1], line[1:]
    q0, q1 = edges
    d, e = p1 - p0, q1 - q0
    denom = d[:, None, 0] * e[None, :, 1] - d[:, None, 1] * e[None, :, 0]
    w = q0[None, :, :] - p0[:, None, :]
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (w[..., 0] * e[None, :, 1] - w[..., 1] * e[None, :, 0]) / denom
        u = (w[..., 0] * d[:, None, 1] - w[..., 1] * d[:, None, 0]) / denom
    hit = (np.abs(denom) > 1e-12) & (t > 0.0) & (t < 1.0) & (u >= 0.0) & (u < 1.0)
    segment, _ = np.nonzero(hit)
    return np.sort(segment + t[hit])


def _point_at(line, s):
    k = min(int(s), len(line) - 2)
    return line[k] + (s - k) * (line[k + 1] - line[k])


def _piece(line, a, b):
    """The polyline between parameters a < b."""
    inner = line[int(math.floor(a)) + 1:int(math.ceil(b))]
    return np.vstack([_point_at(line, a), inner, _point_at(line, b)])


def clip(line, edges):
    """The parts of a polyline inside the outline (nonzero rule)."""
    line = np.asarray(line, float)
    cuts = np.concatenate([[0.0], _crossings(line, edges), [len(line) - 1.0]])
    middles = [_point_at(line, (a + b) / 2) for a, b in zip(cuts[:-1], cuts[1:])]
    middles = np.array(middles)
    # A part that runs along the outline counts as outside (the outline is drawn there); its
    # crossings are not well defined, and without an inset it could run on past the letter.
    inside = (winding(middles, edges) != 0) & (distance(middles, edges) > ON_OUTLINE_MM)
    pieces, start = [], None
    for number, keep in enumerate(inside):
        if keep and start is None:
            start = cuts[number]
        if not keep and start is not None:
            pieces.append(_piece(line, start, cuts[number]))
            start = None
    if start is not None:
        pieces.append(_piece(line, start, cuts[-1]))
    return [piece for piece in pieces if len(piece) >= 2]


def _lengths(points):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))])


def _cut(points, start, end):
    """The polyline from arc length `start` to `end`."""
    along = _lengths(points)
    keep = (along > start) & (along < end)
    first = np.array([np.interp(start, along, points[:, 0]), np.interp(start, along, points[:, 1])])
    last = np.array([np.interp(end, along, points[:, 0]), np.interp(end, along, points[:, 1])])
    return np.vstack([first, points[keep], last])


def _at_lengths(points, along, lengths):
    return np.column_stack([np.interp(lengths, along, points[:, 0]), np.interp(lengths, along, points[:, 1])])


def _first_clear(points, along, edges, margin, a, b):
    """The smallest arc length in [a, b] at least `margin` from the outline (to 1e-4 mm), or None.
    Sampled, then refined around the first clear sample (the gap grows away from the outline)."""
    for _ in range(4):
        lengths = np.linspace(a, b, INSET_SAMPLES)
        clear = np.nonzero(distance(_at_lengths(points, along, lengths), edges) >= margin)[0]
        if not len(clear):
            return None
        k = int(clear[0])
        if k == 0 or b - a < 1e-4:
            return float(lengths[k])
        a, b = float(lengths[k - 1]), float(lengths[k])
    return b


def inset(piece, edges, margin=FILL_INSET_MM):
    """The piece with both ends moved in along it until they are `margin` from the outline
    (measured straight out from the outline); None if nothing is left."""
    along = _lengths(piece)
    total = float(along[-1])
    if total < MIN_STROKE_MM:
        return None
    if margin <= 0.0:
        return piece
    half = total / 2.0
    start = _first_clear(piece, along, edges, margin, 0.0, half)
    reverse = piece[::-1]
    back = _first_clear(reverse, _lengths(reverse), edges, margin, 0.0, half)
    if start is None or back is None or total - back - start < MIN_STROKE_MM:
        return None
    return _cut(piece, start, total - back)


def _line_family(centre, radius, spacing, angle_deg, wave=False):
    """Parallel lines (or waves) at `angle_deg`, `spacing` apart, covering a circle of `radius`."""
    angle = math.radians(angle_deg)
    along = np.array([math.cos(angle), math.sin(angle)])
    across = np.array([-along[1], along[0]])
    count = int(math.ceil(radius / spacing))
    if wave:
        wavelength = 4.0 * spacing
        steps = max(2, int(math.ceil(2 * radius / min(CURVE_STEP_MM, wavelength / 12))))
        x = np.linspace(-radius, radius, steps + 1)
        y = 0.5 * spacing * np.sin(2 * math.pi * x / wavelength)
    else:
        x, y = np.array([-radius, radius]), np.zeros(2)
    lines = []
    for number in range(-count, count + 1):
        offset = number * spacing
        lines.append(centre + x[:, None] * along + (y + offset)[:, None] * across)
    return lines


def _circles(centre, radius, spacing):
    lines = []
    r = spacing / 2
    while r <= radius:
        step = min(CURVE_STEP_MM, 2 * math.sqrt(max(2 * r * CIRCLE_TOLERANCE_MM, 1e-6)))
        count = max(12, int(math.ceil(2 * math.pi * r / step)))
        angle = np.linspace(0.0, 2 * math.pi, count + 1)
        lines.append(centre + r * np.column_stack([np.cos(angle), np.sin(angle)]))
        r += spacing
    return lines


def pattern(fill, centre, radius, spacing, angle_deg):
    """The fill's strokes before clipping, covering a circle of `radius` about `centre`."""
    if fill == "solid":
        return _line_family(centre, radius, SOLID_SPACING_MM, angle_deg)
    spacing = max(float(spacing), MIN_SPACING_MM)
    if fill == "hatch":
        return _line_family(centre, radius, spacing, angle_deg)
    if fill == "cross-hatch":
        return _line_family(centre, radius, spacing, angle_deg) + _line_family(centre, radius, spacing, angle_deg + 90)
    if fill == "wave":
        return _line_family(centre, radius, spacing, angle_deg, wave=True)
    if fill == "circles":
        return _circles(centre, radius, spacing)
    return []


def _order(pieces):
    """Pieces in pattern order (line by line, along each line), each in the pattern's own direction:
    every parallel line is drawn the same way; the pen lifts between pieces."""
    return list(pieces)


def fill_strokes(polygons, fill, spacing_mm=1.0, angle_deg=45.0, margin=FILL_INSET_MM):
    """A letter's fill strokes (mm), from its outline polygons; [] for no fill."""
    if fill not in FILLS or fill == "none":
        return []
    edges = _edges(polygons)
    if not len(edges[0]):
        return []
    points = np.vstack([edges[0], edges[1]])
    low, high = points.min(axis=0), points.max(axis=0)
    centre = (low + high) / 2
    radius = float(np.linalg.norm(high - low)) / 2 + 1.0
    pieces = []
    for line in pattern(fill, centre, radius, spacing_mm, angle_deg):
        for piece in clip(line, edges):
            piece = inset(piece, edges, margin)
            if piece is not None:
                pieces.append(piece)
    return _order(pieces)
