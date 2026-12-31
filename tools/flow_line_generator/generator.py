"""From an artwork's settings to lines on the page.

1. Key lines (or ribbons) get random paths from the seed.
2. The lines between are blended from them.
3. The lines are divided into close points and the modifiers move those; then the whole is scaled
   and moved.
4. Lines under another sheet (Over and under) or behind the text are left out, and what is outside
   the page is cut off.

Only exactly defined arithmetic is used (see exact.py), so the result is the same everywhere.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from . import modifiers as mods
from .exact import PI, cos, cubic, noise, signed, sin, uniform
from .lettering import lettering
from .overlap import hidden_parts, in_box, order, tidy, visible_pieces
from .turbulence import carry

# Streams of random numbers.
SWING, DRIFT, ROUGH_U, ROUGH_V, TOP, BOTTOM, KEY_PLACE, LINE_PLACE, WIDTH, TWIST = range(1, 11)
LAYER_PLACE, WEAVE, RIBBON_ORDER, KEY_HEIGHT, HEIGHT = range(11, 16)
APART = 1000         # Between the random numbers of two layers.
SHORTEST_MM = 0.5     # Shorter pieces, left over at the page's edge, are dropped.
DRAFT_WORK = 12_000   # Lines × modifiers in a draft, at most: more leaves out lines.
SMALLEST_GAP = 0.12   # Between key lines that may not cross, as a share of their even spacing.


@dataclass
class Drawing:
    lines: list      # One (n, 2) array of x, y in mm per pen-down line, in drawing order.
    page: tuple      # Width, height in mm.
    smooth: bool
    text: list = field(default_factory=list)  # Pen lines of the name and the artist.

    def length_mm(self):
        total = 0.0
        for line in self.lines + self.text:
            d = np.diff(line, axis=0)
            total += float(np.sqrt(d[:, 0] ** 2 + d[:, 1] ** 2).sum())
        return total


def _shares(art, groups, layer):
    """Where the lines are between two key lines, 0…1: an array (groups, lines between + 2)."""
    count = art.lines_between() + 1
    s = np.broadcast_to(np.arange(count + 1) / count, (groups, count + 1)).copy()
    variation = art["spacing_variation"] / 100.0
    if art["spacing"] == "Random" and count > 1:
        group, line = np.ogrid[:groups, 1:count]
        s[:, 1:-1] += variation * 0.95 * 0.5 * signed(art.seed, LINE_PLACE, group + layer * APART, line) / count
    elif art["spacing"] == "Dense at edges":
        s += variation * (0.5 * (1.0 - cos(PI * s)) - s)
        s[:, -1] = 1.0
    return s


def _places(layers, seed):
    """The layers' ranks from left to right: mixed up, so that the order on the page is random."""
    order = np.argsort(uniform(seed, LAYER_PLACE, np.arange(layers)), kind="stable")
    rank = np.empty(layers)
    rank[order] = np.arange(layers)
    return rank


@dataclass
class _Lines:
    """Lines by their control points; all arrays are (lines, points), `group` is (lines,)."""
    u: np.ndarray
    v: np.ndarray
    z: np.ndarray        # Height inside the band, for Over and under.
    base_u: np.ndarray   # Undisturbed places, for Calm.
    base_v: np.ndarray
    group: np.ndarray    # The band (sheet or ribbon), 0…; the lines of one band follow each other.
    layer: np.ndarray    # (lines,)

    def map(self, change):
        return _Lines(*(change(value) for value in vars(self).values()))


def _width_shape(art, f):
    """The width at each place along the lines (f: 0…1), or None when it is the same everywhere."""
    top, middle, bottom = (art[key] / 100.0 for key in ("top_width", "middle_width", "bottom_width"))
    if top == middle == bottom == 1.0:
        return None
    first = cubic(2.0 * top - middle, top, middle, bottom, 2.0 * f)
    second = cubic(top, middle, bottom, 2.0 * bottom - middle, 2.0 * f - 1.0)
    return np.maximum(np.where(f < 0.5, first, second), 0.0)


def _control_points(art, across, along):
    """The lines of all layers, each with its own settings."""
    left, right = across
    layers = art["layers"]
    rank = _places(layers, art.seed)
    parts, bands = [], 0
    for layer in range(layers):
        own = art.layer(layer)
        share = own["layer_width"] / 100.0 if layers > 1 else 1.0
        room = (right - left) * (1.0 - share)
        start = left + (room * float(rank[layer]) / (layers - 1) if layers > 1 else 0.0)
        part = _layer(own, layer, (start, start + (right - left) * share), along)
        part.group = part.group + bands
        bands = int(part.group[-1]) + 1
        if art["taper"] == "Whole artwork":
            shape = _width_shape(own, np.arange(art["points"]) / (art["points"] - 1))
            if shape is not None:
                middle = 0.5 * (left + right)
                part.u = middle + (part.u - middle) * shape
        parts.append(part)
    lines = _Lines(*(np.concatenate(values) for values in zip(*(vars(part).values() for part in parts))))
    # Squeeze the artwork between the margins when it is wider.
    low, high = min(float(lines.u.min()), left), max(float(lines.u.max()), right)
    if high - low > right - left:
        lines.u = left + (lines.u - low) * ((right - left) / (high - low))
    return lines


def _layer(art, layer, across, along):
    """The lines of one layer; its bands are counted from 0."""
    seed, keys, points = art.seed, art["key_lines"], art["points"]
    left, right = across
    start, end = along
    width, length = right - left, end - start
    ribbons = art["layout"] == "Ribbons"
    count = keys - 1 if ribbons else keys
    k = np.arange(count, dtype=float)[:, None]
    own = k + layer * APART  # Each layer has random numbers of its own.
    f = np.arange(points, dtype=float)[None, :] / (points - 1)
    space = width / (keys - 1)
    place = left + (k + 0.5 if ribbons else k) * space
    if art["spacing"] == "Random":
        shift = 0.4 * space * art["spacing_variation"] / 100.0 * signed(seed, KEY_PLACE, own)
        if not ribbons:
            shift[0] = shift[-1] = 0.0
        place = place + shift

    along_mm = f * length
    reach = 1.0 + 7.0 * art["similarity"] / 100.0  # Key lines between two random values.
    swing_at = along_mm / art["swing_length"]
    difference = art["layer_difference"] / 100.0

    def wander(stream, over, at):
        """Noise that is the same in all layers, or different, or between."""
        first = noise(seed, stream, over, at)
        if layer == 0 or difference == 0.0:
            return first
        return first + difference * (noise(seed, stream, over + layer * APART, at) - first)

    rough = art["roughness"] / 100.0
    row = np.arange(points)[None, :]
    path = place + art["swing"] * wander(SWING, k / reach, swing_at)
    drift = art["drift"] * wander(DRIFT, 0.0, along_mm / (0.45 * length))
    path = path + drift
    path = path + rough * 0.6 * space * signed(seed, ROUGH_U, own, row)

    ragged = art["raggedness"] if art["ends"] == "Ragged" else 0.0
    lower = art["height_variation"] / 100.0 * length * uniform(seed, HEIGHT, own if ribbons else layer * APART)
    top = start + lower + ragged * signed(seed, TOP, own)
    bottom = end + ragged * signed(seed, BOTTOM, own)
    shift = rough * 0.4 / (points - 1) * signed(seed, ROUGH_V, own, row)
    shift[:, 0] = shift[:, -1] = 0.0
    v_keys = top + (bottom - top) * (f + shift)
    crossing = art["crossing"] / 100.0

    shape = _width_shape(art, f) if art["taper"] == "Each band" else None

    if ribbons:
        s = _shares(art, count, layer)[:, :, None]
        half = 0.5 * space * (1.0 + 0.9 * crossing) * (1.15 + 0.75 * wander(WIDTH, k / reach, 0.6 * swing_at))
        if shape is not None:
            half = half * shape
        curl = 0.15 + 2.1 * crossing
        twist = 4.5 * crossing * wander(TWIST, k / reach, 0.8 * swing_at)
        scale = half / sin(min(curl, PI / 2.0))
        angle = twist[:, None, :] + (2.0 * s - 1.0) * curl
        u = path[:, None, :] + scale[:, None, :] * sin(angle)
        z = 0.4 * cos(angle)
        v = v_keys[:, None, :]
        base_u = place[:, :, None] + (s - 0.5) * space
        flat = (u.shape[0] * u.shape[1], points)
        u, v, z, base_u = (np.broadcast_to(value, u.shape).reshape(flat) for value in (u, v, z, base_u))
        group = np.repeat(np.arange(count), s.shape[1])
    else:
        if crossing < 1.0:
            ordered = np.sort(path, axis=0)
            for n in range(1, count):
                ordered[n] = np.maximum(ordered[n], ordered[n - 1] + SMALLEST_GAP * space)
            path = ordered + crossing * (path - ordered)
        if shape is not None:
            middle = 0.5 * (left + right) + drift
            path = middle + (path - middle) * shape
        s = _shares(art, keys - 1, layer)[:, :-1, None]

        def blend(key_values):
            between = key_values[:-1, None, :] + s * (key_values[1:, None, :] - key_values[:-1, None, :])
            return np.concatenate([between.reshape(-1, key_values.shape[1]), key_values[-1:]])

        u, v = blend(path), blend(v_keys)
        z = blend(0.5 * noise(seed, KEY_HEIGHT, own, swing_at))
        base_u = np.broadcast_to(blend(place), u.shape)
        group = np.zeros(len(u), dtype=np.int64)
    return _Lines(u, v, z, base_u, np.broadcast_to(start + f * length, u.shape), group, np.full(len(u), layer))


def _divide(values, steps, smooth):
    """Close points between the control points: `steps` from one to the next."""
    t = (np.arange(steps) / steps)[None, None, :]
    p1, p2 = values[:, :-1, None], values[:, 1:, None]
    straight = p1 + (p2 - p1) * t
    if smooth is None:
        dense = straight
    else:
        inner = values.copy()
        amount = max(0.0, 2.0 * smooth - 1.0)
        for _ in range(4):  # Upper half of Smoothness: even out the points.
            middle = 0.5 * (inner[:, :-2] + inner[:, 2:])
            inner[:, 1:-1] += 0.6 * amount * (middle - inner[:, 1:-1])
        padded = np.concatenate([2.0 * inner[:, :1] - inner[:, 1:2], inner, 2.0 * inner[:, -1:] - inner[:, -2:-1]],
                                axis=1)[:, :, None]
        curve = cubic(padded[:, :-3], padded[:, 1:-2], padded[:, 2:-1], padded[:, 3:], t)
        dense = straight + min(1.0, 2.0 * smooth) * (curve - straight)  # Lower half: from corners to curves.
        values = inner
    return np.concatenate([dense.reshape(len(values), -1), values[:, -1:]], axis=1)


def _cut(line, page):
    """The pieces of a line that are on the page."""
    a, d = line[:-1], np.diff(line, axis=0)
    first, last = np.zeros(len(a)), np.ones(len(a))
    for axis in (0, 1):
        p, step = a[:, axis], d[:, axis]
        moving = step != 0.0
        safe = np.where(moving, step, 1.0)
        t0, t1 = (0.0 - p) / safe, (page[axis] - p) / safe
        inside = (p >= 0.0) & (p <= page[axis])
        first = np.maximum(first, np.where(moving, np.minimum(t0, t1), np.where(inside, 0.0, 2.0)))
        last = np.minimum(last, np.where(moving, np.maximum(t0, t1), np.where(inside, 1.0, -1.0)))
    seen = first < last
    goes_on = seen[1:] & seen[:-1] & (first[1:] <= 0.0) & (last[:-1] >= 1.0)  # From one step to the next.
    starts = np.nonzero(seen & ~np.concatenate([[False], goes_on]))[0]
    stops = np.nonzero(seen & ~np.concatenate([goes_on, [False]]))[0]
    pieces = [np.concatenate([[a[n] + d[n] * first[n]], line[n + 1:m + 1],
                              [line[m + 1] if last[m] >= 1.0 else a[m] + d[m] * last[m]]])
              for n, m in zip(starts, stops)]
    limit = np.array(page)
    return [np.minimum(np.maximum(piece, 0.0), limit) for piece in pieces]


def _long_enough(line):
    d = np.diff(line, axis=0)
    return float((np.abs(d[:, 0]) + np.abs(d[:, 1])).sum()) >= SHORTEST_MM


def _stacked(art, lines):
    """Which band is over which (see overlap.order), from the bands' places before any modifier."""
    bands = int(lines.group[-1]) + 1
    starts = np.nonzero(np.diff(lines.group, prepend=-1))[0]
    # The first layer is on top; the ribbons of one layer are in any order.
    chance = uniform(art.seed, RIBBON_ORDER, np.arange(bands)) + lines.layer[starts]
    rank = np.empty(bands, dtype=np.int64)
    rank[np.argsort(chance, kind="stable")] = np.arange(bands)
    u = _divide(lines.u, 4, None)
    low, high = np.empty((bands, u.shape[1])), np.empty((bands, u.shape[1]))
    low[rank], high[rank] = np.minimum.reduceat(u, starts), np.maximum.reduceat(u, starts)
    over = order(art.seed, WEAVE, low, high, art["weave"] / 100.0)
    return over[rank][:, rank]


def effort(art):
    """How much work the drawing is, about: 1 is 0.1 s."""
    each = 3 + len(art.modifiers) + (12 if art["overlap"] == "Over and under" else 0)
    work = 0
    for own in map(art.layer, range(art["layers"])):
        work += own["key_lines"] * (own.lines_between() + 1) * (each + (6 if own["turbulence"] > 0 else 0))
    return work * max(art.page_mm()) * max(1.0, *art.scale()) / 600_000


def generate(art, draft=False, finest=0.0, check=lambda: None) -> Drawing:
    """The drawing of an artwork. For the screen only: `finest` is the closest distance between
    points (mm), and `draft` is the same drawing with few points and, when there are very many
    lines or modifiers, fewer lines. `check` is called often and may raise an error to stop the work."""
    page = art.page_mm()
    horizontal = art["direction"] == "Horizontal"
    across_mm, along_mm = (page[1], page[0]) if horizontal else page
    across_margin, along_margin = art["side_margin"], art["end_margin"]
    if horizontal:
        across_margin, along_margin = along_margin, across_margin
    if art["ends"] == "To page edge":
        along_margin = 0.0
    lines = _control_points(art, (across_margin, across_mm - across_margin), (along_margin, along_mm - along_margin))
    count = len(lines.u)
    solid = art["overlap"] == "Over and under"
    if solid:
        over = _stacked(art, lines)
    crowd = max(count / 500, count * (3 + len(art.modifiers)) / DRAFT_WORK) if draft else 1.0
    if crowd > 1.0:
        lines = lines.map(lambda value: value[::int(np.ceil(crowd))])
    strength = art["modifier_strength"] / 100.0
    active = [m for m in art.modifiers if m["strength"] > 0] if strength > 0.0 else []
    scale_along = art.scale()[0 if horizontal else 1]
    row_mm = (along_mm - 2.0 * along_margin) / (art["points"] - 1)
    step = 4.0 if draft else max(mods.finest_mm(active), finest) / max(1.0, *art.scale())
    steps = max(1, int(np.ceil(row_mm / step)))
    is_smooth = art["shape"] == "Smooth"
    smooth = art["smoothness"] / 100.0 if is_smooth else None
    u, v = _divide(lines.u, steps, smooth), _divide(lines.v, steps, smooth)
    shape = u.shape
    u, v = u.ravel(), v.ravel()
    for layer in range(art["layers"]):
        own = art.layer(layer)
        if own["turbulence"] > 0:
            first, last = np.searchsorted(lines.layer, (layer, layer + 1)) * shape[1]
            u[first:last], v[first:last] = carry(art.seed, u[first:last], v[first:last], across_mm, along_mm,
                                                 own["turbulence"], own["whirl_size"],
                                                 own["turbulence_growth"] / 100.0, check)
    if any(m.kind == "Calm" for m in active):
        u, v = mods.calm(active, horizontal, strength, u, v, _divide(lines.base_u, steps, None).ravel(),
                         _divide(lines.base_v, steps, None).ravel())
    mods.apply(active, horizontal, strength, u, v, check)
    xy = np.stack([v, u] if horizontal else [u, v], axis=-1).reshape(*shape, 2)
    if art.scale() != (1.0, 1.0) or art["move_x"] or art["move_y"]:
        xy = np.stack(art.place(xy[..., 0], xy[..., 1]), axis=-1)

    # What is not drawn: under another sheet, or where the text is.
    text, box = lettering(art)
    hidden = None
    parts = max(1, int(np.ceil(row_mm * scale_along / steps / 0.25)))
    if solid:
        z = _divide(lines.z, steps, smooth)
        cell = 1.0 if draft else 0.5 if finest else 0.25
        parts = max(1, int(np.ceil(row_mm * scale_along / steps / cell)))
        starts = np.nonzero(np.diff(lines.group, prepend=-1))[0]
        bands = lines.group[starts]  # A draft may have left out a narrow band.
        hidden = hidden_parts(xy, z, starts.tolist(), over[bands][:, bands], page, cell, parts, check)
    if box is not None:
        near = ((xy > np.array(box[:2]) - 5.0) & (xy < np.array(box[2:]) + 5.0)).all(axis=2).any(axis=1)
        if near.any():
            if hidden is None:
                hidden = np.zeros((len(xy), (shape[1] - 1) * parts), dtype=bool)
            hidden[near] |= in_box(xy[near], box, parts)

    outside = ((xy < 0.0) | (xy > np.array(page))).any(axis=(1, 2))
    covered = hidden.any(axis=1) if hidden is not None else np.zeros(len(xy), dtype=bool)
    out = []
    for number, line in enumerate(xy):  # Every other line backwards: short ways with the pen up.
        if number % 20 == 0:
            check()
        cover = hidden[number] if covered[number] else None
        if number % 2:
            line = line[::-1]
            cover = cover[::-1] if cover is not None else None
        pieces = [line] if cover is None else visible_pieces(line, tidy(cover, line, parts), parts)
        for piece in pieces:
            out += _cut(piece, page) if outside[number] else [piece]
    return Drawing([line for line in out if _long_enough(line)], page, is_smooth, text)
