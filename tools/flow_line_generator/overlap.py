"""Over and under: which parts of the lines are hidden by the sheets above them.

The space between neighbouring lines of a sheet or ribbon (a band) is a solid surface. Each band is
drawn into a fine grid over the page, and lines of the bands under it are hidden there. Inside one
band the surface has a height, so that a curled ribbon hides its own back.
"""
from __future__ import annotations

import numpy as np

from .exact import uniform

TOLERANCE = 0.15       # A surface doesn't hide lines this little below it: they are its own.
NOTHING = -1e9
CHUNK = 400_000        # Points drawn into the grid at a time.
SHORT_SEEN_MM = 2.5    # Shorter visible pieces are left out …
SHORT_HIDDEN_MM = 1.0  # … and shorter gaps are closed.


def order(seed, stream, low, high, weave):
    """Which band is over which: over[b, a, row] is True where band b hides band a. `low` and `high`
    are the bands' edges, (bands, rows). Without weave the first band is on top everywhere. With
    weave two bands change places from one crossing to the next, never in the middle of one."""
    bands, rows = low.shape
    over = np.broadcast_to(np.triu(np.ones((bands, bands), dtype=bool), 1)[..., None], (bands, bands, rows)).copy()
    if weave <= 0.0:
        return over
    meet = (low[:, None] < high[None]) & (low[None] < high[:, None])
    for a in range(bands):
        for b in np.nonzero(meet[a].any(axis=1))[0].tolist():
            if b <= a:
                continue
            crossings = _runs(meet[a, b])
            chance = uniform(seed, stream, a * bands + b, np.arange(len(crossings) + 1))
            for number, (first, last) in enumerate(crossings):
                if (number + int(chance[-1] * 2.0)) % 2 or chance[number] >= weave:
                    continue
                part = slice(first, last)
                # Not when a third band would be under a and over b: then all three would be hidden.
                if (over[a, :, part] & over[:, b, part] & meet[a, :, part] & meet[:, b, part]).any():
                    continue
                part = slice(max(first - 2, 0), last + 2)
                over[a, b, part], over[b, a, part] = False, True
    return over


def hidden_parts(xy, z, starts, over, page, cell, parts, check=lambda: None):
    """(lines, steps × parts): True where that part of a line is under a surface. `starts`: the first
    line of each band; `over` from order()."""
    count, steps = xy.shape[0], xy.shape[1] - 1
    columns = int(np.ceil(page[0] / cell)) + 1
    rows = int(np.ceil(page[1] / cell)) + 1
    cells = np.zeros((count, steps * parts), dtype=np.int32)
    height = np.zeros((count, steps * parts))
    for part in range(parts):
        t = (part + 0.5) / parts
        point = xy[:, :-1] + (xy[:, 1:] - xy[:, :-1]) * t
        height[:, part::parts] = z[:, :-1] + (z[:, 1:] - z[:, :-1]) * t
        x = np.clip(np.floor(point[..., 0] / cell), 0, columns - 1)
        y = np.clip(np.floor(point[..., 1] / cell), 0, rows - 1)
        cells[:, part::parts] = y * columns + x
    hidden = np.zeros(cells.shape, dtype=bool)
    row = ((np.arange(steps * parts) + 0.5) / (steps * parts) * (over.shape[2] - 1) + 0.5).astype(np.int64)
    ends = [*starts[1:], count]
    for b, (first, last) in enumerate(zip(starts, ends)):
        grid = height_grid(xy[first:last], z[first:last], page, cell, check).ravel()
        hidden[first:last] |= grid[cells[first:last]] > height[first:last] + TOLERANCE
        covered = grid > NOTHING
        for a, (start, stop) in enumerate(zip(starts, ends)):
            if a != b and over[b, a].any():
                hidden[start:stop] |= covered[cells[start:stop]] & over[b, a][row]
    return hidden


def height_grid(xy, z, page, cell, check=lambda: None):
    """The highest surface in each cell, or NOTHING; surfaces between all neighbouring lines."""
    columns, rows = (int(np.ceil(size / cell)) + 1 for size in page)
    grid = np.full(columns * rows, NOTHING)
    p = np.concatenate([xy, z[..., None]], axis=2)
    a, b, c, d = (side.reshape(-1, 3) for side in (p[:-1, :-1], p[1:, :-1], p[:-1, 1:], p[1:, 1:]))
    low = np.minimum(np.minimum(a, b), np.minimum(c, d))
    high = np.maximum(np.maximum(a, b), np.maximum(c, d))
    on_page = ((high[:, :2] >= 0.0) & (low[:, :2] <= np.array(page))).all(axis=1)
    a, b, c, d = a[on_page], b[on_page], c[on_page], d[on_page]

    def parts(*sides):
        longest = np.maximum(*(np.maximum(np.abs(s[:, 0]), np.abs(s[:, 1])) for s in sides))
        return np.maximum(np.ceil(longest / (0.8 * cell)), 1.0).astype(np.int64)
    across, along = parts(b - a, d - c), parts(c - a, d - b)
    ends = np.cumsum(across * along)
    start = 0
    while start < len(a):
        check()
        done = ends[start - 1] if start else 0
        stop = max(start + 1, int(np.searchsorted(ends, done + CHUNK, side="right")))
        counts = (across * along)[start:stop]
        n = np.repeat(np.arange(start, stop), counts)
        k = np.arange(len(n)) - np.repeat(ends[start:stop] - counts - done, counts)
        s = ((k // along[n] + 0.5) / across[n])[:, None]
        t = ((k % along[n] + 0.5) / along[n])[:, None]
        near = a[n] + (b[n] - a[n]) * s
        point = near + (c[n] + (d[n] - c[n]) * s - near) * t
        x, y = np.floor(point[:, 0] / cell), np.floor(point[:, 1] / cell)
        inside = (x >= 0) & (y >= 0) & (x < columns) & (y < rows)
        np.maximum.at(grid, (y[inside] * columns + x[inside]).astype(np.int64), point[inside, 2])
        start = stop
    return grid.reshape(rows, columns)


def in_box(xy, box, parts):
    """(lines, steps × parts): True where that part of a line is inside the box."""
    out = np.zeros((xy.shape[0], (xy.shape[1] - 1) * parts), dtype=bool)
    left, top, right, bottom = box
    for part in range(parts):
        point = xy[:, :-1] + (xy[:, 1:] - xy[:, :-1]) * ((part + 0.5) / parts)
        out[:, part::parts] = ((point[..., 0] > left) & (point[..., 0] < right)
                               & (point[..., 1] > top) & (point[..., 1] < bottom))
    return out


def tidy(hidden, line, parts):
    """Without specks: very short gaps closed, then very short visible pieces left out."""
    step = np.repeat(np.abs(np.diff(line, axis=0)).sum(axis=1) / parts, parts)
    way = np.concatenate([[0.0], np.cumsum(step)])
    hidden = hidden.copy()
    for value, shortest in ((True, SHORT_HIDDEN_MM), (False, SHORT_SEEN_MM)):
        for first, last in _runs(hidden == value):
            if way[last] - way[first] < shortest:
                hidden[first:last] = not value
    return hidden


def _runs(flags):
    """[(first, one past the last)] of each row of True values."""
    change = np.diff(np.concatenate([[0], flags.astype(np.int8), [0]]))
    return list(zip(np.nonzero(change == 1)[0].tolist(), np.nonzero(change == -1)[0].tolist()))


def visible_pieces(line, hidden, parts):
    """The pieces of a line that are not hidden."""
    out = []
    for first, last in _runs(~hidden):
        i, j = -(-first // parts), last // parts  # The line's own points in the piece.
        piece = [line[i:j + 1]]
        if first % parts:
            n = first // parts
            piece.insert(0, (line[n] + (line[n + 1] - line[n]) * ((first % parts) / parts))[None])
        if last % parts:
            piece.append((line[j] + (line[j + 1] - line[j]) * ((last % parts) / parts))[None])
        out.append(np.concatenate(piece))
    return out
