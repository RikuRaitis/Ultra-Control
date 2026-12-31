"""Turbulence: carries the points along a random field of whirls, as smoke in air.

The field has no sources or drains, so lines are bent and curled but never bunched to a point.
"""
from __future__ import annotations

import numpy as np

from .exact import noise

STREAM = 40
CELLS = 8    # Grid cells for one whirl.


def carry(seed, u, v, size_across, size_along, distance, whirl, growth, check=lambda: None):
    """New (u, v): each point moved about `distance` mm through whirls of `whirl` mm. `growth` 0: the
    same everywhere; 1: nothing at the far end (the bottom), most at the start (the top)."""
    step = whirl / CELLS
    rows, columns = (int(np.ceil(size / step)) + 3 for size in (size_along, size_across))
    y, x = np.ogrid[:rows, :columns]
    y, x = y / CELLS, x / CELLS
    hill = noise(seed, STREAM, x, y) + 0.35 * noise(seed, STREAM + 1, 2.1 * x, 2.1 * y)
    # Along the contour lines of the hills: (dh/dv, -dh/du).
    across = np.zeros_like(hill)
    along = np.zeros_like(hill)
    across[1:-1] = (hill[2:] - hill[:-2]) * (CELLS / 4.0)
    along[:, 1:-1] = -(hill[:, 2:] - hill[:, :-2]) * (CELLS / 4.0)
    up = np.minimum(np.maximum(1.0 - v / size_along, 0.0), 1.0)
    amount = distance * (1.0 - growth + growth * up * up * 1.6)
    steps = min(max(8, int(np.ceil(5.0 * distance / whirl))), 40)
    u, v = u.copy(), v.copy()
    for _ in range(steps):
        check()
        x = np.minimum(np.maximum(u / step, 0.0), columns - 1.001)
        y = np.minimum(np.maximum(v / step, 0.0), rows - 1.001)
        i, j = x.astype(np.int64), y.astype(np.int64)
        s, t = x - i, y - j
        at = j * columns + i
        for field, target in ((across.ravel(), u), (along.ravel(), v)):
            near = field[at] + (field[at + 1] - field[at]) * s
            far = field[at + columns] + (field[at + columns + 1] - field[at + columns]) * s
            target += (near + (far - near) * t) * amount / steps
    return u, v
