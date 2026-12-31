"""Random numbers and maths that give the same bits on every computer.

Only + - * / and square root are exactly defined by IEEE 754. numpy's sin and power, and its random
generators, may differ between versions and processors, so this module has its own.
"""
from __future__ import annotations

import numpy as np

PI = 3.141592653589793


def _mix(x):
    """splitmix64: scrambles 64-bit integers."""
    x = (x ^ (x >> np.uint64(30))) * np.uint64(0xBF58476D1CE4E5B9)
    x = (x ^ (x >> np.uint64(27))) * np.uint64(0x94D049BB133111EB)
    return x ^ (x >> np.uint64(31))


def uniform(seed, stream, i, j=0):
    """Random numbers 0 ≤ r < 1, one for each (i, j). `stream` keeps the uses apart: a change in
    one setting never reshuffles the random numbers of another."""
    i, j = np.broadcast_arrays(np.atleast_1d(i), np.atleast_1d(j))
    x = np.full(i.shape, seed, dtype=np.uint64)
    for part in (np.full(i.shape, stream), i, j):
        x = _mix(x + np.uint64(0x9E3779B97F4A7C15) + part.astype(np.int64).astype(np.uint64))
    return (x >> np.uint64(11)).astype(np.float64) * 2.0 ** -53


def signed(seed, stream, i, j=0):
    """Random numbers -1 ≤ r < 1."""
    return 2.0 * uniform(seed, stream, i, j) - 1.0


def cubic(p0, p1, p2, p3, t):
    """Catmull-Rom curve from p1 (t = 0) to p2 (t = 1)."""
    return p1 + 0.5 * t * (p2 - p0 + t * (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3 + t * (3.0 * (p1 - p2) + p3 - p0)))


def noise(seed, stream, across, along):
    """Smooth random surface, about -1…1, with one random value per whole number both ways."""
    across, along = np.broadcast_arrays(np.asarray(across, float), np.asarray(along, float))
    i, j = np.floor(across), np.floor(along)
    s, t = across - i, along - j
    s = s * s * (3.0 - 2.0 * s)
    row = [cubic(*(signed(seed, stream, i + di, j + dj) for dj in (-1, 0, 1, 2)), t) for di in (0, 1)]
    return row[0] + (row[1] - row[0]) * s


def sin(x):
    x = np.asarray(x, float)
    n = np.rint(x / PI)
    r = x - n * PI
    r2 = r * r
    y = 1.0
    for k in (16, 14, 12, 10, 8, 6, 4, 2):  # Taylor series; error below 1e-11 for |r| ≤ π/2.
        y = 1.0 - y * r2 / (k * (k + 1))
    return np.where(n % 2.0 == 0.0, r * y, -r * y)


def cos(x):
    return sin(np.asarray(x, float) + PI / 2.0)


def radians(degrees):
    return degrees * (PI / 180.0)
