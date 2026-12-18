"""Estimated pen track (v2, 2026-12-18): the drawing moves as the controller is likely to draw
them on the paper with the current settings, from the few measurements on paper so far. An
estimate to compare settings (stop, blend or round a corner; slow or fast), not exact mm.

Two effects:
- Corners: a blended join (pass motion @P) or a rounded one (numeric pass @n) is cut by a curve
  that starts `s` mm before the corner and ends `s` mm after it (a quadratic Bezier with the
  corner as its control point): it passes s × sin(turn / 2) / 2 from the corner, 0.354 × s for
  a 90° corner. @n: s = n mm (T10, 2026-12-08: 0.354 × n mm from a 90° corner at 10%). @P: s from
  the stopping length v² / a (speed and acceleration of the run), fitted to the photos of T14
  (30 mm lines; C3 2026-12-17 and P1–P5 2026-12-18): a 90° corner cut about 1 mm at 10%
  (80 mm/s, 550 mm/s²), 3–5 mm at 20% (the two days apart), 4–6.5 mm from 30%, where the
  blend takes the whole half move; 10% speed with 30% acceleration nearly sharp. The cut grows
  as (v² / a) ** 2.1 up to half the move. A stop leaves the corner exact.
  A corner's speed is at most what its moves allow from a standstill: v² ≤ a × the shorter
  move's length (a short move never reaches the draw speed).
- Bends: arcs and free curves are drawn inside the curve, by K × v² / radius on gentle bends
  (servo lag; the draw speed tooltip's arcs: within 0.5 mm at 80 mm/s, 2.5–3.6 mm inside at
  400 mm/s on radii of 10–20 mm). Done as a smoothing of the stroke along its length (a Gaussian
  of sigma = v × sqrt(2K)), weighted to the curved moves: it never spikes at the joins between
  moves and saturates on tight bends. Lines, and free curves of two points, stay straight.

Measured but not modelled (2026-12-18, ±0.5 mm from photos): a hairpin (170°) is cut about
1.5× the model, as the blends of neighbouring corners on 30 mm lines overlap (the pen stays
1–3 mm inside the middle lines); circles r10 were about 0.9 mm inside at 10% and 20% (the model:
0.2 and 0.7), the 10% figure not explained. Not measured: how much a curve's own speed drops
on a tight bend."""
from __future__ import annotations

import math

import numpy as np

CORNER_REF_Q_MM = 80.0 ** 2 / 550.0  # v² / a of the 10% C3 run (80 mm/s, 550 mm/s²) ...
CORNER_REF_CUT_MM = 1.0              # ... which cut a 90° corner by about this much.
CORNER_POWER = 2.1                   # 20% (2× v² / a) cut 3 mm (C3) and 5 mm (P1, 12-18): 4.3.
NUMERIC_PASS_MM_PER_N = 1.0          # @n: the blend starts n mm before the corner (T10).
BEND_LAG_S2 = 2.8e-4                 # Inside a bend by this × v² / radius (s², arcs at 400 mm/s).
BEND_MAX_SAMPLES = 20000             # Points of a stroke resampled for the bend smoothing, at most.
MIN_TURN_DEG = 1.0                   # Gentler joins are left as they are.
CURVE_POINTS = 12                    # Points on each corner curve.
_SIN45_HALF = math.sin(math.radians(45.0)) / 2.0


def blend_start_mm(blend, speed_mm_s, accel_mm_s2):
    """How far before (and after) a corner the pen leaves the drawn line: `blend` True for
    pass motion @P, an int n for numeric pass @n; 0 for a stop."""
    if blend is True:
        q = speed_mm_s ** 2 / max(accel_mm_s2, 1e-6)
        cut_90 = CORNER_REF_CUT_MM * (q / CORNER_REF_Q_MM) ** CORNER_POWER
        return cut_90 / _SIN45_HALF
    if blend is False or blend is None:
        return 0.0
    return float(blend) * NUMERIC_PASS_MM_PER_N


def corner_cut_mm(turn_deg, start_mm):
    """How far the pen passes from a corner that turns `turn_deg`, the blend starting
    `start_mm` before it."""
    return start_mm * math.sin(math.radians(turn_deg) / 2.0) / 2.0


def _lengths(points):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))])


def _at(points, distance, along):
    """The point `along` mm along the polyline (`distance`: its running lengths)."""
    k = int(np.clip(np.searchsorted(distance, along), 1, len(points) - 1))
    span = distance[k] - distance[k - 1]
    f = 0.0 if span <= 0 else (along - distance[k - 1]) / span
    return points[k - 1] + (points[k] - points[k - 1]) * f


def _gaussian(values, sigma_samples, mode, **kw):
    """`values` (n, k) smoothed along axis 0 by a Gaussian of `sigma_samples` samples."""
    reach = int(3 * sigma_samples) + 1
    offsets = np.arange(-reach, reach + 1)
    kernel = np.exp(-0.5 * (offsets / sigma_samples) ** 2)
    kernel /= kernel.sum()
    padded = np.pad(values, ((reach, reach), (0, 0)), mode=mode, **kw)
    return np.stack([np.convolve(padded[:, j], kernel, mode="valid") for j in range(values.shape[1])], axis=1)


def _inside_bends(points, curved, speed_mm_s):
    """`points` (one stroke) drawn inside its bends: smoothed along the stroke by a Gaussian of
    sigma = v × sqrt(2 × BEND_LAG_S2), which moves a circle of radius r inside by
    r × (1 − exp(−sigma² / 2r²)), about BEND_LAG_S2 × v² / r on gentle bends. `curved`: one
    weight per segment, 1 on arcs and free curves, 0 on lines (smoothed too, so the shift fades
    in and out). The stroke's ends stay (odd reflection)."""
    sigma = speed_mm_s * math.sqrt(2.0 * BEND_LAG_S2)
    distance = _lengths(points)
    total = distance[-1]
    if sigma < 0.05 or total <= 0 or not np.any(curved):
        return points
    step = max(sigma / 6.0, total / BEND_MAX_SAMPLES, 0.02)
    count = int(total / step) + 2
    along = np.linspace(0.0, total, count)
    sampled = np.stack([np.interp(along, distance, points[:, j]) for j in range(points.shape[1])], axis=1)
    segment = np.clip(np.searchsorted(distance, along, side="right") - 1, 0, len(curved) - 1)
    weight = np.asarray(curved, dtype=float)[segment][:, None]
    sigma_samples = sigma * (count - 1) / total
    shift = (_gaussian(sampled, sigma_samples, "reflect", reflect_type="odd") - sampled) \
        * _gaussian(weight, sigma_samples, "edge")
    return points + np.stack([np.interp(distance, along, shift[:, j]) for j in range(points.shape[1])], axis=1)


def estimate_pen_track(pieces, speed_mm_s, accel_mm_s2):
    """Estimated pen polylines (mm) on the paper.

    `pieces`: the drawing moves on the paper in order, (kind, points (k, 3) mm, blend after it):
    kind "linear", "arc" or "spline"; blend True (@P), an int n (@n) or False (it stops at its
    end). A piece that starts where the one before ended continues its stroke."""
    strokes, current = [], None
    for kind, points, blend in pieces:
        points = np.asarray(points, dtype=float)
        if len(points) < 2:
            continue
        curved = [1.0 if kind in ("arc", "spline") and len(points) > 2 else 0.0] * (len(points) - 1)
        if current is not None and np.allclose(current["points"][-1], points[0], atol=1e-6):
            current["joins"].append((len(current["points"]) - 1, current["blend"]))
            current["points"] = np.vstack([current["points"], points[1:]])
            current["curved"].extend(curved)
        else:
            current = {"points": points, "joins": [], "curved": curved}
            strokes.append(current)
        current["blend"] = blend
    return [_round_corners(_inside_bends(stroke["points"], stroke["curved"], speed_mm_s), stroke["joins"],
                           speed_mm_s, accel_mm_s2) for stroke in strokes]


def _round_corners(points, joins, speed_mm_s, accel_mm_s2):
    """`points` with each blended join (index, blend) cut by its corner curve."""
    distance = _lengths(points)
    marks = [0.0] + [distance[index] for index, _ in joins] + [distance[-1]]
    cuts = []  # (from mm, to mm, curve points)
    for number, (index, blend) in enumerate(joins, 1):
        before, after = marks[number] - marks[number - 1], marks[number + 1] - marks[number]
        # A short move never reaches the draw speed: v² ≤ a × its length.
        speed = min(speed_mm_s, math.sqrt(max(accel_mm_s2, 0.0) * min(before, after)))
        start = blend_start_mm(blend, speed, accel_mm_s2)
        if start <= 0 or index <= 0 or index >= len(points) - 1:
            continue
        incoming = points[index] - _at(points, distance, max(distance[index] - 0.05, 0.0))
        outgoing = _at(points, distance, min(distance[index] + 0.05, distance[-1])) - points[index]
        lengths = np.linalg.norm(incoming) * np.linalg.norm(outgoing)
        if lengths <= 0:
            continue
        turn = math.degrees(math.acos(float(np.clip(incoming @ outgoing / lengths, -1.0, 1.0))))
        if turn < MIN_TURN_DEG:
            continue
        # Never past the middle of the move on either side (the next corner may use the rest).
        start = min(start, before / 2.0, after / 2.0)
        if start <= 1e-6:
            continue
        here = distance[index]
        p0, p2, corner = _at(points, distance, here - start), _at(points, distance, here + start), points[index]
        t = np.linspace(0.0, 1.0, CURVE_POINTS)[:, None]
        curve = (1 - t) ** 2 * p0 + 2 * (1 - t) * t * corner + t ** 2 * p2
        cuts.append((here - start, here + start, curve))
    if not cuts:
        return points
    # The points between the cuts, each cut's curve in place of the points it spans.
    out, after = [], -1.0
    for begin, end, curve in cuts:
        out.append(points[(distance > after) & (distance < begin)])
        out.append(curve)
        after = end
    out.append(points[distance > after])
    return np.vstack(out)
