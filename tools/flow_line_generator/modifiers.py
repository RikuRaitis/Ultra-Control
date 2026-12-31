"""What each modifier does to the points of the lines.

Points are (u, v) in mm: u across the lines and v along them. A modifier works inside an ellipse
and fades to nothing at its edge.
"""
from __future__ import annotations

import numpy as np

from .exact import PI, cos, radians, sin
from .settings import MAX_MODIFIERS, MODIFIER_TYPES, Modifier

PUSH_SHARE = 0.6    # Full strength moves lines this share of the radius.
WAVE_SHARE = 0.35   # Full strength makes ripples this high against their length.


def _weight(t, falloff):
    """1 at the centre, 0 at the edge; t = (distance / radius)². Both curves are
    smooth at the edge, and gentle enough that Pinch and Spread never swap lines."""
    f = 1.0 - t
    f2 = f * f
    return (1.0 - falloff) * f2 + falloff * f2 * f2 * f2


class _Area:
    """The points of `u`, `v` (flat arrays) inside a modifier, in its own axes: a across, b along."""

    def __init__(self, modifier, horizontal, strength, u, v):
        values = modifier.values
        self.centre = (values["y"], values["x"]) if horizontal else (values["x"], values["y"])
        self.turn = -1.0 if horizontal else 1.0  # Swapping x and y mirrors the page.
        angle = self.turn * radians(values.get("angle", 0))
        self.c, self.s = float(cos(angle)), float(sin(angle))
        radius, stretch = values["radius"], values.get("stretch", 100) / 100.0
        reach = radius * max(stretch, 1.0)
        du, dv = u - self.centre[0], v - self.centre[1]
        near = np.nonzero((np.abs(du) < reach) & (np.abs(dv) < reach))[0]
        a = du[near] * self.c + dv[near] * self.s
        b = dv[near] * self.c - du[near] * self.s
        t = (a * a + (b / stretch) * (b / stretch)) / (radius * radius)
        inside = t < 1.0
        self.index, self.a, self.b = near[inside], a[inside], b[inside]
        self.weight = _weight(t[inside], values["falloff"] / 100.0) * (values["strength"] / 100.0 * strength)


def calm(modifiers, horizontal, strength, u, v, base_u, base_v):
    """Calm modifiers: move the points towards their undisturbed places."""
    keep = np.ones_like(u)
    for modifier in modifiers:
        if modifier.kind == "Calm":
            area = _Area(modifier, horizontal, strength, base_u, base_v)
            keep[area.index] *= 1.0 - np.minimum(area.weight, 1.0)
    return base_u + (u - base_u) * keep, base_v + (v - base_v) * keep


def apply(modifiers, horizontal, strength, u, v, check=lambda: None):
    """All other modifiers, one after the other. Changes `u` and `v`. `check` is called before each."""
    for modifier in modifiers:
        check()
        kind = modifier.kind
        if kind == "Calm":
            continue
        area = _Area(modifier, horizontal, strength, u, v)
        a, b, weight = area.a, area.b, area.weight
        if not len(a):
            continue
        if kind == "Swirl":
            angle = weight * PI * area.turn * (1.0 if modifier["clockwise"] else -1.0)
            c, s = cos(angle), sin(angle)
            a, b = a * c - b * s, a * s + b * c
        elif kind == "Pinch":
            a = a * (1.0 - np.minimum(weight, 1.0))
        elif kind == "Spread":
            a = a * (1.0 + weight)
        elif kind == "Fold":
            a = a * (1.0 - 2.0 * weight)
        elif kind == "Push":
            a = a + weight * modifier["radius"] * PUSH_SHARE
        elif kind == "Wave":
            length = modifier["wavelength"]
            a = a + weight * WAVE_SHARE * length * sin(2.0 * PI * b / length + radians(modifier["phase"]))
        u[area.index] = area.centre[0] + a * area.c - b * area.s
        v[area.index] = area.centre[1] + a * area.s + b * area.c


def finest_mm(modifiers):
    """The distance between points that shows every modifier well."""
    step = 1.0
    for modifier in modifiers:
        if modifier.kind == "Swirl":
            step = min(step, 0.5)
        elif modifier.kind == "Wave":
            step = min(step, max(modifier["wavelength"] / 16.0, 0.3))
    return step


def scatter(artwork, count, kind=None):
    """Adds `count` modifiers in places from the seed. `kind` None: a mix of all types. More
    scattered later land in new places. Returns the number added."""
    from .exact import uniform
    width, height = artwork.page_mm()
    first = len(artwork.modifiers)
    count = max(0, min(count, MAX_MODIFIERS - first))
    kinds = list(MODIFIER_TYPES)
    for number in range(first, first + count):
        r = [float(x) for x in uniform(artwork.seed, 900, number, np.arange(12))]
        name = kind or kinds[int(r[0] * len(kinds))]
        values = {"x": width * (0.08 + 0.84 * r[1]), "y": height * (0.08 + 0.84 * r[2]),
                  "radius": min(width, height) * (0.07 + 0.16 * r[3]), "strength": 40 + 60 * r[4],
                  "falloff": 60 * r[5], "angle": 90 * r[6] - 45 if name != "Push" else 360 * r[6] - 180,
                  "stretch": 80 + 120 * r[7], "clockwise": r[8] < 0.5, "wavelength": 6 + 18 * r[9],
                  "phase": 360 * r[10]}
        artwork.modifiers.append(Modifier(name, values))
    return count
