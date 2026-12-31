"""SVG files: single pen lines in mm, with the artwork's settings inside."""
from __future__ import annotations

from html import escape, unescape
from pathlib import Path
import re

import numpy as np

from .generator import generate
from .settings import Artwork, SettingsError

CORNER_TOLERANCE_MM = 0.02   # Points this close to the straight line between others are left out.
CURVE_TOLERANCE_MM = 0.03    # Curves run this close to the generated points.
LONGEST_CURVE = 16           # Generated points per curve, at most.
_METADATA = re.compile(r'<metadata id="flow-line-generator">(.*?)</metadata>', re.S)


def _hundredths(points):
    return np.rint(np.asarray(points) * 100.0).astype(np.int64)


def _text(value):
    sign, value = ("-", -value) if value < 0 else ("", value)
    return f"{sign}{value // 100}.{value % 100:02d}"


def corners(line):
    """Indexes of the points needed to draw the line with straight pieces (Douglas-Peucker)."""
    keep, stack = {0, len(line) - 1}, [(0, len(line) - 1)]
    while stack:
        first, last = stack.pop()
        if last - first < 2:
            continue
        a, d = line[first], line[last] - line[first]
        rel = line[first + 1:last] - a
        size = d[0] * d[0] + d[1] * d[1]
        t = np.clip((rel[:, 0] * d[0] + rel[:, 1] * d[1]) / size, 0.0, 1.0) if size > 0 else np.zeros(len(rel))
        off = rel - t[:, None] * d
        off = off[:, 0] * off[:, 0] + off[:, 1] * off[:, 1]
        n = int(np.argmax(off))
        if off[n] > CORNER_TOLERANCE_MM ** 2:
            keep.add(first + 1 + n)
            stack += [(first, first + 1 + n), (first + 1 + n, last)]
    return sorted(keep)


def curves(line):
    """Cubic curves along the points: (start, control 1, control 2, end), each (n, 2)."""
    last = len(line) - 1
    slope = np.empty_like(line)  # Per point step.
    slope[1:-1] = 0.5 * (line[2:] - line[:-2])
    slope[0], slope[-1] = line[1] - line[0], line[-1] - line[-2]
    todo = [(i, min(i + LONGEST_CURVE, last)) for i in range(0, last, LONGEST_CURVE)]
    done = []
    while todo:
        ends = np.array(todo)
        i, j = ends[:, 0], ends[:, 1]
        h = (j - i)[:, None] / 3.0
        p0, p3 = line[i], line[j]
        p1, p2 = p0 + h * slope[i], p3 - h * slope[j]
        worst = np.zeros(len(todo))
        for part in np.arange(1, LONGEST_CURVE) / LONGEST_CURVE:
            at = i + np.rint((j - i) * part).astype(int)
            t = ((at - i) / (j - i))[:, None]
            r = 1.0 - t
            off = r * r * r * p0 + 3.0 * r * r * t * p1 + 3.0 * r * t * t * p2 + t * t * t * p3 - line[at]
            worst = np.maximum(worst, off[:, 0] * off[:, 0] + off[:, 1] * off[:, 1])
        good = (worst <= CURVE_TOLERANCE_MM ** 2) | (j - i < 2)
        done += [(int(i[n]), p0[n], p1[n], p2[n], p3[n]) for n in np.nonzero(good)[0]]
        todo = []
        for n in np.nonzero(~good)[0]:
            middle = int(i[n] + j[n]) // 2
            todo += [(int(i[n]), middle), (middle, int(j[n]))]
    done.sort(key=lambda curve: curve[0])
    return [np.array(column) for column in list(zip(*done))[1:]]


def _path(line, smooth, limit):
    if not smooth:
        return "M " + " L ".join(f"{_text(x)} {_text(y)}" for x, y in _hundredths(line[corners(line)]).tolist())
    start, c1, c2, end = curves(line)
    c1, c2 = (np.clip(c, 0.0, limit) for c in (c1, c2))
    numbers = _hundredths(np.concatenate([c1, c2, end], axis=1)).tolist()
    x, y = _hundredths(start[0]).tolist()
    return f"M {_text(x)} {_text(y)} " + " ".join("C " + " ".join(map(_text, row)) for row in numbers)


def to_svg(art, drawing=None) -> str:
    """The SVG text. The same artwork gives the same text, byte for byte."""
    drawing = drawing or generate(art)
    width, height = (f"{size:g}" for size in drawing.page)
    limit = np.array(drawing.page)
    out = ['<?xml version="1.0" encoding="UTF-8"?>',
           f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}mm" height="{height}mm" '
           f'viewBox="0 0 {width} {height}">',
           *([f"<title>{escape(art['name'].strip(), quote=False)}</title>"] if art["name"].strip() else []),
           *([f"<desc>Artist: {escape(art['artist'].strip(), quote=False)}</desc>"] if art["artist"].strip() else []),
           f'<metadata id="flow-line-generator">{escape(art.to_json(), quote=False)}</metadata>',
           f'<g fill="none" stroke="#000000" stroke-width="{art["line_width"]:g}" stroke-linecap="round" '
           'stroke-linejoin="round">']
    out += [f'<path d="{_path(line, drawing.smooth, limit)}"/>' for line in drawing.lines]
    out += [f'<path d="{_path(line, False, limit)}"/>' for line in drawing.text]
    return "\n".join(out + ["</g>", "</svg>", ""])


def save(path, art):
    """Writes the file only when all of it is ready, so a failed save never damages the old one."""
    path = Path(path)
    data = to_svg(art).encode("utf-8")
    part = path.with_name(path.name + ".part")
    try:
        part.write_bytes(data)
        part.replace(path)
    finally:
        part.unlink(missing_ok=True)


def load(path):
    """(artwork, generator version) from an SVG made by this tool."""
    found = _METADATA.search(Path(path).read_text(encoding="utf-8", errors="replace"))
    if not found:
        raise SettingsError("This SVG has no flow line generator settings, so it can't be edited here.")
    return Artwork.from_json(unescape(found.group(1)))
