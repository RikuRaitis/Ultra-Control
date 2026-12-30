"""Text plotting (Text tab, user, 2026-12-18): text laid out as pen strokes in mm, written as an
SVG drawing for the Plotter.

Single-line fonts are the Hershey fonts (fonts/hershey; hershey.txt has their notice): the pen
draws each stroke once. Outline fonts are the computer's own fonts, traced around each letter
(for large text), optionally filled with a pattern letter by letter (text_fill.py). Sizes are cap
heights in mm: the height of a capital H.
"""
from __future__ import annotations

from dataclasses import dataclass, field, asdict
from functools import lru_cache
from pathlib import Path
import math

import numpy as np

from .text_fill import FILL_INSET_MM, FILLS, fill_strokes

FONT_DIR = Path(__file__).resolve().parents[1] / "fonts" / "hershey"
# Single-line families: (regular, bold, italic, bold italic) font files; None: the regular one,
# slanted for italic (ITALIC_SLANT), as it is for bold.
FAMILIES = {
    "Sans": ("futural", "futuram", None, None),
    "Serif": ("timesr", "timesrb", "timesi", "timesib"),
    "Script": ("scripts", "scriptc", None, None),
    "Cursive": ("cursive", None, None, None),
    "Gothic": ("gothiceng", None, None, None),
}
OUTLINE = "outline:"  # A family "outline:Arial" is the computer's font Arial, traced.
ITALIC_SLANT = 0.21  # x += slant × height above the baseline (about 12°).
LINE_PITCH = 1.6  # Baseline to baseline, in cap heights, at line spacing 1.
ALIGNS = ("left", "center", "right")
# Letters made of an ASCII letter and a mark above it: (base, mark).
ACCENTED = {"ä": ("a", "dots"), "ö": ("o", "dots"), "ü": ("u", "dots"), "Ä": ("A", "dots"),
            "Ö": ("O", "dots"), "Ü": ("U", "dots"), "å": ("a", "ring"), "Å": ("A", "ring"),
            "é": ("e", "acute"), "É": ("E", "acute")}


@dataclass
class Run:
    """Text in one style."""
    text: str
    family: str = "Sans"
    size_mm: float = 10.0
    bold: bool = False
    italic: bool = False
    fill: str = "none"  # Outline fonts: a FILLS pattern inside each letter.
    fill_spacing_mm: float = 1.0
    fill_angle_deg: float = 45.0
    fill_inset_mm: float = FILL_INSET_MM  # Fill lines end this far inside the outline.


@dataclass
class Paragraph:
    runs: list = field(default_factory=list)
    align: str = "left"


@dataclass
class Glyph:
    left: float
    right: float
    strokes: list  # (N, 2) arrays, font units, y down.


@dataclass
class Layout:
    strokes: list  # (N, 2) arrays, mm, y up, the text's lower left corner at (0, 0).
    width_mm: float
    height_mm: float
    missing: str  # Characters the fonts don't have (left out).


def _parse_jhf(text):
    """{character: Glyph} of a Hershey .jhf font: one glyph per line from ASCII 32 on."""
    glyphs = {}
    for number, line in enumerate(row for row in text.splitlines() if row.strip()):
        count = int(line[5:8])
        data = line[8:8 + 2 * count]
        coords = [(ord(data[i]) - ord("R"), ord(data[i + 1]) - ord("R")) for i in range(0, len(data) - 1, 2)]
        if not coords:
            continue
        (left, right), points = coords[0], coords[1:]
        strokes, current = [], []
        for x, y in points:
            if (x, y) == (-50, 0):  # " R": pen up.
                if len(current) > 1:
                    strokes.append(np.array(current, float))
                current = []
            else:
                current.append((x, y))
        if len(current) > 1:
            strokes.append(np.array(current, float))
        elif len(current) == 1:  # A dot: a tiny stroke so the pen comes down.
            strokes.append(np.array([current[0], current[0]], float))
        glyphs[chr(32 + number)] = Glyph(float(left), float(right), strokes)
    return glyphs


@lru_cache(maxsize=None)
def load_font(name):
    """{character: Glyph}, with cap height and baseline (font units) as glyphs '_cap', '_base'."""
    glyphs = _parse_jhf((FONT_DIR / f"{name}.jhf").read_text(encoding="ascii"))
    h = np.vstack(glyphs["H"].strokes)
    return glyphs, float(h[:, 1].max() - h[:, 1].min()), float(h[:, 1].max())


def _font_for(family, bold, italic):
    """(font file, slant) for a single-line family and style."""
    files = FAMILIES.get(family, FAMILIES["Sans"])
    regular, heavy, slanted, both = files
    if italic and bold and both:
        return both, 0.0
    if italic and slanted and not bold:
        return slanted, 0.0
    name = (heavy or regular) if bold else regular
    return name, ITALIC_SLANT if italic else 0.0


def _circle(cx, cy, r, count=10):
    angle = np.linspace(0.0, 2 * math.pi, count + 1)
    return np.column_stack([cx + r * np.cos(angle), cy + r * np.sin(angle)])


def _accented(glyphs, cap, char):
    """The glyph of an accented letter: its base letter and the mark above (font units, y down)."""
    base, mark = ACCENTED[char]
    glyph = glyphs.get(base)
    if glyph is None:
        return None
    points = np.vstack(glyph.strokes)
    top, middle = points[:, 1].min(), (points[:, 0].min() + points[:, 0].max()) / 2
    gap = 0.22 * cap
    if mark == "dots":
        spread, r = 0.17 * cap, 0.06 * cap
        extra = [_circle(middle - spread, top - gap, r), _circle(middle + spread, top - gap, r)]
    elif mark == "ring":
        r = 0.1 * cap
        extra = [_circle(middle, top - 0.08 * cap - r, r, 14)]
    else:  # acute
        extra = [np.array([[middle - 0.05 * cap, top - 0.12 * cap], [middle + 0.15 * cap, top - 0.35 * cap]])]
    return Glyph(glyph.left, glyph.right, list(glyph.strokes) + extra)


def _single_line_run(run):
    """(strokes in mm with y up, the baseline at 0 and the run starting at x 0; advance mm; missing)."""
    name, slant = _font_for(run.family, run.bold, run.italic)
    glyphs, cap, base = load_font(name)
    scale = run.size_mm / cap
    strokes, x, missing = [], 0.0, ""
    for char in run.text:
        glyph = glyphs.get(char)
        if glyph is None and char in ACCENTED:
            glyph = _accented(glyphs, cap, char)
        if glyph is None:
            missing += char
            glyph = glyphs.get("?")
            if glyph is None:
                continue
        for stroke in glyph.strokes:
            px = (stroke[:, 0] - glyph.left) * scale + x
            py = (base - stroke[:, 1]) * scale
            strokes.append(np.column_stack([px + slant * py, py]))
        x += (glyph.right - glyph.left) * scale
    return strokes, x, missing


def _outline_font(family, bold, italic):
    from PySide6.QtGui import QFont, QFontMetricsF
    font = QFont(family[len(OUTLINE):])
    font.setPixelSize(200)  # Large, then scaled: the outlines keep their detail.
    font.setBold(bold)
    font.setItalic(italic)
    metrics = QFontMetricsF(font)
    return font, metrics, metrics.capHeight() or metrics.ascent() * 0.7


def _outlines(font, scale, text, x=0.0):
    """Closed outlines (mm, y up) of text written at x (font pixels)."""
    from PySide6.QtGui import QPainterPath, QTransform
    path = QPainterPath()
    path.addText(x, 0.0, font, text)
    out = []
    for polygon in path.toSubpathPolygons(QTransform()):
        points = np.array([(p.x(), p.y()) for p in polygon], float)
        if len(points) > 1:
            if not np.allclose(points[0], points[-1]):
                points = np.vstack([points, points[:1]])
            out.append(np.column_stack([points[:, 0] * scale, -points[:, 1] * scale]))
    return out


@lru_cache(maxsize=4096)
def _filled_letter(family, bold, italic, size_mm, char, fill, spacing_mm, angle_deg, inset_mm=FILL_INSET_MM):
    """One letter at x 0: its fill strokes, then its outline (mm). Cached: the fill takes time."""
    font, _, cap = _outline_font(family, bold, italic)
    letter = _outlines(font, size_mm / cap, char)
    return tuple(fill_strokes(letter, fill, spacing_mm, angle_deg, inset_mm) + letter)


def _outline_run(run):
    """As _single_line_run, for a computer font: each letter's outline as closed lines (Qt); with a
    fill, letter by letter: each letter's fill first and its outline over the fill's ends."""
    font, metrics, cap = _outline_font(run.family, run.bold, run.italic)
    scale = run.size_mm / cap
    advance = metrics.horizontalAdvance(run.text) * scale
    if run.fill not in FILLS or run.fill == "none":
        return _outlines(font, scale, run.text), advance, ""
    strokes = []
    for number, char in enumerate(run.text):
        if char.isspace():
            continue
        x = metrics.horizontalAdvance(run.text[:number]) * scale
        letter = _filled_letter(run.family, run.bold, run.italic, float(run.size_mm), char, run.fill,
                                float(run.fill_spacing_mm), float(run.fill_angle_deg),
                                float(run.fill_inset_mm))
        strokes += [stroke + (x, 0.0) for stroke in letter]
    return strokes, advance, ""


def run_strokes(run):
    if run.family.startswith(OUTLINE):
        return _outline_run(run)
    return _single_line_run(run)


def layout(paragraphs, line_spacing=1.0):
    """Lay the paragraphs out, one line each, aligned within the widest line."""
    lines, missing = [], ""
    last_size = 10.0
    for paragraph in paragraphs:
        strokes, x, size = [], 0.0, 0.0
        for run in paragraph.runs:
            if not run.text:
                continue
            parts, advance, lost = run_strokes(run)
            missing += lost
            strokes += [part + (x, 0.0) for part in parts]
            x += advance
            size = max(size, run.size_mm)
        size = size or (paragraph.runs[-1].size_mm if paragraph.runs else last_size)
        last_size = size
        lines.append((strokes, x, size, paragraph.align if paragraph.align in ALIGNS else "left"))
    width = max((line[1] for line in lines), default=0.0)
    placed, y = [], 0.0
    for number, (strokes, line_width, size, align) in enumerate(lines):
        y -= size if number == 0 else size * LINE_PITCH * line_spacing
        shift = (width - line_width) * {"left": 0.0, "center": 0.5, "right": 1.0}[align]
        placed += [stroke + (shift, y) for stroke in strokes]
    if not placed:
        return Layout([], 0.0, 0.0, missing)
    points = np.vstack(placed)
    low = points.min(axis=0)
    high = points.max(axis=0)
    strokes = [stroke - low for stroke in placed]
    return Layout(strokes, float(high[0] - low[0]), float(high[1] - low[1]), "".join(dict.fromkeys(missing)))


def to_svg(result):
    """An SVG drawing (bytes) of a Layout, in mm."""
    width, height = max(result.width_mm, 0.001), max(result.height_mm, 0.001)
    paths = []
    for stroke in result.strokes:
        points = " L ".join(f"{x:.3f} {height - y:.3f}" for x, y in stroke)
        paths.append(f'<path d="M {points}"/>')
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{width:.3f}mm" height="{height:.3f}mm" '
            f'viewBox="0 0 {width:.3f} {height:.3f}"><g fill="none" stroke="black" stroke-width="0.3">'
            + "".join(paths) + "</g></svg>").encode("utf-8")


def to_settings(paragraphs, line_spacing):
    return {"line_spacing": float(line_spacing),
            "paragraphs": [{"align": p.align, "runs": [asdict(run) for run in p.runs]} for p in paragraphs]}


def from_settings(saved):
    """(paragraphs, line spacing) from to_settings; bad entries are left out."""
    paragraphs = []
    if not isinstance(saved, dict):
        return paragraphs, 1.0
    for entry in saved.get("paragraphs") or []:
        try:
            runs = [Run(str(r["text"]), str(r.get("family", "Sans")), float(r.get("size_mm", 10.0)),
                        bool(r.get("bold", False)), bool(r.get("italic", False)),
                        r.get("fill", "none") if r.get("fill", "none") in FILLS else "none",
                        float(r.get("fill_spacing_mm", 1.0)), float(r.get("fill_angle_deg", 45.0)),
                        max(float(r.get("fill_inset_mm", FILL_INSET_MM)), 0.0))
                    for r in entry.get("runs", [])]
            paragraphs.append(Paragraph(runs, str(entry.get("align", "left"))))
        except (KeyError, TypeError, ValueError, AttributeError):
            continue
    try:
        spacing = float(saved.get("line_spacing", 1.0))
    except (TypeError, ValueError):
        spacing = 1.0
    return paragraphs, spacing
