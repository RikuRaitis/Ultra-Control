"""The artwork's name and the artist's name as pen lines: every stroke is drawn once.

"Technical" is this tool's own font: capitals with cut corners. The others are Hershey fonts
(fonts/hershey.txt has their notice).
"""
from __future__ import annotations

from functools import lru_cache
from pathlib import Path

import numpy as np

FONTS = {"Technical": None, "Sans": "futural", "Serif": "timesr", "Script": "scripts", "Cursive": "cursive"}
ARTIST_SIZE = 0.75     # The artist's letters against those of the name.
LINE_GAP = 0.8         # Between the two lines, in heights of the name's letters.
CLEAR_MM = 2.0         # Kept free of artwork around the text.
EDGE_MM = 6.0          # Smallest distance from the text to the edge of the page.
UNDER_MM = 4.0         # From the artwork to the text, when the margin has room.
FOLDER = Path(__file__).resolve().parent / "fonts"

# Letter: width, then strokes as x,y points; capitals are 8 high, y down.
_TECHNICAL = {
    "A": "6 0,8 3,0 6,8|1.1,5 4.9,5", "B": "5 0,4 4,4 5,5 5,7 4,8 0,8 0,0 3.7,0 4.7,1 4.7,3 3.7,4",
    "C": "5.5 5.5,1.5 4,0 1.5,0 0,1.5 0,6.5 1.5,8 4,8 5.5,6.5",
    "D": "5.5 0,0 0,8 3.7,8 5.5,6.2 5.5,1.8 3.7,0 0,0", "E": "4.5 4.5,0 0,0 0,8 4.5,8|0,4 3.8,4",
    "F": "4.5 4.5,0 0,0 0,8|0,4 3.8,4", "G": "5.5 5.5,1.5 4,0 1.5,0 0,1.5 0,6.5 1.5,8 4,8 5.5,6.5 5.5,4.5 3.2,4.5",
    "H": "5 0,0 0,8|5,0 5,8|0,4 5,4", "I": "0 0,0 0,8", "J": "4 4,0 4,6.5 2.5,8 1.5,8 0,6.5",
    "K": "5 0,0 0,8|5,0 0,4.8|1.7,3.4 5,8", "L": "4.5 0,0 0,8 4.5,8", "M": "6 0,8 0,0 3,5 6,0 6,8",
    "N": "5 0,8 0,0 5,8 5,0", "O": "5.5 1.5,0 4,0 5.5,1.5 5.5,6.5 4,8 1.5,8 0,6.5 0,1.5 1.5,0",
    "P": "5 0,8 0,0 4,0 5,1 5,3.4 4,4.4 0,4.4",
    "Q": "5.5 1.5,0 4,0 5.5,1.5 5.5,6.5 4,8 1.5,8 0,6.5 0,1.5 1.5,0|3.5,5.7 5.7,8.4",
    "R": "5 0,8 0,0 4,0 5,1 5,3 4,4 0,4|2.5,4 5,8", "S": "5 5,1 4,0 1,0 0,1 0,3 1,4 4,4 5,5 5,7 4,8 1,8 0,7",
    "T": "5 0,0 5,0|2.5,0 2.5,8", "U": "5 0,0 0,6.5 1.5,8 3.5,8 5,6.5 5,0", "V": "6 0,0 3,8 6,0",
    "W": "8 0,0 2,8 4,2 6,8 8,0", "X": "5 0,0 5,8|5,0 0,8", "Y": "5 0,0 2.5,4 5,0|2.5,4 2.5,8", "Z": "5 0,0 5,0 0,8 5,8",
    "0": "5 1.5,0 3.5,0 5,1.5 5,6.5 3.5,8 1.5,8 0,6.5 0,1.5 1.5,0", "1": "1.8 0,1.8 1.8,0 1.8,8",
    "2": "5 0,1.3 1.2,0 3.8,0 5,1.2 5,2.8 0,8 5,8", "3": "5 0,1 1,0 4,0 5,1 5,3 4,4 1.8,4|4,4 5,5 5,7 4,8 1,8 0,7",
    "4": "5 3.8,8 3.8,0 0,5.6 5,5.6", "5": "5 4.7,0 0.4,0 0,3.6 3.8,3.6 5,4.8 5,6.8 3.8,8 1.2,8 0,6.9",
    "6": "5 4.6,0.8 3.8,0 1.5,0 0,1.5 0,6.8 1.2,8 3.8,8 5,6.8 5,4.8 3.8,3.6 1.2,3.6 0,4.8", "7": "5 0,0 5,0 1.8,8",
    "8": "5 1,4 0,3 0,1 1,0 4,0 5,1 5,3 4,4 1,4 0,5 0,7 1,8 4,8 5,7 5,5 4,4",
    "9": "5 0.4,7.2 1.2,8 3.5,8 5,6.5 5,1.2 3.8,0 1.2,0 0,1.2 0,3.2 1.2,4.4 3.8,4.4 5,3.2",
    " ": "1.5", ".": "0.4 0,7.6 0.4,7.6 0.4,8 0,8 0,7.6", ",": "0.8 0.8,7.4 0,9.2", "-": "3 0,4.4 3,4.4", "–": "4.5 0,4.4 4.5,4.4",
    "_": "5 0,8.6 5,8.6", "+": "4 0,4.4 4,4.4|2,2.4 2,6.4", "=": "4 0,3.4 4,3.4|0,5.4 4,5.4", "/": "4 0,8 4,0",
    "'": "0 0,0 0,1.8", "’": "0 0,0 0,1.8", '"': "1.5 0,0 0,1.8|1.5,0 1.5,1.8", "!": "0.4 0.2,0 0.2,5.8|0,7.6 0.4,7.6 0.4,8 0,8 0,7.6",
    "?": "4.5 0,1.2 1.2,0 3.3,0 4.5,1.2 4.5,2.8 2.2,4.4 2.2,5.8|2,7.6 2.4,7.6 2.4,8 2,8 2,7.6",
    ":": "0.4 0,2.6 0.4,2.6 0.4,3 0,3 0,2.6|0,7.2 0.4,7.2 0.4,7.6 0,7.6 0,7.2", ";": "0.8 0.4,2.6 0.8,2.6 0.8,3 0.4,3 0.4,2.6|0.8,7 0,8.8",
    "(": "1.8 1.8,-0.5 0,1.6 0,6.4 1.8,8.5", ")": "1.8 0,-0.5 1.8,1.6 1.8,6.4 0,8.5", "#": "5 1.8,0.8 1,7.2|4,0.8 3.2,7.2|0.3,2.8 5,2.8|0,5.2 4.7,5.2",
    "&": "5.6 5.6,8 1,2.6 1,1 2,0 3,0 4,1 4,2.4 0,5 0,6.8 1.2,8 3.2,8 5.4,5",
    "©": "8 2.4,0 5.6,0 8,2.4 8,5.6 5.6,8 2.4,8 0,5.6 0,2.4 2.4,0|5.5,3 4.7,2.2 3.3,2.2 2.5,3 2.5,5 3.3,5.8 4.7,5.8 5.5,5",
}
_MARKED = {"ä": "a:", "ö": "o:", "ü": "u:", "Ä": "A:", "Ö": "O:", "Ü": "U:", "å": "ao", "Å": "Ao", "é": "e'", "É": "E'",
           "è": "e`", "È": "E`", "á": "a'", "Á": "A'", "ó": "o'", "Ó": "O'"}
_SAME = {"’": "'", "‘": "'", "–": "-", "—": "-", "“": '"', "”": '"'}


@lru_cache(maxsize=None)
def _font(name):
    """{letter: (width with its own side spaces, strokes)}, scaled to capitals 1 high, y down from
    the top of the capitals."""
    if FONTS[name] is None:
        out = {}
        for letter, text in _TECHNICAL.items():
            width, _, strokes = text.partition(" ")
            lines = [np.array([[float(n) for n in point.split(",")] for point in stroke.split()])
                     for stroke in strokes.split("|") if stroke]
            out[letter] = (float(width) + 1.6) / 8.0, [(line + [0.8, 0.0]) / 8.0 for line in lines]
        return out
    raw = {}
    for number, row in enumerate((FOLDER / f"{FONTS[name]}.jhf").read_text(encoding="ascii").splitlines()):
        count = int(row[5:8])
        values = [ord(c) - ord("R") for c in row[8:8 + 2 * count]]
        (left, right), points = values[:2], list(zip(values[2::2], values[3::2]))
        strokes, current = [], []
        for point in [*points, (-50, 0)]:  # (-50, 0) lifts the pen.
            if point != (-50, 0):
                current.append((point[0] - left, point[1]))
            elif current:
                strokes.append(np.array(current if len(current) > 1 else current * 2, float))
                current = []
        raw[chr(32 + number)] = right - left, strokes
    capital = np.concatenate(raw["H"][1])[:, 1]
    top, size = capital.min(), capital.max() - capital.min()
    return {letter: (width / size, [(line - [0.0, top]) / size for line in strokes])
            for letter, (width, strokes) in raw.items()}


def _glyph(font, letter):
    """(width, strokes) or None when the font doesn't have it."""
    glyphs = _font(font)
    mark = ""
    if letter in _MARKED:
        letter, mark = _MARKED[letter]
    if FONTS[font] is None:
        letter = letter.upper()
    if letter not in glyphs:
        letter = _SAME.get(letter, letter)
    if letter not in glyphs:
        return None
    width, strokes = glyphs[letter]
    if mark:
        points = np.concatenate(strokes)
        x, y = (points[:, 0].min() + points[:, 0].max()) / 2.0, points[:, 1].min() - 0.17
        marks = {":": [[(-.2, -.03), (-.14, -.03), (-.14, .03), (-.2, .03), (-.2, -.03)],
                       [(.14, -.03), (.2, -.03), (.2, .03), (.14, .03), (.14, -.03)]],
                 "o": [[(-.05, -.12), (.05, -.12), (.11, -.06), (.11, .02), (.05, .08), (-.05, .08), (-.11, .02),
                        (-.11, -.06), (-.05, -.12)]],
                 "'": [[(-.04, .06), (.12, -.12)]], "`": [[(.04, .06), (-.12, -.12)]]}[mark]
        strokes = strokes + [np.array(m) + [x, y] for m in marks]
    return width, strokes


def missing(font, text):
    """The letters that the font can't draw."""
    return "".join(dict.fromkeys(letter for letter in text if _glyph(font, letter) is None))


def _line(font, text, size, spacing):
    """(strokes, width), the ink from x = 0 and the capitals from y = 0 to `size`."""
    strokes, x = [], 0.0
    for letter in text.strip():
        glyph = _glyph(font, letter)
        if glyph is not None:
            strokes += [line * size + [x, 0.0] for line in glyph[1]]
            x += (glyph[0] + spacing) * size
    if not strokes:
        return [], 0.0
    points = np.concatenate(strokes)
    low = points[:, 0].min()
    return [line - [low, 0.0] for line in strokes], float(points[:, 0].max() - low)


def lettering(art):
    """(strokes, box) of the name and the artist on the page, in mm; box: left, top, right, bottom of
    the area to keep free, or None without text."""
    width, height = art.page_mm()
    size, spacing = art["text_size"], art["letter_spacing"] / 100.0
    name = _line(art["font"], art["name"], size, spacing)
    artist = _line(art["font"], art["artist"], size * ARTIST_SIZE, spacing)
    rows = [row for row in ((*name, size), (*artist, size * ARTIST_SIZE)) if row[0]]
    if not rows:
        return [], None
    side = max(art["side_margin"], EDGE_MM)
    wide = max(row[1] for row in rows)
    fit = min(1.0, (width - 2.0 * side) / wide)  # A long name gets smaller letters.
    tall = (sum(row[2] for row in rows) + (len(rows) - 1) * LINE_GAP * size) * fit
    across = art["text_place"].split()[1]
    margin = 0.0 if art["ends"] == "To page edge" and art["direction"] == "Vertical" else art["end_margin"]
    y = max(min(margin - UNDER_MM - tall, margin), EDGE_MM)  # From the page's edge to the text.
    y = y if art["text_place"].startswith("Top") else height - y - tall
    strokes = []
    for lines, length, row_size in rows:
        length *= fit
        x = {"left": side, "center": (width - length) / 2.0, "right": width - side - length}[across]
        strokes += [line * fit + [x, y] for line in lines]
        y += (row_size + LINE_GAP * size) * fit
    points = np.concatenate(strokes)
    low, high = points.min(axis=0) - CLEAR_MM, points.max(axis=0) + CLEAR_MM
    return strokes, (float(low[0]), float(low[1]), float(high[0]), float(high[1]))
