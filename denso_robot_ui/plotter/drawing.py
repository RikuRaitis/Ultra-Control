"""Read SVG and DXF line drawings as 2D strokes in millimetres.

SVG files are read with svgelements and DXF files (ASCII or binary) with ezdxf.
Only geometry is read: fills, stroke widths, colours, text and images are ignored.
Curves are flattened finely here; the track simplifies them later at the placed
scale. The drawing's Y axis points up (SVG's downward Y is flipped).

Next to the flattened strokes, `paths` keeps each line's own segments for the exact
free-curve track: straight lines (two points), circular arcs and other curves (Béziers,
ellipses, DXF splines), each sampled every EXACT_STEP_MM along the curve so it counts as
exact (chord error below 0.001 mm on paper at 300% for radii above 1 mm).

SVG: every shape and path, nested groups, transforms, <use> references and
width/height/viewBox units. <text> and <image> are skipped and counted.
DXF: LINE, LWPOLYLINE, POLYLINE, CIRCLE, ARC, ELLIPSE and SPLINE in model space,
including those inside blocks (INSERT). $INSUNITS sets the unit. Other entities
(text, hatches, dimensions, ...) and entities on hidden layers are skipped and counted.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from functools import cached_property
import io
import math
from pathlib import Path

import numpy as np

SVG_STEP_MM = 0.5         # Curve sample spacing for SVG segments.
DXF_TOLERANCE_MM = 0.02   # Maximum chord distance when flattening DXF curves.
MAX_CURVE_SEGMENTS = 2000
EXACT_STEP_MM = 0.02      # Sample spacing of curves in `paths` (drawing millimetres).
MAX_EXACT_SAMPLES = 20000
MM_PER_PX = 25.4 / 96.0
# DXF $INSUNITS codes to millimetres; 0 (unitless) is read as millimetres.
DXF_UNITS_MM = {0: 1.0, 1: 25.4, 2: 304.8, 4: 1.0, 5: 10.0, 6: 1000.0, 8: 25.4e-6, 9: 0.0254,
                10: 914.4, 13: 1e-3, 14: 100.0}
DXF_LINE_TYPES = {"LINE", "LWPOLYLINE", "POLYLINE", "CIRCLE", "ARC", "ELLIPSE", "SPLINE"}
# Lines whose ends are closer than this are one line: CAD files often keep an outline as
# separate entities meeting end to end (TestVectorImage_v1.dxf: four polylines), and drawn
# separately each would start with pen up and pen down (2026-12-10).
JOIN_MM = 0.01


class DrawingError(ValueError):
    """The file can't be read as a line drawing."""


@dataclass
class Piece:
    """One segment of a drawing line: "line" (its two end points), "arc" (a circular arc)
    or "curve" (anything else), with points sampled on it (mm)."""
    kind: str
    points: np.ndarray


@dataclass(eq=False)  # Compared by identity, not point by point.
class Drawing:
    strokes: list  # [(N, 2) float arrays, mm]
    name: str = ""
    skipped: dict = field(default_factory=dict)  # Unsupported element -> count.
    paths: list = None  # [[Piece, ...] per line]: the segments themselves (exact free-curve track).

    @cached_property  # The strokes don't change once read; `center` is asked for every piece placed.
    def bounds(self):
        """(min_xy, max_xy) in mm."""
        points = np.vstack(self.strokes)
        return points.min(axis=0), points.max(axis=0)

    @property
    def size(self):
        low, high = self.bounds
        return high - low

    @property
    def center(self):
        low, high = self.bounds
        return (low + high) / 2.0

    @property
    def length_mm(self):
        return float(sum(np.linalg.norm(np.diff(s, axis=0), axis=1).sum() for s in self.strokes))


def load_drawing(path) -> Drawing:
    path = Path(path)
    return parse_drawing(path.name, path.read_bytes())


def parse_drawing(name, data) -> Drawing:
    """Parse file contents by the file name's extension (.svg or .dxf)."""
    suffix = Path(name).suffix.lower()
    if suffix == ".svg":
        svg = _read_svg(data)
        strokes, skipped = parse_svg(data, svg)
        paths = svg_paths(data, svg)
    elif suffix == ".dxf":
        strokes, skipped = parse_dxf(data)
        paths = dxf_paths(data)
    else:
        raise DrawingError(f"Unsupported file type {suffix or '(none)'}; use .svg or .dxf")
    strokes = _join(_clean(strokes), lambda s: (s[0], s[-1]), lambda s: s[::-1],
                    lambda chain: np.vstack([chain[0]] + [s[1:] for s in chain[1:]]))
    if not strokes:
        raise DrawingError("No lines found in the file")
    paths = _join(_clean_paths(paths), lambda p: (p[0].points[0], p[-1].points[-1]),
                  lambda p: [Piece(piece.kind, piece.points[::-1]) for piece in reversed(p)],
                  lambda chain: [piece for path in chain for piece in path])
    return Drawing(strokes, Path(name).name, skipped, paths)


def _join(items, ends, reverse, concat):
    """Chain lines whose ends meet (within JOIN_MM) into one line, reversing lines where
    needed. Where more than two lines meet, a chain takes the first one in file order."""
    if len(items) < 2:
        return items
    from scipy.spatial import cKDTree
    count = len(items)
    starts = np.array([ends(item)[0] for item in items], dtype=float)
    stops = np.array([ends(item)[1] for item in items], dtype=float)
    tree = cKDTree(np.vstack([starts, stops]))  # Index j < count: start of j; else end of j - count.
    used = [False] * count
    result = []
    for first in range(count):
        if used[first]:
            continue
        used[first] = True
        chain = [(first, False)]  # (item, reversed)
        for forward in (True, False):
            while True:
                item, flipped = chain[-1] if forward else chain[0]
                if forward:
                    tip = starts[item] if flipped else stops[item]
                else:
                    tip = stops[item] if flipped else starts[item]
                found = None
                for j in sorted(tree.query_ball_point(tip, JOIN_MM)):
                    other, at_start = j % count, j < count
                    if not used[other]:
                        # Forward, the next line must begin at the tip; backward, end there.
                        found = (other, not at_start if forward else at_start)
                        break
                if found is None:
                    break
                used[found[0]] = True
                if forward:
                    chain.append(found)
                else:
                    chain.insert(0, found)
        result.append(concat([reverse(items[i]) if flipped else items[i] for i, flipped in chain]))
    return result


def _clean_paths(paths):
    """Drop pieces without length (and their repeated points) and empty paths."""
    result = []
    for path in paths:
        pieces = []
        for piece in path:
            points = np.asarray(piece.points, dtype=float).reshape(-1, 2)
            if len(points) < 2 or not np.isfinite(points).all():
                continue
            keep = np.ones(len(points), dtype=bool)
            keep[1:] = np.linalg.norm(np.diff(points, axis=0), axis=1) > 1e-9
            points = points[keep]
            if len(points) >= 2 and np.linalg.norm(points[-1] - points[0]) + len(points) > 2 + 1e-6:
                pieces.append(Piece(piece.kind if len(points) > 2 or piece.kind == "line" else "line", points))
        if pieces:
            result.append(pieces)
    return result


def _samples(length_mm):
    return int(min(MAX_EXACT_SAMPLES, max(8, math.ceil(length_mm / EXACT_STEP_MM))))


def _clean(strokes):
    """Drop repeated points and strokes without length."""
    result = []
    for stroke in strokes:
        stroke = np.asarray(stroke, dtype=float).reshape(-1, 2)
        if len(stroke) < 2 or not np.isfinite(stroke).all():
            continue
        keep = np.ones(len(stroke), dtype=bool)
        keep[1:] = np.linalg.norm(np.diff(stroke, axis=0), axis=1) > 1e-6
        stroke = stroke[keep]
        if len(stroke) >= 2:
            result.append(stroke)
    return result


def _count(skipped, kind):
    skipped[kind] = skipped.get(kind, 0) + 1


# ----- SVG -----
def _read_svg(data):
    """The svgelements document (transforms applied) from SVG bytes."""
    import svgelements as se

    try:
        svg = se.SVG.parse(io.BytesIO(data), reify=True, ppi=96.0)
    except Exception as exc:  # The library raises XML and value errors of several kinds.
        raise DrawingError(f"Not a readable SVG file: {exc}") from exc
    if not isinstance(svg, se.SVG):
        raise DrawingError("Not an SVG file")
    return svg


# Gauss-Legendre nodes and weights on 0..1, for the length of a cubic Bézier.
_NODES, _WEIGHTS = np.polynomial.legendre.leggauss(16)
_NODES, _WEIGHTS = (_NODES + 1.0) / 2.0, _WEIGHTS / 2.0
_CUBIC_SPEED = 3.0 * np.array([(1 - _NODES) ** 2, 2 * (1 - _NODES) * _NODES, _NODES ** 2])


def _length_mm(segment, se):
    """A curved segment's length (mm); it only sets how many points are sampled on it."""
    if isinstance(segment, se.CubicBezier):  # svgelements integrates these one point at a time (slow).
        points = np.array([(p.x, p.y) for p in (segment.start, segment.control1, segment.control2, segment.end)])
        speed = np.hypot(*(np.diff(points, axis=0).T @ _CUBIC_SPEED))
        return float(speed @ _WEIGHTS) * MM_PER_PX
    return segment.length(error=1e-4) * MM_PER_PX


def _curve_points(segment, ts):
    """(N, 2) points of a curved segment (px, Y down) at the parameters `ts`."""
    if hasattr(segment, "npoint"):
        return np.asarray(segment.npoint(ts), dtype=float).reshape(-1, 2)
    return np.array([(q.x, q.y) for q in (segment.point(t) for t in ts)], dtype=float)


def parse_svg(data, svg=None):
    """(strokes in mm, skipped counts) from SVG bytes (`svg`: already read by _read_svg)."""
    import svgelements as se

    svg = _read_svg(data) if svg is None else svg
    strokes, skipped = [], {}
    for element in svg.elements():
        if isinstance(element, se.SVGText):
            _count(skipped, "text")
        elif isinstance(element, se.SVGImage):
            _count(skipped, "image")
        elif isinstance(element, se.Shape):
            if element.values.get("visibility") == "hidden" or element.values.get("display") == "none":
                _count(skipped, "hidden shape")
                continue
            strokes.extend(_shape_strokes(element, se))
    return strokes, skipped


def _shape_strokes(shape, se):
    strokes, current = [], None
    for segment in shape.segments(transformed=True):
        if isinstance(segment, se.Move):
            current = [(segment.end.x, segment.end.y)]
            strokes.append(current)
            continue
        if segment.end is None:
            continue
        if current is None:
            current = [(segment.start.x, segment.start.y)]
            strokes.append(current)
        if isinstance(segment, (se.Line, se.Close)):
            current.append((segment.end.x, segment.end.y))
        else:
            count = int(min(MAX_CURVE_SEGMENTS, max(4, math.ceil(_length_mm(segment, se) / SVG_STEP_MM))))
            current.extend(_curve_points(segment, np.linspace(0.0, 1.0, count + 1)[1:]).tolist())
    # SVG Y points down; the drawing's Y points up.
    return [np.array(stroke, dtype=float) * [MM_PER_PX, -MM_PER_PX]
            for stroke in strokes if len(stroke) > 1]


def svg_paths(data, svg=None):
    """Each SVG line as its pieces (see Piece), in mm with Y up (`svg`: already read by _read_svg)."""
    import svgelements as se

    if svg is None:
        try:
            svg = _read_svg(data)
        except DrawingError:
            return []
    paths = []
    for element in svg.elements():
        if not isinstance(element, se.Shape) or isinstance(element, (se.SVGText, se.SVGImage)):
            continue
        if element.values.get("visibility") == "hidden" or element.values.get("display") == "none":
            continue
        current = None
        for segment in element.segments(transformed=True):
            if isinstance(segment, se.Move):
                current = []
                paths.append(current)
                continue
            if segment.end is None or segment.start is None:
                continue
            if current is None:
                current = []
                paths.append(current)
            if isinstance(segment, (se.Line, se.Close)):
                points = np.array([(segment.start.x, segment.start.y), (segment.end.x, segment.end.y)], dtype=float)
                kind = "line"
            else:
                points = _curve_points(segment, np.linspace(0.0, 1.0, _samples(_length_mm(segment, se)) + 1))
                circular = (isinstance(segment, se.Arc)
                            and abs(abs(segment.rx) - abs(segment.ry)) <= 1e-9 * max(abs(segment.rx), 1.0))
                kind = "arc" if circular else "curve"
            current.append(Piece(kind, np.asarray(points, dtype=float) * [MM_PER_PX, -MM_PER_PX]))
    return paths


# ----- DXF -----
BINARY_DXF_SENTINEL = b"AutoCAD Binary DXF"


def _read_dxf(data):
    """The ezdxf document from ASCII or binary DXF bytes, repairing what it can.
    ezdxf's recover module reads only ASCII; binary DXF goes through ezdxf.readfile()
    (which detects it) from a temporary file."""
    import ezdxf
    from ezdxf import recover

    if not data.startswith(BINARY_DXF_SENTINEL):
        return recover.read(io.BytesIO(data))[0]
    import os
    import tempfile
    handle, name = tempfile.mkstemp(suffix=".dxf")
    try:
        with os.fdopen(handle, "wb") as file:
            file.write(data)
        return ezdxf.readfile(name)
    finally:
        os.unlink(name)


def parse_dxf(data):
    """(strokes in mm, skipped counts) from ASCII or binary DXF bytes."""
    from ezdxf.disassemble import recursive_decompose
    from ezdxf.path import make_path

    try:
        doc = _read_dxf(data)
    except Exception as exc:  # DXFStructureError and others from broken files.
        raise DrawingError(f"Not a readable DXF file: {exc}") from exc
    units = doc.header.get("$INSUNITS", 0)
    if units not in DXF_UNITS_MM:
        raise DrawingError(f"Unsupported DXF unit code $INSUNITS={units}")
    scale_mm = DXF_UNITS_MM[units]
    hidden_layers = {layer.dxf.name.lower() for layer in doc.layers
                     if layer.is_off() or layer.is_frozen()}
    strokes, skipped = [], {}
    for entity in recursive_decompose(doc.modelspace()):
        kind = entity.dxftype()
        if kind not in DXF_LINE_TYPES:
            _count(skipped, kind)
            continue
        if entity.dxf.get("layer", "0").lower() in hidden_layers:
            _count(skipped, "hidden layer")
            continue
        try:
            path = make_path(entity)
        except Exception:  # For example a polyface mesh stored as POLYLINE.
            _count(skipped, kind)
            continue
        for sub_path in path.sub_paths():
            points = [(v.x, v.y) for v in sub_path.flattening(DXF_TOLERANCE_MM / scale_mm)]
            if len(points) > 1:
                strokes.append(np.array(points, dtype=float) * scale_mm)
    return strokes, skipped


def dxf_paths(data):
    """Each DXF line as its pieces (see Piece), in mm. ARC and CIRCLE are circular arcs;
    polylines are lines (bulges become curves); ELLIPSE and SPLINE are curves."""
    from ezdxf.disassemble import recursive_decompose
    from ezdxf.math import Bezier3P, Bezier4P
    from ezdxf.path import Command, make_path

    try:
        doc = _read_dxf(data)
    except Exception:
        return []
    scale_mm = DXF_UNITS_MM.get(doc.header.get("$INSUNITS", 0))
    if scale_mm is None:
        return []
    hidden_layers = {layer.dxf.name.lower() for layer in doc.layers if layer.is_off() or layer.is_frozen()}
    paths = []
    for entity in recursive_decompose(doc.modelspace()):
        kind = entity.dxftype()
        if kind not in DXF_LINE_TYPES or entity.dxf.get("layer", "0").lower() in hidden_layers:
            continue
        if kind in ("ARC", "CIRCLE"):
            radius = entity.dxf.radius
            start = math.radians(entity.dxf.start_angle) if kind == "ARC" else 0.0
            end = math.radians(entity.dxf.end_angle) if kind == "ARC" else 2 * math.pi
            if end <= start:
                end += 2 * math.pi
            count = _samples((end - start) * radius * scale_mm)
            angles = np.linspace(start, end, count + 1)
            # Center and angles are in the entity's own coordinates (OCS): a mirrored block or
            # an extrusion of (0, 0, -1) flips them. vertices() gives world coordinates, as the
            # strokes (make_path) use (code review 2026-12-10).
            points = np.array([(v.x, v.y) for v in entity.vertices(np.degrees(angles))], dtype=float)
            paths.append([Piece("arc", points * scale_mm)])
            continue
        try:
            path = make_path(entity)
        except Exception:
            continue
        for sub_path in path.sub_paths():
            pieces, start = [], sub_path.start
            for command in sub_path.commands():
                if command.type == Command.LINE_TO:
                    pieces.append(Piece("line", np.array([[start.x, start.y], [command.end.x, command.end.y]])
                                        * scale_mm))
                elif command.type in (Command.CURVE3_TO, Command.CURVE4_TO):
                    controls = ([start, command.ctrl, command.end] if command.type == Command.CURVE3_TO
                                else [start, command.ctrl1, command.ctrl2, command.end])
                    curve = (Bezier3P if len(controls) == 3 else Bezier4P)(controls)
                    count = _samples(curve.approximated_length(64) * scale_mm)
                    points = [(v.x, v.y) for v in curve.approximate(count)]
                    pieces.append(Piece("curve", np.array(points, dtype=float) * scale_mm))
                start = command.end
            if pieces:
                paths.append(pieces)
    return paths
