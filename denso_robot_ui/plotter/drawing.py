"""Read SVG and DXF line drawings as 2D strokes in millimetres.

SVG files are read with svgelements and DXF files (ASCII or binary) with ezdxf.
Only geometry is read: fills, stroke widths, colours, text and images are ignored.
Curves are flattened finely here; the track simplifies them later at the placed
scale. The drawing's Y axis points up (SVG's downward Y is flipped).

SVG: every shape and path, nested groups, transforms, <use> references and
width/height/viewBox units. <text> and <image> are skipped and counted.
DXF: LINE, LWPOLYLINE, POLYLINE, CIRCLE, ARC, ELLIPSE and SPLINE in model space,
including those inside blocks (INSERT). $INSUNITS sets the unit. Other entities
(text, hatches, dimensions, ...) and entities on hidden layers are skipped and counted.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import io
import math
from pathlib import Path

import numpy as np

SVG_STEP_MM = 0.5         # Curve sample spacing for SVG segments.
DXF_TOLERANCE_MM = 0.02   # Maximum chord distance when flattening DXF curves.
MAX_CURVE_SEGMENTS = 2000
MM_PER_PX = 25.4 / 96.0
# DXF $INSUNITS codes to millimetres; 0 (unitless) is read as millimetres.
DXF_UNITS_MM = {0: 1.0, 1: 25.4, 2: 304.8, 4: 1.0, 5: 10.0, 6: 1000.0, 8: 25.4e-6, 9: 0.0254,
                10: 914.4, 13: 1e-3, 14: 100.0}
DXF_LINE_TYPES = {"LINE", "LWPOLYLINE", "POLYLINE", "CIRCLE", "ARC", "ELLIPSE", "SPLINE"}
FORMATS = (".svg", ".dxf")


class DrawingError(ValueError):
    """The file can't be read as a line drawing."""


@dataclass
class Drawing:
    strokes: list  # [(N, 2) float arrays, mm]
    name: str = ""
    skipped: dict = field(default_factory=dict)  # Unsupported element -> count.

    @property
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
        strokes, skipped = parse_svg(data)
    elif suffix == ".dxf":
        strokes, skipped = parse_dxf(data)
    else:
        raise DrawingError(f"Unsupported file type {suffix or '(none)'}; use .svg or .dxf")
    strokes = _clean(strokes)
    if not strokes:
        raise DrawingError("No lines found in the file")
    return Drawing(strokes, Path(name).name, skipped)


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
def parse_svg(data):
    """(strokes in mm, skipped counts) from SVG bytes."""
    import svgelements as se

    try:
        svg = se.SVG.parse(io.BytesIO(data), reify=True, ppi=96.0)
    except Exception as exc:  # The library raises XML and value errors of several kinds.
        raise DrawingError(f"Not a readable SVG file: {exc}") from exc
    if not isinstance(svg, se.SVG):
        raise DrawingError("Not an SVG file")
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
            current = [segment.end]
            strokes.append(current)
            continue
        if segment.end is None:
            continue
        if current is None:
            current = [segment.start]
            strokes.append(current)
        if isinstance(segment, (se.Line, se.Close)):
            current.append(segment.end)
        else:
            length_mm = segment.length(error=1e-4) * MM_PER_PX
            count = int(min(MAX_CURVE_SEGMENTS, max(4, math.ceil(length_mm / SVG_STEP_MM))))
            current.extend(segment.point(t) for t in np.linspace(0.0, 1.0, count + 1)[1:])
    # SVG Y points down; the drawing's Y points up.
    return [np.array([(p.x, -p.y) for p in stroke], dtype=float) * MM_PER_PX
            for stroke in strokes if len(stroke) > 1]


# ----- DXF -----
def parse_dxf(data):
    """(strokes in mm, skipped counts) from ASCII or binary DXF bytes."""
    from ezdxf import recover
    from ezdxf.disassemble import recursive_decompose
    from ezdxf.path import make_path

    try:
        doc, _auditor = recover.read(io.BytesIO(data))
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
