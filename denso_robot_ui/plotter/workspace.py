"""Workspace (Plotter tab, user, 2026-12-29): several objects (SVG / DXF drawings and texts from the
Text plotting tab), each placed on the paper with its own X, Y, rotation and scale, plotted as one
drawing with the same settings.

The objects are merged into one Drawing in workspace coordinates (mm on the paper plane, the robot's
X and Y when the paper is not tilted) before Generate, so everything after it (the toolpath, the
solve, Simulate, the 3D view, plotting) works as for one drawing. Moving, turning and scaling by the
same amount in X and Y keeps lines straight and arcs circular, so nothing is approximated. The
merged drawing remembers which object each line came from: Generate draws the objects one after
another, in list order.

A workspace file (*.workspace.json) holds the objects (their files' contents, or a path for a file
too large to copy), their placements, the paper height and tilt; not the plot settings.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .drawing import Drawing, DrawingError, Piece, parse_drawing

FORMAT = "ultra-control-workspace"
VERSION = 1
FILE_FILTER = "Workspace (*.workspace.json)"
FILE_SUFFIX = ".workspace.json"
GAP_MM = 10.0  # A new object is placed this far beside the selected one.


@dataclass(eq=False)  # Objects compare by identity: two copies of one file are two objects.
class WorkObject:
    """One drawing or text in the workspace. `drawing` is the parsed file, in its own coordinates;
    (x, y) is where its centre goes, `rotation` turns it (degrees, counterclockwise on the paper)
    and `scale` sizes it (1 = 100%)."""
    name: str
    data: bytes
    drawing: Drawing
    kind: str = "drawing"  # "drawing" or "text".
    text: dict = None  # Text objects: the Text plotting tab's content (text.to_settings).
    file_path: str = ""  # Where a drawing was loaded from ("" for text and restored copies).
    x: float = 300.0
    y: float = 0.0
    rotation: float = 0.0
    scale: float = 1.0

    @property
    def center(self):
        return self.drawing.center

    @property
    def size(self):
        return self.drawing.size

    def matrix(self):
        """2 × 2 rotation and scale of the object's own coordinates onto the workspace."""
        angle = math.radians(self.rotation)
        c, s = math.cos(angle), math.sin(angle)
        return np.array([[c, -s], [s, c]]) * self.scale

    def to_workspace(self, points):
        """(N, 2) points of the object's drawing (mm) to workspace coordinates (mm)."""
        points = np.asarray(points, float)
        return (points - self.center) @ self.matrix().T + (self.x, self.y)

    def to_object(self, points):
        """The inverse of to_workspace."""
        points = np.atleast_2d(np.asarray(points, float))
        return (points - (self.x, self.y)) @ np.linalg.inv(self.matrix()).T + self.center

    def outline(self):
        """The placed bounding rectangle, (5, 2) workspace mm, closed."""
        low, high = self.drawing.bounds
        corners = np.array([[low[0], low[1]], [high[0], low[1]], [high[0], high[1]], [low[0], high[1]],
                            [low[0], low[1]]])
        return self.to_workspace(corners)

    def contains(self, point):
        """`point` (workspace mm) lies within the object's bounding rectangle."""
        local = self.to_object(point)[0]
        low, high = self.drawing.bounds
        return bool(low[0] <= local[0] <= high[0] and low[1] <= local[1] <= high[1])

    def area(self):
        width, height = self.size * self.scale
        return float(width * height)

    def placement(self):
        return {"x": self.x, "y": self.y, "rotation": self.rotation, "scale": self.scale}


def object_at(objects, point):
    """The object whose rectangle holds `point` (workspace mm): the smallest where several do; None."""
    hits = [obj for obj in objects if obj.contains(point)]
    return min(hits, key=lambda obj: obj.area()) if hits else None


def beside(objects, selected, new_drawing):
    """(x, y) for a new object: to the side of `selected` (on robot −Y), clear of it; else (None, None)."""
    if selected is None:
        return None, None
    reach = float(np.linalg.norm(selected.size * selected.scale)) / 2
    new = float(np.linalg.norm(new_drawing.size)) / 2
    return selected.x, selected.y - (reach + new + GAP_MM)


def _placed_paths(obj):
    paths = obj.drawing.paths
    if paths is None:  # Every drawing parsed today has paths; plain lines otherwise.
        paths = [[Piece("line", stroke[i:i + 2]) for i in range(len(stroke) - 1)] for stroke in obj.drawing.strokes]
    return [[Piece(piece.kind, obj.to_workspace(piece.points)) for piece in path] for path in paths]


def combine(objects):
    """One Drawing of all objects in workspace coordinates, or None without objects. Its
    `stroke_groups` and `path_groups` give each line's object index (list order)."""
    if not objects:
        return None
    strokes, paths, stroke_groups, path_groups, skipped = [], [], [], [], {}
    for number, obj in enumerate(objects):
        placed = [obj.to_workspace(stroke) for stroke in obj.drawing.strokes]
        strokes += placed
        stroke_groups += [number] * len(placed)
        object_paths = _placed_paths(obj)
        paths += object_paths
        path_groups += [number] * len(object_paths)
        for kind, count in (obj.drawing.skipped or {}).items():
            skipped[kind] = skipped.get(kind, 0) + count
    name = objects[0].name if len(objects) == 1 else f"Workspace ({len(objects)} objects)"
    drawing = Drawing(strokes, name, skipped, paths)
    drawing.stroke_groups, drawing.path_groups = stroke_groups, path_groups
    return drawing


def text_name(paragraphs):
    """A text object's name: its first words."""
    words = " ".join(run.text for paragraph in paragraphs for run in paragraph.runs).split()
    shown = " ".join(words)
    return "Text: " + (shown[:24] + "…" if len(shown) > 25 else shown or "(empty)")


# ----- Files -----
def _encode(data):
    try:
        return "utf-8", data.decode("utf-8")
    except UnicodeDecodeError:  # Older DXF code pages; latin-1 keeps every byte.
        return "latin-1", data.decode("latin-1")


def object_to_dict(obj, max_bytes, path_setting=str):
    """A JSON-ready object: its file's content (not when larger than `max_bytes` and it has a file)
    and its file's path (`path_setting`: relative inside the repository), if it has one."""
    entry = {"kind": obj.kind, "name": obj.name, **{k: round(float(v), 4) for k, v in obj.placement().items()}}
    if obj.text is not None:
        entry["text_plot"] = obj.text
    if obj.file_path:
        entry["file"] = path_setting(obj.file_path)
    if len(obj.data) <= max_bytes or not obj.file_path:
        entry["encoding"], entry["content"] = _encode(obj.data)
    return entry


def object_from_dict(entry, resolve_path=str):
    """A WorkObject from object_to_dict: from its content, else from its file. Raises DrawingError
    (also for a missing file without content)."""
    if not isinstance(entry, dict) or not entry.get("name"):
        raise DrawingError("not an object")
    name = str(entry["name"])
    file_path = str(resolve_path(entry["file"])) if entry.get("file") else ""
    if isinstance(entry.get("content"), str):
        try:
            data = entry["content"].encode(entry.get("encoding", "utf-8"))
        except (LookupError, UnicodeError) as exc:
            raise DrawingError(str(exc)) from exc
    elif file_path:
        try:
            with open(file_path, "rb") as handle:
                data = handle.read()
        except OSError as exc:
            raise DrawingError(f"file not found: {file_path}") from exc
    else:
        raise DrawingError("no content")
    drawing = parse_drawing(name if entry.get("kind") != "text" else "Text.svg", data)
    drawing.name = name
    try:
        placement = {key: float(entry.get(key, default)) for key, default in
                     (("x", 300.0), ("y", 0.0), ("rotation", 0.0), ("scale", 1.0))}
    except (TypeError, ValueError) as exc:
        raise DrawingError("bad placement") from exc
    placement["scale"] = placement["scale"] if placement["scale"] > 0 else 1.0
    kind = "text" if entry.get("kind") == "text" else "drawing"
    text = entry.get("text_plot") if isinstance(entry.get("text_plot"), dict) else None
    return WorkObject(name, data, drawing, kind, text, file_path, **placement)


def workspace_to_dict(objects, selected, paper, max_bytes, path_setting=str):
    """`paper`: {"z", "rx", "ry"} (paper height and tilt)."""
    return {"format": FORMAT, "version": VERSION,
            "selected": objects.index(selected) if selected in objects else None,
            "paper": {k: round(float(v), 4) for k, v in paper.items()},
            "objects": [object_to_dict(obj, max_bytes, path_setting) for obj in objects]}


def workspace_from_dict(saved, resolve_path=str):
    """(objects, selected object or None, paper dict or None, problems) from workspace_to_dict.
    Objects that can't be read are left out, each with a problem text."""
    if not isinstance(saved, dict) or saved.get("format") != FORMAT:
        raise DrawingError("not an Ultra Control workspace")
    objects, problems = [], []
    for number, entry in enumerate(saved.get("objects") or []):
        try:
            objects.append(object_from_dict(entry, resolve_path))
        except DrawingError as exc:
            name = entry.get("name") if isinstance(entry, dict) else None
            problems.append(f"{name or f'object {number + 1}'}: {exc}")
    selected = saved.get("selected")
    chosen = objects[selected] if isinstance(selected, int) and 0 <= selected < len(objects) else (
        objects[0] if objects else None)
    paper = saved.get("paper") if isinstance(saved.get("paper"), dict) else None
    if paper is not None:
        try:
            paper = {k: float(paper[k]) for k in ("z", "rx", "ry") if k in paper}
        except (TypeError, ValueError):
            paper = None
    return objects, chosen, paper, problems
