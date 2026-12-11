"""Tools on the J6 flange: a folder with tool.json and, optionally, 3D files (parts).

tool.json (lengths in mm, angles in degrees, all in the flange frame):

    {
      "name": "PenPlotter",
      "tcp_mm": [76.9, 0.0, 23.0],
      "mounting": {"position_mm": [0, 0, 0], "rotation_deg": [90, 90, 0]},
      "parts": [{"file": "Pen.stl", "position_mm": [0, 0, 0], "rotation_deg": [0, 0, 0],
                 "scale": [1, 1, 1], "color": "#2b2b2b", "collision": true}],
      "box_mm": {"x_up": 90, "x_down": 80, "y": 50, "z": 60, "x_offset": 0, "y_offset": 0, "z_offset": 0}
    }

A part's vertices are scaled (per axis), rotated and moved by the part's own values, then the
whole tool is placed on the flange by the mounting values. Rotations are fixed-axis X, Y, Z
(URDF roll / pitch / yaw: Rz @ Ry @ Rx). 3D files are in mm. A tool without parts is a box
(box_mm, robot.collision.TOOL_BOX_MM keys); a tool with parts ignores the box.

The TCP is set on its own (tcp_mm): the parts show the tool and are checked for collisions,
they do not move the TCP.
"""
from __future__ import annotations

from dataclasses import dataclass, field, asdict
import json
import math
import os
from pathlib import Path
import tempfile

import numpy as np

from .collision import TOOL_BOX_MM, tool_box_corners_mm

REPO = Path(__file__).resolve().parents[2]
TOOLS_DIR = REPO / "tools"
DEFAULT_TOOL = TOOLS_DIR / "PenPlotter"
TOOL_FILE = "tool.json"
MESH_SUFFIXES = (".stl", ".obj", ".ply")
PART_COLOR = "#9aa4ad"
SCALE_RANGE = (0.01, 100.0)


class ToolError(ValueError):
    """A tool folder or one of its files cannot be used."""


def _triple(values, default, name):
    if values is None:
        return [float(v) for v in default]
    try:
        result = [float(v) for v in values]
    except (TypeError, ValueError):
        raise ToolError(f"{name} must be three numbers") from None
    if len(result) != 3 or not all(math.isfinite(v) for v in result):
        raise ToolError(f"{name} must be three numbers")
    return result


@dataclass
class Part:
    file: str
    position_mm: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    rotation_deg: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    scale: list = field(default_factory=lambda: [1.0, 1.0, 1.0])
    color: str = PART_COLOR
    collision: bool = True


@dataclass
class Tool:
    folder: Path | None  # None: no tool loaded (nothing is saved).
    name: str
    tcp_mm: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    mounting_position_mm: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    mounting_rotation_deg: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    parts: list = field(default_factory=list)
    box_mm: dict = field(default_factory=lambda: dict(TOOL_BOX_MM))

    def to_json(self):
        return {
            "name": self.name,
            "tcp_mm": [float(v) for v in self.tcp_mm],
            "mounting": {"position_mm": [float(v) for v in self.mounting_position_mm],
                         "rotation_deg": [float(v) for v in self.mounting_rotation_deg]},
            "parts": [asdict(part) for part in self.parts],
            "box_mm": {key: float(self.box_mm.get(key, TOOL_BOX_MM[key])) for key in TOOL_BOX_MM},
        }


def mesh_files(folder):
    """The 3D files in a tool folder, sorted by name."""
    return sorted((p for p in Path(folder).iterdir() if p.suffix.lower() in MESH_SUFFIXES),
                  key=lambda p: p.name.lower())


def load_tool(folder):
    """Read a tool folder. A folder without tool.json gets one, with every 3D file in it as a
    part (no 3D files: a box). Raises ToolError."""
    folder = Path(folder).resolve()
    if not folder.is_dir():
        raise ToolError(f"Tool folder not found: {folder}")
    path = folder / TOOL_FILE
    if not path.exists():
        tool = Tool(folder, folder.name, parts=[Part(p.name) for p in mesh_files(folder)])
        save_tool(tool)
        return tool
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise ToolError(f"{path} cannot be read: {exc}") from None
    if not isinstance(data, dict):
        raise ToolError(f"{path} must contain a JSON object")
    mounting = data.get("mounting") or {}
    if not isinstance(mounting, dict):
        raise ToolError("mounting must be an object")
    parts = []
    for entry in data.get("parts") or []:
        if not isinstance(entry, dict) or not isinstance(entry.get("file"), str) or not entry["file"]:
            raise ToolError("Every part needs a file name")
        if Path(entry["file"]).name != entry["file"]:
            raise ToolError(f"Part file {entry['file']!r} must be in the tool folder")
        scale = _triple(entry.get("scale"), (1, 1, 1), f"{entry['file']} scale")
        if not all(SCALE_RANGE[0] <= v <= SCALE_RANGE[1] for v in scale):
            raise ToolError(f"{entry['file']} scale must be {SCALE_RANGE[0]}–{SCALE_RANGE[1]}")
        parts.append(Part(entry["file"],
                          _triple(entry.get("position_mm"), (0, 0, 0), f"{entry['file']} position"),
                          _triple(entry.get("rotation_deg"), (0, 0, 0), f"{entry['file']} rotation"),
                          scale, str(entry.get("color") or PART_COLOR), bool(entry.get("collision", True))))
    box = data.get("box_mm") or {}
    if not isinstance(box, dict):
        raise ToolError("box_mm must be an object")
    try:
        box = {key: float(box.get(key, default)) for key, default in TOOL_BOX_MM.items()}
    except (TypeError, ValueError):
        raise ToolError("box_mm values must be numbers") from None
    return Tool(folder, str(data.get("name") or folder.name),
                _triple(data.get("tcp_mm"), (0, 0, 0), "tcp_mm"),
                _triple(mounting.get("position_mm"), (0, 0, 0), "mounting position_mm"),
                _triple(mounting.get("rotation_deg"), (0, 0, 0), "mounting rotation_deg"),
                parts, box)


def save_tool(tool):
    """Write the tool's tool.json; other files in the folder stay. Atomic replace."""
    if tool.folder is None:
        return
    path = Path(tool.folder) / TOOL_FILE
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, prefix=".tool-",
                                         suffix=".tmp", delete=False) as target:
            temporary = Path(target.name)
            json.dump(tool.to_json(), target, indent=2, ensure_ascii=False, allow_nan=False)
            target.write("\n")
            target.flush()
            os.fsync(target.fileno())
        os.replace(temporary, path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def placement_matrix(position_mm, rotation_deg, scale=(1.0, 1.0, 1.0)):
    """4 × 4 (mm): scale per axis, then rotate (fixed X, Y, Z), then move."""
    from ..ui.robot_model import rpy_matrix
    matrix = np.eye(4)
    matrix[:3, :3] = rpy_matrix(np.radians(np.asarray(rotation_deg, float))) @ np.diag(np.asarray(scale, float))
    matrix[:3, 3] = np.asarray(position_mm, float)
    return matrix


_RAW = {}  # (path, modified, size) -> (vertices, faces) as read from the file.


def _read_mesh(path):
    import trimesh
    stat = path.stat()
    key = (str(path), stat.st_mtime_ns, stat.st_size)
    if key not in _RAW:
        try:
            mesh = trimesh.load(path, force="mesh")
        except Exception as exc:
            raise ToolError(f"{path.name} cannot be read: {exc}") from None
        if len(mesh.faces) == 0:
            raise ToolError(f"{path.name} has no triangles")
        _RAW[key] = (np.asarray(mesh.vertices, float), np.asarray(mesh.faces, np.int64))
    return _RAW[key]


@dataclass
class PartMesh:
    part: Part
    vertices_mm: np.ndarray  # Flange frame.
    faces: np.ndarray


def tool_meshes(tool):
    """Every part placed on the flange. Raises ToolError naming a part that cannot be read."""
    if tool.folder is None or not tool.parts:
        return []
    mounting = placement_matrix(tool.mounting_position_mm, tool.mounting_rotation_deg)
    meshes = []
    for part in tool.parts:
        path = Path(tool.folder) / part.file
        if not path.is_file():
            raise ToolError(f"Part file not found: {part.file}")
        vertices, faces = _read_mesh(path)
        matrix = mounting @ placement_matrix(part.position_mm, part.rotation_deg, part.scale)
        meshes.append(PartMesh(part, vertices @ matrix[:3, :3].T + matrix[:3, 3], faces))
    return meshes


def collision_shapes_mm(tool, meshes):
    """Point sets (mm, flange frame) checked for collisions, one convex envelope each: the
    convex hull of every part with collision on, or the box for a tool without parts."""
    if not tool.parts:
        corners = tool_box_corners_mm(box_volume(tool.box_mm))
        return [] if corners is None else [corners]
    from scipy.spatial import ConvexHull
    shapes = []
    for mesh in meshes:
        if mesh.part.collision:
            points = mesh.vertices_mm
            try:
                points = points[ConvexHull(points).vertices]
            except Exception:  # Flat or degenerate: keep every vertex.
                pass
            shapes.append(points)
    return shapes


def box_volume(box_mm):
    """The box, or None when it has no volume."""
    if box_mm["x_up"] + box_mm["x_down"] <= 0 or box_mm["y"] <= 0 or box_mm["z"] <= 0:
        return None
    return dict(box_mm)


def path_setting(folder):
    """A tool folder as saved in settings.json: relative to the repository when inside it."""
    folder = Path(folder).resolve()
    try:
        return folder.relative_to(REPO).as_posix()
    except ValueError:
        return str(folder)


def folder_from_setting(value):
    path = Path(value)
    return path if path.is_absolute() else REPO / path


def settings_tool():
    """The tool the app loaded last (settings TOOL_PATH, else tools/PenPlotter), for scripts.
    Raises ToolError, also when no tool is selected (TOOL_PATH "")."""
    from .. import config
    saved = getattr(config, "TOOL_PATH", None)
    if saved == "":
        raise ToolError("No tool selected (Tool tab)")
    return load_tool(folder_from_setting(saved) if saved else DEFAULT_TOOL)
