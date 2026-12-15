"""Tools on the J6 flange: a folder with tool.json and, optionally, 3D files (parts).

tool.json (lengths in mm, angles in degrees, all in the flange frame):

    {
      "name": "HorizontalHolder",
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

Optional (since 2026-12-14), for tools whose parts follow a few measurements (a pen's length
and diameter):

    "parameters": [{"name": "pen_length", "value": 170, "unit": "mm", "min": 50, "max": 250}],
    "parts": [{..., "formulas": {"scale_y": {"expr": "pen_length / 170", "on": true}}}],
    "calibration": {"part": "Pen.stl", "shift_mm": [0, 0, 0]}

A part value (FIELDS: position_x … scale_z) with its formula on is computed from the parameters
(apply_formulas) and stored in the part's numbers, so a formula that fails keeps the last good
value. Formulas are plain arithmetic (evaluate: + − * / ** %, numbers, parameter names,
FUNCTIONS, CONSTANTS); they are parsed and checked, never run as Python. Calibrate (Plotter tab)
moves the calibration part with the TCP: shift_mm (flange frame) is added after the mounting.

Optional (since 2026-12-14): the TCP on a part,

    "tcp_anchor": {"part": "Pen.stl", "point_mm": [-27.38, 98.5, 0], "on": true}

point_mm is in the part file's own coordinates (mm); with "on" the TCP is that point where the
part is placed (its scale, turn and position, the mounting and the calibration shift), so it
follows the part's formulas and Calibrate (anchor_tcp_mm). Off, the TCP is tcp_mm as typed.

Optional (since 2026-12-15): how the tool is held while it works,

    "orientation": "Tool X down"

one of ORIENTATIONS. The Plotter tab then uses that pen axis and locks it. Left out: free.
"""
from __future__ import annotations

from dataclasses import dataclass, field, asdict
import ast
import json
import math
import operator
import os
from pathlib import Path
import tempfile

import numpy as np

from .collision import TOOL_BOX_MM, tool_box_corners_mm

REPO = Path(__file__).resolve().parents[2]
TOOLS_DIR = REPO / "Plotter tools"
DEFAULT_TOOL = TOOLS_DIR / "HorizontalHolder"
TOOL_FILE = "tool.json"
MESH_SUFFIXES = (".stl", ".obj", ".ply")
PART_COLOR = "#9aa4ad"
SCALE_RANGE = (0.01, 100.0)
ORIENTATIONS = {"Tool X down": 0, "Tool Y down": 1, "Tool Z down": 2}  # tool.json orientation -> flange axis.
# A part's values that can be computed by a formula: (key, Part attribute, axis).
FIELDS = [(f"{what}_{axis}", attribute, index)
          for what, attribute in (("position", "position_mm"), ("rotation", "rotation_deg"), ("scale", "scale"))
          for index, axis in enumerate("xyz")]
FIELD_KEYS = [key for key, _, _ in FIELDS]
FUNCTIONS = {"sqrt": math.sqrt, "sin": math.sin, "cos": math.cos, "tan": math.tan, "asin": math.asin,
             "acos": math.acos, "atan": math.atan, "atan2": math.atan2, "radians": math.radians,
             "degrees": math.degrees, "abs": abs, "min": min, "max": max}
CONSTANTS = {"pi": math.pi}
FORMULA_MAX_LENGTH = 500
_OPERATORS = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul, ast.Div: operator.truediv,
              ast.Pow: operator.pow, ast.Mod: operator.mod, ast.USub: operator.neg, ast.UAdd: operator.pos}


class ToolError(ValueError):
    """A tool folder or one of its files cannot be used."""


class FormulaError(ValueError):
    """A formula that cannot be used (the reason in words)."""


def evaluate(expr, values):
    """The number a formula gives with the parameter values (name -> number). Raises FormulaError."""
    if not isinstance(expr, str) or not expr.strip():
        raise FormulaError("empty formula")
    if len(expr) > FORMULA_MAX_LENGTH:
        raise FormulaError(f"longer than {FORMULA_MAX_LENGTH} characters")
    try:
        tree = ast.parse(expr.strip(), mode="eval")
    except (SyntaxError, ValueError, RecursionError, MemoryError):
        raise FormulaError("not a formula") from None

    def number(node):
        if isinstance(node, ast.Constant) and type(node.value) in (int, float):
            return float(node.value)
        if isinstance(node, ast.Name):
            if node.id in values:
                return float(values[node.id])
            if node.id in CONSTANTS:
                return CONSTANTS[node.id]
            raise FormulaError(f"unknown name {node.id!r}")
        if isinstance(node, ast.BinOp) and type(node.op) in _OPERATORS:
            return _OPERATORS[type(node.op)](number(node.left), number(node.right))
        if isinstance(node, ast.UnaryOp) and type(node.op) in _OPERATORS:
            return _OPERATORS[type(node.op)](number(node.operand))
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id in FUNCTIONS
                and not node.keywords and node.args):
            return float(FUNCTIONS[node.func.id](*(number(arg) for arg in node.args)))
        raise FormulaError(f"not allowed: {ast.unparse(node)}")

    try:
        result = number(tree.body)
    except FormulaError:
        raise
    except (ArithmeticError, ValueError, TypeError) as exc:
        raise FormulaError(str(exc) or type(exc).__name__) from None
    except RecursionError:
        raise FormulaError("too deeply nested") from None
    if isinstance(result, complex) or not math.isfinite(result):
        raise FormulaError("the result is not a finite number")
    return float(result)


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
    # FIELDS key -> {"expr": formula, "on": computed from it}; a formula that is off is kept.
    formulas: dict = field(default_factory=dict)

    def to_json(self):
        data = asdict(self)
        if not self.formulas:
            del data["formulas"]
        return data


@dataclass
class Parameter:
    """A tool measurement the part formulas use (for example the pen's length)."""
    name: str
    value: float
    unit: str = "mm"
    minimum: float = -1000.0
    maximum: float = 1000.0

    def to_json(self):
        return {"name": self.name, "value": float(self.value), "unit": self.unit,
                "min": float(self.minimum), "max": float(self.maximum)}


def parameter_name_error(name, others=()):
    """Why a parameter name cannot be used, or ""."""
    if not isinstance(name, str) or not name.isidentifier():
        return f"{name!r} is not a name (letters, digits and _, not starting with a digit)"
    if name in FUNCTIONS or name in CONSTANTS:
        return f"{name!r} is a function or constant in formulas"
    if name in others:
        return f"{name!r} is used twice"
    return ""


@dataclass
class Tool:
    folder: Path | None  # None: no tool loaded (nothing is saved).
    name: str
    tcp_mm: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    mounting_position_mm: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    mounting_rotation_deg: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    parts: list = field(default_factory=list)
    box_mm: dict = field(default_factory=lambda: dict(TOOL_BOX_MM))
    parameters: list = field(default_factory=list)
    calibration_part: str | None = None  # The part's file name; Calibrate moves it with the TCP.
    calibration_shift_mm: list = field(default_factory=lambda: [0.0, 0.0, 0.0])  # Flange frame.
    # The TCP on a part: {"part": file name, "point_mm": [x, y, z] in the file, "on": bool}, or None.
    tcp_anchor: dict | None = None
    orientation: str | None = None  # ORIENTATIONS: the flange axis that points down; None: free.

    @property
    def down_axis(self):
        """The flange axis (0-2) that points down while the tool works, or None when free."""
        return ORIENTATIONS.get(self.orientation)

    def to_json(self):
        data = {
            "name": self.name,
            "tcp_mm": [float(v) for v in self.tcp_mm],
            "mounting": {"position_mm": [float(v) for v in self.mounting_position_mm],
                         "rotation_deg": [float(v) for v in self.mounting_rotation_deg]},
        }
        if self.orientation:
            data["orientation"] = self.orientation
        if self.parameters:
            data["parameters"] = [parameter.to_json() for parameter in self.parameters]
        data["parts"] = [part.to_json() for part in self.parts]
        if self.calibration_part or any(self.calibration_shift_mm):
            data["calibration"] = {"part": self.calibration_part,
                                   "shift_mm": [float(v) for v in self.calibration_shift_mm]}
        if self.tcp_anchor:
            data["tcp_anchor"] = {"part": self.tcp_anchor["part"],
                                  "point_mm": [float(v) for v in self.tcp_anchor["point_mm"]],
                                  "on": bool(self.tcp_anchor.get("on"))}
        data["box_mm"] = {key: float(self.box_mm.get(key, TOOL_BOX_MM[key])) for key in TOOL_BOX_MM}
        return data

    def parameter_values(self):
        return {parameter.name: float(parameter.value) for parameter in self.parameters}


def part_matrix(tool, part):
    """4 × 4 (mm): the part's file coordinates to the flange frame."""
    matrix = (placement_matrix(tool.mounting_position_mm, tool.mounting_rotation_deg)
              @ placement_matrix(part.position_mm, part.rotation_deg, part.scale))
    if part.file == tool.calibration_part:
        matrix[:3, 3] += np.asarray(tool.calibration_shift_mm, float)
    return matrix


def anchor_tcp_mm(tool):
    """The TCP (mm, flange frame) given by tcp_anchor when it is on, else None."""
    anchor = tool.tcp_anchor
    if not anchor or not anchor.get("on"):
        return None
    part = next((p for p in tool.parts if p.file == anchor["part"]), None)
    if part is None:
        return None
    point = part_matrix(tool, part) @ np.append(np.asarray(anchor["point_mm"], float), 1.0)
    return [float(v) for v in point[:3]]


def apply_formulas(tool):
    """Compute every part value whose formula is on and store it in the part. A formula that
    fails leaves its value as it was. Returns {(part index, FIELDS key): reason} for those."""
    values = tool.parameter_values()
    errors = {}
    for index, part in enumerate(tool.parts):
        for key, attribute, axis in FIELDS:
            formula = part.formulas.get(key)
            if not formula or not formula.get("on"):
                continue
            try:
                value = evaluate(formula.get("expr", ""), values)
                if attribute == "scale" and not SCALE_RANGE[0] <= value <= SCALE_RANGE[1]:
                    raise FormulaError(f"scale {value:g} is outside {SCALE_RANGE[0]}–{SCALE_RANGE[1]}")
            except FormulaError as exc:
                errors[(index, key)] = str(exc)
                continue
            triple = list(getattr(part, attribute))
            triple[axis] = value
            setattr(part, attribute, triple)
    return errors


def mesh_files(folder):
    """The 3D files in a tool folder, sorted by name."""
    return sorted((p for p in Path(folder).iterdir() if p.suffix.lower() in MESH_SUFFIXES),
                  key=lambda p: p.name.lower())


def tool_folders(root=TOOLS_DIR):
    """The tool folders under Plotter tools/ (with tool.json or 3D files), sorted by name."""
    root = Path(root)
    if not root.is_dir():
        return []
    return sorted((p for p in root.iterdir() if p.is_dir() and ((p / TOOL_FILE).is_file() or mesh_files(p))),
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
                          scale, str(entry.get("color") or PART_COLOR), bool(entry.get("collision", True)),
                          _formulas(entry.get("formulas"), entry["file"])))
    parameters = []
    for entry in data.get("parameters") or []:
        if not isinstance(entry, dict):
            raise ToolError("Every parameter must be an object")
        error = parameter_name_error(entry.get("name"), [p.name for p in parameters])
        if error:
            raise ToolError(f"Parameter {error}")
        try:
            low, high = float(entry.get("min", -1000.0)), float(entry.get("max", 1000.0))
            value = float(entry.get("value", 0.0))
        except (TypeError, ValueError):
            raise ToolError(f"Parameter {entry['name']}: value, min and max must be numbers") from None
        if not all(math.isfinite(v) for v in (low, high, value)) or low > high:
            raise ToolError(f"Parameter {entry['name']}: min must be at most max")
        parameters.append(Parameter(entry["name"], min(max(value, low), high), str(entry.get("unit", "")),
                                    low, high))
    calibration = data.get("calibration") or {}
    if not isinstance(calibration, dict):
        raise ToolError("calibration must be an object")
    calibration_part = calibration.get("part") or None
    if calibration_part is not None and calibration_part not in [part.file for part in parts]:
        raise ToolError(f"Calibration part {calibration_part!r} is not one of the tool's parts")
    anchor = data.get("tcp_anchor")
    if anchor is not None:
        if not isinstance(anchor, dict) or anchor.get("part") not in [part.file for part in parts]:
            raise ToolError("tcp_anchor part must be one of the tool's parts")
        anchor = {"part": anchor["part"], "point_mm": _triple(anchor.get("point_mm"), (0, 0, 0), "tcp_anchor point_mm"),
                  "on": bool(anchor.get("on", False))}
    orientation = data.get("orientation") or None
    if orientation is not None and (not isinstance(orientation, str) or orientation not in ORIENTATIONS):
        raise ToolError(f"orientation must be one of {', '.join(ORIENTATIONS)}")
    box = data.get("box_mm") or {}
    if not isinstance(box, dict):
        raise ToolError("box_mm must be an object")
    try:
        box = {key: float(box.get(key, default)) for key, default in TOOL_BOX_MM.items()}
    except (TypeError, ValueError):
        raise ToolError("box_mm values must be numbers") from None
    tool = Tool(folder, str(data.get("name") or folder.name),
                _triple(data.get("tcp_mm"), (0, 0, 0), "tcp_mm"),
                _triple(mounting.get("position_mm"), (0, 0, 0), "mounting position_mm"),
                _triple(mounting.get("rotation_deg"), (0, 0, 0), "mounting rotation_deg"),
                parts, box, parameters, calibration_part,
                _triple(calibration.get("shift_mm"), (0, 0, 0), "calibration shift_mm"), anchor, orientation)
    apply_formulas(tool)  # Values computed from the parameters (a formula that fails keeps its value).
    tcp = anchor_tcp_mm(tool)
    if tcp is not None:
        tool.tcp_mm = tcp
    return tool


def _formulas(data, file):
    """A part's formulas as read from tool.json; the formulas themselves are checked when used."""
    if data is None:
        return {}
    if not isinstance(data, dict):
        raise ToolError(f"{file} formulas must be an object")
    result = {}
    for key, entry in data.items():
        if key not in FIELD_KEYS:
            raise ToolError(f"{file} formula {key!r}: use one of {', '.join(FIELD_KEYS)}")
        if not isinstance(entry, dict) or not isinstance(entry.get("expr", ""), str):
            raise ToolError(f"{file} formula {key}: needs a text expr")
        result[key] = {"expr": entry.get("expr", ""), "on": bool(entry.get("on", False))}
    return result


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
    meshes = []
    for part in tool.parts:
        path = Path(tool.folder) / part.file
        if not path.is_file():
            raise ToolError(f"Part file not found: {part.file}")
        vertices, faces = _read_mesh(path)
        matrix = part_matrix(tool, part)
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
    """The tool the app loaded last (settings TOOL_PATH, else DEFAULT_TOOL), for scripts.
    Raises ToolError, also when no tool is selected (TOOL_PATH "")."""
    from .. import config
    saved = getattr(config, "TOOL_PATH", None)
    if saved == "":
        raise ToolError("No tool selected (Tool tab)")
    return load_tool(folder_from_setting(saved) if saved else DEFAULT_TOOL)
