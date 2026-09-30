from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path

import numpy as np
import trimesh


Color = tuple[float, float, float, float]


@dataclass
class ToolPart:
    name: str
    vertices: np.ndarray
    faces: np.ndarray
    color: Color
    smooth: bool = False


@dataclass
class ToolMesh:
    key: str
    name: str
    parts: tuple[ToolPart, ...]


def _part(name: str, vertices, faces, color: Color, smooth: bool = False) -> ToolPart:
    return ToolPart(
        name=name,
        vertices=np.asarray(vertices, dtype=float),
        faces=np.asarray(faces, dtype=np.int32),
        color=color,
        smooth=smooth,
    )


def _box_part(name: str, center, size, color: Color) -> ToolPart:
    cx, cy, cz = center
    sx, sy, sz = (v / 2.0 for v in size)
    vertices = [
        (cx - sx, cy - sy, cz - sz),
        (cx + sx, cy - sy, cz - sz),
        (cx + sx, cy + sy, cz - sz),
        (cx - sx, cy + sy, cz - sz),
        (cx - sx, cy - sy, cz + sz),
        (cx + sx, cy - sy, cz + sz),
        (cx + sx, cy + sy, cz + sz),
        (cx - sx, cy + sy, cz + sz),
    ]
    faces = [
        (0, 1, 2), (0, 2, 3),
        (4, 6, 5), (4, 7, 6),
        (0, 4, 5), (0, 5, 1),
        (1, 5, 6), (1, 6, 2),
        (2, 6, 7), (2, 7, 3),
        (3, 7, 4), (3, 4, 0),
    ]
    return _part(name, vertices, faces, color)


def _cylinder_z_part(
    name: str,
    radius: float,
    height: float,
    center=(0.0, 0.0, 0.0),
    color: Color = (0.7, 0.7, 0.7, 1.0),
    segments: int = 48,
    smooth: bool = True,
) -> ToolPart:
    cx, cy, cz = center
    z_top = cz + height / 2.0
    z_bottom = cz - height / 2.0
    top = []
    bottom = []
    for index in range(segments):
        angle = 2.0 * math.pi * index / segments
        x = cx + math.cos(angle) * radius
        y = cy + math.sin(angle) * radius
        top.append((x, y, z_top))
        bottom.append((x, y, z_bottom))

    vertices = top + bottom + [(cx, cy, z_top), (cx, cy, z_bottom)]
    top_center = segments * 2
    bottom_center = top_center + 1
    faces = []
    for index in range(segments):
        nxt = (index + 1) % segments
        faces.append((index, segments + index, segments + nxt))
        faces.append((index, segments + nxt, nxt))
        faces.append((top_center, index, nxt))
        faces.append((bottom_center, segments + nxt, segments + index))
    return _part(name, vertices, faces, color, smooth=smooth)


def _ellipse_ring_part(
    name: str,
    center,
    outer_radius,
    inner_radius,
    thickness: float,
    color: Color,
    segments: int = 72,
) -> ToolPart:
    cx, cy, cz = center
    outer_x, outer_y = outer_radius
    inner_x, inner_y = inner_radius
    z_top = cz + thickness / 2.0
    z_bottom = cz - thickness / 2.0

    outer_top = []
    inner_top = []
    outer_bottom = []
    inner_bottom = []
    for index in range(segments):
        angle = 2.0 * math.pi * index / segments
        ca = math.cos(angle)
        sa = math.sin(angle)
        outer_top.append((cx + ca * outer_x, cy + sa * outer_y, z_top))
        inner_top.append((cx + ca * inner_x, cy + sa * inner_y, z_top))
        outer_bottom.append((cx + ca * outer_x, cy + sa * outer_y, z_bottom))
        inner_bottom.append((cx + ca * inner_x, cy + sa * inner_y, z_bottom))

    vertices = outer_top + inner_top + outer_bottom + inner_bottom
    inner_top_offset = segments
    outer_bottom_offset = segments * 2
    inner_bottom_offset = segments * 3
    faces = []
    for index in range(segments):
        nxt = (index + 1) % segments
        outer_i = index
        outer_j = nxt
        inner_i = inner_top_offset + index
        inner_j = inner_top_offset + nxt
        outer_bottom_i = outer_bottom_offset + index
        outer_bottom_j = outer_bottom_offset + nxt
        inner_bottom_i = inner_bottom_offset + index
        inner_bottom_j = inner_bottom_offset + nxt

        faces.append((outer_i, outer_j, inner_j))
        faces.append((outer_i, inner_j, inner_i))
        faces.append((outer_bottom_i, inner_bottom_j, outer_bottom_j))
        faces.append((outer_bottom_i, inner_bottom_i, inner_bottom_j))
        faces.append((outer_i, outer_bottom_i, outer_bottom_j))
        faces.append((outer_i, outer_bottom_j, outer_j))
        faces.append((inner_i, inner_j, inner_bottom_j))
        faces.append((inner_i, inner_bottom_j, inner_bottom_i))

    return _part(name, vertices, faces, color)


def _prism_part(name: str, points, z_center: float, thickness: float, color: Color) -> ToolPart:
    z_top = z_center + thickness / 2.0
    z_bottom = z_center - thickness / 2.0
    top = [(x, y, z_top) for x, y in points]
    bottom = [(x, y, z_bottom) for x, y in points]
    vertices = top + bottom
    count = len(points)
    faces = []

    for index in range(1, count - 1):
        faces.append((0, index, index + 1))
        faces.append((count, count + index + 1, count + index))

    for index in range(count):
        nxt = (index + 1) % count
        faces.append((index, count + index, count + nxt))
        faces.append((index, count + nxt, nxt))

    return _part(name, vertices, faces, color)


def _build_bottle_opener() -> ToolMesh:
    metal = (0.72, 0.75, 0.76, 1.0)
    brushed = (0.60, 0.64, 0.66, 1.0)
    dark = (0.12, 0.13, 0.14, 1.0)
    bolt = (0.05, 0.055, 0.06, 1.0)

    parts: list[ToolPart] = [
        _cylinder_z_part("tool flange", 0.036, 0.012, color=dark, segments=56, smooth=True),
        _cylinder_z_part("center hub", 0.020, 0.020, center=(0.0, 0.0, 0.004), color=(0.24, 0.25, 0.26, 1.0), segments=48, smooth=True),
        _box_part("mount neck", (0.032, 0.0, 0.0), (0.045, 0.034, 0.008), brushed),
        _box_part("handle", (0.095, 0.0, 0.0), (0.125, 0.026, 0.006), metal),
        _ellipse_ring_part("opener head", (0.178, 0.0, 0.0), (0.052, 0.036), (0.028, 0.017), 0.006, metal),
        _prism_part("cap hook", [(0.197, -0.011), (0.232, 0.0), (0.197, 0.011)], 0.0, 0.008, brushed),
        _box_part("cap lifting lip", (0.218, 0.0, -0.006), (0.024, 0.016, 0.006), dark),
    ]

    for x, y in ((0.024, 0.024), (0.024, -0.024), (-0.024, 0.024), (-0.024, -0.024)):
        parts.append(_cylinder_z_part("flange bolt", 0.0042, 0.006, center=(x, y, 0.009), color=bolt, segments=20, smooth=True))

    for x in (0.070, 0.120):
        parts.append(_cylinder_z_part("handle rivet", 0.005, 0.008, center=(x, 0.0, 0.003), color=dark, segments=24, smooth=True))

    return ToolMesh("bottle_opener", "Bottle opener", tuple(parts))


def _material_color(geometry: trimesh.Trimesh) -> Color:
    material = getattr(geometry.visual, "material", None)
    diffuse = getattr(material, "diffuse", None)
    if diffuse is not None and len(diffuse) >= 3:
        values = np.asarray(diffuse, dtype=float) / 255.0
        alpha = float(values[3]) if len(values) >= 4 else 1.0
        return (float(values[0]), float(values[1]), float(values[2]), alpha)

    name = (getattr(material, "name", "") or "").lower()
    if "orange" in name:
        return (1.0, 0.50, 0.0, 1.0)
    if "gray" in name or "grey" in name:
        return (0.74, 0.74, 0.74, 1.0)
    return (0.9, 0.9, 0.9, 1.0)


def _load_obj_tool(path: Path, key: str, name: str) -> ToolMesh | None:
    if not path.is_file():
        return None

    try:
        loaded = trimesh.load(path, process=False)
    except Exception:
        return None

    meshes: list[tuple[str, trimesh.Trimesh]] = []
    if isinstance(loaded, trimesh.Trimesh):
        meshes.append((path.stem, loaded))
    elif isinstance(loaded, trimesh.Scene):
        for node_name in loaded.graph.nodes_geometry:
            node_transform, geometry_name = loaded.graph[node_name]
            geometry = loaded.geometry[geometry_name].copy()
            geometry.apply_transform(node_transform)
            meshes.append((geometry_name, geometry))

    if not meshes:
        return None

    raw_parts: list[tuple[str, np.ndarray, np.ndarray, Color]] = []
    all_vertices = []
    for part_name, mesh in meshes:
        vertices = np.asarray(mesh.vertices, dtype=float).copy()
        faces = np.asarray(mesh.faces, dtype=np.int32).copy()
        if len(vertices) == 0 or len(faces) == 0:
            continue

        # OBJ axes: Z is length, X is width, Y is thickness.
        # Tool axes: X extends forward from tool0, Y is width, Z is face normal.
        # Rotate 180 degrees around tool Z so the handle end mounts to the robot.
        vertices = vertices[:, [2, 0, 1]]
        vertices[:, :2] *= -1.0
        raw_parts.append((part_name, vertices, faces, _material_color(mesh)))
        all_vertices.append(vertices)

    if not raw_parts:
        return None

    bounds = np.vstack(all_vertices)
    mins = bounds.min(axis=0)
    maxs = bounds.max(axis=0)
    scale = 0.230 / max(1e-9, maxs[0] - mins[0])
    offset = np.asarray(
        [
            0.040 - mins[0] * scale,
            -((mins[1] + maxs[1]) * scale) / 2.0,
            -((mins[2] + maxs[2]) * scale) / 2.0,
        ],
        dtype=float,
    )

    parts: list[ToolPart] = [
        _cylinder_z_part("tool flange", 0.036, 0.012, color=(0.12, 0.13, 0.14, 1.0), segments=56, smooth=True),
        _cylinder_z_part("center hub", 0.020, 0.020, center=(0.0, 0.0, 0.004), color=(0.24, 0.25, 0.26, 1.0), segments=48, smooth=True),
        _box_part("mount neck", (0.030, 0.0, 0.0), (0.040, 0.032, 0.010), (0.60, 0.64, 0.66, 1.0)),
    ]
    for x, y in ((0.024, 0.024), (0.024, -0.024), (-0.024, 0.024), (-0.024, -0.024)):
        parts.append(_cylinder_z_part("flange bolt", 0.0042, 0.006, center=(x, y, 0.009), color=(0.05, 0.055, 0.06, 1.0), segments=20, smooth=True))

    for part_name, vertices, faces, color in raw_parts:
        parts.append(_part(part_name, vertices * scale + offset, faces, color, smooth=True))

    return ToolMesh(key, name, tuple(parts))


def build_tool_meshes() -> dict[str, ToolMesh]:
    root = Path(__file__).resolve().parent
    tools = [
        ToolMesh("none", "No tool", ()),
        _build_bottle_opener(),
    ]
    imported = _load_obj_tool(root / "tools" / "beer_opener.obj", "beer_opener_obj", "Beer opener OBJ")
    if imported is not None:
        tools.append(imported)
    return {tool.key: tool for tool in tools}
