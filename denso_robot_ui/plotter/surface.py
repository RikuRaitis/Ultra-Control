"""Surfaces (Surface tab, user, 2026-12-30): flat planes taught with the pen tip.

A surface is the best-fit plane (least squares) through three or more points that the user jogs
the calibrated pen tip to and stores. The Plotter can plot on it instead of on the level paper
(Paper height and Tilt): the surface gives the Plotter's frame, so the pen stays perpendicular to
it and the toolpath, Simulate, the 3D view and plotting are unchanged. Flat only for now; curved
surfaces are a later step (Project_status.md, Surface).

Everything is in mm, robot coordinates. The normal points out of the surface, to the side the pen
comes from: up for a surface that faces up (Z > 0); for a steep one, towards the robot's axis.
*Flip normal* turns it round.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math

import numpy as np

from .track import Placement

FLAT_WARNING_MM = 0.5  # A point further than this from the fitted plane: the surface is not flat.
MIN_SPREAD_MM = 5.0  # The points must spread at least this far across, both ways, to give a plane.
MAX_TILT_DEG = 80.0  # The Plotter plots on surfaces up to this tilt from level.
GROUND_NAME = "Ground"  # Always there: level at Z 0 mm of the robot base, no points, not deleted.
DISC_RADIUS_MM = 500.0  # The round area drawn around each surface (its plane has no edge).
DISC_CORNERS = 72


class SurfaceError(ValueError):
    """The points do not give a plane."""


@dataclass(eq=False)
class SurfacePoint:
    name: str
    xyz: list  # Pen tip (mm).
    joints: list | None = None  # The joints it was stored at (degrees), to recompute after a recalibration.


@dataclass(eq=False)
class Surface:
    name: str
    points: list = field(default_factory=list)  # SurfacePoint
    flip: bool = False
    fixed: bool = False  # The Ground.
    check: bool = False  # The self-collision guard keeps the arm and tool in front of it (Settings tab).
    visible: bool = True  # In the 3D view (View panel).
    reach: dict | None = None  # Reach line: {"tool", "generated", "line": [[x, y, z] mm]}.

    def xyz(self):
        return np.array([p.xyz for p in self.points], float).reshape(-1, 3)

    def plane(self):
        """The plane through the points; SurfaceError when they don't give one."""
        if self.fixed:
            return Plane(np.zeros(3), np.array([0.0, 0.0, 1.0]), 0.0, np.zeros(0))
        return fit_plane(self.xyz(), self.flip)


def ground_surface(check=True):
    return Surface(GROUND_NAME, fixed=True, check=check)


def surface_at(name, z, rx=0.0, ry=0.0, x=300.0, y=0.0, half=100.0):
    """A surface at height `z` (mm) and tilt (degrees) through robot X, Y: four points around them."""
    rotation = Placement(rx=rx, ry=ry).rotation()
    corners = [(-half, -half), (half, -half), (half, half), (-half, half)]
    return Surface(name, [SurfacePoint(f"P{'ABCD'[i]}", [round(float(v), 4) for v in
                                                         np.array([x, y, z]) + rotation @ [u, v, 0.0]])
                          for i, (u, v) in enumerate(corners)])


def with_ground(surfaces, check=True):
    """`surfaces` with the Ground (first when it was not among them). A taught surface of that name
    gives way to it when it lies at Z 0, else it gets another name."""
    if any(s.fixed for s in surfaces):
        return surfaces
    ground, kept = ground_surface(check), []
    for surface in surfaces:
        if surface.name == GROUND_NAME:
            try:
                plane = surface.plane()
                same = plane.tilt_deg < 0.1 and abs(plane.centre[2]) < 0.5 and plane.normal[2] > 0
            except SurfaceError:
                same = False
            if same:
                continue
            surface.name = next_name({s.name for s in surfaces}, GROUND_NAME + " ")
        kept.append(surface)
    return [ground, *kept]


@dataclass
class Plane:
    centre: np.ndarray  # mm
    normal: np.ndarray  # Unit; out of the surface.
    flatness_mm: float  # Largest distance of a point from the plane.
    distances: np.ndarray  # Each point's signed distance from the plane (mm).

    @property
    def tilt_deg(self):
        """The angle between the surface and level."""
        return math.degrees(math.acos(min(1.0, abs(float(self.normal[2])))))

    def height_at(self, x, y):
        """Z (mm) of the plane at robot X, Y; None on a vertical plane."""
        n = self.normal
        if abs(n[2]) < 1e-9:
            return None
        return float(self.centre[2] - (n[0] * (x - self.centre[0]) + n[1] * (y - self.centre[1])) / n[2])

    def angles(self):
        """(rx, ry) degrees: Placement's rotation (X then Y, no Z turn) whose Z axis is the normal."""
        n = self.normal
        rx = -math.degrees(math.asin(max(-1.0, min(1.0, float(n[1])))))
        ry = math.degrees(math.atan2(float(n[0]), float(n[2])))
        return rx, ry

    def frame(self, x, y):
        """The Plotter's frame on this plane: through the plane's point under robot X, Y (the paper
        sheet's centre), its X and Y axes the robot's X and Y tilted onto the plane."""
        if self.tilt_deg > MAX_TILT_DEG:
            raise SurfaceError(f"the surface is tilted {self.tilt_deg:.0f}°; the Plotter plots on "
                               f"surfaces up to {MAX_TILT_DEG:.0f}°")
        rx, ry = self.angles()
        return Placement(x=float(x), y=float(y), z=self.height_at(x, y), rx=rx, ry=ry, rz=0.0, scale=1.0)

    def to_local(self, points_mm):
        """Points (mm) to (u, v) on the plane, along the frame's X and Y axes."""
        rx, ry = self.angles()
        rotation = Placement(rx=rx, ry=ry).rotation()
        return (np.asarray(points_mm, float).reshape(-1, 3) - self.centre) @ rotation[:, :2]

    def from_local(self, uv):
        rx, ry = self.angles()
        rotation = Placement(rx=rx, ry=ry).rotation()
        return self.centre + np.asarray(uv, float).reshape(-1, 2) @ rotation[:, :2].T

    def disc(self, radius=DISC_RADIUS_MM):
        """A closed circle (mm) on the plane round its centre, (DISC_CORNERS + 1, 3)."""
        angle = np.linspace(0.0, 2.0 * math.pi, DISC_CORNERS + 1)
        return self.from_local(radius * np.column_stack([np.cos(angle), np.sin(angle)]))

    def outline(self, points_mm):
        """The closed outline (mm) of the points on the plane: their convex hull, (M + 1, 3)."""
        hull = convex_hull(self.to_local(points_mm))
        return self.from_local(np.vstack([hull, hull[:1]]))


def fit_plane(points_mm, flip=False):
    """The least-squares plane through the points (mm); SurfaceError when they don't give one."""
    points = np.asarray(points_mm, float).reshape(-1, 3)
    if len(points) < 3:
        raise SurfaceError(f"a surface needs at least 3 points ({len(points)} now)")
    centre = points.mean(axis=0)
    _, spread, axes = np.linalg.svd(points - centre)
    # Singular values over sqrt(n) are the RMS spread along the axes; the smallest is the normal.
    if spread[1] / math.sqrt(len(points)) < MIN_SPREAD_MM / 2.0:
        raise SurfaceError("the points are too close together or in a line")
    normal = axes[2] / np.linalg.norm(axes[2])
    if abs(normal[2]) > 0.1:
        outward = normal[2] > 0.0
    else:  # A steep surface: the pen comes from the robot's side.
        outward = float(normal[:2] @ -centre[:2]) > 0.0
    if not outward:
        normal = -normal
    if flip:
        normal = -normal
    distances = (points - centre) @ normal
    return Plane(centre, normal, float(np.abs(distances).max()), distances)


def convex_hull(points_2d):
    """Convex hull (counter-clockwise, no repeat) of 2D points: Andrew's monotone chain."""
    points = sorted({(round(float(x), 9), round(float(y), 9)) for x, y in np.asarray(points_2d, float)})
    if len(points) < 3:
        return np.array(points, float)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in points:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(points):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1], float)


def inside_outline(uv, hull):
    """Points (u, v) inside or on the convex `hull` (counter-clockwise)."""
    uv = np.asarray(uv, float).reshape(-1, 2)
    if len(hull) < 3:
        return np.zeros(len(uv), bool)
    a, b = hull, np.roll(hull, -1, axis=0)
    cross = ((b[:, 0] - a[:, 0])[None] * (uv[:, None, 1] - a[None, :, 1])
             - (b[:, 1] - a[:, 1])[None] * (uv[:, None, 0] - a[None, :, 0]))
    return (cross >= -1e-6).all(axis=1)


def next_name(used, prefix=""):
    """A, B, ..., Z, AA, ... (with `prefix`): the first not in `used`."""
    for index in range(1, 100_000):
        name, n = "", index
        while n:
            n, rest = divmod(n - 1, 26)
            name = chr(65 + rest) + name
        if prefix + name not in used:
            return prefix + name
    return f"{prefix}{len(used) + 1}"


# ----- Settings (settings.json SURFACES) -----
def surface_to_dict(surface):
    extra = {"check": bool(surface.check)}
    if surface.fixed:
        extra["fixed"] = True
    if not surface.visible:
        extra["visible"] = False
    if surface.reach is not None:
        extra["reach"] = surface.reach
    return {"name": surface.name, "flip": bool(surface.flip), **extra,
            "points": [{"name": p.name, "x": float(p.xyz[0]), "y": float(p.xyz[1]), "z": float(p.xyz[2]),
                        **({"joints": [float(j) for j in p.joints]} if p.joints is not None else {})}
                       for p in surface.points]}


def same_place(one, two):
    """The same surface: name, points and side (not what is shown or checked)."""
    keys = ("name", "flip", "points", "fixed")
    a, b = surface_to_dict(one), surface_to_dict(two)
    return all(a.get(k) == b.get(k) for k in keys)


def surface_from_dict(saved):
    """A Surface from surface_to_dict; ValueError for a bad entry."""
    try:
        points = []
        for p in saved.get("points") or []:
            joints = p.get("joints")
            joints = [float(j) for j in joints] if isinstance(joints, list) and len(joints) == 6 else None
            points.append(SurfacePoint(str(p["name"]), [float(p[k]) for k in ("x", "y", "z")], joints))
        if saved.get("fixed") is True:
            points = []
        reach = saved.get("reach")
        if not (isinstance(reach, dict) and isinstance(reach.get("line"), list) and len(reach["line"]) > 2
                and np.array(reach["line"], float).shape[1:] == (3,)):
            reach = None
        return Surface(GROUND_NAME if saved.get("fixed") is True else str(saved["name"]), points,
                       bool(saved.get("flip", False)) and saved.get("fixed") is not True, saved.get("fixed") is True,
                       bool(saved.get("check", False)), saved.get("visible", True) is not False, reach)
    except (KeyError, TypeError, AttributeError) as exc:
        raise ValueError(f"bad surface: {exc}") from exc


def surfaces_from_settings(saved):
    """(surfaces, problems) from the saved list; bad entries are left out and named."""
    surfaces, problems = [], []
    for entry in saved if isinstance(saved, list) else []:
        try:
            surfaces.append(surface_from_dict(entry))
        except ValueError as exc:
            problems.append(str(exc))
    return surfaces, problems
