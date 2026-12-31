"""Reach limit of a tool: where the pen tip can touch the paper, as one closed line saved in the
tool's folder (reach.svg) and shown in the 3D view (2026-12-16).

The paper is flat (no tilt) at a given height. A point counts as reachable when the arm puts the
pen tip there, pen into the paper, at some pen angle about the pen's own axis (as with Turn pen
while up on: each line may start at its own angle; Turn pen while drawing and Rotate pen along line
off), within the joint limits and clear of the self-collision guard's quick check (ReachPlanner,
QuickCollisions); every pen angle and wrist is tried (near the base often only the wrist turned
about 150° is clear). The area is traced along rays from the robot's axis, one per AZIMUTH_STEP_DEG
of J1: each ray's outer and inner edge found to EDGE_MM, then smoothed a little. The outer and
inner edges are one continuous line: joined where J1 cannot point (behind the robot), or by a short
bridge when the area is a full ring. A guide only: Generate still checks every drawing as placed."""
from __future__ import annotations

from datetime import datetime
import json
from pathlib import Path
import re
from xml.sax.saxutils import escape

import numpy as np

REACH_FILE = "reach.svg"
AZIMUTH_STEP_DEG = 2.0  # One ray per this much of J1's direction.
RAY_STEP_MM = 10.0      # Points checked along each ray, then each edge refined ...
EDGE_MM = 1.0           # ... to this.
EXTENT_MM = 700.0       # Rays this long from the robot's axis.
ANGLE_STEP_DEG = 15.0   # Pen angles tried at each point.
SMOOTH_RAYS = 2         # The edges are smoothed over this many rays either side (median, then mean).
SIMPLIFY_MM = 0.2       # The line, simplified this much.
CHUNK = 3000            # Points posed at once (memory).
POSES_PER_CALL = 20000  # Poses per collision check call (memory).


def _reachable(planner, points, cancelled=lambda: False, progress=lambda percent: None, done=0.0, share=100.0):
    """(N,) True where the pen tip reaches the point at some pen angle and wrist, clear of the
    quick self-collision check: the most natural poses (wrist least turned) first, in growing
    groups, for the points still open."""
    from .reach import Cancelled
    points = np.asarray(points, float)
    reach = np.zeros(len(points), bool)
    for start in range(0, len(points), CHUNK):
        if cancelled():
            raise Cancelled
        progress(done + share * start / max(len(points), 1))
        chunk = points[start:start + CHUNK]
        joints, good = planner._poses(chunk)  # (N, angles, 2 wrists, 6), (N, angles, 2)
        n = len(chunk)
        joints, good = joints.reshape(n, -1, 6), good.reshape(n, -1)
        score = np.where(good, np.abs(joints[..., 3]) + np.abs(joints[..., 5]), np.inf)
        order = np.argsort(score, axis=1)
        found = np.zeros(n, bool)
        # Poses in growing groups by rank, for the points still open: few calls (2026-12-16: one
        # call per rank took 22 min for HorizontalHolder, whose base hole needs every pose), yet
        # most points are settled by their first pose or two.
        for ranks in (slice(0, 1), slice(1, 4), slice(4, 12), slice(12, None)):
            todo = np.flatnonzero(~found)
            point, rank = np.nonzero(good[todo[:, None], order[todo, ranks]])
            point = todo[point]
            state = order[point, rank + ranks.start]
            for part in range(0, len(point), POSES_PER_CALL):
                rows = slice(part, part + POSES_PER_CALL)
                poses = joints[point[rows], state[rows]].astype(float)
                clear = ~planner.checker(poses) if planner.checker is not None else np.ones(len(poses), bool)
                found[point[rows][clear]] = True
        reach[start:start + CHUNK] = found
    return reach


def _smooth_edge(values, rays, closed):
    """Median, then mean, over `rays` either side (wrapping round when `closed`)."""
    if rays <= 0 or len(values) < 2 * rays + 1:
        return values
    padded = np.pad(values, rays, mode="wrap" if closed else "edge")
    windows = np.lib.stride_tricks.sliding_window_view(padded, 2 * rays + 1)
    median = np.median(windows, axis=1)
    padded = np.pad(median, rays, mode="wrap" if closed else "edge")
    return np.lib.stride_tricks.sliding_window_view(padded, 2 * rays + 1).mean(axis=1)


def trace_reach(reachable, z_mm=0.0, extent_mm=EXTENT_MM, azimuth_step_deg=AZIMUTH_STEP_DEG,
                ray_step_mm=RAY_STEP_MM, edge_mm=EDGE_MM, smooth_rays=SMOOTH_RAYS,
                progress=lambda percent: None, to_points=None):
    """The reachable area's edge as one closed line (N, 2) in mm, or None when nothing is
    reachable. `reachable(points (N, 3) mm)` -> (N,) bool. `to_points((N, 2) mm)` puts the rays on
    another plane than the level one at `z_mm` (surface_reach). On each ray the outer reachable
    stretch counts (a pocket of one sample inside it is left out)."""
    azimuths = np.radians(np.arange(0.0, 360.0, azimuth_step_deg))
    radii = np.arange(0.0, extent_mm + 1e-9, ray_step_mm)
    directions = np.column_stack([np.cos(azimuths), np.sin(azimuths)])

    def points(rays, r):
        xy = directions[rays] * np.asarray(r, float)[:, None]
        return np.column_stack([xy, np.full(len(xy), float(z_mm))]) if to_points is None else to_points(xy)
    # Each ray from the outside in, all rays a radius at a time, until two unreachable samples
    # in a row after reachable ones: the hole near the base, where every pose must be checked
    # (about 72 a point), is not searched further.
    samples = np.zeros((len(azimuths), len(radii)), bool)
    seen, misses = np.zeros(len(azimuths), bool), np.zeros(len(azimuths), int)
    for index in range(len(radii) - 1, -1, -1):
        open_rays = np.flatnonzero(misses < 2)
        if not len(open_rays):
            break
        ok = reachable(points(open_rays, np.full(len(open_rays), radii[index])))
        samples[open_rays, index] = ok
        seen[open_rays] |= ok
        misses[open_rays] = np.where(ok, 0, misses[open_rays] + seen[open_rays])
        progress(60.0 * (len(radii) - index) / len(radii))
    # A single unreachable sample inside a stretch is a pocket, not an edge.
    samples[:, 1:-1] |= samples[:, :-2] & samples[:, 2:]
    progress(60.0)
    inner, outer = np.full(len(azimuths), np.nan), np.full(len(azimuths), np.nan)
    first, last = np.zeros(len(azimuths), int), np.zeros(len(azimuths), int)
    for k, row in enumerate(samples):
        edges = np.flatnonzero(np.diff(np.concatenate([[0], row.astype(int), [0]])))
        if not len(edges):
            continue
        starts, ends = edges[0::2], edges[1::2] - 1  # Index of the first and last reachable sample.
        longest = int(np.argmax(ends - starts))
        first[k], last[k] = starts[longest], ends[longest]
        inner[k], outer[k] = radii[first[k]], radii[last[k]]
    valid = ~np.isnan(outer)
    if not valid.any():
        return None
    # Each edge by bisection between its reachable and unreachable samples (all rays at once).
    k_out = np.flatnonzero(valid & (last < len(radii) - 1))
    k_in = np.flatnonzero(valid & (first > 0))
    good = np.concatenate([radii[last[k_out]], radii[first[k_in]]])
    bad = np.concatenate([radii[last[k_out] + 1], radii[first[k_in] - 1]])
    which = np.concatenate([k_out, k_in])
    while len(which) and np.max(np.abs(good - bad)) > edge_mm:
        middle = 0.5 * (good + bad)
        ok = reachable(points(which, middle))
        good, bad = np.where(ok, middle, good), np.where(ok, bad, middle)
    outer[k_out], inner[k_in] = good[:len(k_out)], good[len(k_out):]
    progress(95.0)
    if valid.all():  # A full ring: the outer edge round, a bridge in, the inner edge round the other way.
        outer, inner = _smooth_edge(outer, smooth_rays, True), _smooth_edge(inner, smooth_rays, True)
        bridge = int(np.argmin(outer - inner))
        order = np.roll(np.arange(len(azimuths)), -bridge)
        out = directions[order] * outer[order, None]
        back = directions[order[::-1]] * inner[order[::-1], None]
        line = np.vstack([out, out[:1], directions[order[:1]] * inner[order[:1], None], back])
    else:  # Open where J1 cannot point: the longest run of rays, out along the outer edge, back along the inner.
        start = int(np.flatnonzero(~valid)[-1]) + 1  # Start after a gap, so no run is cut in two.
        order = np.roll(np.arange(len(azimuths)), -start)
        runs, current = [], []
        for k in order:
            if valid[k]:
                current.append(k)
            elif current:
                runs.append(current); current = []
        if current:
            runs.append(current)
        run = np.array(max(runs, key=len))
        o, i = _smooth_edge(outer[run], smooth_rays, False), _smooth_edge(inner[run], smooth_rays, False)
        line = np.vstack([directions[run] * o[:, None], (directions[run] * i[:, None])[::-1]])
    line = _simplify(line, SIMPLIFY_MM)
    return np.vstack([line, line[:1]])


def _simplify(points, tolerance):
    from .track import simplify  # Takes 3D points.
    points = np.asarray(points, float)
    return simplify(np.column_stack([points, np.zeros(len(points))]), tolerance)[:, :2]


def _area(loop):
    x, y = loop[:, 0], loop[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))


def write_reach_svg(path, outline_mm, info):
    """Save the line in robot coordinates: SVG x = robot X, SVG y = -robot Y (mm), so it reads as
    the robot seen from above with Y up. `info` (JSON) goes with it."""
    outline_mm = np.asarray(outline_mm, float)
    low, high = outline_mm.min(axis=0) - 10.0, outline_mm.max(axis=0) + 10.0
    width, height = high - low
    d = "M " + " L ".join(f"{x:.2f},{-y:.2f}" for x, y in outline_mm[:-1]) + " Z"
    text = (f'<?xml version="1.0" encoding="UTF-8"?>\n'
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{width:.1f}mm" height="{height:.1f}mm" '
            f'viewBox="{low[0]:.2f} {-high[1]:.2f} {width:.2f} {height:.2f}">\n'
            f'  <title>Reach limit</title>\n'
            f'  <desc>{escape(json.dumps(info))}</desc>\n'
            f'  <path id="reach" fill="none" stroke="#ff4040" stroke-width="0.5" d="{d}"/>\n'
            f'</svg>\n')
    path = Path(path)
    temporary = path.with_suffix(".tmp")
    temporary.write_text(text, encoding="utf-8")
    temporary.replace(path)


def read_reach_svg(path):
    """(points (N, 3) mm, info) from a reach.svg; None when missing or unreadable."""
    try:
        text = Path(path).read_text(encoding="utf-8")
        d = re.search(r'<path[^>]*id="reach"[^>]*\sd="([^"]+)"', text).group(1)
        desc = re.search(r"<desc>(.*?)</desc>", text, re.S)
        from xml.sax.saxutils import unescape
        info = json.loads(unescape(desc.group(1))) if desc else {}
        pairs = np.array([float(v) for v in re.findall(r"-?\d+(?:\.\d+)?", d)]).reshape(-1, 2)
        z = float(info.get("paper_height_mm", 0.0))
        points = np.column_stack([pairs[:, 0], -pairs[:, 1], np.full(len(pairs), z)])
        return np.vstack([points, points[:1]]), info
    except Exception:  # Missing, edited by hand or broken: nothing is shown.
        return None


def reach_info(tool_name, z_mm, pen_axis):
    return {"tool": tool_name, "paper_height_mm": round(float(z_mm), 2), "pen_axis": int(pen_axis),
            "generated": datetime.now().strftime("%Y-%m-%d %H:%M"), "azimuth_step_deg": AZIMUTH_STEP_DEG,
            "edge_mm": EDGE_MM, "pen_angle_step_deg": ANGLE_STEP_DEG,
            "settings": "Turn pen while up on, Turn pen while drawing off, Rotate pen along line off; "
                        "paper flat; joint limits and the self-collision quick check"}


def area_mm2(outline_mm):
    return abs(_area(np.asarray(outline_mm, float)[:-1]))


def radius_range_mm(outline_mm):
    r = np.hypot(*np.asarray(outline_mm, float)[:, :2].T)
    return float(r.min()), float(r.max())


def _planner(model, checker, offset_m, pen_axis, direction, joint_limits):
    from .reach import ReachPlanner
    from .solve import pen_orientation
    planner = ReachPlanner(model, [], -direction, 0.0, 0.0, offset_m, pen_axis, direction, joint_limits, checker)
    planner.angles = np.arange(0.0, 360.0, ANGLE_STEP_DEG)
    planner.rotations = np.array([pen_orientation(pen_axis, direction, a) for a in planner.angles])
    return planner


def surface_reach(model, checker, offset_m, pen_axis, plane, joint_limits, cancelled=lambda: False,
                  progress=lambda percent: None):
    """The reach line (N, 3) mm on a surface (Surface tab): as a tool's reach limit, but on its plane,
    the pen perpendicular to it. The rays start where the shoulder is nearest the plane: the arm
    reaches about equally far from there in every direction. ValueError when nothing is reachable."""
    from .arm_ik import ClosedForm
    from .track import Placement
    rx, ry = plane.angles()
    axes = Placement(rx=rx, ry=ry).rotation()[:, :2]
    shoulder = np.array([0.0, 0.0, ClosedForm(model).shoulder_z * 1000.0])
    foot = shoulder - ((shoulder - plane.centre) @ plane.normal) * plane.normal

    def to_points(uv):
        return foot + np.asarray(uv, float) @ axes.T
    planner = _planner(model, checker, offset_m, pen_axis, -np.asarray(plane.normal, float), joint_limits)
    line = trace_reach(lambda points: _reachable(planner, points, cancelled), progress=progress, to_points=to_points)
    if line is None:
        raise ValueError("no point on this surface is within reach with the pen perpendicular to it")
    progress(100.0)
    return to_points(line)


def generate_reach(model, checker, offset_m, pen_axis, z_mm, joint_limits, folder, tool_name,
                   cancelled=lambda: False, progress=lambda percent: None):
    """Compute a tool's reach limit and save it as `folder`/reach.svg. Returns (points (N, 3) mm,
    info); raises ValueError when no point is reachable, reach.Cancelled when cancelled."""
    planner = _planner(model, checker, offset_m, pen_axis, np.array([0.0, 0.0, -1.0]), joint_limits)
    line = trace_reach(lambda points: _reachable(planner, points, cancelled), z_mm, progress=progress)
    if line is None:
        raise ValueError("no point at this paper height is within reach")
    progress(100.0)
    info = reach_info(tool_name, z_mm, pen_axis)
    write_reach_svg(Path(folder) / REACH_FILE, line, info)
    return read_reach_svg(Path(folder) / REACH_FILE)
