"""Safe way to the plot's start pose: straight up, across at a safe height, straight down.

A single joint move (PTP) from wherever the arm is to the start pose turns every joint at a
steady rate, so the pen tip follows a curve that can sag below both ends: with the pen near
the paper or a large wrist turn it went below the paper (user, 2026-12-10). Here the pen first
rises along the paper normal (linear move, orientation unchanged), crosses with a joint move
between two poses at the same height, and comes straight down onto the start pose. The joint
move is sampled with the robot model; if the pen would dip below the safe height anywhere, the
crossing height is raised.

The tool (Tool tab: its 3D parts, or the tool box) counts too: a crossing that flipped the wrist
swung the pen holder nearly into the table while the pen tip stayed above the safe height
(robot, 2026-12-11 13:45). Its lowest point may hang below the pen tip only as far as it does at
the start pose.
"""
from __future__ import annotations

import numpy as np

NAMES = [f"joint{i}" for i in range(1, 7)]
MIN_LEG_MM = 0.5         # Legs shorter than this are left out.
HEIGHT_STEP_MM = 10.0    # The crossing height is raised in these steps.
MAX_HEIGHT_MM = 250.0    # Highest crossing above the paper tried.
SAMPLES = 60             # Points checked along the joint move.
IK_POSITION_M = 1e-4     # A lifted pose must hit its point within 0.1 mm ...
IK_ROTATION_DEG = 0.05   # ... and keep the orientation.


class NoSafeStart(ValueError):
    """No crossing height up to MAX_HEIGHT_MM keeps the pen above the safe height."""


def lifted_pose(model, joints, normal, rise_mm, joint_limits):
    """The pose `rise_mm` along `normal` from `joints`, the orientation unchanged, that a line can
    reach; None without one."""
    if abs(rise_mm) < MIN_LEG_MM:
        return np.asarray(joints[:6], float)
    limits = [joint_limits.get(f"J{i}", (-360.0, 360.0)) for i in range(1, 7)]
    flange = model.tcp_pose(dict(zip(NAMES, joints[:6])))
    target = flange[:3, 3] + np.asarray(normal, float) * rise_mm / 1000.0
    solved, position_error, rotation_error = model.solve_flange_pose(joints[:6], target, flange[:3, :3])
    if position_error > IK_POSITION_M or rotation_error > IK_ROTATION_DEG:
        return None
    if any(not low <= value <= high for value, (low, high) in zip(solved, limits)):
        return None
    if solved[4] * joints[4] < 0:  # A line can't pass J5 = 0° (RC7 error 607F, figure mismatch).
        return None
    return np.asarray(solved, float)


def start_moves(model, tool_offset_m, from_joints, start_joints, normal, paper_point_mm, joint_limits,
                safe_height_mm, tool_points_mm=None):
    """Moves from `from_joints` to `start_joints`: a list of (joints, path, label), path
    "linear" or "joint". `normal` is the paper's upward unit normal, `paper_point_mm` a
    point on the paper; `tool_points_mm` (N × 3, flange frame) the tool: its parts' convex
    hull points or the tool box corners. Raises NoSafeStart when no crossing height works."""
    normal = np.asarray(normal, float) / np.linalg.norm(normal)
    paper = np.asarray(paper_point_mm, float)
    offset = np.asarray(tool_offset_m, float)

    def height(joints):
        tip = model.tcp_pose(dict(zip(NAMES, joints[:6])), offset)[:3, 3] * 1000.0
        return float((tip - paper) @ normal)

    def lifted(joints, to_height):
        """The pose with the same orientation and the pen at `to_height`, or None."""
        return lifted_pose(model, joints, normal, to_height - height(joints), joint_limits)

    corners = None if tool_points_mm is None else np.asarray(tool_points_mm, float) / 1000.0

    def box_height(joints):
        """Height of the tool's lowest point above the paper (mm); the tip without a tool."""
        if corners is None:
            return height(joints)
        flange = model.tcp_pose(dict(zip(NAMES, joints[:6])))
        points = corners @ flange[:3, :3].T + flange[:3, 3]
        return float(((points * 1000.0 - paper) @ normal).min())

    current = np.asarray(from_joints[:6], float)
    start = np.asarray(start_joints[:6], float)
    hang = min(0.0, box_height(start) - height(start))  # The box below the tip at the start pose.

    def lowest(a, b):
        """Lowest pen tip, or tool allowing its hang at the start, along a joint move."""
        return min(min(height(q), box_height(q) - hang) for q in (a + (b - a) * t for t in np.linspace(0.0, 1.0, SAMPLES)))

    safe = max(safe_height_mm, height(start) - MIN_LEG_MM)
    crossing = max(height(start), safe)
    highest = max(MAX_HEIGHT_MM, crossing)  # A start already higher is tried at its own height.
    while crossing <= highest + 1e-9:
        # An arm already above the crossing height is not lowered first: it crosses down to
        # the pose above the start, and only the samples between are checked.
        up = current if height(current) >= crossing - MIN_LEG_MM else lifted(current, crossing)
        above = lifted(start, crossing)
        if up is not None and above is not None and lowest(up, above) >= safe - MIN_LEG_MM:
            moves = []
            if height(up) - height(current) >= MIN_LEG_MM:
                moves.append((up.tolist(), "linear", "lift"))
            if np.abs(above - up).max() > 1e-6:
                moves.append((above.tolist(), "joint", "travel to start"))
            if height(above) - height(start) >= MIN_LEG_MM:
                moves.append((start.tolist(), "linear", "start position"))
            elif moves:
                moves[-1] = (start.tolist(), moves[-1][1], "start position")
            return moves or [(start.tolist(), "joint", "start position")]  # Already there.
        crossing = max(crossing + HEIGHT_STEP_MM, safe)
    raise NoSafeStart(f"No path to the start keeps the pen and the tool {safe_height_mm:.0f} mm above the paper "
                      f"(tried up to {highest:.0f} mm); move the arm up first")
