"""Model estimate of the tool-head path between two joint poses, for the 3D view."""
import math

import numpy as np

JOINT_STEP_DEG = 2.0
LINEAR_STEP_MM = 5.0
MAX_SAMPLES = 200


def _joint_dict(values):
    return {f"joint{i}": float(v) for i, v in enumerate(values[:6], 1)}


def tool_path_mm(model, start, end, tool_offset, path="joint"):
    """(N, 3) tool-head positions in mm from joint pose `start` to `end` (degrees).

    joint: all joints interpolated together, so the tool head follows a curve.
    linear: the J6 flange moves in a straight line while its orientation turns
    evenly (as the controller does with Tool0); the tool head follows from that.
    """
    start, end = np.asarray(start[:6], dtype=float), np.asarray(end[:6], dtype=float)
    offset = np.zeros(3) if tool_offset is None else np.asarray(tool_offset, dtype=float)
    if path == "joint":
        count = min(MAX_SAMPLES, max(2, math.ceil(np.abs(end - start).max() / JOINT_STEP_DEG) + 1))
        return np.array([model.tcp_pose(_joint_dict(start + (end - start) * t), offset)[:3, 3]
                         for t in np.linspace(0.0, 1.0, count)]) * 1000.0
    if path == "linear":
        from scipy.spatial.transform import Rotation, Slerp  # Imported here: scipy is slow to load.
        first, last = model.tcp_pose(_joint_dict(start)), model.tcp_pose(_joint_dict(end))
        rotations = Rotation.from_matrix([first[:3, :3], last[:3, :3]])
        turn_deg = math.degrees((rotations[0].inv() * rotations[1]).magnitude())
        distance_mm = np.linalg.norm(last[:3, 3] - first[:3, 3]) * 1000.0
        count = min(MAX_SAMPLES, max(2, math.ceil(max(distance_mm / LINEAR_STEP_MM,
                                                      turn_deg / JOINT_STEP_DEG)) + 1))
        t = np.linspace(0.0, 1.0, count)
        positions = first[:3, 3] + t[:, None] * (last[:3, 3] - first[:3, 3])
        turned = Slerp([0.0, 1.0], rotations)(t).as_matrix()
        return (positions + turned @ offset) * 1000.0
    raise ValueError(f"Unknown path type {path!r}")
