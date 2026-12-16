"""Simulate mode: play moves on the target robot along the path the real arm takes.

A joint move (PTP) turns every joint at a steady rate, so it is a straight line in joint
space. A linear move keeps the flange on a straight line (the controller's Move L with its
Tool0) while the orientation turns evenly; it is sampled here with inverse kinematics.
Each move starts and ends gently (smoothstep), as the real arm accelerates and stops.
"""
from __future__ import annotations

import math

import numpy as np

NAMES = [f"joint{i}" for i in range(1, 7)]
LINEAR_STEP_MM = 2.0   # Samples along a linear move ...
LINEAR_TURN_STEP_DEG = 2.0  # ... and along its turn.
MIN_DURATION_S = 0.2


def _linear_frames(model, a, b, turn_step_deg=LINEAR_TURN_STEP_DEG):
    """Joint poses along the flange's straight line from pose `a` to pose `b`."""
    from scipy.spatial.transform import Rotation, Slerp  # Imported here: scipy is slow to load.
    start, end = model.tcp_pose(dict(zip(NAMES, a))), model.tcp_pose(dict(zip(NAMES, b)))
    length_mm = float(np.linalg.norm(end[:3, 3] - start[:3, 3])) * 1000.0
    turn_deg = math.degrees((Rotation.from_matrix(start[:3, :3]).inv() *
                             Rotation.from_matrix(end[:3, :3])).magnitude())
    count = max(2, int(math.ceil(max(length_mm / LINEAR_STEP_MM, turn_deg / turn_step_deg))) + 1)
    turn = Slerp([0.0, 1.0], Rotation.from_matrix([start[:3, :3], end[:3, :3]]))
    frames, seed = [np.asarray(a, float)], np.asarray(a, float)
    for t in np.linspace(0.0, 1.0, count)[1:-1]:
        position = start[:3, 3] + (end[:3, 3] - start[:3, 3]) * t
        # Tight tolerances: short legs of a Self-motion step keep the pen tip fixed within 0.01 mm.
        seed, _, _ = model.solve_flange_pose(seed, position, turn([t]).as_matrix()[0], 25, 1e-6, 1e-5)
        seed = np.asarray(seed, float)
        frames.append(seed)
    frames.append(np.asarray(b, float))
    return np.array(frames), length_mm


def plan(model, start, legs, joint_speed_deg_s, linear_speed_mm_s, turn_step_deg=LINEAR_TURN_STEP_DEG):
    """[(frames K×6, duration s)] for `legs` [(joints, "joint" | "linear")] from `start`.
    `joint_speed_deg_s`: one speed for every joint, or six (J1-J6); a joint move takes as long
    as its slowest joint needs."""
    joint_speed = np.maximum(np.asarray(joint_speed_deg_s, float), 1e-6)
    planned, current = [], np.asarray(start[:6], float)
    for joints, path in legs:
        target = np.asarray(joints[:6], float)
        if path == "linear":
            frames, length = _linear_frames(model, current, target, turn_step_deg)
            duration = length / max(linear_speed_mm_s, 1e-6)
        else:
            frames = np.array([current, target])
            duration = float((np.abs(target - current) / joint_speed).max())
        planned.append((frames, max(MIN_DURATION_S, duration)))
        current = target
    return planned


def total_s(planned):
    return sum(duration for _, duration in planned)


def pose_at(planned, elapsed, ease="both"):
    """Joint pose `elapsed` seconds into the planned moves (the end pose after them). `ease`:
    "both" each move starts and stops gently; "in" starts gently and ends at its even speed
    (the next move runs on, as Self-motion's blended steps do); "none" even speed throughout."""
    for frames, duration in planned:
        if elapsed < duration:
            f = elapsed / duration
            if ease == "both":
                f = f * f * (3 - 2 * f)  # Gentle start and stop.
            elif ease == "in":
                f = f * f * (2 - f)  # From rest to the move's even speed (slope 1 at the end).
            at = f * (len(frames) - 1)
            i = min(int(at), len(frames) - 2)
            return frames[i] + (frames[i + 1] - frames[i]) * (at - i)
        elapsed -= duration
    return planned[-1][0][-1]
