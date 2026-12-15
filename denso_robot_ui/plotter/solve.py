"""Solve a pen track with inverse kinematics: the joint targets of every waypoint, the pen
angle about its own axis, and the self-collision check of the solved track. The saved
toolpath key (plotter_tab.SOLVER_SOURCES) hashes this file, so only solver changes here
make a saved toolpath stale."""
from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

MAX_JOINT_STEP_DEG = 15.0  # A larger change between neighbouring waypoints is a configuration jump.
MAX_FAILURES = 20  # Unreachable waypoints are slow to solve; stop checking after this many.
# Linear moves are straight for the J6 flange; if the tool turns during a move the pen
# tip leaves the straight line. Larger deviations are reported as problems.
MAX_PEN_DEVIATION_MM = 0.3
POSE_TOLERANCE_M = 0.00002  # Pen tip within 0.02 mm of each waypoint.
POSE_TOLERANCE_DEG = 0.05   # Tool orientation within this of the track's fixed orientation.
POSE_ITERATIONS = 100  # Near singular poses converge slowly; reachable ones stop early.
SCREEN_STRIDE = 8  # Quick reachability screening solves every 8th waypoint plus the move targets.
START_ITERATIONS = 200  # The first waypoint is solved from a fixed posture, further away.


@dataclass
class TrackSolution:
    joints: np.ndarray  # (M, 6) degrees; NaN rows where no solution.
    ok: np.ndarray      # (M,) bool: solved and checked.
    failed: np.ndarray  # (M,) bool: checked and not reachable (unchecked rows are neither).
    problems: list      # Human-readable issues (first few).
    collision_checked: bool = False  # The whole track passed the self-collision check.
    pen_angle_deg: float | None = None  # Pen turn about its own axis (pen_orientation), if chosen.
    wrist_travel_deg: float | None = None  # Total J4 + J5 + J6 travel over the track.
    # Let the pen angle change: solved on the lines-only track (Move L only), the pen angle
    # turning by this much in all along the drawing.
    lines_only: bool = False
    pen_angle_change_deg: float | None = None
    # Waypoints that end a robot move besides track.key: where the pen turns, every waypoint
    # (a Move L that turns the tool over a long way would take the pen off the line).
    extra_keys: np.ndarray | None = None
    # Rotate pen along line: the pen's angle follows the line (track.pen_angle); lines_only too.
    along_line: bool = False

    @property
    def reachable(self):
        return bool(self.ok.all())


COLLISION_STEP_DEG = 1.0  # Joint interpolation step between waypoints, as the live guard uses.


def check_track_collisions(checker, track, solution, cancelled=lambda: False, progress=lambda percent: None):
    """Self-collision check of a solved track, once, instead of before every move.

    Every waypoint and the joint interpolation between consecutive waypoints (at most
    COLLISION_STEP_DEG apart) are checked. Waypoints are dense and solved at one tool
    orientation, so this follows the linear moves closely; like the live guard it is a
    model estimate, not the controller's exact trajectory. Problem waypoints are marked
    failed. Returns False when cancelled.
    """
    joints = solution.joints
    count = len(joints)
    last_percent = -1
    reported = set()
    for index in range(count):
        if cancelled():
            return False
        start = joints[max(index - 1, 0)]
        end = joints[index]
        steps = max(1, int(np.ceil(np.abs(end - start).max() / COLLISION_STEP_DEG))) if index else 1
        for step in range(1, steps + 1):
            pairs = checker.collisions(start + (end - start) * step / steps)
            if pairs:
                solution.failed[index] = True
                solution.ok[index] = False
                line = int(track.stroke[index]) if track.stroke is not None else 0
                key = (line, pairs)
                if key not in reported and len(solution.problems) < 5:
                    reported.add(key)
                    where = f"line {line}" if line else f"waypoint {index + 1}"
                    from ..robot.collision import pairs_text
                    solution.problems.append(
                        f"self-collision guard: {pairs_text(pairs)} overlap on {where} "
                        f"(J5 {end[4]:.0f}°); move or turn the drawing, or switch the guard off")
                break
        percent = (index + 1) * 100 // count
        if percent != last_percent:
            progress(percent)
            last_percent = percent
    solution.collision_checked = solution.reachable
    return True


PEN_TURN_ITERATIONS = 100  # Solving with the pen angle free (Let the pen angle change).


def _solve_pen_axis(model, seed_deg, tip_m, offset, pen_axis, pen_direction, iterations=PEN_TURN_ITERATIONS):
    """Joints that put the pen tip at `tip_m` with tool axis `pen_axis` along `pen_direction`,
    the pen angle about that axis free: damped least squares from `seed_deg`, so the angle
    turns as little as it must. Returns (joints, position error m, pen axis error degrees)."""
    q = np.asarray(seed_deg, dtype=float)[:6].copy()
    direction = np.asarray(pen_direction, dtype=float)
    direction = direction / np.linalg.norm(direction)
    steps = np.eye(6) * 1e-3

    def residuals(rows):
        poses = model.kinematics.forward(np.radians(rows))
        tips = poses[:, :3, 3] + poses[:, :3, :3] @ offset
        return np.concatenate((tip_m - tips, np.cross(poses[:, :3, pen_axis], direction)), axis=1)

    for _ in range(iterations):
        rows = residuals(np.vstack((q, q + steps)))
        error = rows[0]
        if np.linalg.norm(error[:3]) < POSE_TOLERANCE_M / 2 and np.linalg.norm(error[3:]) < math.radians(
                POSE_TOLERANCE_DEG) / 2:
            break
        jacobian = ((rows[1:] - error) / -1e-3).T
        q += jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + 1e-6 * np.eye(6), error)
    pose = model.kinematics.forward(np.radians(q)[None, :])[0]
    position_error = float(np.linalg.norm(tip_m - pose[:3, 3] - pose[:3, :3] @ offset))
    axis_error = math.degrees(math.acos(float(np.clip(pose[:3, pen_axis] @ direction, -1.0, 1.0))))
    return q, position_error, axis_error


def pen_angle_deg(rotation, pen_axis, pen_direction):
    """The pen angle (see pen_orientation) of flange rotation `rotation`, 0-360°."""
    zero = pen_orientation(pen_axis, pen_direction, 0.0)
    down = zero[:, pen_axis]
    reference, side = zero[:, (pen_axis + 1) % 3], zero[:, (pen_axis + 2) % 3]
    turned = rotation[:, (pen_axis + 1) % 3]
    turned = turned - down * (turned @ down)
    return math.degrees(math.atan2(turned @ side, turned @ reference)) % 360.0


PEN_TURN_SHOWN_DEG = 0.05  # A smaller change of the pen angle between waypoints is not shown.


def pen_turn_indices(model, joints, pen_axis, pen_direction, min_deg=PEN_TURN_SHOWN_DEG):
    """Waypoints whose pen angle differs from the waypoint before by more than `min_deg`."""
    rows = np.asarray(joints, dtype=float)
    if len(rows) < 2 or np.isnan(rows).any():
        return np.zeros(0, dtype=int)
    poses = model.kinematics.forward(np.radians(rows))
    angles = np.unwrap(np.radians([pen_angle_deg(pose[:3, :3], pen_axis, pen_direction) for pose in poses]))
    return np.flatnonzero(np.abs(np.degrees(np.diff(angles))) > min_deg) + 1


def pen_angle_change_deg(model, joints, pen_axis, pen_direction):
    """Largest minus smallest pen angle along the solved rows (unwrapped)."""
    rows = joints[~np.isnan(joints).any(axis=1)]
    if not len(rows):
        return 0.0
    poses = model.kinematics.forward(np.radians(rows))
    angles = np.unwrap(np.radians([pen_angle_deg(pose[:3, :3], pen_axis, pen_direction) for pose in poses]))
    return float(np.degrees(angles.max() - angles.min()))


def solve_track(model, track, seed_deg, tool_offset_m, pen_axis, pen_direction, joint_limits,
                cancelled=lambda: False, progress=lambda percent: None, orientation=None, screen=False,
                fail_fast=False, watch=None, turn_pen=False, pen_angles=None):
    """Joint targets for every waypoint, each seeded from the previous solution.

    The tool keeps one orientation for the whole track: `orientation`, a flange rotation
    (see pen_orientation; required). The first waypoint is solved from `seed_deg` and every
    waypoint is then solved to that exact flange orientation. The J6 flange then moves
    parallel to the pen tip, so the controller's linear moves keep the pen on the line.
    Each linear move between key waypoints is still checked: the pen tip must stay
    within MAX_PEN_DEVIATION_MM of the straight line.

    `screen`: a quick reachability check of the move targets (key and via waypoints) only
    (every waypoint with `pen_angles`), without the joint-jump and straight-line checks; the result is not a usable solution.
    `fail_fast`: stop at the first problem waypoint (screening always does).
    `watch(index, joints, problem)`: called for every waypoint solved (joints) or failed
    (joints None, problem text), to show the search in the 3D view.
    `turn_pen` (Let the pen angle change): a waypoint the pen cannot reach at the angle of
    the one before is solved with the pen angle free (it turns as little as it must), and
    the next waypoints keep the new angle. Only for a lines-only track: Move C and Move S
    keep the pen on the line only at one orientation.
    `pen_angles` (Rotate pen along line, lines only): the pen angle of every waypoint
    (pen_orientation); `orientation` is then only the first waypoint's, for the start.
    """
    count = len(track.points)
    # With pen_angles the screening solves every waypoint: the pen can turn far between the
    # move targets, and near J5 = 0° the solver does not converge over such a step.
    if screen and track.key is not None and pen_angles is None:
        wanted = track.key.copy()
        wanted[::SCREEN_STRIDE] = True  # Nearby seeds keep each solve short.
        if track.via is not None:
            wanted[track.via[track.via >= 0]] = True
    else:
        wanted = np.ones(count, dtype=bool)
    joints = np.full((count, 6), np.nan)
    ok = np.zeros(count, dtype=bool)
    failed = np.zeros(count, dtype=bool)
    problems = []
    offset = np.zeros(3) if tool_offset_m is None else np.asarray(tool_offset_m, dtype=float)
    seed = np.asarray(seed_deg[:6], dtype=float)
    limits = [joint_limits[f"J{i}"] for i in range(1, 7)]
    rotation = None if orientation is None else np.asarray(orientation, dtype=float)
    if rotation is None:
        raise ValueError("solve_track needs the tool orientation (see pen_orientation)")
    first_done = False
    previous = None
    last_percent = -1
    turned_at = []  # turn_pen: waypoints where the pen angle changed.
    for index, point in enumerate(track.points):
        if cancelled():
            return None
        if not wanted[index]:
            ok[index] = True  # Screening: only the move targets are solved.
            continue
        problem = None
        if pen_angles is not None:
            rotation = pen_orientation(pen_axis, pen_direction, pen_angles[index])
            if index and abs(pen_angles[index] - pen_angles[index - 1]) > PEN_TURN_SHOWN_DEG:
                turned_at.append(index)
        if not first_done:
            first_done = True
            start, _, _ = model.solve_flange_pose(seed, point / 1000.0 - rotation @ offset, rotation,
                                                  START_ITERATIONS)
            seed = _wrap_wrist(start)  # Checked below like every waypoint.
        elif pen_angles is not None:
            seed = _turn_flange(model, seed, rotation)
        if problem is None:
            values, position_error, rotation_error = model.solve_flange_pose(
                seed, point / 1000.0 - rotation @ offset, rotation, POSE_ITERATIONS)
            problem = _waypoint_problem(index, point, values, position_error, rotation_error, limits,
                                        None if screen else previous, "with the pen at the same angle")
            if problem is not None and turn_pen and index > 0:
                turned = _turn_pen(model, seed, point, offset, rotation, pen_axis, pen_direction, limits,
                                   None if screen else previous, index)
                if turned is not None:
                    values, rotation, problem = turned[0], turned[1], None
                    turned_at.append(index)
        if watch is not None:
            watch(index, None if problem is not None else values, problem)
        if problem is None:
            joints[index], ok[index] = values, True
            seed = previous = values
        else:
            failed[index] = True
            if len(problems) < 5:
                problems.append(problem)
            if screen or fail_fast:
                break  # One unreachable waypoint rules this pen angle out.
            if failed.sum() >= MAX_FAILURES and index + 1 < count:
                problems.append(f"checking stopped after {MAX_FAILURES} problem waypoints "
                                f"({count - index - 1} not checked)")
                break
        percent = (index + 1) * 100 // count
        if percent != last_percent:
            progress(percent)
            last_percent = percent
    extra = None
    if turned_at and track.key is not None:
        extra = np.unique(np.clip(np.concatenate((np.array(turned_at) - 1, turned_at)), 0, count - 1))
        extra = extra[~track.key[extra]]
    if ok.all() and track.key is not None and not screen:
        keys = track.key.copy()
        if extra is not None:
            keys[extra] = True
        _check_linear_moves(model, track, joints, tool_offset_m, ok, failed, problems, keys)
    return TrackSolution(joints, ok, failed, problems, extra_keys=extra)


def _turn_flange(model, seed, rotation):
    """`seed` with J6 turned by the part of the turn to `rotation` that is about J6's own axis.
    Near J5 = 0° J4 and J6 turn the tool about almost the same axis; solved from the old J6,
    the turn would be shared between them and J4 would drift until the pose is out of reach.
    For a pen across J6's axis this changes next to nothing."""
    turn = model.kinematics.forward(np.radians(seed)[None, :])[0, :3, :3].T @ rotation
    seed = seed.copy()
    seed[5] += math.degrees(math.atan2(turn[1, 0] - turn[0, 1], turn[0, 0] + turn[1, 1]))
    return seed


PEN_TURN_STEPS_DEG = tuple(sign * step for step in range(2, 16, 2) for sign in (1, -1))


def _turn_pen(model, seed, point, offset, rotation, pen_axis, pen_direction, limits, previous, index):
    """Let the pen angle change at waypoint `index`: (joints, flange rotation) with the pen
    turned as little as it must from `rotation`, within the joint limits and without a jump
    from `previous`; None if no turn up to the largest PEN_TURN_STEPS_DEG works. The
    least-turn solve comes first; when it breaks a limit, whole pen angles nearby are tried."""
    values, position_error, axis_error = _solve_pen_axis(model, seed, point / 1000.0, offset, pen_axis, pen_direction)
    if _waypoint_problem(index, point, values, position_error, axis_error, limits, previous, "") is None:
        return values, model.kinematics.forward(np.radians(values)[None, :])[0, :3, :3]
    angle = pen_angle_deg(rotation, pen_axis, pen_direction)
    for step in PEN_TURN_STEPS_DEG:
        turned = pen_orientation(pen_axis, pen_direction, angle + step)
        values, position_error, rotation_error = model.solve_flange_pose(
            seed, point / 1000.0 - turned @ offset, turned, POSE_ITERATIONS)
        if _waypoint_problem(index, point, values, position_error, rotation_error, limits, previous, "") is None:
            return values, turned
    return None


def _waypoint_problem(index, point, values, position_error, angle_error, limits, previous, how):
    """Why the solved `values` do not draw waypoint `index`, or None: not reached, a joint
    outside its limits, or (with `previous`) a jump of the arm configuration."""
    if position_error > POSE_TOLERANCE_M or angle_error > POSE_TOLERANCE_DEG:
        return (f"waypoint {index + 1} at {np.round(point, 1).tolist()} mm is not reachable "
                f"{how} ({position_error * 1000:.1f} mm, {angle_error:.1f}° off)")
    outside = [i for i, (v, (low, high)) in enumerate(zip(values, limits)) if not low <= v <= high]
    if outside:
        return f"waypoint {index + 1} needs J{outside[0] + 1} = {values[outside[0]]:.1f}° outside limits"
    if previous is not None and np.abs(values - previous).max() > MAX_JOINT_STEP_DEG:
        return (f"arm configuration changes at waypoint {index + 1} "
                f"(J{int(np.argmax(np.abs(values - previous))) + 1} jumps {np.abs(values - previous).max():.0f}°)")
    return None


# The pen angles (turn about the pen's own axis) and wrist postures (J5 sign of the
# fixed start seed) Generate compares. The arm's current pose plays no part.
PEN_ANGLES_DEG = tuple(float(a) for a in range(0, 360, 15))
WRIST_SEEDS_DEG = (60.0, -60.0)
SEED_SHOULDER_DEG, SEED_ELBOW_DEG = 45.0, 90.0


LINE_ANGLE_PERIOD_DEG = 180.0  # Rotate pen along line: a line drawn either way gives the same pen angle.
CORNER_TURN_STEP_DEG = 10.0    # The pen turns at most this much per waypoint, on the spot and while it moves.


# A turn this close to half the period (90° for a flat nib) costs about the same either way.
EITHER_WAY_DEG = 15.0


def _wrapped(delta, period):
    return (delta + period / 2) % period - period / 2


def _balanced_unwrap(values, period, either_deg=EITHER_WAY_DEG):
    """Pen angles unwrapped along the drawing. Each change takes the short way, except where
    both ways are nearly as short (within `either_deg` of half the period): there it takes
    the way that keeps the pen nearest its first angle. Round a closed outline the line
    turns 360°; turning the same way at every 90° corner adds that up, and with the pen off
    J6 the arm runs out of J4 (TestVectorImage, 2026-12-15). Alternating keeps it narrow."""
    values = np.asarray(values, dtype=float)
    if not len(values):
        return values
    out = [values[0]]
    for value in values[1:]:
        delta = _wrapped(value - out[-1], period)
        if abs(delta) >= period / 2 - either_deg:
            other = delta - math.copysign(period, delta)
            if abs(out[-1] + other - values[0]) < abs(out[-1] + delta - values[0]):
                delta = other
        out.append(out[-1] + delta)
    return np.array(out)


def along_line_track(track, pen_axis, pen_direction, corner_deg, period=LINE_ANGLE_PERIOD_DEG,
                     step_deg=CORNER_TURN_STEP_DEG):
    """Rotate pen along line: `track` (lines only) with `pen_angle`, the pen angle (see
    pen_orientation) along the line's direction at every waypoint, unwrapped.

    Each straight piece keeps one angle. Where pieces meet at less than `corner_deg` (a
    curve drawn as short lines) the waypoint takes the mean of both directions, so the pen
    turns while it moves on. At a sharper corner the arm stops anyway: the waypoint keeps
    the incoming direction and copies of it (pen down, same place) turn the pen on the spot
    to the outgoing direction, in steps of at most `step_deg`. Pen up, the angle changes
    evenly from the end of one line to the start of the next. Where the pen would turn more
    than `step_deg` between two waypoints (tight curves with short pieces), waypoints are
    added between them: a bigger turn would count as a jump of J6 (MAX_JOINT_STEP_DEG).
    `period` 180°: a line drawn either way gives the same angle, as for a flat nib, so the
    pen turns less."""
    from .track import Track
    zero = pen_orientation(pen_axis, pen_direction, 0.0)
    reference, side = zero[:, (pen_axis + 1) % 3], zero[:, (pen_axis + 2) % 3]
    points, down = np.asarray(track.points, float), np.asarray(track.down, bool)
    count = len(points)

    def direction(i):  # Of the drawn segment ending at waypoint i; None if not drawn or zero length.
        if i <= 0 or i >= count or not down[i]:
            return None
        vector = points[i] - points[i - 1]
        return vector if np.linalg.norm(vector) > 1e-9 else None

    def angle(vector):
        return math.degrees(math.atan2(vector @ side, vector @ reference))

    plan = []  # Per waypoint: None (pen up) or (angle in, angle out, sharp corner).
    for i in range(count):
        incoming, outgoing = direction(i), direction(i + 1)
        if incoming is None and outgoing is None:
            plan.append(None)
        elif incoming is None or outgoing is None:
            a = angle(incoming if outgoing is None else outgoing)
            plan.append((a, a, False))
        else:
            cosine = incoming @ outgoing / (np.linalg.norm(incoming) * np.linalg.norm(outgoing))
            turn = math.degrees(math.acos(min(1.0, max(-1.0, cosine))))
            a_in, a_out = angle(incoming), angle(outgoing)
            if turn > corner_deg:
                plan.append((a_in, a_out, True))
            else:
                mean = a_in + _wrapped(a_out - a_in, period) / 2
                plan.append((mean, mean, False))
    # Unwrap along the drawing (pen-down values in order): the short way, balanced where both are alike.
    values = [v for item in plan if item is not None for v in item[:2]]
    if not values:
        return track
    unwrapped = iter(_balanced_unwrap(values, period))
    rows, angles = [], []  # rows: original index of each new waypoint; angles: its angle or NaN.
    for i, item in enumerate(plan):
        if item is None:
            rows.append(i); angles.append(np.nan)
            continue
        a_in, a_out = next(unwrapped), next(unwrapped)
        rows.append(i); angles.append(a_in)
        if item[2]:
            steps = max(1, math.ceil(abs(a_out - a_in) / step_deg))
            for k in range(1, steps + 1):
                rows.append(i); angles.append(a_in + (a_out - a_in) * k / steps)
    rows, angles = np.array(rows), np.array(angles)
    known = np.flatnonzero(~np.isnan(angles))
    angles = np.interp(np.arange(len(angles)), known, angles[known])  # Pen up: evenly to the next line.
    copy = np.concatenate(([False], rows[1:] == rows[:-1]))  # The turns on the spot.
    key = np.asarray(track.key, bool)[rows].copy()
    key[copy] = True
    key[np.flatnonzero(copy) - 1] = True
    down = down[rows].copy()
    down[copy] = True
    stroke = None if track.stroke is None else np.asarray(track.stroke)[rows].copy()
    via = None if track.via is None else np.full(len(rows), -1)
    curve = None if track.curve is None else np.zeros(len(rows), bool)
    points = points[rows]
    # Split the moves that turn the pen too much. Each added waypoint takes the line number and
    # pen state of the move it is on; it is no key of its own (solve_track: extra_keys).
    parts = np.maximum(1, np.ceil(np.abs(np.diff(angles, prepend=angles[0])) / step_deg - 1e-9)).astype(int)
    ends = np.cumsum(parts) - 1  # Where each waypoint lands.
    total = int(parts.sum())
    owner = np.repeat(np.arange(len(parts)), parts)
    split_key = np.zeros(total, bool)
    split_key[ends] = key
    return Track(np.column_stack([np.interp(np.arange(total), ends, points[:, i]) for i in range(3)]),
                 down[owner], track.stroke_count, split_key, None if stroke is None else stroke[owner],
                 None if via is None else np.full(total, -1), None if curve is None else np.zeros(total, bool),
                 pen_angle=np.interp(np.arange(total), ends, angles))


def pen_orientation(pen_axis, pen_direction, angle_deg):
    """Flange rotation with tool axis `pen_axis` along `pen_direction`, turned `angle_deg`
    about it. At 0° the next tool axis points along robot X (Y if the pen points along X)."""
    down = np.asarray(pen_direction, dtype=float)
    down = down / np.linalg.norm(down)
    reference = np.array([1.0, 0.0, 0.0])
    if abs(reference @ down) > 0.9:
        reference = np.array([0.0, 1.0, 0.0])
    reference = reference - down * (reference @ down)
    from scipy.spatial.transform import Rotation  # Imported here: scipy is slow to load.

    reference = Rotation.from_rotvec(down * math.radians(angle_deg)).apply(reference / np.linalg.norm(reference))
    rotation = np.empty((3, 3))
    rotation[:, pen_axis] = down
    rotation[:, (pen_axis + 1) % 3] = reference
    rotation[:, (pen_axis + 2) % 3] = np.cross(down, reference)
    return rotation


def _wrap_wrist(values):
    """J4 and J6 turned by whole turns to the nearest 0°: the same pose, more room to the limits."""
    values = np.array(values, dtype=float)
    for joint in (3, 5):
        values[joint] -= 360.0 * round(values[joint] / 360.0)
    return values


def _start_pose(model, point, orientation, tool_offset_m, joint_limits, seed):
    """Joints for the first waypoint at `orientation`, solved from the fixed `seed`; None if
    not reachable within the joint limits."""
    offset = np.zeros(3) if tool_offset_m is None else np.asarray(tool_offset_m, dtype=float)
    values, position_error, rotation_error = model.solve_flange_pose(
        seed, np.asarray(point) / 1000.0 - orientation @ offset, orientation, START_ITERATIONS)
    values = _wrap_wrist(values)
    if position_error > POSE_TOLERANCE_M or rotation_error > POSE_TOLERANCE_DEG:
        return None
    if any(not low <= v <= high for v, (low, high) in zip(values, (joint_limits[f"J{i}"] for i in range(1, 7)))):
        return None
    return values


def wrist_travel_deg(joints):
    """Total J4 + J5 + J6 travel along the solved rows; the wrist limits speed at high override."""
    rows = joints[~np.isnan(joints).any(axis=1)]
    return float(np.abs(np.diff(rows[:, 3:6], axis=0)).sum()) if len(rows) > 1 else 0.0


def solve_track_best(model, track, tool_offset_m, pen_axis, pen_direction, joint_limits,
                     cancelled=lambda: False, progress=lambda percent: None, check=None,
                     trying=lambda angle: None, angles=PEN_ANGLES_DEG, wrists=WRIST_SEEDS_DEG, watch=None,
                     turn_track=None, along=None):
    """The pen angle and wrist posture with the least wrist travel that draws the whole track.

    Independent of the arm's current pose: angles from `angles` are tried from a fixed
    start posture per entry of `wrists`, every other angle first and then the neighbours
    of those that work. Each is screened on the move targets (fast) and scored by wrist
    travel; the best are then solved in full, and `check(solution)` (the self-collision
    check) marks problems and returns False when cancelled. Returns the best solution
    that passes, else the best one only the check failed, else a full report of the first
    angle; None when cancelled. `trying(angle)` reports each angle screened.

    `watch(event, **info)` follows the search step by step (the 3D view shows it):
    "start" (stage "screen" or "solve", angle, wrist, joints of the start pose),
    "point" (stage, angle, wrist, index, joints or None, problem), "result" (stage, angle, wrist, ok, travel,
    problem) and "no_start" (angle, wrist: the first waypoint is out of reach, or the
    other wrist seed found the same posture: `same`).

    `turn_track` (Let the pen angle change): the same drawing as lines only. When no single
    pen angle draws `track`, it is solved with the pen angle free to turn (solve_track
    turn_pen), from the start poses whose quick check got furthest; that solution has
    `lines_only` set and belongs to `turn_track`.

    `along` (Rotate pen along line): the pen angle of every waypoint of the lines-only
    `track` (track.pen_angle). Each angle tried is then the pen's angle to the line, added to
    `along`; solutions have `lines_only` and `along_line` set.
    """
    arguments = (model, track)
    along = None if along is None else np.asarray(along, float)

    def angles_for(angle):  # Per-waypoint pen angles for `angle`, or None (one angle).
        return None if along is None else angle + along

    def first_orientation(angle):
        return pen_orientation(pen_axis, pen_direction, angle if along is None else angle + along[0])

    def mark(solution):
        if solution is not None and along is not None:
            solution.lines_only = solution.along_line = True
            solution.pen_angle_change_deg = float(np.abs(np.diff(along)).sum())
        return solution
    notify = watch or (lambda event, **info: None)

    def points(stage, angle, wrist):
        if watch is None:
            return None
        return lambda index, joints, problem: watch("point", stage=stage, angle=angle, wrist=wrist,
                                                     index=index, joints=joints, problem=problem)

    def finished(stage, angle, wrist, solution):
        problem = solution.problems[0] if solution.problems else None
        notify("result", stage=stage, angle=angle, wrist=wrist, ok=bool(solution.reachable),
               travel=wrist_travel_deg(solution.joints), problem=problem)
    common = (tool_offset_m, pen_axis, pen_direction, joint_limits)
    first = track.points[0]
    base = math.degrees(math.atan2(first[1], first[0]))
    candidates, starts, tried, partial = [], [], set(), []

    def screen(angle):
        tried.add(angle)
        trying(angle)
        orientation = first_orientation(angle)
        for wrist in wrists:
            if cancelled():
                return False
            start = _start_pose(model, first, orientation, tool_offset_m, joint_limits,
                                [base, SEED_SHOULDER_DEG, SEED_ELBOW_DEG, 0.0, wrist, 0.0])
            same = start is not None and any(np.abs(start - other).max() < 1.0 for other in starts)
            if start is None or same:
                notify("no_start", angle=angle, wrist=wrist, same=same)
                continue  # Not reachable, or the other wrist seed found the same posture.
            starts.append(start)
            notify("start", stage="screen", angle=angle, wrist=wrist, joints=start)
            screened = solve_track(*arguments, start, *common, cancelled=cancelled, orientation=orientation,
                                   screen=True, watch=points("screen", angle, wrist), pen_angles=angles_for(angle))
            if screened is None:
                return False
            finished("screen", angle, wrist, screened)
            if screened.reachable:
                candidates.append((wrist_travel_deg(screened.joints), angle, wrist, start, orientation))
            else:  # How far the quick check got: the most promising starts to let the pen turn from.
                reached = int(np.argmax(screened.failed)) if screened.failed.any() else len(screened.failed)
                partial.append((-reached / max(1, len(screened.failed)), angle, wrist, start, orientation))
        return True

    for angle in angles[::2]:
        if not screen(angle):
            return None
    working = {candidate[1] for candidate in candidates}
    for index, angle in enumerate(angles):
        neighbours = (angles[index - 1], angles[(index + 1) % len(angles)])
        if angle not in tried and working.intersection(neighbours) and not screen(angle):
            return None
    candidates.sort(key=lambda candidate: candidate[:2])
    collision_failure = None  # The best solution that only the check failed: the most useful report.
    for travel, angle, wrist, start, orientation in candidates:
        if cancelled():
            return None
        notify("start", stage="solve", angle=angle, wrist=wrist, joints=start)
        solution = mark(solve_track(*arguments, start, *common, cancelled=cancelled, progress=progress,
                                    orientation=orientation, fail_fast=True, watch=points("solve", angle, wrist),
                                    pen_angles=angles_for(angle)))
        if solution is None:
            return None
        finished("solve", angle, wrist, solution)
        solution.pen_angle_deg = angle
        solution.wrist_travel_deg = wrist_travel_deg(solution.joints)
        if solution.reachable and check is not None and not check(solution):
            return None
        if solution.reachable:
            return solution
        if collision_failure is None and not np.isnan(solution.joints).any():
            collision_failure = solution
    if collision_failure is not None:
        return collision_failure
    if turn_track is not None and along is None:
        turned = _solve_turning(model, turn_track, partial, common, cancelled, progress, check, trying, notify,
                                points, finished)
        if turned is not False:
            return turned
    # Nothing works: the first angle's full report (every problem waypoint, up to MAX_FAILURES).
    seed = [base, SEED_SHOULDER_DEG, SEED_ELBOW_DEG, 0.0, wrists[0], 0.0]
    solution = mark(solve_track(*arguments, seed, *common, cancelled=cancelled, progress=progress,
                                orientation=first_orientation(angles[0]), pen_angles=angles_for(angles[0])))
    if solution is not None:
        solution.pen_angle_deg = angles[0]
    return solution


TURN_STARTS = 4  # Let the pen angle change: start poses tried, most promising first.


def _solve_turning(model, track, partial, common, cancelled, progress, check, trying, notify, points, finished):
    """Solve the lines-only `track` with the pen angle free to turn, from the starts in
    `partial` that got furthest. Returns the first solution that draws everything (after
    `check`), else the one that got furthest; None when cancelled; False when there was no
    start to try."""
    tool_offset_m, pen_axis, pen_direction, joint_limits = common
    best = None
    for _, angle, wrist, _, orientation in sorted(partial, key=lambda item: item[:2])[:TURN_STARTS]:
        if cancelled():
            return None
        trying(angle)
        start = _start_pose(model, track.points[0], orientation, tool_offset_m, joint_limits,
                            [math.degrees(math.atan2(track.points[0][1], track.points[0][0])),
                             SEED_SHOULDER_DEG, SEED_ELBOW_DEG, 0.0, wrist, 0.0])
        if start is None:
            continue
        notify("start", stage="turn", angle=angle, wrist=wrist, joints=start)
        solution = solve_track(model, track, start, *common, cancelled=cancelled, progress=progress,
                               orientation=orientation, watch=points("turn", angle, wrist), turn_pen=True)
        if solution is None:
            return None
        finished("turn", angle, wrist, solution)
        solution.pen_angle_deg = angle
        solution.lines_only = True
        solution.wrist_travel_deg = wrist_travel_deg(solution.joints)
        solution.pen_angle_change_deg = pen_angle_change_deg(model, solution.joints, pen_axis, pen_direction)
        if solution.reachable and check is not None and not check(solution):
            return None
        if solution.reachable:
            return solution
        if best is None or solution.ok.sum() > best.ok.sum():
            best = solution
    return False if best is None else best


def _check_linear_moves(model, track, joints, tool_offset_m, ok, failed, problems, keys=None):
    from ..ui.point_paths import tool_path_mm

    keys = np.flatnonzero(track.key if keys is None else keys)
    for a, b in zip(keys, keys[1:]):
        if track.via is not None and track.via[b] >= 0:
            # Move C: the controller moves the flange on the circle through the three
            # solved flange positions. The tool keeps one orientation, so the pen tip
            # follows the same circle shifted by the tool offset: no deviation to check.
            continue
        if track.curve is not None and track.curve[b]:
            continue  # Move S: the controller's free curve through the solved waypoints.
        path = tool_path_mm(model, joints[a], joints[b], tool_offset_m, "linear")
        start, end = track.points[a], track.points[b]
        chord = end - start
        length = np.linalg.norm(chord)
        offset = path - start
        if length < 1e-9:
            deviation = np.linalg.norm(offset, axis=1).max()
        else:
            along = np.clip(offset @ chord / length, 0.0, length)
            deviation = np.linalg.norm(offset - np.outer(along, chord / length), axis=1).max()
        if deviation > MAX_PEN_DEVIATION_MM:
            ok[b], failed[b] = False, True
            if len(problems) < 5:
                problems.append(f"the pen leaves the straight line by {deviation:.1f} mm before waypoint "
                                f"{b + 1} (the tool turns during the linear move)")
