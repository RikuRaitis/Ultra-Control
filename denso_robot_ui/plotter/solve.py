"""Solve a pen track with inverse kinematics: the joint targets of every waypoint, the pen
angle about its own axis, and the self-collision check of the solved track. The saved
toolpath key (plotter_tab.SOLVER_SOURCES) hashes this file, so only solver changes here
make a saved toolpath stale."""
from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

MAX_JOINT_STEP_DEG = 15.0  # A larger change between neighbouring waypoints is a configuration jump.
# Wrist singularity: |J5| must stay at least this far from 0°. A line or arc (Move L / C) can't
# change the sign of J5 (the wrist figure): the RC7 refuses it with error 607F, robot figure
# mismatch (robot, 2026-12-17); close to 0° J4 and J6 turn fast (DENSO: error 6080 possible).
J5_MIN_DEG = 5.0
JOINT_CLEAR_MM = 2.0  # Lift pen to change arm configuration: the pen tip stays this high during the joint move.
JOINT_CHECK_STEPS = 24  # Poses checked along such a joint move.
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
    # Solved on the lines-only track (Rotate pen along line), and how much the pen angle changes
    # along the drawing (also with Turn pen while up / while drawing).
    lines_only: bool = False
    pen_angle_change_deg: float | None = None
    # Waypoints that end a robot move besides track.key: where the pen turns, every waypoint
    # (a Move L that turns the tool over a long way would take the pen off the line).
    extra_keys: np.ndarray | None = None
    # Rotate pen along line: the pen's angle follows the line (track.pen_angle); lines_only too.
    along_line: bool = False
    # Skip unreachable lines: the parts drawn (reach.ReachPlanner's plan); None: the whole drawing.
    plan: dict | None = None

    @property
    def reachable(self):
        return bool(self.ok.all())


COLLISION_STEP_DEG = 1.0  # Joint interpolation step between waypoints, as the live guard uses.


CLEAR_BATCH = 256  # Waypoints whose poses check_track_collisions tests at once.


def _substeps(joints, index):
    """The poses check_track_collisions checks for waypoint `index`, in order."""
    start, end = joints[max(index - 1, 0)], joints[index]
    if not (np.isfinite(start).all() and np.isfinite(end).all()):
        return []  # Left to the guard, as before.
    steps = max(1, int(np.ceil(np.abs(end - start).max() / COLLISION_STEP_DEG))) if index else 1
    return [start + (end - start) * step / steps for step in range(1, steps + 1)]


def _pose_doubts(doubts_many, joints, first, end):
    """{waypoint: [doubts per substep]} for waypoints first..end-1 (checker.doubts_many)."""
    poses = {index: _substeps(joints, index) for index in range(first, end)}
    rows = [pose for index in range(first, end) for pose in poses[index]]
    doubts = iter(doubts_many(np.array(rows)) if rows else ())
    return {index: [next(doubts) for _ in poses[index]] for index in range(first, end)}


def check_track_collisions(checker, track, solution, cancelled=lambda: False, progress=lambda percent: None,
                           first_only=False):
    """Self-collision check of a solved track, once, instead of before every move.

    Every waypoint and the joint interpolation between consecutive waypoints (at most
    COLLISION_STEP_DEG apart) are checked. Waypoints are dense and solved at one tool
    orientation, so this follows the linear moves closely; like the live guard it is a
    model estimate, not the controller's exact trajectory. Problem waypoints are marked
    failed. Returns False when cancelled. `first_only`: stop at the first collision (enough to
    turn a candidate down; 10.1 #26: a full check of a large drawing took about 50 s).
    """
    joints = solution.joints
    count = len(joints)
    last_percent = -1
    reported = set()
    doubts_many = checker.doubts_many if hasattr(type(checker), "doubts_many") else None
    doubts, batch_end = None, 0
    for index in range(count):
        if cancelled():
            return False
        start = joints[max(index - 1, 0)]
        end = joints[index]
        steps = max(1, int(np.ceil(np.abs(end - start).max() / COLLISION_STEP_DEG))) if index else 1
        if doubts_many is not None and index >= batch_end:
            # The next waypoints' poses at once (10.1 #26): only those the quick tests can't
            # clear go to the guard one by one, and only with the pairs of parts in doubt.
            batch_end = min(count, index + CLEAR_BATCH)
            doubts = _pose_doubts(doubts_many, joints, index, batch_end)
        for step in range(1, steps + 1):
            found = doubts.get(index) if doubts is not None else None
            limited = {}
            if found and len(found) == steps:
                if found[step - 1] is None:
                    continue
                only, ground = found[step - 1]
                limited = {"only": only, "ground": ground}
            pairs = checker.collisions(start + (end - start) * step / steps, **limited)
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
        if first_only and solution.failed[index]:
            break
        percent = (index + 1) * 100 // count
        if percent != last_percent:
            progress(percent)
            last_percent = percent
    solution.collision_checked = solution.reachable
    return True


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


def solve_track(model, track, seed_deg, tool_offset_m, pen_axis, pen_direction, joint_limits,
                cancelled=lambda: False, progress=lambda percent: None, orientation=None, screen=False,
                fail_fast=False, watch=None, pen_angles=None, keep_going=False):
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
    `pen_angles` (Rotate pen along line, Turn pen while up / while drawing): the pen angle of every waypoint
    (pen_orientation); `orientation` is then only the first waypoint's, for the start.
    `keep_going` (Skip unreachable lines): report every problem waypoint, also after
    MAX_FAILURES, and do not count the way past one as a jump of the arm.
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
    turned_at = []  # pen_angles: waypoints where the pen angle changed.
    remaining = enumerate(track.points)
    if watch is None and count:
        # The whole track in closed form; only when a waypoint has a problem, step by step.
        turned = rotation if pen_angles is None else pen_orientation(pen_axis, pen_direction, pen_angles[0])
        start, _, _ = model.solve_flange_pose(seed, track.points[0] / 1000.0 - turned @ offset, turned, START_ITERATIONS)
        exact = _solve_exact(model, track, wanted, _wrap_wrist(start), turned, offset, limits, pen_angles, pen_axis,
                             pen_direction, screen)
        if exact is not None and (screen or fail_fast or not exact[3]):
            joints, ok, failed, problems = exact
            remaining = ()
            if pen_angles is not None:
                turned_at = list(np.flatnonzero((np.abs(np.diff(pen_angles)) > PEN_TURN_SHOWN_DEG) & wanted[1:]) + 1)
            progress(100)
    for index, point in remaining:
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
        joint_move = track.joint is not None and bool(track.joint[index]) and first_done
        if joint_move and np.isfinite(track.seed[index]).all():
            seed = np.asarray(track.seed[index], float)  # The plan's arm configuration after the joint move.
        if not first_done:
            first_done = True
            start, _, _ = model.solve_flange_pose(seed, point / 1000.0 - rotation @ offset, rotation,
                                                  START_ITERATIONS)
            seed = _wrap_wrist(start)  # Checked below like every waypoint.
        elif pen_angles is not None and not joint_move:
            seed = _turn_flange(model, seed, rotation)
        if problem is None:
            values, position_error, rotation_error = model.solve_flange_pose(
                seed, point / 1000.0 - rotation @ offset, rotation, START_ITERATIONS if joint_move else POSE_ITERATIONS)
            problem = _waypoint_problem(index, point, values, position_error, rotation_error, limits,
                                        None if screen or joint_move else previous, "with the pen at the same angle")
        if watch is not None:
            watch(index, None if problem is not None else values, problem)
        if problem is None:
            joints[index], ok[index] = values, True
            seed = previous = values
        else:
            failed[index] = True
            if keep_going:
                previous = None
            if len(problems) < 5:
                problems.append(problem)
            if screen or fail_fast:
                break  # One unreachable waypoint rules this pen angle out.
            if failed.sum() >= MAX_FAILURES and not keep_going and index + 1 < count:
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
        _check_joint_moves(model, track, joints, offset, ok, failed, problems)
    return TrackSolution(joints, ok, failed, problems, extra_keys=extra)


def _pen_orientations(pen_axis, pen_direction, angles):
    """pen_orientation for every angle, (N, 3, 3): each different angle worked out once."""
    values, index = np.unique(np.asarray(angles, float), return_inverse=True)
    return np.array([pen_orientation(pen_axis, pen_direction, value) for value in values])[index.reshape(-1)]


EXACT_CHUNK = 20000  # Waypoints solved at once in closed form, at most.


def _exact_joints(model, track, wanted, start, rotations, offset, limits, screen):
    """The waypoints `wanted` (indexes) solved in closed form, all at once: (joints (N, 6), number
    of them without a problem). `start`: the first one's joints (its wrist, and J4 and J6 as
    turned there, are kept along the track, as when each waypoint is solved from the one before);
    after a joint move the arm goes on from the plan's track.seed. `rotations`: one flange
    rotation, or one per waypoint of `wanted`. The same limits as _waypoint_problem, checked with
    the model's own forward kinematics. None when the arm's configuration isn't the closed form's."""
    from .arm_ik import ClosedForm
    arm = ClosedForm(model)
    rotations = np.broadcast_to(rotations, (len(wanted), 3, 3))
    flange = track.points[wanted] / 1000.0 - rotations @ offset
    jumps = [] if track.joint is None else [k for k in np.flatnonzero(np.asarray(track.joint, bool)[wanted]) if k]
    edges = [0, *jumps, len(wanted)]
    joints, good = np.empty((len(wanted), 6)), np.empty(len(wanted), bool)
    for first, last in zip(edges, edges[1:]):
        seed = start if first == 0 else np.asarray(track.seed[wanted[first]], float)
        if not np.isfinite(seed).all():
            return None
        part = np.concatenate([arm.joints(flange[i:min(i + EXACT_CHUNK, last)], rotations[i:min(i + EXACT_CHUNK, last)],
                                          (1.0 if seed[4] >= 0 else -1.0,))[0][:, 0]
                               for i in range(first, last, EXACT_CHUNK)])
        part[:, (3, 5)] = np.unwrap(part[:, (3, 5)], axis=0)
        part = np.degrees(part)
        part[:, (3, 5)] += 360.0 * np.round((seed[[3, 5]] - part[0, (3, 5)]) / 360.0)
        if np.abs(part[0] - seed).max() > (POSE_TOLERANCE_DEG if first == 0 else 1.0):
            return None  # Another configuration (or the wrist straight): solved step by step.
        joints[first:last] = part
    for i in range(0, len(wanted), EXACT_CHUNK):
        poses = model.kinematics.forward(np.radians(joints[i:i + EXACT_CHUNK]))
        off = np.linalg.norm(poses[:, :3, 3] - flange[i:i + EXACT_CHUNK], axis=1)
        # The angle between two rotations from the length of their difference (exact near 0).
        turned = np.linalg.norm(poses[:, :3, :3] - rotations[i:i + EXACT_CHUNK], axis=(1, 2)) / math.sqrt(8.0)
        good[i:i + EXACT_CHUNK] = ((off <= POSE_TOLERANCE_M)
                                   & (np.degrees(2.0 * np.arcsin(np.minimum(turned, 1.0))) <= POSE_TOLERANCE_DEG))
    low, high = np.array(limits, float).T
    good &= ((joints >= low) & (joints <= high)).all(axis=1) & (np.abs(joints[:, 4]) >= J5_MIN_DEG)
    if not screen:
        step = np.abs(np.diff(joints, axis=0)).max(axis=1, initial=0.0) <= MAX_JOINT_STEP_DEG
        step[[k - 1 for k in jumps]] = True
        good[1:] &= step
    return joints, len(good) if good.all() else int(np.argmin(good))


def _solve_exact(model, track, wanted, start, orientation, offset, limits, pen_angles, pen_axis, pen_direction, screen):
    """(joints (M, 6), ok, failed, problems) of a whole track solved in closed form, up to its first
    problem waypoint as with solve_track's `fail_fast`; None when it must be solved step by step."""
    if not hasattr(model, "arm_joints"):
        return None
    indexes = np.flatnonzero(wanted)
    rotations = orientation if pen_angles is None else _pen_orientations(pen_axis, pen_direction,
                                                                         np.asarray(pen_angles)[indexes])
    solved = _exact_joints(model, track, indexes, start, rotations, offset, limits, screen)
    if solved is None:
        return None
    exact, count = solved
    joints = np.full((len(track.points), 6), np.nan)
    ok, failed, problems = ~wanted, np.zeros(len(wanted), bool), []
    joints[indexes[:count]], ok[indexes[:count]] = exact[:count], True
    if count < len(indexes):
        # The first problem waypoint: the step-by-step solver has the last word, and says what is wrong.
        index = indexes[count]
        if count == 0:
            return None
        rotation = rotations if pen_angles is None else rotations[count]
        joint_move = track.joint is not None and bool(track.joint[index])
        seed = np.asarray(track.seed[index], float) if joint_move else exact[count - 1]
        if pen_angles is not None and not joint_move:
            seed = _turn_flange(model, seed, rotation)
        values, position_error, rotation_error = model.solve_flange_pose(
            seed, track.points[index] / 1000.0 - rotation @ offset, rotation,
            START_ITERATIONS if joint_move else POSE_ITERATIONS)
        problem = _waypoint_problem(index, track.points[index], values, position_error, rotation_error, limits,
                                    None if screen or joint_move else exact[count - 1],
                                    "with the pen at the same angle")
        if problem is None:
            return None
        ok[index:], failed[index] = False, True
        problems.append(problem)
    return joints, ok, failed, problems


def _solve_many(model, track, starts, orientations, tool_offset_m, pen_axis, pen_direction, joint_limits,
                pen_angles=None, cancelled=lambda: False, screen=True, progress=None):
    """solve_track(screen=True), or with `screen` False solve_track(fail_fast=True), for
    several start poses and orientations at once: one batched solve per waypoint for every row
    still going, row by row the same steps. `pen_angles`: one array per row, or None.
    `progress(percent)`: as solve_track. Returns a TrackSolution per row, or None when cancelled."""
    count, rows = len(track.points), len(starts)
    if screen and track.key is not None and pen_angles is None:
        wanted = track.key.copy()
        wanted[::SCREEN_STRIDE] = True
        if track.via is not None:
            wanted[track.via[track.via >= 0]] = True
    else:
        wanted = np.ones(count, dtype=bool)
    joints = np.full((rows, count, 6), np.nan)
    ok = np.zeros((rows, count), dtype=bool)
    failed = np.zeros((rows, count), dtype=bool)
    problems = [[] for _ in range(rows)]
    turned_at = [[] for _ in range(rows)]
    offset = np.zeros(3) if tool_offset_m is None else np.asarray(tool_offset_m, dtype=float)
    seeds = np.array([np.asarray(start, dtype=float)[:6] for start in starts])
    limits = [joint_limits[f"J{i}"] for i in range(1, 7)]
    rotations = np.array([np.asarray(orientation, dtype=float) for orientation in orientations])
    slow = []  # Rows the closed form can't settle: solved step by step.
    for row in range(rows):
        if cancelled():
            return None
        first, _, _ = model.solve_flange_pose(seeds[row], track.points[0] / 1000.0 - rotations[row] @ offset,
                                              rotations[row], START_ITERATIONS)
        exact = _solve_exact(model, track, wanted, _wrap_wrist(first), rotations[row], offset, limits,
                             None if pen_angles is None else pen_angles[row], pen_axis, pen_direction, screen)
        if exact is None:
            slow.append(row)
            continue
        joints[row], ok[row], failed[row], problems[row] = exact
        if pen_angles is not None:
            turned = np.abs(np.diff(pen_angles[row])) > PEN_TURN_SHOWN_DEG
            turned_at[row] = list(np.flatnonzero(turned & wanted[1:]) + 1)
        if progress is not None:
            progress((row + 1) * 100 // rows)
    going = np.array(slow, dtype=int)  # Rows without a problem waypoint so far.
    previous = np.full((rows, 6), np.nan)  # Each row's last solved waypoint (the jump check).
    first_done = False
    last_percent = -1
    for index, point in enumerate(track.points):
        if cancelled():
            return None
        if not len(going):
            break
        if not wanted[index]:
            ok[going, index] = True
            continue
        if pen_angles is not None:
            for row in going:
                rotations[row] = pen_orientation(pen_axis, pen_direction, pen_angles[row][index])
                if index and abs(pen_angles[row][index] - pen_angles[row][index - 1]) > PEN_TURN_SHOWN_DEG:
                    turned_at[row].append(index)
        joint_move = track.joint is not None and bool(track.joint[index]) and first_done
        if joint_move and np.isfinite(track.seed[index]).all():
            seeds[going] = np.asarray(track.seed[index], float)
        targets = point / 1000.0 - rotations[going] @ offset
        if not first_done:
            first_done = True
            start, _, _ = model.solve_flange_poses(seeds[going], targets, rotations[going], START_ITERATIONS)
            seeds[going] = [_wrap_wrist(values) for values in start]
        elif pen_angles is not None and not joint_move:
            seeds[going] = _turn_flanges(model, seeds[going], rotations[going])
        values, position_errors, rotation_errors = model.solve_flange_poses(
            seeds[going], targets, rotations[going], START_ITERATIONS if joint_move else POSE_ITERATIONS)
        keep = np.ones(len(going), dtype=bool)
        for k, row in enumerate(going):
            before = None if screen or joint_move or np.isnan(previous[row, 0]) else previous[row]
            problem = _waypoint_problem(index, point, values[k], float(position_errors[k]), float(rotation_errors[k]),
                                        limits, before, "with the pen at the same angle")
            if problem is None:
                joints[row, index], ok[row, index] = values[k], True
                seeds[row] = previous[row] = values[k]
            else:  # One unreachable waypoint rules this row out.
                failed[row, index], keep[k] = True, False
                problems[row].append(problem)
        going = going[keep]
        percent = (index + 1) * 100 // count
        if progress is not None and percent != last_percent:
            progress(percent)
            last_percent = percent
    solutions = []
    for row in range(rows):
        extra = None
        if turned_at[row] and track.key is not None:
            at = np.array(turned_at[row])
            extra = np.unique(np.clip(np.concatenate((at - 1, at)), 0, count - 1))
            extra = extra[~track.key[extra]]
        if not screen and ok[row].all() and track.key is not None:
            keys = track.key.copy()
            if extra is not None:
                keys[extra] = True
            _check_linear_moves(model, track, joints[row], tool_offset_m, ok[row], failed[row], problems[row], keys)
            _check_joint_moves(model, track, joints[row], offset, ok[row], failed[row], problems[row])
        solutions.append(TrackSolution(joints[row], ok[row], failed[row], problems[row], extra_keys=extra))
    return solutions


def _turn_flanges(model, seeds, rotations):
    """_turn_flange for each row of `seeds` (B, 6) and `rotations` (B, 3, 3)."""
    turn = model.kinematics.forward(np.radians(seeds))[:, :3, :3].swapaxes(-1, -2) @ rotations
    seeds = seeds.copy()
    seeds[:, 5] += np.degrees(np.arctan2(turn[:, 1, 0] - turn[:, 0, 1], turn[:, 0, 0] + turn[:, 1, 1]))
    return seeds


def _turn_flange(model, seed, rotation):
    """`seed` with J6 turned by the part of the turn to `rotation` that is about J6's own axis.
    Near J5 = 0° J4 and J6 turn the tool about almost the same axis; solved from the old J6,
    the turn would be shared between them and J4 would drift until the pose is out of reach.
    For a pen across J6's axis this changes next to nothing."""
    turn = model.kinematics.forward(np.radians(seed)[None, :])[0, :3, :3].T @ rotation
    seed = seed.copy()
    seed[5] += math.degrees(math.atan2(turn[1, 0] - turn[0, 1], turn[0, 0] + turn[1, 1]))
    return seed


def _waypoint_problem(index, point, values, position_error, angle_error, limits, previous, how):
    """Why the solved `values` do not draw waypoint `index`, or None: not reached, a joint
    outside its limits, or (with `previous`) a jump of the arm configuration."""
    if position_error > POSE_TOLERANCE_M or angle_error > POSE_TOLERANCE_DEG:
        return (f"waypoint {index + 1} at {np.round(point, 1).tolist()} mm is not reachable "
                f"{how} ({position_error * 1000:.1f} mm, {angle_error:.1f}° off)")
    outside = [i for i, (v, (low, high)) in enumerate(zip(values, limits)) if not low <= v <= high]
    if outside:
        return f"waypoint {index + 1} needs J{outside[0] + 1} = {values[outside[0]]:.1f}° outside limits"
    if abs(values[4]) < J5_MIN_DEG:
        return (f"waypoint {index + 1} needs J5 = {values[4]:.1f}°, within ±{J5_MIN_DEG:g}° of the wrist "
                f"singularity")
    if previous is not None and values[4] * previous[4] < 0:
        return (f"the wrist flips at waypoint {index + 1} (J5 {previous[4]:.1f}° → {values[4]:.1f}°): "
                f"a line can't pass J5 = 0°")
    if previous is not None and np.abs(values - previous).max() > MAX_JOINT_STEP_DEG:
        return (f"arm configuration changes at waypoint {index + 1} "
                f"(J{int(np.argmax(np.abs(values - previous))) + 1} jumps {np.abs(values - previous).max():.0f}°)")
    return None


FULL_BATCH = 4  # Generate: once the best candidate fails, the next ones are solved this many at a time.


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
                     along=None, keep_going=False, collides=None, report=True):
    """The pen angle and wrist posture with the least wrist travel that draws the whole track.

    Independent of the arm's current pose: angles from `angles` are tried from a fixed
    start posture per entry of `wrists`, every other angle first and then the neighbours
    of those that work; the rest only when none of these passes (2026-12-31: a drawing that fits
    at 195° and 345° only was sent to the slow planner). Each is screened on the move targets
    (fast) and scored by wrist travel; the best are then solved in full, and `check(solution, first_only=…)` (the
    self-collision check) marks problems and returns False when cancelled: candidates are
    checked to their first collision, the one reported in full. Returns the best solution
    that passes, else the best one only the check failed, else a full report of the first
    angle; None when cancelled. `trying(angle)` reports each angle screened.

    `watch(event, **info)` follows the search step by step (the 3D view shows it):
    "start" (stage "screen" or "solve", angle, wrist, joints of the start pose),
    "point" (stage, angle, wrist, index, joints or None, problem), "result" (stage, angle, wrist, ok, travel,
    problem) and "no_start" (angle, wrist: the first waypoint is out of reach, or the
    other wrist seed found the same posture: `same`).

    `along` (Rotate pen along line): the pen angle of every waypoint of the lines-only
    `track` (track.pen_angle). Each angle tried is then the pen's angle to the line, added to
    `along`; solutions have `lines_only` and `along_line` set.

    `keep_going`: see solve_track; for the report when no angle works.

    `collides(joints)`: True when some of these poses certainly collides, looked for quickly
    before `check`, so a candidate that can't pass is turned down at once (2026-12-31).
    `report` False: when no angle works, the solution returned says only that (not which
    waypoints): the caller tries something else first.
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
    candidates, starts, tried = [], [], set()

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
        return True

    def screen_all(batch):
        """screen() for every angle of `batch` at once (the start poses in the same order):
        the waypoints are solved for all of them in one batch. Without `watch` only: the 3D
        view follows the search one angle at a time."""
        if watch is not None:
            return all(screen(angle) for angle in batch)
        rows = []
        for angle in batch:
            tried.add(angle)
            trying(angle)
            orientation = first_orientation(angle)
            for wrist in wrists:
                if cancelled():
                    return False
                start = _start_pose(model, first, orientation, tool_offset_m, joint_limits,
                                    [base, SEED_SHOULDER_DEG, SEED_ELBOW_DEG, 0.0, wrist, 0.0])
                if start is None or any(np.abs(start - other).max() < 1.0 for other in starts):
                    continue  # Not reachable, or the other wrist seed found the same posture.
                starts.append(start)
                rows.append((angle, wrist, start, orientation))
        if not rows:
            return True
        screened = _solve_many(model, track, [row[2] for row in rows], [row[3] for row in rows], *common,
                                pen_angles=None if along is None else [angles_for(row[0]) for row in rows],
                                cancelled=cancelled)
        if screened is None:
            return False
        for (angle, wrist, start, orientation), solution in zip(rows, screened):
            if solution.reachable:
                candidates.append((wrist_travel_deg(solution.joints), angle, wrist, start, orientation))
        return True

    if not screen_all(angles[::2]):
        return None
    working = {candidate[1] for candidate in candidates}
    if not screen_all([angle for index, angle in enumerate(angles) if angle not in tried and
                       working.intersection((angles[index - 1], angles[(index + 1) % len(angles)]))]):
        return None

    def by_travel(candidate):
        # The wrist's two postures often travel the same: rounding must not choose between them (a run
        # turns the wrist to the one nearest the arm anyway, nearest_wrist).
        return round(candidate[0], 2), candidate[1]
    candidates.sort(key=by_travel)
    collision_failure = None  # The best solution that only the check failed: the most useful report.
    unchecked = None  # Its marks before its check, which stopped at the first collision.
    solved = {}  # Candidates solved ahead, in a batch.

    def full(number):
        """Candidate `number` solved in full: the best alone; once it fails, the next
        FULL_BATCH together (without `watch`): a batch takes little longer than one of them."""
        if number not in solved:
            travel, angle, wrist, start, orientation = candidates[number]
            if number == 0 or watch is not None:
                return solve_track(*arguments, start, *common, cancelled=cancelled, progress=progress,
                                   orientation=orientation, fail_fast=True, watch=points("solve", angle, wrist),
                                   pen_angles=angles_for(angle))
            group = list(range(number, min(number + FULL_BATCH, len(candidates))))
            rows = [candidates[n] for n in group]
            solutions = _solve_many(model, track, [row[3] for row in rows], [row[4] for row in rows], *common,
                                    pen_angles=None if along is None else [angles_for(row[1]) for row in rows],
                                    cancelled=cancelled, screen=False, progress=progress)
            if solutions is None:
                return None
            solved.update(zip(group, solutions))
        return solved.pop(number)

    number = -1
    while True:
        number += 1
        if cancelled():
            return None
        if number == len(candidates):  # None passed: the angles not tried yet, before giving up.
            rest = [angle for angle in angles if angle not in tried]
            if rest and not screen_all(rest):
                return None
            candidates[number:] = sorted(candidates[number:], key=by_travel)
            if number == len(candidates):
                break
        travel, angle, wrist, start, orientation = candidates[number]
        notify("start", stage="solve", angle=angle, wrist=wrist, joints=start)
        solution = mark(full(number))
        if solution is None:
            return None
        finished("solve", angle, wrist, solution)
        solution.pen_angle_deg = angle
        solution.wrist_travel_deg = wrist_travel_deg(solution.joints)
        before = None
        if solution.reachable and check is not None:
            before = (solution.ok.copy(), solution.failed.copy(), len(solution.problems))
            if collides is not None and collides(solution.joints):
                solution.ok[-1], solution.failed[-1] = False, True  # Which waypoints: the full check below.
            elif not check(solution, first_only=True):
                return None
        if solution.reachable:
            return solution
        if collision_failure is None and not np.isnan(solution.joints).any():
            collision_failure, unchecked = solution, before
    if collision_failure is not None:
        if unchecked is not None and report:  # Every collision of the one reported (the red waypoints).
            ok, failed, count = unchecked
            collision_failure.ok[:], collision_failure.failed[:] = ok, failed
            del collision_failure.problems[count:]
            if not check(collision_failure):
                return None
        return collision_failure
    if not report:
        count = len(track.points)
        return TrackSolution(np.full((count, 6), np.nan), np.zeros(count, bool), np.zeros(count, bool), [])
    # Nothing works: the first angle's full report (every problem waypoint, up to MAX_FAILURES).
    seed = [base, SEED_SHOULDER_DEG, SEED_ELBOW_DEG, 0.0, wrists[0], 0.0]
    solution = mark(solve_track(*arguments, seed, *common, cancelled=cancelled, progress=progress,
                                orientation=first_orientation(angles[0]), pen_angles=angles_for(angles[0]),
                                keep_going=keep_going))
    if solution is not None:
        solution.pen_angle_deg = angles[0]
    return solution


def _check_linear_moves(model, track, joints, tool_offset_m, ok, failed, problems, keys=None):
    from ..ui.point_paths import tool_path_mm

    keys = np.flatnonzero(track.key if keys is None else keys)
    # Where the tool keeps its orientation and both ends are on their points, the pen goes straight.
    poses = model.kinematics.forward(np.radians(joints[keys]))
    offset = np.zeros(3) if tool_offset_m is None else np.asarray(tool_offset_m, float)
    off = np.linalg.norm(poses[:, :3, 3] + poses[:, :3, :3] @ offset - track.points[keys] / 1000.0, axis=1) * 1000.0
    turned = np.linalg.norm(np.diff(poses[:, :3, :3], axis=0), axis=(1, 2)) * np.linalg.norm(offset) * 1000.0
    straight = np.maximum(off[:-1], off[1:]) + turned < MAX_PEN_DEVIATION_MM / 2
    for a, b, sure in zip(keys, keys[1:], straight):
        if sure:
            continue
        if track.via is not None and track.via[b] >= 0:
            # Move C: the controller moves the flange on the circle through the three
            # solved flange positions. The tool keeps one orientation, so the pen tip
            # follows the same circle shifted by the tool offset: no deviation to check.
            continue
        if track.curve is not None and track.curve[b]:
            continue  # Move S: the controller's free curve through the solved waypoints.
        if track.joint is not None and track.joint[b]:
            continue  # Move P: checked by _check_joint_moves.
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


def _check_joint_moves(model, track, joints, offset, ok, failed, problems):
    """Lift pen to change arm configuration: along each joint move (joints interpolated, as the
    controller's Move P) the pen tip stays JOINT_CLEAR_MM above the paper."""
    if track.joint is None or track.paper is None:
        return
    normal, level = np.asarray(track.paper[0], float), float(track.paper[1])
    for b in np.flatnonzero(track.joint):
        a = b - 1
        steps = np.linspace(0.0, 1.0, JOINT_CHECK_STEPS + 1)[:, None]
        poses = joints[a] + (joints[b] - joints[a]) * steps
        tips = model.kinematics.forward(np.radians(poses), offset)[:, :3, 3] * 1000.0
        lowest = float((tips @ normal).min() - level)
        if lowest < JOINT_CLEAR_MM:
            ok[b], failed[b] = False, True
            if len(problems) < 5:
                problems.append(f"the pen comes within {lowest:.1f} mm of the paper while the arm changes its "
                                f"configuration before waypoint {b + 1} (raise Pen-up height)")
