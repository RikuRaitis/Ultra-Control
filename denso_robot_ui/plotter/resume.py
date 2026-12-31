"""Continue a plot that stopped on an error (user, 2026-12-31): the moves left from where the pen is.

A plot that stopped with the pen on the paper goes on from the point of the line nearest the pen: the
pen comes down on it from above, and the move it was in is cut there (a line or arc at its last
waypoint before that point, so up to 2 mm are drawn twice; a free curve at the point itself). One
that stopped in the air goes on with the move it was in, from that move's start."""
from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np

from .start_path import NAMES, lifted_pose
from .track import RobotMove, _distinct_joints, smooth_points

NEAR_MM = 5.0        # The pen counts as on the line within this of it ...
ON_PAPER_MM = 1.0    # ... and at most this far above the paper.
MOVES_AROUND = 2     # The move under way is within this many of the one last reported (the feedback lags).
PIN_SEGMENTS = 2     # A cut free curve keeps its shape: extra points in this many of its first gaps ...
PINS = 3             # ... this many in each.


class CannotContinue(ValueError):
    """No way to go on from where the pen is."""


@dataclass
class Resume:
    entry: list    # Joints above the point where drawing goes on (or of the pose in the air).
    entry_index: int  # Its track waypoint.
    moves: list    # RobotMove, from there.
    skipped: int   # The interrupted run's moves [skipped:] are the last moves of `moves`, unchanged.
    on_line: bool  # Goes on in the middle of a line.


def _draws(track, moves, k):
    return (0 < k < len(moves) and moves[k].drawing and bool(track.down[moves[k].point_index])
            and moves[k].point_index > moves[k - 1].point_index)


def last_drawing_move(track, moves):
    """The last move that draws (0: none): the top of Start from move."""
    return max((k for k in range(1, len(moves)) if _draws(track, moves, k)), default=0)


def start_at(model, offset, track, moves, number, normal, lift_mm, limits):
    """A plot from its move `number` (user, 2026-12-31): (the pose to go to first, the moves from there, the number
    of the plot's first move among them). A move on the paper starts with the pen coming down where it
    begins; a pen-up right after a line is left out (the pen would only touch the paper). CannotContinue."""
    if number <= 1:
        return moves[0], moves[1:], 1
    number = min(number, len(moves) - 1)
    if _draws(track, moves, number - 1) and not _draws(track, moves, number) and number + 1 < len(moves):
        number += 1
    before, rest = moves[number - 1], moves[number:]
    if not _draws(track, moves, number):
        return RobotMove(list(before.joints), "joint", "start position", before.point_index), rest, number
    above = lifted_pose(model, before.joints, normal, lift_mm, limits)
    if above is None:
        raise CannotContinue(f"the pen can't be lifted above the start of move {number}; choose another move")
    landing = RobotMove(list(before.joints), "linear", f"pen down, {moves[number].label}", before.point_index,
                        drawing=True, ahead=True)
    return RobotMove(above.tolist(), "joint", "start position", before.point_index), [landing, *rest], number


def _nearest(track, moves, index, first, tip):
    """(distance, move, dense points, their waypoint indexes, segment, share) of the drawn point nearest `tip`."""
    best = None
    for k in range(max(first, index - MOVES_AROUND), min(len(moves), index + MOVES_AROUND + 1)):
        if not _draws(track, moves, k):
            continue
        a, b = moves[k - 1].point_index, moves[k].point_index
        dense, at = smooth_points("spline" if moves[k].path == "spline" else "linear", track.points[a:b + 1])
        legs = np.diff(dense, axis=0)
        share = np.clip(np.einsum("ij,ij->i", tip - dense[:-1], legs)
                        / np.maximum(np.einsum("ij,ij->i", legs, legs), 1e-12), 0.0, 1.0)
        distance = np.linalg.norm(dense[:-1] + share[:, None] * legs - tip, axis=1)
        i = int(np.argmin(distance))
        if best is None or distance[i] < best[0] - 1e-6:
            best = (float(distance[i]), k, dense, a + at, i, float(share[i]))
    return best


def _cut_curve(model, offset, move, dense, at, segment, share):
    """Pass points (joints) of the free curve from the point `share` along dense[segment]: that point,
    PINS more in each of the first gaps so the cut curve keeps its shape, and the rest as they were."""
    point = dense[segment] + share * (dense[segment + 1] - dense[segment])
    here = at[segment] + share * (at[segment + 1] - at[segment])
    first = move.spline_start  # points[j] is pass point first + j unless near-equal ones were dropped.
    seeds = np.asarray(move.points, float)
    tips = [model.tcp_pose(dict(zip(NAMES, q)), offset) for q in seeds]
    places = np.array([np.interp(0, [0], [at[np.argmin(np.linalg.norm(dense - t[:3, 3] * 1000.0, axis=1))]]) for t in tips])
    places[0], places[-1] = first, at[-1]
    places = np.maximum.accumulate(places)

    def pose_at(place, xyz):
        near = int(np.argmin(np.abs(places - place)))
        flange = tips[near][:3, :3]
        solved, position, rotation = model.solve_flange_pose(
            seeds[near], xyz / 1000.0 - flange @ np.asarray(offset, float), flange)
        if position > 1e-4 or rotation > 0.05:
            raise CannotContinue("no exact pose for the point where the pen stopped")
        return np.asarray(solved, float)

    left = [j for j in range(len(places)) if places[j] > here + 1e-3]
    rows, begin = [pose_at(here, point)], here
    for number, j in enumerate(left):
        if number < PIN_SEGMENTS:
            for place in np.linspace(begin, places[j], PINS + 2)[1:-1]:
                rows.append(pose_at(place, np.array([np.interp(place, at, dense[:, axis]) for axis in range(3)])))
        rows.append(seeds[j])
        begin = places[j]
    return point, _distinct_joints(rows)


def resume_moves(model, offset, track, solution_joints, moves, index, first, tip, normal, height, lift_mm, limits):
    """The moves left of a run `moves` that stopped at move `index`, the pen tip at `tip` (mm).
    `first`: the run's first move that is the plot's (before it: the way to the start).
    `solution_joints`: every waypoint's joints, with the wrist as in `moves`. `normal`, `height`: the
    paper (normal · point, mm). None when nothing was plotted yet: start again. CannotContinue."""
    tip = np.asarray(tip, float)
    if index < first:
        return None
    index = min(index, len(moves) - 1)
    best = _nearest(track, moves, index, first, tip) if tip @ normal - height < ON_PAPER_MM else None
    if best is not None and best[0] <= NEAR_MM:
        _, k, dense, at, segment, share = best
        move, end = moves[k], moves[k].point_index
        waypoint = int(np.floor(at[segment] + share * (at[segment + 1] - at[segment]) + 1e-6))
        waypoint = min(waypoint, end - 1)
        if move.path == "spline":
            _, points = _cut_curve(model, offset, move, dense, at, segment, share)
            down = points[0]
            cut = replace(move, points=points, spline_start=waypoint) if len(points) > 2 else \
                replace(move, path="linear", points=None, spline_start=-1)
        else:
            down = np.asarray(solution_joints[waypoint], float).tolist()
            middle = (waypoint + end) // 2
            cut = replace(move, via=np.asarray(solution_joints[middle], float).tolist(), via_index=middle) \
                if move.path == "arc" and end - waypoint >= 4 else \
                replace(move, path="linear", via=None, via_index=-1) if move.path == "arc" else replace(move)
        above = lifted_pose(model, down, normal, lift_mm, limits)
        if above is None:
            raise CannotContinue("the pen can't be lifted above the point where it stopped")
        landing = RobotMove(list(down), "linear", f"pen down, {move.label}", waypoint, drawing=True, ahead=True)
        return Resume(above.tolist(), waypoint, [landing, cut, *moves[k + 1:]], k + 1, True)
    # In the air (or moved away from the line): from the start of the move it was in, on the paper with the pen
    # down again on that line's start, or after a line from the pose above its end.
    k = index
    while k > first and _draws(track, moves, k - 1) and _draws(track, moves, k):
        k -= 1  # Lost the place on a line: from the line's start.
    if _draws(track, moves, k):
        k -= 1  # Its pen-down move.
    if k > 0 and _draws(track, moves, k - 1):  # Pen up after a line: the line is done.
        k += 1
    k = max(k, 1)
    if k >= len(moves):
        raise CannotContinue("the drawing was finished")
    return Resume(list(moves[k - 1].joints), moves[k - 1].point_index, list(moves[k:]), k, False)
