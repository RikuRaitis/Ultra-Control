"""Skip unreachable lines and the turning pen: which parts of the drawing the pen can draw, at
which pen angles.

Every line of the drawing is sampled about every millimetre, and the arm's pose is computed at
every sample for every pen angle (closed form: the VP-6242 has a spherical wrist). On that map
the planner picks the parts and the pen angles that draw the most: a line is drawn as far as
the arm reaches, and the pen comes down again where it comes back within reach. The pen may
turn about its own axis while it is up (*Turn pen while up*) and while it draws (*Turn pen
while drawing*); without *Skip unreachable lines* such a plan must draw the whole drawing.

The result is a plan (JSON data, saved with the toolpath): the pieces in drawing order, each a
part of one line of the drawing, so `cut_path` gives exactly the drawing's own shape. The plan
is only a proposal: solve_track and the self-collision check still check the finished track as
a whole, and what they refuse is blocked here (`block`) before planning again."""
from __future__ import annotations

import math

import numpy as np

from .arm_ik import ClosedForm
from .solve import (J5_MIN_DEG, PEN_ANGLES_DEG, WRIST_SEEDS_DEG, pen_orientation, solve_track,
                    solve_track_best, wrist_travel_deg)

SAMPLE_MM = 1.0        # Spacing of the points checked along the lines...
MAX_SAMPLES = 8000     # ...wider on drawings with more than this many metres x 1000.
TURN_STEP_DEG = 5.0    # Pen angles compared when the pen may turn; at most one step per sample.
LIFT_COST_MM = 1.0     # A pen lift must gain at least this much line: no piece is shorter.
TURN_COST = 0.001      # mm of line per degree turned: turn only to draw more or to save a lift.
JUMP_DEG_PER_MM = 7.5  # As solve.MAX_JOINT_STEP_DEG on the track's 2 mm waypoints.
MOVE_JUMP_DEG = 12.0   # Between two samples of a pen-up move (at most AIR_STEP_MM apart).
AIR_STEP_MM = 10.0
TURN_AIR_STEP_MM = 2.0
AIR_STRIDE = 5         # Pen up along a line: every this many samples.
AIR_RETRY = 5          # Where the pen cannot get to, the next try is this many strides on.
REPLANS = 10           # Turn pen while up: planned again without landings the pen cannot get to.
COLLISION_BLOCK = 5    # Samples that share one collision result of the other pen angles.
CLOSED_MM = 0.05
POSE_ERROR_M = 1e-5
MIN_BEND_DEG = 8.0     # Elbow: with a straighter arm the solver converges too slowly (1 mm of reach).


# ----- Cutting a line -----
def path_length(path):
    return float(sum(np.linalg.norm(np.diff(points, axis=0), axis=1).sum() for _, points in path))


def _cut(path, first, last, sliver=1e-3):
    result, start = [], 0.0
    for kind, points in path:
        points = np.asarray(points, float)
        at = start + np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))))
        start = at[-1]
        low, high = max(first, at[0]), min(last, at[-1])
        if high - low <= sliver:
            continue
        if low - at[0] <= sliver and at[-1] - high <= sliver:
            result.append((kind, points))
            continue
        inside = (at > low + 1e-9) & (at < high - 1e-9)
        ends = [np.array([np.interp(s, at, points[:, i]) for i in range(3)]) for s in (low, high)]
        result.append((kind, np.vstack([ends[0], points[inside], ends[1]])))
    return result


def cut_path(path, first, last):
    """The part of `path` ([(kind, points)]) from `first` to `last` mm along it: the same
    segments, the cut ones shorter. Backwards when first > last; past the end of a closed
    line it goes on from its start."""
    if first > last:
        return [(kind, points[::-1]) for kind, points in reversed(cut_path(path, last, first))]
    length = path_length(path)
    if first >= length - 1e-9:
        first, last = first - length, last - length
    if last > length + 1e-9:
        return _cut(path, first, length) + _cut(path, 0.0, last - length)
    return _cut(path, first, last)


def joined(path):
    return np.vstack([path[0][1]] + [points[1:] for _, points in path[1:]])


def left_out(paths, plan):
    """The parts of the drawing the plan does not draw, as polylines (shown red)."""
    result = []
    for line, path in enumerate(paths):
        length = path_length(path)
        spans = []
        for piece in plan["pieces"]:
            if piece["line"] != line:
                continue
            low, high = sorted((piece["from"], piece["to"]))
            spans += [(low, high)] if high <= length + 1e-6 else [(low, length), (0.0, high - length)]
        at = 0.0
        for low, high in sorted(spans) + [(length, length)]:
            if low - at > 1e-3:
                part = _cut(path, at, low)
                if part:
                    result.append(joined(part))
            at = max(at, high)
    return result


# ----- Planning -----
class _Line:
    """One line's samples: positions along it (mm) and points (mm)."""

    def __init__(self, index, path, step):
        points = joined(path)
        at = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))))
        self.index, self.length = index, float(at[-1])
        count = max(1, math.ceil(self.length / step)) + 1
        self.pos = np.linspace(0.0, self.length, count)
        self.points = np.column_stack([np.interp(self.pos, at, points[:, i]) for i in range(3)])
        self.closed = count > 3 and float(np.linalg.norm(points[-1] - points[0])) <= CLOSED_MM
        self.joints = self.reach = self.blocked = None
        self.hits = None  # Per sample, angle and wrist: -1 not checked, 1 collides.

    def erode(self, good):
        """`good` (samples first) only where the neighbouring samples are good too: the pen
        stops a sample before the limit. A line's own ends are not limits."""
        before, after = np.roll(good, 1, axis=0), np.roll(good, -1, axis=0)
        if self.closed:
            before[0], after[-1] = good[-2], good[1]
        else:
            before[0], after[-1] = good[0], good[-1]
        return good & before & after


CHUNK_VALUES = 200_000  # QuickCollisions._apart: projections worked out at once, at most.


class QuickCollisions:
    """The self-collision guard's shapes checked for many poses at once, for planning only: two
    parts are apart when a face of either (or one of the guard's fixed directions) has the other
    on its outer side. Parts that are only just apart edge to edge count as touching, so a few
    poses the guard allows are refused; the guard itself (check_track_collisions) still checks
    the finished toolpath. Each pair is first tried with a coarse shape around each part (26
    faces, the guard's fixed directions): parts apart that way are apart, and only the rest are
    tried with the parts' own shapes, which have up to 2000 corners."""

    def __init__(self, checker):
        self.checker, model = checker, checker.model
        envelopes, self.pairs = checker._geometry
        self.joints = model.arm_joints
        self.links = [box.link for box in envelopes]
        self.vertices = [box.vertices for box in envelopes]
        self.axes = []
        for box in envelopes:
            normals = np.unique(np.round(box.planes[:, :3] * 8) / 8, axis=0)
            normals = np.vstack([checker.directions, -checker.directions, normals])
            self.axes.append(normals / np.linalg.norm(normals, axis=1)[:, None])
        self.first = 2 * len(checker.directions)  # These few axes first: they clear most pairs.
        self.reach = [(box.vertices @ axes.T).max(axis=0) for box, axes in zip(envelopes, self.axes)]
        self.gap = 2 * checker.margin_m
        from ..robot.collision import GROUND_FREE_LINKS, GROUND_TOLERANCE_M, TOOL_LINK
        self.tool = TOOL_LINK
        self.radius = [(box.center, float(np.linalg.norm(box.vertices - box.center, axis=1).max())) for box in envelopes]
        self.planes = [(np.asarray(normal, float), offset - GROUND_TOLERANCE_M) for _, normal, offset in checker.planes]
        self.ground_free = GROUND_FREE_LINKS
        directions = np.vstack([checker.directions, -checker.directions])
        coarse = [self._around(vertices, directions) for vertices in self.vertices]
        self.coarse = (coarse, [directions] * len(coarse), [(c @ directions.T).max(axis=0) for c in coarse])

    @staticmethod
    def _around(vertices, directions):
        """Corners of the shape with faces along `directions` just around `vertices`, or the
        vertices themselves when they are few or flat."""
        from scipy.spatial import ConvexHull, HalfspaceIntersection, QhullError
        if len(vertices) <= 2 * len(directions):
            return vertices
        reach = (vertices @ directions.T).max(axis=0)
        try:
            corners = HalfspaceIntersection(np.column_stack([directions, -reach]), vertices.mean(axis=0)).intersections
            return corners[ConvexHull(corners).vertices]
        except (QhullError, ValueError):
            return vertices

    def _float32(self, vertices):
        """`vertices` transposed in float32, kept for the next call."""
        cache = self.__dict__.setdefault("_corners32", {})
        key = id(vertices)
        if key not in cache:
            cache[key] = (vertices, np.ascontiguousarray(vertices.T, dtype=np.float32))
        return cache[key][1]

    def _apart(self, poses, near, a, b, shapes, part=slice(None)):
        """`near` (pose rows) less those where a face of `a` or `b` of `shapes` (vertices, axes,
        reach per part) parts them."""
        vertices, axes, reach = shapes
        for one, other in ((a, b), (b, a)):
            # Faces of `one`, vertices of `other` in its frame.
            if not len(near):
                break
            (r1, p1), (r2, p2) = poses[one], poses[other]
            r1, p1, r2, p2 = r1[near], p1[near], r2[near], p2[near]
            back = np.swapaxes(r1, 1, 2)
            turn, shift = back @ r2, (back @ (p2 - p1)[:, :, None])[:, :, 0]
            along = axes[one][part]
            # In float32 (10.1 #26: 2.6x faster; under a micrometre against the 4 mm gap, and the
            # guard checks the finished toolpath in float64): the axes in the other part's frame
            # against its corners.
            local = (along @ turn).astype(np.float32)
            corners = self._float32(vertices[other])
            lowest = shift @ along.T
            step = max(1, CHUNK_VALUES // (local.shape[1] * corners.shape[1]))  # Kept in the cache.
            for i in range(0, len(near), step):
                lowest[i:i + step] += (local[i:i + step] @ corners).min(axis=2)
            near = near[~(lowest - reach[one][part] > self.gap).any(axis=1)]
        return near

    def _link_poses(self, joints):
        """{link: (rotations (N, 3, 3), positions (N, 3))}."""
        count = len(joints)
        rotation, position = np.tile(np.eye(3), (count, 1, 1)), np.zeros((count, 3))
        identity = (rotation, position)
        poses = {}
        for joint, angle in zip(self.joints, np.radians(joints).T):
            position = position + rotation @ joint.origin[:3, 3]
            x, y, z = joint.axis / np.linalg.norm(joint.axis)
            skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
            turn = np.eye(3) + np.sin(angle)[:, None, None] * skew + (
                1 - np.cos(angle))[:, None, None] * (skew @ skew)
            rotation = rotation @ joint.origin[:3, :3] @ turn
            poses[joint.child] = (rotation, position)
        return [poses.get("link6" if link == self.tool else link, identity) for link in self.links]

    def __call__(self, joints):
        """(N,) True where the pose collides."""
        joints = np.asarray(joints, float)
        poses = self._link_poses(joints)
        hit = np.zeros(len(joints), bool)
        for normal, lowest in self.planes:
            for link, vertices, (rotation, position) in zip(self.links, self.vertices, poses):
                if link not in self.ground_free:
                    hit |= ((normal @ rotation) @ vertices.T).min(axis=1) + position @ normal < lowest
        for a, b in self.pairs:
            near = np.flatnonzero(~hit)
            centres = [poses[i][1] + poses[i][0] @ self.radius[i][0] for i in (a, b)]
            apart = np.linalg.norm(centres[0] - centres[1], axis=1)
            near = near[apart[near] <= self.radius[a][1] + self.radius[b][1] + self.gap]
            near = self._apart(poses, near, a, b, self.coarse)
            exact = (self.vertices, self.axes, self.reach)
            for part in (slice(0, self.first), slice(self.first, None)):
                near = self._apart(poses, near, a, b, exact, part)
            hit[near] = True
        return hit


class Cancelled(Exception):
    pass


class ReachPlanner:
    """Plans what to draw of `paths` (placed, [(kind, points mm)] per line)."""

    def __init__(self, model, paths, normal, start_lift_mm, travel_lift_mm, tool_offset_m, pen_axis, pen_direction,
                 joint_limits, checker=None, cancelled=lambda: False, progress=lambda percent: None):
        checker = QuickCollisions(checker) if hasattr(checker, "_geometry") else checker
        self.model, self.checker, self.cancelled, self.progress = model, checker, cancelled, progress
        self.normal = np.asarray(normal, float) / np.linalg.norm(normal)
        self.start_lift, self.travel_lift = float(start_lift_mm), float(travel_lift_mm)
        self.limits = np.array([joint_limits[f"J{i}"] for i in range(1, 7)], float)
        self.offset = np.zeros(3) if tool_offset_m is None else np.asarray(tool_offset_m, float)
        self.angles = np.arange(0.0, 360.0, TURN_STEP_DEG)
        self.rotations = np.array([pen_orientation(pen_axis, pen_direction, a) for a in self.angles])
        self.closed_form = ClosedForm(model)
        self.last = None  # The plan solved last.
        self.missed = False  # A piece was left out because the pen could not get to its start.
        self.turn_up = self.turn_drawing = False  # As planned now (plan).
        # Lift pen to change arm configuration: where the pen can't fly to the next piece in the
        # arm's configuration (the other wrist, J6 a turn further, or no straight way), the arm
        # changes configuration with a joint move at the pen-up height (_plan_for).
        self.change_config = False
        self.total = sum(path_length(path) for path in paths)
        step = max(SAMPLE_MM, self.total / MAX_SAMPLES)
        self.lines = [_Line(i, path, step) for i, path in enumerate(paths)]
        for line in self.lines:
            self._check_cancelled()
            line.joints, line.reach = self._poses(line.points)
            line.blocked = np.zeros_like(line.reach)
            line.hits = np.full(line.reach.shape, -1, np.int8)

    def _check_cancelled(self):
        if self.cancelled():
            raise Cancelled

    # ----- The arm -----
    def _poses(self, points):
        """Joints (N, angles, 2 wrists, 6; degrees, J4 and J6 within ±180°) that put the pen tip
        at each point at each pen angle, and whether they are within the joint limits."""
        points = np.asarray(points, float) / 1000.0
        n, a = len(points), len(self.angles)
        flange = points[:, None] - self.rotations @ self.offset  # (N, A, 3)
        joints, cosine = self.closed_form.joints(flange, self.rotations)
        within = np.abs(cosine) <= math.cos(math.radians(MIN_BEND_DEG))
        # The model itself decides: a pose that does not put the flange there does not count.
        tips = self.model.kinematics.forward(joints.reshape(-1, 6))[:, :3, 3].reshape(n, a, 2, 3)
        exact = np.linalg.norm(tips - flange[:, :, None], axis=-1) < POSE_ERROR_M
        joints = np.degrees(joints)
        good = exact & within[..., None] & ((joints >= self.limits[:, 0]) & (joints <= self.limits[:, 1])).all(-1)
        good &= np.abs(joints[..., 4]) >= J5_MIN_DEG  # Clear of the wrist singularity (solve.J5_MIN_DEG).
        return joints.astype(np.float32), good

    def _states(self, joints, good, angles):
        """Joints and reach per state: pen angle (index in `angles`) x wrist x whole turn of J6."""
        joints, good = joints[:, angles], good[:, angles]
        turned = np.repeat(joints[:, :, :, None], 3, axis=3)
        turned[..., 5] += np.array([-360.0, 0.0, 360.0], np.float32)
        good = good[..., None] & (turned[..., 5] >= self.limits[5, 0]) & (turned[..., 5] <= self.limits[5, 1])
        return turned.reshape(len(joints), -1, 6), good.reshape(len(joints), -1)

    @staticmethod
    def _neighbours(count, steps):
        """(states, M) the states a state may come from with its pen angle `steps` away, and how
        many steps each turns. The same wrist (sign of J5: a line or arc can't pass J5 = 0°,
        RC7 error 607F), any turn of J6: the joint change decides."""
        steps = [0] if count == 1 else steps
        state = np.arange(count * 6)
        angle, wrist = state // 6, state % 6 // 3
        table = np.stack([((angle + d) % count) * 6 + wrist * 3 + turn for d in steps for turn in range(3)], axis=1)
        return table, np.repeat(steps, 3)

    # ----- One line -----
    def _draw(self, joints, good, landing, pos, near, first_piece, later=None):
        """The parts of a line to draw, [(first sample, last sample, state per sample)]: least
        line left out, then fewest lifts, then least turning. `landing`: the states the pen can
        come down in at each sample; `near`: the pen angle index the pen comes with
        (`first_piece`: the plan's first, which may start at any). `later`: the states the pen
        can come down in once it has drawn and lifted (else `landing` throughout)."""
        count = joints.shape[1]
        angles = count // 6
        table, steps = self._neighbours(angles, [0, -1, 1] if self.turn_drawing else [0])
        turn_cost = np.abs(steps) * TURN_STEP_DEG * TURN_COST
        angle = np.repeat(np.arange(angles), 6)

        def air_cost(origin):
            apart = np.abs(angle - origin)
            if not self.turn_up and not first_piece:
                return np.where(apart == 0, LIFT_COST_MM, np.inf)
            return LIFT_COST_MM + TURN_COST * TURN_STEP_DEG * np.minimum(apart, angles - apart)
        cost = np.full(count, np.inf)
        came = np.full((len(joints), count), -1, np.int32)  # Previous state; -2: the pen came down here.
        lifted = np.full(len(joints), -1)
        up, offers = 0.0, air_cost(near)
        first_piece = False  # From here on the pen comes from a piece of this line.
        fresh = True  # Nothing drawn yet: the pen comes down by `landing`, later by `later`.
        rows = np.arange(count)
        for s in range(len(joints)):
            if s:
                gap = abs(float(pos[s] - pos[s - 1]))
                options = cost[table] + turn_cost
                limit = JUMP_DEG_PER_MM * gap + np.abs(steps) * TURN_STEP_DEG
                open_ = np.isfinite(options).any(axis=1) & good[s]
                cost = np.full(count, np.inf)
                if open_.any():
                    jump = np.abs(joints[s - 1][table[open_]] - joints[s][open_][:, None]).max(-1)
                    choice = np.where(jump <= limit, options[open_], np.inf)
                    best = np.argmin(choice, axis=1)
                    cost[open_] = choice[np.arange(len(best)), best]
                    came[s][open_] = table[open_][np.arange(len(best)), best]
                up += gap
            best = int(np.argmin(cost))
            if cost[best] < up - 1e-9:
                up, offers = cost[best], air_cost(angle[best])
                lifted[s] = best
                fresh = False
            mask = landing[s] if fresh or later is None else later[s]
            land = good[s] & mask & (up + offers < cost - 1e-9)
            cost[land] = up + offers[land]
            came[s][rows[land]] = -2
        pieces, s = [], len(joints) - 1
        while s >= 0:
            while s >= 0 and lifted[s] < 0:
                s -= 1
            if s < 0:
                break
            last, states = s, [int(lifted[s])]
            while came[s][states[-1]] != -2:
                states.append(int(came[s][states[-1]]))
                s -= 1
            if last > s:
                pieces.append((s, last, np.array(states[::-1])))
            # A lift and a landing at the same sample (the pen turns in the air): `lifted` of this
            # sample was used for this landing, unless it is the lift just taken.
            if last == s:
                s -= 1
        return pieces[::-1]

    def _check_hits(self, line, poses):
        """Whether each of `poses` (rows of sample, angle index, wrist) collides."""
        unknown = np.unique(poses[line.hits[tuple(poses.T)] < 0], axis=0)
        for rows in np.array_split(unknown, math.ceil(len(unknown) / 64)) if len(unknown) else ():
            self._check_cancelled()
            line.hits[tuple(rows.T)] = self.checker(line.joints[tuple(rows.T)])
        return line.hits[tuple(poses.T)] > 0

    def _block_collisions(self, line, samples, angles, pieces):
        """Check the poses of `pieces`; block what collides. Returns True when something did.
        Around a collision the other pen angles are checked too, coarsely, so the next plan
        does not try them one by one."""
        if self.checker is None or not pieces:
            return False
        poses = np.vstack([np.column_stack([samples[first:last + 1], angles[states // 6], states % 6 // 3])
                           for first, last, states in pieces])
        bad = poses[self._check_hits(line, poses)]
        if not len(bad):
            return False
        line.blocked[tuple(bad.T)] = True
        blocks = np.unique(bad[:, 0] // COLLISION_BLOCK)
        around = [0] if len(angles) == 1 else [-1, 0, 1]
        middle = np.minimum(blocks * COLLISION_BLOCK + COLLISION_BLOCK // 2, len(line.pos) - 1)
        others = np.array([(m, a, k) for m in middle for a in angles[::3] for k in (0, 1) if line.reach[m, a, k]])
        if len(others):
            for sample, angle, wrist in others[self._check_hits(line, others)]:
                part = sample // COLLISION_BLOCK * COLLISION_BLOCK
                line.blocked[part:part + COLLISION_BLOCK, [(angle + d) % len(self.angles) for d in around], wrist] = True
        return True

    # ----- Pen up -----
    def _fly(self, points, angles, costs, turn):
        """Pen up through `points`, the pen turning as little as it must: [cost per state] at
        every point and the way back. `costs`: the states it starts in. `turn`: it may turn."""
        joints, good = self._states(*self._poses(points), angles)
        count = joints.shape[1]
        table, steps = self._neighbours(len(angles), [0, -1, 1] if turn else [0])
        spot, spot_steps = self._neighbours(len(angles), [-1, 1])
        rows = np.arange(count)
        layers, back = [], []
        for s in range(len(points)):
            came = np.full(count, -1)
            if s == 0:
                costs = np.where(good[0], costs, np.inf)
            else:
                options = costs[table] + 0.9 * np.abs(steps)
                jump = np.abs(joints[s - 1][table] - joints[s][:, None]).max(-1)
                options = np.where(jump <= MOVE_JUMP_DEG + np.abs(steps), options, np.inf)
                best = np.argmin(options, axis=1)
                costs = np.where(good[s], options[rows, best], np.inf)
                came = np.where(np.isfinite(costs), table[rows, best], -1)
            if turn and len(angles) > 1 and np.isfinite(costs).any():  # Turning on the spot.
                smooth = np.abs(joints[s][spot] - joints[s][:, None]).max(-1) <= MOVE_JUMP_DEG
                while True:
                    options = np.where(smooth, costs[spot] + np.abs(spot_steps), np.inf)
                    best = np.argmin(options, axis=1)
                    better = good[s] & (options[rows, best] < costs - 1e-9)
                    if not better.any():
                        break
                    costs = np.where(better, options[rows, best], costs)
                    came = np.where(better, -2 - spot[rows, best], came)
            layers.append(costs)
            back.append(came)
        return layers, back

    def _way_back(self, points, angles, back, state):
        """[(point, pen angle index)] of the flight that ends in `state`."""
        way, s = [], len(points) - 1
        while True:
            way.append((points[s], int(state // 6)))
            came = int(back[s][state])
            if came <= -2:
                state = -2 - came
            elif came == -1 or s == 0:
                return way[::-1]
            else:
                state, s = came, s - 1

    @staticmethod
    def _between(a, b, step=AIR_STEP_MM):
        count = max(1, math.ceil(np.linalg.norm(b - a) / step))
        return a + (b - a) * np.linspace(0.0, 1.0, count + 1)[:, None]

    def _routes(self, a, b):
        """Pen-up ways from a to b: straight, and round the robot's base."""
        yield self._between(a, b)
        (ra, ta), (rb, tb) = ((math.hypot(p[0], p[1]), math.atan2(p[1], p[0])) for p in (a, b))
        arc = max(ra, rb) * abs(tb - ta)
        count = max(2, math.ceil(math.hypot(arc, rb - ra) / AIR_STEP_MM))
        f = np.linspace(0.0, 1.0, count + 1)
        r, t = ra + (rb - ra) * f, ta + (tb - ta) * f
        way = np.column_stack([r * np.cos(t), r * np.sin(t), a[2] + (b[2] - a[2]) * f])
        if abs(self.normal[2]) > 0.999:  # A tilted paper: the way round would not stay above it.
            way[0], way[-1] = a, b
            yield way

    # ----- The whole drawing -----
    def _walk(self, line, good):
        """Sample order along the line; a closed line starts where nothing can be drawn."""
        order, pos = np.arange(len(line.pos)), line.pos
        empty = np.flatnonzero(~good.any(axis=1))
        if line.closed and len(empty) and len(empty) < len(order):
            r = int(empty[0]) % (len(order) - 1)
            order = np.concatenate((np.arange(r, len(order) - 1), np.arange(0, r + 1)))
            pos = np.concatenate((line.pos[r:-1], line.length + line.pos[:r + 1]))
        return order, pos

    def _plan_for(self, angles, wrist, prefer, share=(0, 100)):
        """A plan with the pen angles `angles` (indexes; one, or all of them), the arm starting
        with `wrist`."""
        angles = np.asarray(angles)
        count = len(angles) * 6
        up = self.normal * self.travel_lift
        start_states = np.zeros(count, bool)
        start_states.reshape(-1, 2, 3)[:, wrist, 1] = True  # J6 within ±180°, as the solver starts.
        remaining, pieces = list(self.lines), []
        position = self.lines[0].points[0]
        tip, state, shown = None, None, None  # The pen's point, state and unwrapped angle index.
        near = int(np.flatnonzero(angles == prefer)[0])
        ranges = {}
        for line in self.lines:
            drawable = np.flatnonzero((line.erode(line.reach & ~line.blocked))[:, angles].any(axis=(1, 2)))
            ranges[line.index] = (drawable[0], drawable[-1]) if len(drawable) else None
        remaining = [line for line in remaining if ranges[line.index] is not None]
        total = max(1, len(remaining))
        deferred = []  # Lines the plot can't start on: reached later by a change of configuration.
        while remaining or (deferred and tip is not None):
            if tip is not None and deferred:
                remaining, deferred = remaining + deferred, []
            self._check_cancelled()
            self.progress(int(share[0] + (share[1] - share[0]) * (1 - len(remaining) / total)))
            ends = [[line.points[ranges[line.index][k]] for k in (0, 1)] for line in remaining]
            distance = np.linalg.norm(np.array(ends) - position, axis=-1)
            choice, flip = np.unravel_index(int(np.argmin(distance)), distance.shape)
            line = remaining.pop(int(choice))
            parts = []
            landing = self._landing(line, angles, start_states, tip, state, up, ranges[line.index][int(flip)])
            if landing is None:
                if tip is None and self.change_config:
                    deferred.append(line)
                continue
            later = None
            if tip is None and self.change_config:  # The first line: later landings may change configuration.
                later = self._states(*self._poses(line.points + up), angles)[1]
            for _ in range(40):  # Until the plan of this line is free of collisions.
                good = line.erode(line.reach & ~line.blocked)
                order, pos = self._walk(line, good[:, angles].any(axis=2))
                if flip:
                    order, pos = order[::-1], pos[::-1]
                joints, good = self._states(line.joints[order], good[order], angles)
                parts = self._draw(joints, good, landing[order], pos, near, tip is None,
                                   None if later is None else later[order])
                if not self._block_collisions(line, order, angles, parts):
                    break
            for first, last, states in parts:
                start, travel = line.points[order[first]], None
                if tip is None:
                    shown = int(states[0] // 6)
                else:
                    way = self._flight(tip + up, start + up, state, int(states[0]), angles,
                                       line.points[order] + up, first)
                    if way is None and self.change_config:
                        q, _ = self._states(line.joints[order[first]][None], line.reach[order[first]][None], angles)
                        # As high as each side lets the arm rise straight: the safe height, else the pen-up height.
                        rise = [self.start_lift if self._states(*self._poses((p + self.normal * self.start_lift)[None]),
                                                                angles)[1][0, k] else self.travel_lift
                                for p, k in ((tip, state), (start, int(states[0])))]
                        shown += self._step(state // 6, states[0] // 6, len(angles))
                        way = "joint"
                    if way is None:  # The pen cannot get there: planned again without (plan), else left out.
                        landing_angle = int(angles[states[0] // 6])
                        line.blocked[order[first], landing_angle] |= self.turn_up
                        self.missed = self.missed or self.turn_up
                        continue
                    if way == "joint":
                        travel = None
                    else:
                        travel, shown = self._unwrapped(way, shown, len(angles), angles)
                profile = [[0.0, shown]]
                for s in range(1, len(states)):
                    shown += self._step(states[s - 1] // 6, states[s] // 6, len(angles))
                    profile.append([abs(float(pos[first + s] - pos[first])), shown])
                base = float(self.angles[angles[0]]) if len(angles) == 1 else 0.0
                pieces.append({"line": line.index, "from": float(pos[first]), "to": float(pos[last]),
                               "angles": [[at, base + TURN_STEP_DEG * step] for at, step in _corners_only(profile)],
                               "travel": travel})
                if tip is not None and way == "joint":
                    pieces[-1].update(joint=True, seed=q[0, states[0]].astype(float).tolist(), rise=rise)
                tip, state = line.points[order[last]], int(states[-1])
                near, position = state // 6, tip
                if len(pieces) == 1:
                    q, _ = self._states(line.joints[order[first]][None], line.reach[order[first]][None], angles)
                    seed = q[0, states[0]].astype(float).tolist()
        if not pieces:
            return None
        drawn = sum(abs(p["to"] - p["from"]) for p in pieces)
        raised, end = self._states(*self._poses((tip + self.normal * self.start_lift)[None]), angles)
        return {"pieces": pieces, "seed": seed, "drawn_mm": drawn, "total_mm": self.total,
                "end_lift": self.start_lift if end[0, state] else self.travel_lift}

    @staticmethod
    def _step(a, b, count):
        d = int(b - a) % count
        return d if d <= count // 2 else d - count

    def _unwrapped(self, way, shown, count, angles):
        """The flight's way points for the plan (None: straight, one angle) and the pen's
        unwrapped angle step at its end. Its first and last point are the pen-up points."""
        steps = [shown]
        for (_, a), (_, b) in zip(way, way[1:]):
            steps.append(steps[-1] + self._step(a, b, count))
        chord = way[-1][0] - way[0][0]
        straight = all(np.linalg.norm(np.cross(p - way[0][0], chord)) <= 1e-3 * max(1.0, np.linalg.norm(chord))
                       for p, _ in way)
        if straight and len(set(steps)) == 1:
            return None, shown
        base = float(self.angles[angles[0]]) if count == 1 else 0.0
        return [[*map(float, p), base + TURN_STEP_DEG * step] for (p, _), step in zip(way, steps)][1:], steps[-1]

    def _landing(self, line, angles, start_states, tip, state, up, first):
        """The states the pen can come down in at each sample of `line` (from the air, coming
        from `tip` in `state`), None if there are none. Sample `first` is tried first; from
        where the pen can get to, the arm moves on along the line as far as it goes. The pen may
        turn on the way here: _draw and _flight hold it to one angle in the air when it must."""
        samples = len(line.points)
        picks = np.unique(np.append(np.arange(0, samples, AIR_STRIDE), samples - 1))
        nearest = np.minimum(np.round(np.arange(samples) / AIR_STRIDE).astype(int), len(picks) - 1)
        raised = line.points[picks]
        if tip is None:  # The first line: from the safe height, any pen angle.
            good = self._states(*self._poses(raised + self.normal * self.start_lift), angles)[1] & start_states
            return good[nearest] if good.any() else None
        raised = raised + up
        good = self._states(*self._poses(raised), angles)[1].any(axis=1)
        start = np.full(len(start_states), np.inf)
        start[state] = 0.0
        landing = np.zeros((len(picks), len(start_states)), bool)
        untried = good.copy()
        pick = int(nearest[first])
        while untried.any():
            self._check_cancelled()
            if not untried[pick]:
                pick = int(np.argmax(untried))
            untried[max(0, pick - AIR_RETRY):pick + AIR_RETRY + 1] = False
            for way in self._routes(tip + up, raised[pick]):
                costs = self._fly(way, angles, start, True)[0][-1]
                if np.isfinite(costs).any():
                    landing[pick:] |= np.isfinite(np.array(self._fly(raised[pick:], angles, costs, True)[0]))
                    landing[:pick + 1] |= np.isfinite(np.array(self._fly(raised[pick::-1], angles, costs, True)[0]))[::-1]
                    untried &= ~landing.any(axis=1)
                    break
        flown = landing[nearest] if landing.any() else None
        if self.change_config:  # Any configuration at the pen-up height (a joint move there).
            jump = self._states(*self._poses(raised), angles)[1][nearest]
            if jump.any():
                return jump if flown is None else flown | jump
        return flown

    def _flight(self, a, b, state, target, angles, along, first):
        """The pen-up way from a (in `state`) to b (in `target`), or None."""
        start = np.full(len(angles) * 6, np.inf)
        start[state] = 0.0
        ways = list(self._routes(a, b))
        nearest = int(np.argmin(np.linalg.norm(along[:first + 1] - a, axis=1)))
        if nearest < first:  # Back along the line the pen draws.
            picks = np.unique(np.append(np.arange(nearest, first, AIR_STRIDE), first))
            ways.append(np.vstack([self._between(a, along[nearest])[:-1], along[picks]]))
        if self.turn_up:  # Turn further in, then come back: at the edge of reach the arm cannot.
            for away in (15, -15, 40, -40):
                inner = along[min(max(first + away, 0), len(along) - 1)]
                ways.append(np.vstack([self._between(a, inner, TURN_AIR_STEP_MM)[:-1],
                                       self._between(inner, b, TURN_AIR_STEP_MM)]))
        for way in ways:
            layers, back = self._fly(way, angles, start, self.turn_up)
            if np.isfinite(layers[-1][target]):
                return self._way_back(way, angles, back, target)
        return None

    def plan(self, turn_up=False, turn_drawing=False):
        """The plan that draws the most, or None when nothing can be drawn: the pen at one angle
        for the whole drawing, or turning while it is up (`turn_up`) or while it draws
        (`turn_drawing`) where that draws more."""
        turn_pen = turn_up or turn_drawing
        fixed = [int(round(a / TURN_STEP_DEG)) for a in PEN_ANGLES_DEG]
        reach, either, most = np.zeros((len(self.angles), 2)), np.zeros(len(self.angles)), 0.0
        for line in self.lines:
            good = line.erode(line.reach & ~line.blocked)
            each = line.length / max(1, len(line.pos) - 1)
            reach += good.sum(axis=0) * each
            either += good.any(axis=2).sum(axis=0) * each
            most += good.any(axis=(1, 2)).sum() * each
        favourite = int(max(fixed, key=lambda a: reach[a].max()))
        if turn_pen:
            candidates = [(most, range(len(self.angles)), wrist, favourite) for wrist in (0, 1)]
        else:
            # The wrist (sign of J5) stays the same, unless the arm may change configuration in the air.
            candidates = sorted(((either[a] if self.change_config else reach[a][wrist], [a], wrist, a)
                                 for a in fixed for wrist in (0, 1)), key=lambda c: -c[0] - reach[c[3]][c[2]] * 1e-3)
        best = self.plan() if turn_pen else None
        self.turn_up, self.turn_drawing = turn_up, turn_drawing
        best_score = None if best is None else self._score(best)
        for number, (bound, angles, wrist, prefer) in enumerate(candidates):
            # The line ends of every piece count half a sample too much in the bound.
            if best is not None and bound <= best["drawn_mm"] + SAMPLE_MM * (1 + len(best["pieces"])):
                continue
            for _ in range(REPLANS):
                self.missed = False
                plan = self._plan_for(angles, wrist, prefer, (number * 100 // len(candidates),
                                                              (number + 1) * 100 // len(candidates)))
                if not self.missed:
                    break
            if plan is None:
                continue
            score = self._score(plan)
            if best is None or score > best_score + 1e-6:
                best, best_score = plan, score
        return best

    @staticmethod
    def _score(plan):
        """What a plan is worth, mm: the line drawn less its lifts and the pen's turning (also in the air)."""
        angles = [angle for piece in plan["pieces"]
                  for angle in [way[3] for way in piece["travel"] or ()] + [angle for _, angle in piece["angles"]]]
        turned = float(np.abs(np.diff(angles)).sum())
        return plan["drawn_mm"] - LIFT_COST_MM * len(plan["pieces"]) - TURN_COST * turned

    def line_plan(self):
        """Turn pen while up, tried first: every line whole at one pen angle, the same for all but the
        lines it can't draw (out of reach or colliding there), which take the nearest angle that can.
        None when some line has no such angle: plan() then looks for more. Much faster than plan(),
        which follows the pen angle along every line (2026-12-31: 205 lines, seconds, not minutes)."""
        whole = np.array([(line.reach & ~line.blocked).all(axis=0) for line in self.lines])  # (lines, angles, wrists)
        count, angles = len(self.lines), len(self.angles)
        free = {}

        def draws(line, angle, wrist):
            if not whole[line, angle, wrist]:
                return False
            key = (line, angle, wrist)
            if key not in free:
                self._check_cancelled()
                samples = np.unique(np.append(np.arange(0, len(self.lines[line].pos), 2), len(self.lines[line].pos) - 1))
                poses = np.column_stack([samples, np.full(len(samples), angle), np.full(len(samples), wrist)])
                free[key] = self.checker is None or not self._check_hits(self.lines[line], poses).any()
            return free[key]
        totals, best = whole.sum(axis=0), None
        for flat in np.argsort(-totals, axis=None, kind="stable"):
            angle, wrist = np.unravel_index(flat, totals.shape)
            if best is not None and totals[angle, wrist] <= best[0]:
                break
            drawn = 0
            for line in range(count):
                drawn += draws(line, angle, wrist)
                if best is not None and drawn + count - 1 - line <= best[0]:
                    break
            if best is None or drawn > best[0]:
                best = (drawn, int(angle), int(wrist))
        _, base, wrist = best
        guard = getattr(self.checker, "checker", None)

        def allowed(line, angle):
            """draws(), but where the quick test sees a collision the guard itself decides: the quick
            test also refuses some poses that are only close."""
            if not whole[line, angle, wrist]:
                return False
            hits = self.lines[line].hits[:, angle, wrist]
            for sample in np.flatnonzero(hits > 0):
                self._check_cancelled()
                if guard.collisions(self.lines[line].joints[sample, angle, wrist].astype(float)):
                    return False
            hits[hits > 0] = 0
            return True
        turns = []  # Per line, 5° steps from the pen angle of most lines.
        for line in range(count):
            step = next((d for d in sorted(range(-(angles // 2), angles // 2), key=abs)
                         if draws(line, (base + d) % angles, wrist)), None)
            if step is None and guard is not None:
                step = next((d for d in sorted(range(-(angles // 2), angles // 2), key=abs)
                             if allowed(line, (base + d) % angles)), None)
            if step is None:
                return None
            turns.append(step)
        up, position, shown = self.normal * self.travel_lift, self.lines[0].points[0], None
        ends = np.array([[line.points[0], line.points[-1]] for line in self.lines])
        left, pieces = np.ones(count, bool), []
        for _ in range(count):  # The nearest line end next, as in _plan_for.
            distance = np.where(left[:, None], np.linalg.norm(ends - position, axis=2), np.inf)
            number, flip = (int(i) for i in np.unravel_index(int(np.argmin(distance)), distance.shape))
            left[number] = False
            line, travel = self.lines[number], None
            angle = float(self.angles[base]) + TURN_STEP_DEG * turns[number]
            start, end = ends[number][flip], ends[number][1 - flip]
            if shown is None:
                seed = line.joints[-flip, (base + turns[number]) % angles, wrist].astype(float).tolist()
            elif angle != shown:  # Turn where the pen left the paper, then across.
                steps = np.linspace(shown, angle, round(abs(angle - shown) / TURN_STEP_DEG) + 1)[1:]
                travel = [[*map(float, position + up), float(step)] for step in steps]
                travel += [[*map(float, point), angle] for point in self._between(position + up, start + up)[1:]]
            pieces.append({"line": line.index, "from": line.length if flip else 0.0, "to": 0.0 if flip else line.length,
                           "angles": [[0.0, angle], [line.length, angle]], "travel": travel})
            position, shown = end, angle
        poses, good = self._poses((position + self.normal * self.start_lift)[None])
        high = good[0, (base + turns[number]) % angles, wrist]
        return {"pieces": pieces, "seed": seed, "drawn_mm": self.total, "total_mm": self.total,
                "end_lift": self.start_lift if high else self.travel_lift}

    def along_plan(self, pen_axis, pen_direction):
        """Rotate pen along line: the parts to draw at the pen's angle to the line that draws
        the most, or None. The line gives the pen angle of every sample (either way round,
        180° apart, as along_line_track); the pen-up ways are left to the track."""
        zero = pen_orientation(pen_axis, pen_direction, 0.0)
        reference, side = zero[:, (pen_axis + 1) % 3], zero[:, (pen_axis + 2) % 3]
        count, best = len(self.angles), None
        maps = []
        for line in self.lines:
            ahead = np.gradient(line.points, axis=0)
            angle = np.degrees(np.arctan2(ahead @ side, ahead @ reference))
            good = line.reach & ~line.blocked
            maps.append((np.round(angle / TURN_STEP_DEG).astype(int), good | np.roll(good, count // 2, axis=1)))
        for offset in PEN_ANGLES_DEG:
            for wrist in (0, 1):
                pieces = []
                for line, (angle, good) in zip(self.lines, maps):
                    rows = np.arange(len(angle))
                    drawn = line.erode(good[rows, (angle + int(round(offset / TURN_STEP_DEG))) % count, wrist])
                    edges = np.flatnonzero(np.diff(np.concatenate(([0], drawn.astype(int), [0]))))
                    for first, last in zip(edges[::2], edges[1::2] - 1):
                        if line.pos[last] - line.pos[first] >= min(LIFT_COST_MM, line.length):
                            pieces.append({"line": line.index, "from": float(line.pos[first]),
                                           "to": float(line.pos[last])})
                drawn = sum(p["to"] - p["from"] for p in pieces)
                if pieces and (best is None or drawn > best["drawn_mm"] + 1e-6):
                    best = {"pieces": pieces, "drawn_mm": drawn, "total_mm": self.total, "along": offset,
                            "wrist": wrist}
        return best

    def block(self, track, failed):
        """Do not plan again what the solver or the collision check refused: the `failed`
        waypoints of a track built from a plan. Pen up, the place where the pen comes down
        next (or left the paper last) is blocked."""
        down = np.flatnonzero(track.down)
        for index in np.flatnonzero(failed):
            at = index
            if not track.down[index]:
                later = down[down > index]
                at = later[0] - 1 if len(later) and track.stroke[later[0]] == track.stroke[index] else down[
                    down < index][-1]
            near, lines = slice(None), self.lines
            if "along" not in self.last:  # There the track orders the pieces itself.
                lines = [self.lines[self.last["pieces"][int(track.stroke[index]) - 1]["line"]]]
            apart = [np.linalg.norm(line.points - track.points[at], axis=1) for line in lines]
            nearest = int(np.argmin([d.min() for d in apart]))
            line, sample = lines[nearest], int(np.argmin(apart[nearest]))
            if "along" not in self.last:
                angle = int(round(track.pen_angle[at] / TURN_STEP_DEG))
                near = [(angle + d) % len(self.angles) for d in (-1, 0, 1)]
            line.blocked[max(0, sample - 1):sample + 2, near] = True


PLAN_ROUNDS = 12  # Planned again this many times around what the solver or the collision check refuses.


def solve_reachable(planner, rebuild, common, turn_up=False, turn_drawing=False, along=False, whole=False, check=None,
                    round_started=lambda: None, change_config=False):
    """Plan, build the track (`rebuild(plan)`) and solve and check it as a whole, until every
    waypoint passes. `common`: tool offset, pen axis, pen direction and joint limits. `whole`
    (Skip unreachable lines off): only a plan that draws everything will do. Returns (solution,
    track), the solution's `plan` set; (None, None) when nothing (or not everything) can be
    drawn. Raises Cancelled."""
    model, cancelled, progress = planner.model, planner.cancelled, planner.progress
    planner.change_config = change_config and not along  # Lift pen to change arm configuration.
    solution = track = None
    quick = planner.line_plan() if turn_up and not along else None
    for _ in range(PLAN_ROUNDS + (quick is not None)):
        round_started()
        plan, trying = quick, quick is not None  # The quick plan once; what it gets wrong is not blocked.
        quick = None
        if not trying:
            plan = planner.along_plan(*common[1:3]) if along else planner.plan(turn_up, turn_drawing)
        planner.last = plan
        if plan is None or (whole and plan["total_mm"] - plan["drawn_mm"] > 1e-3 * len(plan["pieces"])):
            return None, None
        track = rebuild(plan)
        if along:
            solution = solve_track_best(model, track, *common, cancelled=cancelled, progress=progress,
                                        angles=(plan["along"],), wrists=(WRIST_SEEDS_DEG[plan["wrist"]],),
                                        along=track.pen_angle, keep_going=True)
        else:
            solution = solve_track(model, track, plan["seed"], *common, cancelled=cancelled, progress=progress,
                                   orientation=pen_orientation(*common[1:3], track.pen_angle[0]),
                                   pen_angles=track.pen_angle, keep_going=True)
        if solution is None:
            raise Cancelled
        if solution.reachable and check is not None and not check(track, solution):
            raise Cancelled
        solution.plan = plan
        if not along:
            solution.pen_angle_deg = float(track.pen_angle[0]) % 360.0
            solution.pen_angle_change_deg = float(np.ptp(track.pen_angle))
        solution.wrist_travel_deg = wrist_travel_deg(solution.joints)
        if solution.reachable:
            break
        if not trying:
            planner.block(track, solution.failed)
    return solution, track


def _corners_only(profile):
    """[[mm, value]] without the points on a straight run between their neighbours."""
    kept = [profile[0]]
    for before, point, after in zip(profile, profile[1:], profile[2:]):
        if point[1] - before[1] != after[1] - point[1]:
            kept.append(point)
    if len(profile) > 1:
        kept.append(profile[-1])
    return kept


def turns(piece):
    """True when the pen turns while it draws this piece of a plan (lines only there)."""
    return len({angle for _, angle in piece["angles"]}) > 1
