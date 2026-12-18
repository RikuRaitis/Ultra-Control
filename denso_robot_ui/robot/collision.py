"""Conservative model-based self-collision checks, independent of robot I/O.

The supplied URDF's collision mesh files are absent. Convex envelopes are built
from the full visual meshes instead; they can reject clear poses near concave
surfaces. Adjacent links share joints and are excluded. The tool (Tool tab,
robot/tool.py) is one convex envelope per 3D part, or a box without parts;
the ground is the plane Z = 0 of the robot base; other surroundings and the
controller's actual trajectory are not modelled: joint moves
are sampled as joint interpolation, linear moves as a straight J6-flange line.
"""
from dataclasses import dataclass
from itertools import combinations, product

import numpy as np

from .motion import MotionRejected

TOOL_LINK = "tool0"  # The flange frame; the tool box is fixed to it.
GROUND = "ground"  # The plane Z = 0 of the robot base, in collision pairs.
GROUND_TOLERANCE_M = 0.001  # The pen tip touches paper lying on the ground: this much below is allowed.
GROUND_FREE_LINKS = {"base_link", "link1"}  # They stand on the ground and never come nearer.
# Tool box defaults (mm, flange frame; the pen points along +X): from the flange axis 90 mm
# back (X up) and 80 mm towards the pen tip (X down), 50 mm wide (Y, centred), 60 mm out
# from the flange face (Z); moved by the x/y/z offsets. User's pen holder, 2026-12-11.
FLANGE_FACE_TOLERANCE_M = 0.0005  # A tool starting this close behind the flange face is on it (rounding).
TOOL_BOX_MM = {"x_up": 90.0, "x_down": 80.0, "y": 50.0, "z": 60.0, "x_offset": 0.0, "y_offset": 0.0, "z_offset": 0.0}


def pairs_text(pairs):
    """Colliding pairs for messages: "link4 / tool, ..."."""
    name = lambda link: "tool" if link == TOOL_LINK else link
    return ", ".join(f"{name(a)} / {name(b)}" for a, b in pairs)


def tool_box_corners_mm(box):
    """The 8 corners (mm, flange frame) of a tool box dict (TOOL_BOX_MM keys); None: no box."""
    if not box:
        return None
    box = {**TOOL_BOX_MM, **box}
    low = np.array([-box["x_up"] + box["x_offset"], -box["y"] / 2 + box["y_offset"], box["z_offset"]])
    high = np.array([box["x_down"] + box["x_offset"], box["y"] / 2 + box["y_offset"], box["z"] + box["z_offset"]])
    return np.array(list(product(*zip(low, high))), dtype=float)


@dataclass(frozen=True)
class LinkEnvelope:
    link: str
    center: np.ndarray
    half_size: np.ndarray
    planes: np.ndarray
    vertices: np.ndarray


def boxes_overlap(center_a, rotation_a, half_a, center_b, rotation_b, half_b):
    """Separating-axis test for oriented boxes, including edge/edge axes."""
    axes = np.vstack((rotation_a.T, rotation_b.T,
                      np.cross(rotation_a.T[:, None, :], rotation_b.T[None, :, :]).reshape(-1, 3)))
    axes = axes[np.linalg.norm(axes, axis=1) > 1e-10]
    distance = np.abs(axes @ (center_b - center_a))
    extent = np.abs(axes @ rotation_a) @ half_a + np.abs(axes @ rotation_b) @ half_b
    return bool(np.all(distance <= extent + 1e-10))


class SelfCollisionChecker:
    """Check 2 mm padded convex envelopes and paths sampled at at most 1 degree."""
    margin_m = 0.002
    step_deg = 1.0

    def __init__(self, model):
        from scipy.optimize import linprog
        from scipy.spatial import ConvexHull

        self.model = model
        self._linprog = linprog
        directions = np.array([v for v in product((-1, 0, 1), repeat=3)
                               if any(v) and next(x for x in v if x) > 0], dtype=float)
        self.directions = directions / np.linalg.norm(directions, axis=1)[:, None]
        self.boxes = []
        for visual in model.visuals:
            points = visual.vertices @ visual.origin[:3, :3].T + visual.origin[:3, 3]
            low, high = points.min(axis=0), points.max(axis=0)
            # Hull planes enclose all original vertices, including unsimplified detail.
            hull = ConvexHull(points)
            self.boxes.append(LinkEnvelope(visual.link, (low + high) / 2,
                                          (high - low) / 2 + self.margin_m,
                                          hull.equations, points[hull.vertices]))
        expected = {"base_link", *(f"link{i}" for i in range(1, 7))}
        if not expected.issubset({box.link for box in self.boxes}):
            raise ValueError("Self-collision geometry is incomplete")
        if any(not np.isfinite(box.center).all() or not np.isfinite(box.half_size).all()
               for box in self.boxes):
            raise ValueError("Self-collision geometry is invalid")
        self._adjacent = {frozenset((joint.parent, joint.child)) for joint in model.joints}
        self._adjacent.add(frozenset(("link6", TOOL_LINK)))  # The tool is mounted on the flange.
        self._ConvexHull = ConvexHull
        self.tool_box_mm = None
        self.tool_shapes_mm = []
        self.tool_wrist_check = False
        self.ground_check = True  # Settings tab.
        self._geometry = (self.boxes, self._pairs(self.boxes))

    def _pairs(self, boxes, skip=()):
        skip = self._adjacent | set(skip)
        return [(a, b) for a, b in combinations(range(len(boxes)), 2)
                if boxes[a].link != boxes[b].link
                and frozenset((boxes[a].link, boxes[b].link)) not in skip]

    def set_tool_box(self, box_mm):
        """Check the tool as a box on the flange (TOOL_BOX_MM keys, mm), or None for no tool."""
        corners = tool_box_corners_mm(box_mm)
        self.set_tool_shapes([] if corners is None else [corners])
        self.tool_box_mm = dict(box_mm) if box_mm else None

    def set_tool_wrist_check(self, check):
        """Check the tool against link5 (the wrist) too (Settings tab). Off by default: link5's
        envelope reaches the flange face, so any tool mounted on the face would touch it."""
        self.tool_wrist_check = bool(check)
        box = self.tool_box_mm
        self.set_tool_shapes(self.tool_shapes_mm)
        self.tool_box_mm = box

    def set_tool_shapes(self, shapes_mm):
        """Check the tool as convex envelopes on the flange, one per point set (mm, flange
        frame; a tool's parts or its box); empty for no tool. Safe while another thread
        checks: the geometry is swapped in one assignment."""
        boxes = [box for box in self._geometry[0] if box.link != TOOL_LINK]
        shapes = [np.asarray(shape, float) / 1000.0 for shape in shapes_mm]
        skip = ()
        # link5 lies behind the flange face (flange z <= 0) and J6 turns about the flange
        # axis, so a tool on the face's pen side can never reach it; the padding would.
        # Without the wrist check, link5 is never checked against the tool.
        in_front = shapes and min(points[:, 2].min() for points in shapes) >= -FLANGE_FACE_TOLERANCE_M
        if not self.tool_wrist_check or in_front:
            skip = (frozenset(("link5", TOOL_LINK)),)
        for points in shapes:
            low, high = points.min(axis=0), points.max(axis=0)
            hull = self._ConvexHull(points)
            boxes.append(LinkEnvelope(TOOL_LINK, (low + high) / 2, (high - low) / 2 + self.margin_m,
                                      hull.equations, points[hull.vertices]))
        self.tool_box_mm = None
        self.tool_shapes_mm = [np.asarray(shape, float) for shape in shapes_mm]
        self._geometry = (boxes, self._pairs(boxes, skip))

    def ground_depths(self, joints):
        """{link: how far (m) it reaches below the ground}, for links below it."""
        poses = self.model.forward_kinematics(self._joint_dict(np.asarray(joints, dtype=float)))
        depths = {}
        for box in self._geometry[0]:
            if box.link in GROUND_FREE_LINKS:
                continue
            pose = poses[box.link]
            depth = -float((box.vertices @ pose[2, :3]).min() + pose[2, 3])
            if depth > 0:
                depths[box.link] = max(depth, depths.get(box.link, 0.0))
        return depths

    def collisions(self, joints, ground_allowed=None, ground=True):
        """Colliding pairs (link, link) at a pose, the ground as GROUND. `ground_allowed`
        (ground_depths) lets links be that deep: an arm already too low may move up. `ground`
        False leaves the ground out of this check."""
        angles = np.asarray(joints, dtype=float)
        if angles.shape != (6,) or not np.isfinite(angles).all():
            raise ValueError("Self-collision check requires six finite joint angles")
        poses = self.model.forward_kinematics(dict(zip(
            (f"joint{i}" for i in range(1, 7)), angles)))
        envelopes, pairs = self._geometry  # One snapshot: the tool box may change meanwhile.
        boxes = []
        for box in envelopes:
            pose = poses[box.link]
            rotation = pose[:3, :3]
            center = rotation @ box.center + pose[:3, 3]
            extent = np.abs(rotation) @ box.half_size
            boxes.append((center, rotation, box.half_size, center - extent, center + extent))
        collisions = set()
        for a, b in pairs:
            first, second = boxes[a], boxes[b]
            if np.any(first[4] < second[3]) or np.any(second[4] < first[3]):
                continue
            if not boxes_overlap(*first[:3], *second[:3]):
                continue
            axes = np.vstack((self.directions @ first[1].T, self.directions @ second[1].T))
            projected = []
            for index in (a, b):
                box = envelopes[index]
                pose = poses[box.link]
                vertices = box.vertices @ pose[:3, :3].T + pose[:3, 3]
                projected.append(np.einsum("vi,ai->va", vertices, axes))
            pa, pb = projected
            gap = 2 * self.margin_m
            if np.any(pa.max(axis=0) + gap < pb.min(axis=0)) or np.any(pb.max(axis=0) + gap < pa.min(axis=0)):
                continue
            normals, offsets = [], []
            for index in (a, b):
                box = envelopes[index]
                pose = poses[box.link]
                world_normals = box.planes[:, :3] @ pose[:3, :3].T
                normals.append(world_normals)
                offsets.append(-box.planes[:, 3] + world_normals @ pose[:3, 3] + self.margin_m)
            # Two convex volumes overlap iff their combined half-spaces have a
            # feasible point. Bounds are unrestricted: robot coordinates can be negative.
            result = self._linprog(np.zeros(3), A_ub=np.vstack(normals), b_ub=np.concatenate(offsets),
                                   bounds=[(None, None)] * 3, method="highs",
                                   options={"primal_feasibility_tolerance": 1e-9})
            if result.status == 0:
                collisions.add((envelopes[a].link, envelopes[b].link))
            elif result.status != 2 and self._overlap_depth(np.vstack(normals), np.concatenate(offsets)) >= -1e-9:
                collisions.add((envelopes[a].link, envelopes[b].link))
        if self.ground_check and ground:
            allowed = ground_allowed or {}
            for link, depth in self.ground_depths(angles).items():
                if depth > max(GROUND_TOLERANCE_M, allowed.get(link, 0.0) + 1e-6):
                    collisions.add((GROUND, link))
        return tuple(sorted(collisions))

    def _poses_many(self, joints):
        """{link: (N, 4, 4) pose} of many poses (degrees, (N, 6)); model.forward_kinematics for
        each row."""
        model = self.model
        names = {f"joint{i}": i - 1 for i in range(1, 7)}
        count = len(joints)
        poses = {model.root_link: np.tile(np.eye(4), (count, 1, 1))}
        todo = [model.root_link]
        while todo:
            parent = todo.pop()
            for joint in model.children.get(parent, []):
                pose = poses[parent] @ joint.origin
                if joint.joint_type in {"revolute", "continuous"} and joint.name in names:
                    axis = np.asarray(joint.axis, float)
                    norm = np.linalg.norm(axis)
                    if norm:
                        x, y, z = axis / norm
                        skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
                        angle = np.radians(joints[:, names[joint.name]])
                        turn = np.tile(np.eye(4), (count, 1, 1))
                        turn[:, :3, :3] += np.sin(angle)[:, None, None] * skew + (
                            1 - np.cos(angle))[:, None, None] * (skew @ skew)
                        pose = pose @ turn
                poses[joint.child] = pose
                todo.append(joint.child)
        return poses

    CLEAR_SLACK_M = 1e-9  # clear_many is this much stricter than collisions, against rounding.

    def clear_many(self, joints):
        """(N,) True where collisions(row) is certain to find nothing (with the ground, nothing
        allowed below it): every pair is parted by collisions' own quick tests (bounding boxes,
        box faces and edges, the fixed directions) and no link is below the ground, each with
        CLEAR_SLACK_M to spare. False rows may still be clear: check them with collisions."""
        joints = np.asarray(joints, float).reshape(-1, 6)
        clear = np.isfinite(joints).all(axis=1)
        if not len(joints):
            return clear
        poses = self._poses_many(np.where(clear[:, None], joints, 0.0))
        envelopes, pairs = self._geometry
        slack = self.CLEAR_SLACK_M
        frames = []
        for box in envelopes:
            pose = poses[box.link]
            rotation, position = pose[:, :3, :3], pose[:, :3, 3]
            center = rotation @ box.center + position
            extent = np.abs(rotation) @ box.half_size
            frames.append((rotation, position, center, extent))
        if self.ground_check:
            for box, (rotation, position, _, _) in zip(envelopes, frames):
                if box.link not in GROUND_FREE_LINKS:
                    depth = -((box.vertices @ rotation[:, 2, :].T).T.min(axis=1) + position[:, 2])
                    clear &= depth < GROUND_TOLERANCE_M - slack
        gap = 2 * self.margin_m
        for a, b in pairs:
            rows = np.flatnonzero(clear)
            if not len(rows):
                break
            ra, pa, ca, ea = (x[rows] for x in frames[a])
            rb, pb, cb, eb = (x[rows] for x in frames[b])
            apart = ((ca + ea + slack < cb - eb) | (cb + eb + slack < ca - ea)).any(axis=1)
            # Box faces and edges (boxes_overlap): apart on any axis that is not near zero.
            ta, tb = np.swapaxes(ra, 1, 2), np.swapaxes(rb, 1, 2)
            axes = np.concatenate([ta, tb, np.cross(ta[:, :, None, :], tb[:, None, :, :]).reshape(-1, 9, 3)], axis=1)
            used = np.linalg.norm(axes, axis=2) > 1e-10 * 2
            distance = np.abs(np.einsum("nki,ni->nk", axes, cb - ca))
            extent = (np.abs(axes @ ra) @ envelopes[a].half_size + np.abs(axes @ rb) @ envelopes[b].half_size)
            apart |= (used & (distance > extent + 1e-10 + slack)).any(axis=1)
            rest = ~apart
            if rest.any():
                # The fixed directions, turned with each part (collisions' third test).
                sub = np.flatnonzero(rest)
                directions = np.concatenate([self.directions @ ta[sub], self.directions @ tb[sub]], axis=1)
                low, high = [], []
                for index, rotation, position in ((a, ra[sub], pa[sub]), (b, rb[sub], pb[sub])):
                    local = directions @ rotation  # Each direction in the part's own frame.
                    projected = local @ envelopes[index].vertices.T
                    shift = np.einsum("nki,ni->nk", directions, position)
                    low.append(projected.min(axis=2) + shift)
                    high.append(projected.max(axis=2) + shift)
                apart[sub] = ((high[0] + gap + slack < low[1]) | (high[1] + gap + slack < low[0])).any(axis=1)
            clear[rows[~apart]] = False
        return clear

    def _overlap_depth(self, normals, offsets):
        """How deep (m, at most 1) a point can lie inside all the half-spaces; negative when they
        share no point. For the rare pose where the plain yes-or-no question ends without an answer
        (HiGHS status Unknown; frog drawing, 2026-12-16, envelopes 0.3-1.8 mm apart): this one
        always has a solution."""
        result = self._linprog([0.0, 0.0, 0.0, -1.0], A_ub=np.hstack((normals, np.ones((len(normals), 1)))),
                               b_ub=offsets, bounds=[(None, None)] * 3 + [(None, 1.0)], method="highs")
        if result.status != 0:
            raise ValueError("Self-collision geometry check could not be completed")
        return float(result.x[3])

    def _joint_dict(self, joints):
        return dict(zip((f"joint{i}" for i in range(1, 7)), joints))

    def linear_path(self, start, end, cancelled=lambda: False):
        """Joint samples for a straight J6-flange line with interpolated orientation.

        Rejects the move when the model cannot follow the line: a sample outside
        joint limits, an unreachable pose, a large joint jump (near a singularity)
        or a final configuration different from the requested joint target.
        """
        from scipy.spatial.transform import Rotation, Slerp
        from .. import config

        first = self.model.tcp_pose(self._joint_dict(start))
        last = self.model.tcp_pose(self._joint_dict(end))
        distance = np.linalg.norm(last[:3, 3] - first[:3, 3])
        turn = np.degrees((Rotation.from_matrix(last[:3, :3]) * Rotation.from_matrix(first[:3, :3]).inv()).magnitude())
        steps = max(1, int(np.ceil(max(distance / self.linear_step_m, turn / self.step_deg))))
        slerp = Slerp([0.0, 1.0], Rotation.from_matrix([first[:3, :3], last[:3, :3]]))
        limits = np.array([config.JOINT_LIMITS[f"J{i}"] for i in range(1, 7)], dtype=float)
        samples, q = [], start.copy()
        for index in range(1, steps + 1):
            if cancelled():
                raise MotionRejected("Move cancelled during self-collision check")
            fraction = index / steps
            position = first[:3, 3] + (last[:3, 3] - first[:3, 3]) * fraction
            solved, position_error, rotation_error = self.model.solve_flange_pose(
                q, position, slerp([fraction]).as_matrix()[0])
            where = f"linear path at {fraction:.0%}"
            if position_error > 0.0005 or rotation_error > 0.5:
                raise MotionRejected(f"Linear path not reachable in the model at {where}; no move sent")
            if np.max(np.abs(solved - q)) > self.max_linear_joint_step_deg:
                raise MotionRejected(f"Linear path passes near a singularity at {where}; no move sent")
            if np.any(solved < limits[:, 0]) or np.any(solved > limits[:, 1]):
                raise MotionRejected(f"Linear path exceeds joint limits at {where}; no move sent")
            samples.append(solved)
            q = solved
        if np.max(np.abs(q - end)) > 1.0:
            raise MotionRejected("Linear path ends in a different arm configuration than the target; no move sent")
        return samples

    linear_step_m = 0.002
    max_linear_joint_step_deg = 5.0

    def validate_path(self, current, target, cancelled=lambda: False, path="joint", ground=True):
        """Raise MotionRejected when the path collides; `ground` False leaves the ground out."""
        start, end = np.asarray(current[:6], dtype=float), np.asarray(target, dtype=float)
        if start.shape != (6,) or end.shape != (6,) or not np.isfinite([start, end]).all():
            raise MotionRejected("Self-collision check requires six finite joint angles")
        if path not in ("joint", "linear"):
            raise MotionRejected(f"Unknown path type {path!r}; no move sent")
        # Endpoints first, then the interior: a clear target alone is insufficient.
        checks = [(1.0, end), (0.0, start)]
        if path == "linear":
            samples = self.linear_path(start, end, cancelled)
            checks += [(index / len(samples), q) for index, q in enumerate(samples[:-1], 1)]
        else:
            steps = max(1, int(np.ceil(np.max(np.abs(end - start)) / self.step_deg)))
            checks += [(index / steps, start + (end - start) * (index / steps)) for index in range(1, steps)]
        ground_allowed = self.ground_depths(start) if self.ground_check and ground else None
        for fraction, joints in checks:
            if cancelled():
                raise MotionRejected("Move cancelled during self-collision check")
            # The target must be clear; on the way no link goes deeper than it is now.
            collisions = self.collisions(joints, None if fraction == 1 else ground_allowed, ground)
            if collisions:
                pairs = pairs_text(collisions)
                location = "target" if fraction == 1 else "current pose" if fraction == 0 else f"path at {fraction:.0%}"
                raise MotionRejected(f"Self-collision guard: {pairs} overlap at {location}")
