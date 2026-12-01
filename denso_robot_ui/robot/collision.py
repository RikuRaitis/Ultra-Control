"""Conservative model-based self-collision checks, independent of robot I/O.

The supplied URDF's collision mesh files are absent. Convex envelopes are built
from the full visual meshes instead; they can reject clear poses near concave
surfaces. Adjacent links share joints and are excluded. Tooling, surroundings
and the controller's actual trajectory are not modelled: joint moves are sampled
as joint interpolation, linear moves as a straight J6-flange line.
"""
from dataclasses import dataclass
from itertools import combinations, product

import numpy as np

from .motion import MotionRejected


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
        adjacent = {frozenset((joint.parent, joint.child)) for joint in model.joints}
        self.pairs = [(a, b) for a, b in combinations(range(len(self.boxes)), 2)
                      if self.boxes[a].link != self.boxes[b].link
                      and frozenset((self.boxes[a].link, self.boxes[b].link)) not in adjacent]

    def collisions(self, joints):
        angles = np.asarray(joints, dtype=float)
        if angles.shape != (6,) or not np.isfinite(angles).all():
            raise ValueError("Self-collision check requires six finite joint angles")
        poses = self.model.forward_kinematics(dict(zip(
            (f"joint{i}" for i in range(1, 7)), angles)))
        boxes = []
        for box in self.boxes:
            pose = poses[box.link]
            rotation = pose[:3, :3]
            center = rotation @ box.center + pose[:3, 3]
            extent = np.abs(rotation) @ box.half_size
            boxes.append((center, rotation, box.half_size, center - extent, center + extent))
        collisions = set()
        for a, b in self.pairs:
            first, second = boxes[a], boxes[b]
            if np.any(first[4] < second[3]) or np.any(second[4] < first[3]):
                continue
            if not boxes_overlap(*first[:3], *second[:3]):
                continue
            axes = np.vstack((self.directions @ first[1].T, self.directions @ second[1].T))
            projected = []
            for index in (a, b):
                box = self.boxes[index]
                pose = poses[box.link]
                vertices = box.vertices @ pose[:3, :3].T + pose[:3, 3]
                projected.append(np.einsum("vi,ai->va", vertices, axes))
            pa, pb = projected
            gap = 2 * self.margin_m
            if np.any(pa.max(axis=0) + gap < pb.min(axis=0)) or np.any(pb.max(axis=0) + gap < pa.min(axis=0)):
                continue
            normals, offsets = [], []
            for index in (a, b):
                box = self.boxes[index]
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
                collisions.add((self.boxes[a].link, self.boxes[b].link))
            elif result.status != 2:
                raise ValueError("Self-collision geometry check could not be completed")
        return tuple(sorted(collisions))

    def _joint_dict(self, joints):
        return dict(zip((f"joint{i}" for i in range(1, 7)), joints))

    def _solve_pose(self, seed, position, rotation, iterations=25):
        """Full-pose damped least-squares IK (degrees) for the J6 flange."""
        q = np.asarray(seed, dtype=float).copy()

        def residual(values):
            pose = self.model.tcp_pose(self._joint_dict(values))
            error = rotation @ pose[:3, :3].T
            angle = np.arccos(np.clip((np.trace(error) - 1) / 2, -1, 1))
            axis = np.array([error[2, 1] - error[1, 2], error[0, 2] - error[2, 0], error[1, 0] - error[0, 1]])
            rotvec = axis * (angle / (2 * np.sin(angle))) if angle > 1e-9 else axis / 2
            return np.concatenate((position - pose[:3, 3], rotvec))

        for _ in range(iterations):
            error = residual(q)
            if np.linalg.norm(error[:3]) < 1e-5 and np.linalg.norm(error[3:]) < 1e-4:
                break
            jacobian = np.empty((6, 6))
            for column in range(6):
                stepped = q.copy()
                stepped[column] += 1e-3
                jacobian[:, column] = (residual(stepped) - error) / -1e-3
            delta = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + 1e-6 * np.eye(6), error)
            q += delta
        error = residual(q)
        return q, float(np.linalg.norm(error[:3])), float(np.degrees(np.linalg.norm(error[3:])))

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
            solved, position_error, rotation_error = self._solve_pose(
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

    def validate_path(self, current, target, cancelled=lambda: False, path="joint"):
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
        for fraction, joints in checks:
            if cancelled():
                raise MotionRejected("Move cancelled during self-collision check")
            collisions = self.collisions(joints)
            if collisions:
                pairs = ", ".join(f"{a} / {b}" for a, b in collisions)
                location = "target" if fraction == 1 else "current pose" if fraction == 0 else f"path at {fraction:.0%}"
                raise MotionRejected(f"Self-collision guard: {pairs} overlap at {location}")
