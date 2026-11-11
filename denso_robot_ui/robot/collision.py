"""Conservative model-based self-collision checks, independent of robot I/O.

The supplied URDF's collision mesh files are absent. Convex envelopes are built
from the full visual meshes instead; they can reject clear poses near concave
surfaces. Adjacent links share joints and are excluded. Tooling, surroundings
and the controller's actual PTP trajectory are not modelled.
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

    def validate_path(self, current, target, cancelled=lambda: False):
        start, end = np.asarray(current[:6], dtype=float), np.asarray(target, dtype=float)
        if start.shape != (6,) or end.shape != (6,) or not np.isfinite([start, end]).all():
            raise MotionRejected("Self-collision check requires six finite joint angles")
        steps = max(1, int(np.ceil(np.max(np.abs(end - start)) / self.step_deg)))
        # Endpoints first, then the interior: a clear target alone is insufficient.
        fractions = [1.0, 0.0, *(index / steps for index in range(1, steps))]
        for fraction in fractions:
            if cancelled():
                raise MotionRejected("Move cancelled during self-collision check")
            collisions = self.collisions(start + (end - start) * fraction)
            if collisions:
                pairs = ", ".join(f"{a} / {b}" for a, b in collisions)
                location = "target" if fraction == 1 else "current pose" if fraction == 0 else f"path at {fraction:.0%}"
                raise MotionRejected(f"Self-collision guard: {pairs} overlap at {location}")
