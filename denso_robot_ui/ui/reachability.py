"""Sample a fixed-height TCP workspace without changing targets or contacting RC7."""
from __future__ import annotations

from dataclasses import dataclass
import numpy as np
from PySide6.QtCore import QThread, Signal


@dataclass
class ReachSurface:
    vertices: np.ndarray
    faces: np.ndarray
    reachable: np.ndarray
    z_mm: float
    spacing_mm: float
    self_collision_checked: bool = False


class WorkspaceKinematics:
    """Vectorized FK/Jacobians for independent, joint-limited IK samples."""

    def __init__(self, model, joint_limits, tool_offset=None):
        # Tool point in the J6 flange frame (metres); zero means the flange itself.
        self.tool_offset = np.zeros(3) if tool_offset is None else np.asarray(tool_offset, dtype=float)
        parents = {joint.child: joint for joint in model.joints}
        chain = []
        link = "tool0"
        while link in parents:
            joint = parents[link]
            chain.append(joint)
            link = joint.parent
        self.chain = list(reversed(chain))
        self.names = [joint.name for joint in model.arm_joints]
        self.lower = np.radians([max(j.lower_deg, joint_limits[f"J{i}"][0])
                                 for i, j in enumerate(model.arm_joints, 1)])
        self.upper = np.radians([min(j.upper_deg, joint_limits[f"J{i}"][1])
                                 for i, j in enumerate(model.arm_joints, 1)])
        if np.any(self.lower > self.upper):
            raise ValueError("Configured joint limits do not overlap the model limits")
        # A point on every preceding rotation axis is stationary. The remaining
        # link lengths give a conservative sphere about each such joint origin.
        self.bounds = []
        pose, previous = np.eye(4), []
        for index, joint in enumerate(self.chain):
            pose = pose @ joint.origin
            center = pose[:3, 3].copy()
            if all(np.linalg.norm(np.cross(axis, center - origin)) < 1e-10
                   for origin, axis in previous):
                radius = sum(np.linalg.norm(j.origin[:3, 3]) for j in self.chain[index + 1:])
                radius += np.linalg.norm(self.tool_offset)
                self.bounds.append((center, radius))
            if joint.name in self.names:
                previous.append((center, pose[:3, :3] @ joint.axis))

    def forward(self, q):
        pose = np.broadcast_to(np.eye(4), (len(q), 4, 4)).copy()
        origins, axes = [], []
        for joint in self.chain:
            pose = pose @ joint.origin
            if joint.name not in self.names:
                continue
            axis = joint.axis / np.linalg.norm(joint.axis)
            origins.append(pose[:, :3, 3].copy())
            axes.append(pose[:, :3, :3] @ axis)
            x, y, z = axis
            skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
            angle = q[:, self.names.index(joint.name), None, None]
            rotation = (np.cos(angle) * np.eye(3) +
                        (1 - np.cos(angle)) * np.outer(axis, axis) + np.sin(angle) * skew)
            pose[:, :3, :3] = pose[:, :3, :3] @ rotation
        pose[:, :3, 3] += pose[:, :3, :3] @ self.tool_offset
        return pose, np.stack(origins, axis=1), np.stack(axes, axis=1)

    def solve(self, targets, seed, down_axis, cancelled=lambda: False):
        """Return converged samples and their joint angles (radians)."""
        q = np.clip(np.broadcast_to(seed, (len(targets), 6)).copy(), self.lower, self.upper)
        found = np.zeros(len(targets), dtype=bool)
        stalled = np.zeros(len(targets), dtype=bool)
        best = np.full(len(targets), np.inf)
        stale_steps = np.zeros(len(targets), dtype=int)
        for _ in range(100):
            if cancelled():
                return found, q
            active = np.flatnonzero(~found & ~stalled)
            if not len(active):
                break
            tcp, origins, axes = self.forward(q[active])
            error = targets[active] - tcp[:, :3, 3]
            good = np.linalg.norm(error, axis=1) < 0.001
            jacobian = np.cross(axes, tcp[:, None, :3, 3] - origins).transpose(0, 2, 1)
            if down_axis is not None:
                tool_axis = tcp[:, :3, down_axis]
                orientation_error = np.array([0., 0., -1.]) - tool_axis
                good &= np.linalg.norm(orientation_error, axis=1) < 2 * np.sin(np.radians(0.5))
                error = np.concatenate((error, 0.2 * orientation_error), axis=1)
                angular = 0.2 * np.cross(axes, tool_axis[:, None, :]).transpose(0, 2, 1)
                jacobian = np.concatenate((jacobian, angular), axis=1)
            found[active[good]] = True
            score = np.linalg.norm(error, axis=1)
            improved = score < best[active] - 1e-6
            stale_steps[active] = np.where(improved, 0, stale_steps[active] + 1)
            best[active] = np.minimum(best[active], score)
            stalled[active] = stale_steps[active] >= 10
            keep = ~good & ~stalled[active]
            active, error, jacobian = active[keep], error[keep], jacobian[keep]
            if not len(active):
                break
            transpose = jacobian.transpose(0, 2, 1)
            lhs = jacobian @ transpose + 0.0001 * np.eye(error.shape[1])
            delta = (transpose @ np.linalg.solve(lhs, error[..., None]))[..., 0]
            delta *= np.minimum(1., 0.25 / np.maximum(np.max(np.abs(delta), axis=1), 1e-12))[:, None]
            q[active] = np.clip(q[active] + delta, self.lower, self.upper)
        return found, q


def surface_from_mask(x, y, z_mm, reachable, spacing_mm, self_collision_checked=False):
    """Keep only local triangles with three reachable corners; preserve holes."""
    xx, yy = np.meshgrid(x, y)
    vertices = np.column_stack((xx.ravel(), yy.ravel(), np.full(xx.size, z_mm))) / 1000.
    indices = np.arange(xx.size).reshape(xx.shape)
    a, b = indices[:-1, :-1].ravel(), indices[:-1, 1:].ravel()
    c, d = indices[1:, :-1].ravel(), indices[1:, 1:].ravel()
    faces = np.concatenate((np.column_stack((a, b, c)), np.column_stack((b, d, c))))
    faces = faces[reachable[faces].all(axis=1)].astype(np.int32)
    return ReachSurface(vertices, faces, reachable, z_mm, spacing_mm, self_collision_checked)


def calculate_surface(model, joint_limits, z_mm, start_deg, down_axis,
                      bounds=((-650., 650.), (-650., 650.)), spacing_mm=10.,
                      cancelled=lambda: False, progress=lambda value: None,
                      check_self_collision=False, collision_checker=None, tool_offset=None):
    """Multi-start IK, optionally filtering endpoint poses through the collision guard.

    A point is retained if any attempted IK configuration passes. This does not
    certify a path from the current pose or between neighbouring surface points.
    With ``tool_offset`` (metres, J6 flange frame) the surface is for the tool point.
    """
    if check_self_collision and collision_checker is None:
        raise ValueError("Self-collision guard unavailable; reachable area was not calculated")
    kinematics = WorkspaceKinematics(model, joint_limits, tool_offset)
    x, y = [np.linspace(lo, hi, int(np.ceil((hi - lo) / spacing_mm)) + 1) for lo, hi in bounds]
    xx, yy = np.meshgrid(x, y)
    targets = np.column_stack((xx.ravel(), yy.ravel(), np.full(xx.size, z_mm))) / 1000.
    reachable = np.zeros(len(targets), dtype=bool)
    candidates = np.ones(len(targets), dtype=bool)
    for center, radius in kinematics.bounds:
        candidates &= np.linalg.norm(targets - center, axis=1) <= radius + 0.001
    candidates = np.flatnonzero(candidates)
    start = np.radians([start_deg[name] for name in kinematics.names])
    # Different shoulder/elbow/wrist starts reduce false negatives from local IK minima.
    seeds = [start] + [np.radians([0., shoulder, elbow, 0., wrist, 0.])
                       for shoulder, elbow, wrist in ((-60, 50, 90), (0, 110, -90),
                                                     (60, 50, -90), (-60, 110, 90))]
    for begin in range(0, len(candidates), 512):
        batch = candidates[begin:begin + 512]
        for index, seed in enumerate(seeds):
            if cancelled():
                return None
            pending = batch[~reachable[batch]]
            if not len(pending):
                break
            guesses = np.broadcast_to(seed, (len(pending), 6)).copy()
            if index:
                guesses[:, 0] = np.arctan2(targets[pending, 1], targets[pending, 0])
                if index == 4:
                    # Also try reaching behind the shoulder, covering the J1 limit gap.
                    guesses[:, 0] = (guesses[:, 0] + 2 * np.pi) % (2 * np.pi) - np.pi
                    guesses[:, 1] *= -1
            good, solutions = kinematics.solve(targets[pending], guesses, down_axis, cancelled)
            if check_self_collision:
                valid = np.flatnonzero(good)
                for number, candidate in enumerate(valid, 1):
                    if cancelled():
                        return None
                    if collision_checker.collisions(np.degrees(solutions[candidate])):
                        good[candidate] = False
                    if number % 32 == 0:
                        completed = begin + len(batch) * (index + number / len(valid)) / len(seeds)
                        progress(round(100 * completed / len(candidates)))
                # Rejected configurations remain pending for the next IK seed.
            reachable[pending[good]] = True
            if check_self_collision:
                completed = begin + len(batch) * (index + 1) / len(seeds)
                progress(round(100 * completed / len(candidates)))
        progress(round(100 * min(begin + 512, len(candidates)) / len(candidates)))
    if cancelled():
        return None
    progress(100)
    return surface_from_mask(x, y, z_mm, reachable, spacing_mm, check_self_collision)


class ReachabilityWorker(QThread):
    progress = Signal(int)
    result = Signal(object)
    failed = Signal(str)

    def __init__(self, model, joint_limits, z_mm, start_deg, down_axis, bounds, parent=None,
                 *, check_self_collision=False, collision_checker=None, tool_offset=None):
        super().__init__(parent)
        self.arguments = (model, joint_limits, z_mm, dict(start_deg), down_axis, bounds)
        self.check_self_collision = check_self_collision
        self.collision_checker = collision_checker
        self.tool_offset = None if tool_offset is None else tuple(tool_offset)

    def run(self):
        try:
            surface = calculate_surface(*self.arguments, cancelled=self.isInterruptionRequested,
                                        progress=self.progress.emit,
                                        check_self_collision=self.check_self_collision,
                                        collision_checker=self.collision_checker,
                                        tool_offset=self.tool_offset)
            if surface is not None and not self.isInterruptionRequested():
                self.result.emit(surface)
        except Exception as exc:
            self.failed.emit(str(exc))
