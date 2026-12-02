from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import trimesh


def _vec(text: str | None, default=(0.0, 0.0, 0.0)) -> np.ndarray:
    if not text:
        return np.asarray(default, dtype=float)
    return np.asarray([float(x) for x in text.split()], dtype=float)


def rpy_matrix(rpy: np.ndarray) -> np.ndarray:
    """URDF fixed-axis roll/pitch/yaw transform: Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=float)
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=float)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=float)
    return rz @ ry @ rx


def axis_angle_matrix(axis: np.ndarray, angle: float) -> np.ndarray:
    axis = np.asarray(axis, dtype=float)
    norm = np.linalg.norm(axis)
    if norm == 0:
        return np.eye(3)
    x, y, z = axis / norm
    c, s = math.cos(angle), math.sin(angle)
    C = 1.0 - c
    return np.array(
        [
            [x * x * C + c, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, y * y * C + c, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, z * z * C + c],
        ],
        dtype=float,
    )


def transform(xyz=(0.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0), rot: np.ndarray | None = None) -> np.ndarray:
    t = np.eye(4, dtype=float)
    t[:3, :3] = rpy_matrix(np.asarray(rpy, dtype=float)) if rot is None else rot
    t[:3, 3] = np.asarray(xyz, dtype=float)
    return t


def transformed_points(points: np.ndarray, t: np.ndarray) -> np.ndarray:
    return points @ t[:3, :3].T + t[:3, 3]


def tool_pose(flange: np.ndarray, tool_offset=None) -> np.ndarray:
    """Translate a flange pose by a tool offset (metres) given in the flange frame."""
    if tool_offset is None:
        return flange
    pose = np.array(flange, dtype=float, copy=True)
    pose[:3, 3] = flange[:3, 3] + flange[:3, :3] @ np.asarray(tool_offset, dtype=float)
    return pose


def rotation_to_rpy_deg(r: np.ndarray) -> tuple[float, float, float]:
    # Same convention as rpy_matrix: R = Rz(yaw) Ry(pitch) Rx(roll)
    sy = math.hypot(r[0, 0], r[1, 0])
    singular = sy < 1e-9
    if not singular:
        roll = math.atan2(r[2, 1], r[2, 2])
        pitch = math.atan2(-r[2, 0], sy)
        yaw = math.atan2(r[1, 0], r[0, 0])
    else:
        roll = math.atan2(-r[1, 2], r[1, 1])
        pitch = math.atan2(-r[2, 0], sy)
        yaw = 0.0
    return tuple(math.degrees(v) for v in (roll, pitch, yaw))


@dataclass
class Visual:
    link: str
    vertices: np.ndarray
    faces: np.ndarray
    origin: np.ndarray


@dataclass
class Joint:
    name: str
    joint_type: str
    parent: str
    child: str
    origin: np.ndarray
    axis: np.ndarray
    lower: float | None
    upper: float | None

    @property
    def lower_deg(self) -> float:
        return math.degrees(self.lower) if self.lower is not None else -360.0

    @property
    def upper_deg(self) -> float:
        return math.degrees(self.upper) if self.upper is not None else 360.0


@dataclass
class IKSolution:
    joint_deg: dict[str, float]
    position_error: float
    orientation_error_deg: float
    iterations: int
    converged: bool


def _load_trimesh(path: Path) -> trimesh.Trimesh:
    loaded = trimesh.load(path, process=False)
    if isinstance(loaded, trimesh.Trimesh):
        return loaded
    if isinstance(loaded, trimesh.Scene):
        parts: list[trimesh.Trimesh] = []
        for node_name in loaded.graph.nodes_geometry:
            node_transform, geometry_name = loaded.graph[node_name]
            part = loaded.geometry[geometry_name].copy()
            part.apply_transform(node_transform)
            parts.append(part)
        if not parts:
            raise ValueError(f"No geometry found in {path}")
        return trimesh.util.concatenate(parts)
    raise TypeError(f"Unsupported mesh type for {path}: {type(loaded)!r}")


def _compact_mesh_arrays(vertices: np.ndarray, faces: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    if len(faces) == 0:
        return vertices[:0].copy(), faces.astype(np.int32, copy=True)
    used_vertices, inverse = np.unique(faces.reshape(-1), return_inverse=True)
    compact_faces = inverse.reshape((-1, 3)).astype(np.int32, copy=False)
    return vertices[used_vertices].copy(), compact_faces


def _clean_mesh_arrays(vertices: np.ndarray, faces: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Remove faces that would produce invalid normals in PyQtGraph."""
    if len(vertices) == 0 or len(faces) == 0:
        return vertices, faces

    keep = np.all((faces >= 0) & (faces < len(vertices)), axis=1)
    candidate_faces = faces[keep]
    if len(candidate_faces) == 0:
        return vertices, faces[:0]

    triangles = vertices[candidate_faces]
    finite_triangles = np.isfinite(triangles).all(axis=(1, 2))
    distinct_indices = (
        (candidate_faces[:, 0] != candidate_faces[:, 1])
        & (candidate_faces[:, 1] != candidate_faces[:, 2])
        & (candidate_faces[:, 0] != candidate_faces[:, 2])
    )
    normal_lengths = np.linalg.norm(
        np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]),
        axis=1,
    )
    valid_candidates = finite_triangles & distinct_indices & (normal_lengths > 1e-12)
    keep[keep] = valid_candidates
    return _compact_mesh_arrays(vertices, faces[keep])


def _face_sample_mesh_arrays(vertices: np.ndarray, faces: np.ndarray, target_faces: int) -> tuple[np.ndarray, np.ndarray]:
    if len(faces) <= target_faces:
        return vertices, faces
    indices = np.linspace(0, len(faces) - 1, target_faces, dtype=np.int64)
    indices = np.unique(indices)
    return _clean_mesh_arrays(vertices, faces[indices])


def _cluster_mesh_arrays(vertices: np.ndarray, faces: np.ndarray, cells: int) -> tuple[np.ndarray, np.ndarray]:
    if len(vertices) == 0 or len(faces) == 0:
        return vertices, faces

    mins = vertices.min(axis=0)
    extents = vertices.max(axis=0) - mins
    max_extent = float(extents.max())
    if max_extent <= 0:
        return vertices, faces

    cell_size = max_extent / max(1, cells)
    grid = np.floor((vertices - mins) / cell_size).astype(np.int64)
    _, inverse = np.unique(grid, axis=0, return_inverse=True)

    counts = np.bincount(inverse).astype(float)
    clustered_vertices = np.zeros((len(counts), 3), dtype=float)
    np.add.at(clustered_vertices, inverse, vertices)
    clustered_vertices /= counts[:, None]

    clustered_faces = inverse[faces].astype(np.int32, copy=False)
    return _clean_mesh_arrays(clustered_vertices, clustered_faces)


def _quadric_simplify_mesh_arrays(
    vertices: np.ndarray,
    faces: np.ndarray,
    target_faces: int,
) -> tuple[np.ndarray, np.ndarray] | None:
    try:
        mesh = trimesh.Trimesh(vertices=vertices, faces=faces, process=False)
        simplified = mesh.simplify_quadric_decimation(face_count=target_faces)
    except Exception:
        return None

    if simplified is None or len(simplified.faces) == 0:
        return None
    simplified_vertices = np.asarray(simplified.vertices, dtype=float).copy()
    simplified_faces = np.asarray(simplified.faces, dtype=np.int32).copy()
    simplified_vertices, simplified_faces = _clean_mesh_arrays(simplified_vertices, simplified_faces)
    if len(simplified_faces) >= len(faces):
        return None
    return simplified_vertices, simplified_faces


def _simplify_mesh_arrays(vertices: np.ndarray, faces: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    target_faces = max(192, int(len(faces) * 0.35))
    if len(faces) <= target_faces:
        return vertices.copy(), faces.copy()

    quadric_result = _quadric_simplify_mesh_arrays(vertices, faces, target_faces)
    if quadric_result is not None:
        return quadric_result

    best_under: tuple[np.ndarray, np.ndarray] | None = None
    best_over: tuple[np.ndarray, np.ndarray] | None = None
    low, high = 2, 96
    for _ in range(9):
        if low > high:
            break
        cells = (low + high) // 2
        clustered = _cluster_mesh_arrays(vertices, faces, cells)
        clustered_faces = len(clustered[1])
        if clustered_faces <= target_faces:
            if best_under is None or clustered_faces > len(best_under[1]):
                best_under = clustered
            low = cells + 1
        else:
            if best_over is None or clustered_faces < len(best_over[1]):
                best_over = clustered
            high = cells - 1

    if best_under is not None and len(best_under[1]) >= max(64, target_faces // 3):
        return best_under
    if best_over is not None:
        return _face_sample_mesh_arrays(best_over[0], best_over[1], target_faces)
    return _face_sample_mesh_arrays(vertices, faces, target_faces)


def _simplify_visual(visual: Visual) -> Visual:
    vertices, faces = _simplify_mesh_arrays(visual.vertices, visual.faces)
    return Visual(visual.link, vertices, faces, visual.origin.copy())


class VP6242Model:
    def __init__(self, urdf_path: str | Path):
        self.urdf_path = Path(urdf_path).resolve()
        self.package_root = self.urdf_path.parent
        self.links: set[str] = set()
        self.joints: list[Joint] = []
        self.joint_by_name: dict[str, Joint] = {}
        self.visuals: list[Visual] = []
        self.simplified_visuals: list[Visual] = []
        self._parse()
        self.simplified_visuals = [_simplify_visual(visual) for visual in self.visuals]

        child_links = {j.child for j in self.joints}
        roots = sorted(self.links - child_links)
        self.root_link = roots[0] if roots else "world"
        self.children: dict[str, list[Joint]] = {}
        for joint in self.joints:
            self.children.setdefault(joint.parent, []).append(joint)

    def _resolve_mesh(self, filename: str) -> Path:
        prefix = "package://vp6242_description/"
        if filename.startswith(prefix):
            return self.package_root / filename[len(prefix):]
        if filename.startswith("file://"):
            return Path(filename[7:])
        return (self.package_root / filename).resolve()

    def _parse_origin(self, element: ET.Element | None) -> np.ndarray:
        if element is None:
            return np.eye(4)
        xyz = _vec(element.attrib.get("xyz"))
        rpy = _vec(element.attrib.get("rpy"))
        return transform(xyz=xyz, rpy=rpy)

    def _parse(self) -> None:
        root = ET.parse(self.urdf_path).getroot()
        for link_elem in root.findall("link"):
            link_name = link_elem.attrib["name"]
            self.links.add(link_name)
            for visual_elem in link_elem.findall("visual"):
                origin = self._parse_origin(visual_elem.find("origin"))
                geometry = visual_elem.find("geometry")
                if geometry is None:
                    continue

                mesh_elem = geometry.find("mesh")
                cylinder_elem = geometry.find("cylinder")

                if mesh_elem is not None:
                    mesh_path = self._resolve_mesh(mesh_elem.attrib["filename"])
                    mesh = _load_trimesh(mesh_path)
                    vertices = np.asarray(mesh.vertices, dtype=float).copy()
                    scale = _vec(mesh_elem.attrib.get("scale"), default=(1.0, 1.0, 1.0))
                    vertices *= scale
                    faces = np.asarray(mesh.faces, dtype=np.int32).copy()
                    vertices, faces = _clean_mesh_arrays(vertices, faces)
                    self.visuals.append(Visual(link_name, vertices, faces, origin))
                elif cylinder_elem is not None:
                    radius = float(cylinder_elem.attrib["radius"])
                    length = float(cylinder_elem.attrib["length"])
                    mesh = trimesh.creation.cylinder(radius=radius, height=length, sections=32)
                    vertices, faces = _clean_mesh_arrays(
                        np.asarray(mesh.vertices, dtype=float).copy(),
                        np.asarray(mesh.faces, dtype=np.int32).copy(),
                    )
                    self.visuals.append(
                        Visual(
                            link_name,
                            vertices,
                            faces,
                            origin,
                        )
                    )

        for joint_elem in root.findall("joint"):
            parent_elem = joint_elem.find("parent")
            child_elem = joint_elem.find("child")
            if parent_elem is None or child_elem is None:
                continue
            axis_elem = joint_elem.find("axis")
            limit_elem = joint_elem.find("limit")
            joint = Joint(
                name=joint_elem.attrib["name"],
                joint_type=joint_elem.attrib.get("type", "fixed"),
                parent=parent_elem.attrib["link"],
                child=child_elem.attrib["link"],
                origin=self._parse_origin(joint_elem.find("origin")),
                axis=_vec(axis_elem.attrib.get("xyz") if axis_elem is not None else None, default=(1.0, 0.0, 0.0)),
                lower=float(limit_elem.attrib["lower"]) if limit_elem is not None and "lower" in limit_elem.attrib else None,
                upper=float(limit_elem.attrib["upper"]) if limit_elem is not None and "upper" in limit_elem.attrib else None,
            )
            self.joints.append(joint)
            self.joint_by_name[joint.name] = joint

    @property
    def arm_joints(self) -> list[Joint]:
        return [self.joint_by_name[f"joint{i}"] for i in range(1, 7)]

    def _arm_angle_array(self, joint_deg: dict[str, float]) -> np.ndarray:
        values = [float(joint_deg.get(joint.name, 0.0)) for joint in self.arm_joints]
        return self._clamp_arm_angle_array(np.asarray(values, dtype=float))

    def _arm_angle_dict(self, values: np.ndarray) -> dict[str, float]:
        return {joint.name: float(value) for joint, value in zip(self.arm_joints, values)}

    def _clamp_arm_angle_array(self, values: np.ndarray) -> np.ndarray:
        lower = np.asarray([joint.lower_deg for joint in self.arm_joints], dtype=float)
        upper = np.asarray([joint.upper_deg for joint in self.arm_joints], dtype=float)
        return np.clip(values, lower, upper)

    def forward_kinematics(self, joint_deg: dict[str, float]) -> dict[str, np.ndarray]:
        poses: dict[str, np.ndarray] = {self.root_link: np.eye(4)}

        def walk(parent: str) -> None:
            for joint in self.children.get(parent, []):
                parent_pose = poses[parent]
                pose = parent_pose @ joint.origin
                if joint.joint_type in {"revolute", "continuous"}:
                    q = math.radians(float(joint_deg.get(joint.name, 0.0)))
                    pose = pose @ transform(rot=axis_angle_matrix(joint.axis, q))
                poses[joint.child] = pose
                walk(joint.child)

        walk(self.root_link)
        return poses

    def joint_frame_poses(self, joint_deg: dict[str, float]) -> dict[str, np.ndarray]:
        link_poses = self.forward_kinematics(joint_deg)
        out: dict[str, np.ndarray] = {}
        for joint in self.arm_joints:
            # Joint frame before applying its own rotation; origin is relative to parent link.
            out[joint.name] = link_poses[joint.parent] @ joint.origin
        return out

    def tcp_pose(self, joint_deg: dict[str, float], tool_offset=None) -> np.ndarray:
        """J6 flange (tool0) pose, optionally moved by a tool offset in metres.

        The offset is expressed in the flange frame and only translates the
        point; the tool frame keeps the flange orientation.
        """
        poses = self.forward_kinematics(joint_deg)
        return tool_pose(poses.get("tool0", poses.get("link6", np.eye(4))), tool_offset)

    def solve_flange_pose(self, seed_deg, position, rotation, iterations=25):
        """Full-pose damped least-squares IK for the J6 flange.

        seed_deg: six joint values (degrees); position in metres; rotation 3x3.
        Returns (joint values, position error in m, orientation error in degrees).
        """
        names = [f"joint{i}" for i in range(1, 7)]
        q = np.asarray(seed_deg, dtype=float)[:6].copy()

        def residual(values):
            pose = self.tcp_pose(dict(zip(names, values)))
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
            q += jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + 1e-6 * np.eye(6), error)
        error = residual(q)
        return q, float(np.linalg.norm(error[:3])), float(np.degrees(np.linalg.norm(error[3:])))

    def solve_tcp_ik(
        self,
        target_xyz: np.ndarray,
        start_deg: dict[str, float],
        keep_z_down: bool = False,
        down_axis: int | None = None,
        max_iterations: int = 80,
        tool_offset=None,
        down_vector=None,
    ) -> IKSolution:
        """`down_axis` (tool X/Y/Z = 0/1/2) points along `down_vector` (default world -Z)."""
        target_xyz = np.asarray(target_xyz, dtype=float)
        q = self._arm_angle_array(start_deg)
        target_down = np.asarray((0.0, 0.0, -1.0) if down_vector is None else down_vector, dtype=float)
        target_down = target_down / np.linalg.norm(target_down)
        orientation_axis = 2 if down_axis is None and keep_z_down else down_axis
        orientation_weight = 0.20
        step_deg = 0.05
        damping = 0.002

        def residual(values: np.ndarray) -> np.ndarray:
            tcp = self.tcp_pose(self._arm_angle_dict(values), tool_offset)
            position_error = target_xyz - tcp[:3, 3]
            if orientation_axis is None:
                return position_error

            tool_axis = tcp[:3, orientation_axis]
            axis_norm = np.linalg.norm(tool_axis)
            if axis_norm > 0:
                tool_axis = tool_axis / axis_norm
            orientation_error = (target_down - tool_axis) * orientation_weight
            return np.concatenate((position_error, orientation_error))

        def score(values: np.ndarray) -> float:
            return float(np.linalg.norm(residual(values)))

        converged = False
        iterations = 0
        for iterations in range(1, max_iterations + 1):
            base_residual = residual(q)
            position_error = float(np.linalg.norm(base_residual[:3]))
            orientation_error = float(np.linalg.norm(base_residual[3:]) / orientation_weight) if orientation_axis is not None else 0.0
            if position_error < 0.001 and (orientation_axis is None or orientation_error < math.sin(math.radians(1.0))):
                converged = True
                break

            jacobian = np.zeros((len(base_residual), len(q)), dtype=float)
            for column in range(len(q)):
                stepped = q.copy()
                stepped[column] = np.clip(
                    stepped[column] + step_deg,
                    self.arm_joints[column].lower_deg,
                    self.arm_joints[column].upper_deg,
                )
                actual_step = stepped[column] - q[column]
                if abs(actual_step) < 1e-9:
                    stepped[column] = np.clip(
                        q[column] - step_deg,
                        self.arm_joints[column].lower_deg,
                        self.arm_joints[column].upper_deg,
                    )
                    actual_step = stepped[column] - q[column]
                if abs(actual_step) < 1e-9:
                    continue
                jacobian[:, column] = (residual(stepped) - base_residual) / actual_step

            try:
                lhs = jacobian @ jacobian.T + (damping**2) * np.eye(len(base_residual))
                delta = -jacobian.T @ np.linalg.solve(lhs, base_residual)
            except np.linalg.LinAlgError:
                break

            max_step = float(np.max(np.abs(delta)))
            if max_step > 8.0:
                delta *= 8.0 / max_step

            base_score = score(q)
            best_q = q
            best_score = base_score
            for alpha in (1.0, 0.5, 0.25, 0.1):
                candidate = self._clamp_arm_angle_array(q + delta * alpha)
                candidate_score = score(candidate)
                if candidate_score < best_score:
                    best_q = candidate
                    best_score = candidate_score

            if best_score >= base_score - 1e-9:
                break
            q = best_q

        tcp = self.tcp_pose(self._arm_angle_dict(q), tool_offset)
        position_error = float(np.linalg.norm(target_xyz - tcp[:3, 3]))
        z_axis = tcp[:3, 2]
        z_norm = np.linalg.norm(z_axis)
        orientation_error_deg = 0.0
        if orientation_axis is not None and z_norm > 0:
            tool_axis = tcp[:3, orientation_axis]
            dot = float(np.clip(np.dot(tool_axis / np.linalg.norm(tool_axis), target_down), -1.0, 1.0))
            orientation_error_deg = math.degrees(math.acos(dot))

        if position_error < 0.001 and (orientation_axis is None or orientation_error_deg < 1.0):
            converged = True

        return IKSolution(
            joint_deg=self._arm_angle_dict(q),
            position_error=position_error,
            orientation_error_deg=orientation_error_deg,
            iterations=iterations,
            converged=converged,
        )
