from __future__ import annotations

from dataclasses import dataclass
from functools import partial
import hashlib
import math
import os
from pathlib import Path
import tempfile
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


def tool_pose(flange: np.ndarray, tool_offset=None) -> np.ndarray:
    """Translate a flange pose by a tool offset (metres) given in the flange frame."""
    if tool_offset is None:
        return flange
    pose = np.array(flange, dtype=float, copy=True)
    pose[:3, 3] = flange[:3, 3] + flange[:3, :3] @ np.asarray(tool_offset, dtype=float)
    return pose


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
    # One int64 key per cell (row-major, so the order equals np.unique(axis=0)): much faster than row uniqueness.
    key = (grid[:, 0] * (grid[:, 1].max() + 1) + grid[:, 1]) * (grid[:, 2].max() + 1) + grid[:, 2]
    _, inverse = np.unique(key, return_inverse=True)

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


# The full and the simplified meshes depend only on the URDF, its mesh files and the code here;
# bump the version when _visual_mesh or _simplify_mesh_arrays changes. They are kept in this process (by digest)
# and in an .npz per digest in a git-ignored folder, so a start after the first one neither parses nor simplifies them (~1-4 s).
SIMPLIFY_VERSION = 2
MESH_CACHE_DIR = Path(__file__).resolve().parents[2] / ".cache" / "robot_mesh"
_MESHES: dict[str, list[tuple[np.ndarray, np.ndarray]]] = {}


def _simplification_digest(urdf_path: Path, mesh_files: list[Path]) -> str:
    digest = hashlib.sha256(f"{SIMPLIFY_VERSION}|{trimesh.__version__}|{np.__version__}".encode())
    for path in [urdf_path, *mesh_files]:
        digest.update(path.read_bytes())
    return digest.hexdigest()


def _load_cached_meshes(path: Path, count: int) -> list[tuple[np.ndarray, np.ndarray]] | None:
    """The cached (vertices, faces) per visual, or None when missing or invalid."""
    try:
        with open(path, "rb") as file, np.load(file, allow_pickle=False) as data:
            if int(data["count"]) != count:
                return None
            meshes = []
            for index in range(count):
                vertices, faces = data[f"v{index}"], data[f"f{index}"]
                if (vertices.dtype != np.float64 or faces.dtype != np.int32 or vertices.ndim != 2
                        or vertices.shape[1] != 3 or faces.ndim != 2 or faces.shape[1] != 3
                        or (len(faces) and (faces.min() < 0 or faces.max() >= len(vertices)))):
                    return None
                meshes.append((vertices, faces))
            return meshes
    except Exception:  # Missing, truncated or corrupt: rebuild.
        return None


def _store_cached_meshes(path: Path, meshes: list[tuple[np.ndarray, np.ndarray]]) -> None:
    arrays = {"count": np.array(len(meshes))}
    for index, (vertices, faces) in enumerate(meshes):
        arrays[f"v{index}"], arrays[f"f{index}"] = vertices, faces
    handle, temporary = tempfile.mkstemp(dir=path.parent, suffix=".tmp")
    try:
        with os.fdopen(handle, "wb") as file:
            np.savez(file, **arrays)
        os.replace(temporary, path)
    except BaseException:
        try:
            os.unlink(temporary)
        except OSError:
            pass
        raise


def _robot_meshes(sources: list, digest: str, cache_dir: Path | None):
    """(full meshes, simplified meshes), one (vertices, faces) per entry of `sources` (functions
    that build the full mesh; called only when there is no cache)."""
    count = len(sources)
    meshes = _MESHES.get(digest)
    if meshes is None:
        path = None if cache_dir is None else Path(cache_dir) / f"{digest}.npz"
        meshes = None if path is None else _load_cached_meshes(path, 2 * count)
        if meshes is None:
            full = [build() for build in sources]
            meshes = full + [_simplify_mesh_arrays(vertices, faces) for vertices, faces in full]
            if path is not None:
                try:
                    path.parent.mkdir(parents=True, exist_ok=True)
                    _store_cached_meshes(path, meshes)
                except Exception:  # A cache that cannot be written only costs the next start its rebuild.
                    pass
        _MESHES.clear()  # One URDF is in use at a time.
        _MESHES[digest] = meshes
    copies = [(vertices.copy(), faces.copy()) for vertices, faces in meshes]
    return copies[:count], copies[count:]


def _mesh_from_file(path: Path, scale: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    mesh = _load_trimesh(path)
    return _clean_mesh_arrays(np.asarray(mesh.vertices, dtype=float) * scale, np.asarray(mesh.faces, dtype=np.int32).copy())


def _cylinder_mesh(radius: float, length: float) -> tuple[np.ndarray, np.ndarray]:
    mesh = trimesh.creation.cylinder(radius=radius, height=length, sections=32)
    return _clean_mesh_arrays(np.asarray(mesh.vertices, dtype=float).copy(), np.asarray(mesh.faces, dtype=np.int32).copy())


class ArmKinematics:
    """Lean forward kinematics of the arm chain (base to tool0) for a batch of joint vectors.

    Fixed joints are folded into the next revolute joint's constant transform, and the
    flange transform into the last one. Each joint's 4x4 transform is then linear in
    (cos q, sin q, 1), so one product with a precomputed table gives all of them and the
    chain is a short tree of 4x4 products.
    """

    def __init__(self, chain: list[Joint], joint_names: list[str]):
        indices, tables = [], []
        pending = np.eye(4)
        for joint in chain:
            pending = pending @ joint.origin
            if joint.name not in joint_names:
                continue
            axis = joint.axis / np.linalg.norm(joint.axis)
            x, y, z = axis
            skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]], dtype=float)
            outer = np.outer(axis, axis)
            # Rotation about the axis: cos q * (I - outer) + outer + sin q * skew.
            table = []
            for rotation, corner in ((np.eye(3) - outer, 0.0), (skew, 0.0), (outer, 1.0)):
                part = np.zeros((4, 4))
                part[:3, :3] = rotation
                part[3, 3] = corner
                table.append(pending @ part)
            tables.append(table)
            indices.append(joint_names.index(joint.name))
            pending = np.eye(4)
        self.indices = np.asarray(indices)
        self.identity_order = bool(np.array_equal(self.indices, np.arange(len(indices))))
        self.tail = pending  # Fixed transform from the last joint to the flange.
        table = np.asarray(tables)  # (J, 3, 4, 4): coefficients of cos, sin and 1.
        table[-1] = table[-1] @ self.tail
        self.table = table.reshape(len(indices), 3, 16)

    def forward(self, q: np.ndarray, tool_offset=None) -> np.ndarray:
        """Flange poses (N, 4, 4) for joint values `q` (N, 6, radians), the tool point moved by
        `tool_offset` (metres, flange frame)."""
        angles = q if self.identity_order else q[:, self.indices]
        coefficients = np.empty(angles.shape + (3,))  # Small batches (IK): np.ones costs more than the work.
        coefficients[..., 2] = 1.0
        np.cos(angles, out=coefficients[..., 0])
        np.sin(angles, out=coefficients[..., 1])
        links = (coefficients[:, :, None, :] @ self.table).reshape(len(q), -1, 4, 4)
        while links.shape[1] > 1:
            half = links.shape[1] // 2
            paired = links[:, 0:2 * half:2] @ links[:, 1:2 * half:2]
            links = paired if links.shape[1] % 2 == 0 else np.concatenate((paired, links[:, -1:]), axis=1)
        pose = links[:, 0]
        if tool_offset is not None:
            pose[:, :3, 3] += pose[:, :3, :3] @ np.asarray(tool_offset, dtype=float)
        return pose


# solve_flange_pose: the current pose (no step) and a 1e-3 degree step of each joint; damping.
_IK_STEPS = np.vstack((np.zeros(6), np.eye(6) * 1e-3))
_IK_DAMPING = 1e-6 * np.eye(6)
# _flange_residuals: the rotation vector from the skew part of the error rotation.
_AXIS_ROWS, _AXIS_COLUMNS = np.array([2, 0, 1]), np.array([1, 2, 0])


class VP6242Model:
    def __init__(self, urdf_path: str | Path, cache_dir: Path | None = MESH_CACHE_DIR):
        self.urdf_path = Path(urdf_path).resolve()
        self._mesh_files: list[Path] = []
        self.package_root = self.urdf_path.parent
        self.links: set[str] = set()
        self.joints: list[Joint] = []
        self.joint_by_name: dict[str, Joint] = {}
        self.visuals: list[Visual] = []
        self.simplified_visuals: list[Visual] = []
        self._mesh_sources: list = []  # Per visual: (link, origin, function that builds its full mesh).
        self._parse()
        digest = _simplification_digest(self.urdf_path, self._mesh_files)
        meshes = _robot_meshes([build for _, _, build in self._mesh_sources], digest, cache_dir)
        self.visuals, self.simplified_visuals = (
            [Visual(link, vertices, faces, origin.copy())
             for (link, origin, _), (vertices, faces) in zip(self._mesh_sources, kind)] for kind in meshes)

        child_links = {j.child for j in self.joints}
        roots = sorted(self.links - child_links)
        self.root_link = roots[0] if roots else "world"
        self.children: dict[str, list[Joint]] = {}
        for joint in self.joints:
            self.children.setdefault(joint.parent, []).append(joint)
        self._arm_names = [joint.name for joint in self.arm_joints]
        self.kinematics = ArmKinematics(self._chain_to("tool0" if "tool0" in self.links else "link6"),
                                        self._arm_names)

    def _chain_to(self, link: str) -> list[Joint]:
        parents = {joint.child: joint for joint in self.joints}
        chain = []
        while link in parents:
            chain.append(parents[link])
            link = parents[link].parent
        return chain[::-1]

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
                    self._mesh_files.append(mesh_path)
                    scale = _vec(mesh_elem.attrib.get("scale"), default=(1.0, 1.0, 1.0))
                    self._mesh_sources.append((link_name, origin, partial(_mesh_from_file, mesh_path, scale)))
                elif cylinder_elem is not None:
                    radius = float(cylinder_elem.attrib["radius"])
                    length = float(cylinder_elem.attrib["length"])
                    self._mesh_sources.append((link_name, origin, partial(_cylinder_mesh, radius, length)))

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

    def tcp_pose(self, joint_deg: dict[str, float], tool_offset=None) -> np.ndarray:
        """J6 flange (tool0) pose, optionally moved by a tool offset in metres.

        The offset is expressed in the flange frame and only translates the
        point; the tool frame keeps the flange orientation.
        """
        values = np.radians([float(joint_deg.get(name, 0.0)) for name in self._arm_names])
        return self.kinematics.forward(values[None, :], tool_offset)[0]

    def _flange_residuals(self, values_deg, position, rotation):
        """Pose error (position, then rotation vector) of each row of `values_deg` against the target."""
        poses = self.kinematics.forward(np.radians(values_deg))
        rot = poses[:, :3, :3]
        # Called for every IK iteration: plain operations, as np.einsum, np.clip and np.stack
        # cost more than the arithmetic here.
        error = rotation @ rot.transpose(0, 2, 1)
        trace = error[:, 0, 0] + error[:, 1, 1] + error[:, 2, 2]
        angle = np.arccos(np.minimum(np.maximum((trace - 1) / 2, -1.0), 1.0))
        axis = error[:, _AXIS_ROWS, _AXIS_COLUMNS] - error[:, _AXIS_COLUMNS, _AXIS_ROWS]
        big = angle > 1e-9
        scale = np.where(big, angle / (2 * np.sin(np.where(big, angle, 1.0))), 0.5)
        return np.concatenate((position - poses[:, :3, 3], axis * scale[:, None]), axis=1)

    def solve_flange_pose(self, seed_deg, position, rotation, iterations=25, position_tolerance=1e-5,
                          rotation_tolerance=1e-4):
        """Full-pose damped least-squares IK for the J6 flange.

        seed_deg: six joint values (degrees); position in metres; rotation 3x3. Stops once the
        position error (m) and the rotation-vector error (rad) are below the tolerances.
        Returns (joint values, position error in m, orientation error in degrees).
        """
        q = np.asarray(seed_deg, dtype=float)[:6].copy()
        position = np.asarray(position, dtype=float)
        rotation = np.asarray(rotation, dtype=float)
        error = None
        for _ in range(iterations):
            # One batch: the current pose and the six pose changes for a 1e-3 degree step of each joint.
            residuals = self._flange_residuals(q + _IK_STEPS, position, rotation)
            error = residuals[0]
            if (math.hypot(error[0], error[1], error[2]) < position_tolerance
                    and math.hypot(error[3], error[4], error[5]) < rotation_tolerance):
                break
            jacobian = ((residuals[1:] - error) / -1e-3).T
            q += jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + _IK_DAMPING, error)
            error = None
        if error is None:
            error = self._flange_residuals(q[None, :], position, rotation)[0]
        return q, float(np.linalg.norm(error[:3])), float(np.degrees(np.linalg.norm(error[3:])))

    def _flange_residuals_many(self, values_deg, positions, rotations):
        """_flange_residuals for B targets at once: `values_deg` (B, K, 6) against `positions`
        (B, 3) and `rotations` (B, 3, 3); returns (B, K, 6)."""
        count, rows = values_deg.shape[:2]
        poses = self.kinematics.forward(np.radians(values_deg.reshape(-1, 6))).reshape(count, rows, 4, 4)
        error = rotations[:, None] @ poses[..., :3, :3].swapaxes(-1, -2)
        trace = error[..., 0, 0] + error[..., 1, 1] + error[..., 2, 2]
        angle = np.arccos(np.minimum(np.maximum((trace - 1) / 2, -1.0), 1.0))
        axis = error[..., _AXIS_ROWS, _AXIS_COLUMNS] - error[..., _AXIS_COLUMNS, _AXIS_ROWS]
        big = angle > 1e-9
        scale = np.where(big, angle / (2 * np.sin(np.where(big, angle, 1.0))), 0.5)
        return np.concatenate((positions[:, None] - poses[..., :3, 3], axis * scale[..., None]), axis=-1)

    def solve_flange_poses(self, seeds_deg, positions, rotations, iterations=25, position_tolerance=1e-5,
                           rotation_tolerance=1e-4):
        """solve_flange_pose for B independent targets in one batch (row by row the same method;
        a row stops once it converges). seeds_deg (B, 6), positions (B, 3) m, rotations (B, 3, 3).
        Returns (joint values (B, 6), position errors (B,) m, orientation errors (B,) degrees)."""
        q = np.array(seeds_deg, dtype=float)[:, :6].copy()
        positions = np.asarray(positions, dtype=float)
        rotations = np.asarray(rotations, dtype=float)
        errors = np.zeros((len(q), 6))
        going = np.arange(len(q))
        for _ in range(iterations):
            if not len(going):
                break
            residuals = self._flange_residuals_many(q[going, None] + _IK_STEPS, positions[going], rotations[going])
            error = residuals[:, 0]
            errors[going] = error
            done = ((np.sqrt((error[:, :3] ** 2).sum(axis=1)) < position_tolerance)
                    & (np.sqrt((error[:, 3:] ** 2).sum(axis=1)) < rotation_tolerance))
            going, residuals, error = going[~done], residuals[~done], error[~done]
            jacobian = ((residuals[:, 1:] - error[:, None]) / -1e-3).swapaxes(-1, -2)
            step = np.linalg.solve(jacobian @ jacobian.swapaxes(-1, -2) + _IK_DAMPING, error[..., None])
            q[going] += (jacobian.swapaxes(-1, -2) @ step)[..., 0]
        if len(going):  # Out of iterations: the error of the last step's result.
            errors[going] = self._flange_residuals_many(q[going, None], positions[going], rotations[going])[:, 0]
        return (q, np.sqrt((errors[:, :3] ** 2).sum(axis=1)),
                np.degrees(np.sqrt((errors[:, 3:] ** 2).sum(axis=1))))

    def solve_tcp_ik(
        self,
        target_xyz: np.ndarray,
        start_deg: dict[str, float],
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
        orientation_axis = down_axis
        orientation_weight = 0.20
        step_deg = 0.05
        damping = 0.002
        lower = np.asarray([joint.lower_deg for joint in self.arm_joints], dtype=float)
        upper = np.asarray([joint.upper_deg for joint in self.arm_joints], dtype=float)

        def residuals(rows: np.ndarray) -> np.ndarray:
            """Residual of each row of joint values (degrees)."""
            tcp = self.kinematics.forward(np.radians(rows), tool_offset)
            position_error = target_xyz - tcp[:, :3, 3]
            if orientation_axis is None:
                return position_error
            tool_axis = tcp[:, :3, orientation_axis]
            norms = np.linalg.norm(tool_axis, axis=1)
            tool_axis = np.where(norms[:, None] > 0, tool_axis / np.where(norms > 0, norms, 1.0)[:, None], tool_axis)
            return np.concatenate((position_error, (target_down - tool_axis) * orientation_weight), axis=1)

        converged = False
        iterations = 0
        for iterations in range(1, max_iterations + 1):
            # One batch: the current pose and each joint stepped by `step_deg` (the other way at a limit).
            stepped = np.tile(q, (6, 1))
            actual = np.zeros(6)
            for column in range(6):
                forward = np.clip(q[column] + step_deg, lower[column], upper[column])
                actual[column] = forward - q[column]
                if abs(actual[column]) < 1e-9:
                    forward = np.clip(q[column] - step_deg, lower[column], upper[column])
                    actual[column] = forward - q[column]
                stepped[column, column] = forward
            moved = np.abs(actual) >= 1e-9
            batch = residuals(np.vstack((q, stepped)))
            base_residual = batch[0]
            position_error = float(np.linalg.norm(base_residual[:3]))
            orientation_error = float(np.linalg.norm(base_residual[3:]) / orientation_weight) if orientation_axis is not None else 0.0
            # Iterate to 0.05 mm (stopping at 1 mm made a 1 mm jog step move 0 or 2 mm); still
            # "converged" from 1 mm below.
            if position_error < 0.00005 and (orientation_axis is None or orientation_error < math.sin(math.radians(1.0))):
                converged = True
                break

            jacobian = np.zeros((len(base_residual), len(q)), dtype=float)
            for column in np.flatnonzero(moved):
                jacobian[:, column] = (batch[1 + column] - base_residual) / actual[column]

            try:
                lhs = jacobian @ jacobian.T + (damping**2) * np.eye(len(base_residual))
                delta = -jacobian.T @ np.linalg.solve(lhs, base_residual)
            except np.linalg.LinAlgError:
                break

            max_step = float(np.max(np.abs(delta)))
            if max_step > 8.0:
                delta *= 8.0 / max_step

            base_score = float(np.linalg.norm(base_residual))
            best_q = q
            best_score = base_score
            candidates = np.clip(q + delta * np.array((1.0, 0.5, 0.25, 0.1))[:, None], lower, upper)
            scores = np.linalg.norm(residuals(candidates), axis=1)
            for candidate, candidate_score in zip(candidates, scores):
                if candidate_score < best_score:
                    best_q = candidate
                    best_score = float(candidate_score)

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
