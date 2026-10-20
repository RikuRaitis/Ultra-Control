"""VP-6242 OpenGL view, isolated from all RC7 communication."""
from __future__ import annotations

from pathlib import Path
import numpy as np
import pyqtgraph as pg
import pyqtgraph.opengl as gl
from PySide6.QtGui import QVector3D, QColor, QFont
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QWidget, QVBoxLayout, QPushButton

from .robot_model import VP6242Model

LINK_COLORS = {
    "base_link": (0.28, 0.30, 0.32, 1.0), "link1": (0.82, 0.84, 0.86, 1.0),
    "link2": (0.88, 0.89, 0.90, 1.0), "link3": (0.82, 0.84, 0.86, 1.0),
    "link4": (0.34, 0.36, 0.38, 1.0), "link5": (0.82, 0.84, 0.86, 1.0),
    "link6": (0.20, 0.20, 0.21, 1.0),
}
AXIS_COLORS = ((1.0, 0.2, 0.2), (0.2, 1.0, 0.2), (0.3, 0.5, 1.0))


class RobotView(QWidget):
    """Solid feedback pose plus an intentionally-visible target-pose ghost."""
    def __init__(self, parent=None):
        super().__init__(parent)
        model_file = Path(__file__).resolve().parents[1] / "model" / "vp6242.urdf"
        self.model = VP6242Model(model_file)
        self.current = {j.name: max(j.lower_deg, min(j.upper_deg, 0.0)) for j in self.model.arm_joints}
        self.target = dict(self.current)
        self.view = gl.GLViewWidget()
        self.view.setBackgroundColor((24, 26, 28))
        self.reset_camera()
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self.view, 1)
        self.overlay = QWidget(self.view)
        self.overlay.setObjectName("viewSettings")
        self.overlay.setStyleSheet(
            "#viewSettings { background: rgba(40, 43, 47, 220); border-radius: 8px; }"
            "#viewSettings QCheckBox { color: white; }")
        self.overlay_layout = QVBoxLayout(self.overlay)
        self.reset_button = QPushButton("Reset 3D camera")
        self.reset_button.clicked.connect(self.reset_camera)
        self.overlay_layout.addWidget(self.reset_button)
        overlay_position = QVBoxLayout(self.view)
        overlay_position.setContentsMargins(12, 12, 12, 12)
        overlay_position.addWidget(self.overlay, 0, Qt.AlignTop | Qt.AlignRight)
        overlay_position.addStretch()
        grid = gl.GLGridItem()
        grid.setSize(1.2, 1.2)
        grid.setSpacing(0.05, 0.05)
        self.view.addItem(grid)
        axes = gl.GLAxisItem()
        axes.setSize(0.12, 0.12, 0.12)
        self.view.addItem(axes)
        self._add_world_axes()
        self.solid_items, self.target_items = [], []
        for visual in self.model.simplified_visuals:
            mesh = gl.MeshData(vertexes=visual.vertices, faces=visual.faces)
            color = LINK_COLORS.get(visual.link, (0.75, 0.77, 0.79, 1.0))
            solid = gl.GLMeshItem(meshdata=mesh, smooth=False, drawEdges=False, color=color, shader="shaded")
            ghost = gl.GLMeshItem(meshdata=mesh, smooth=False, drawEdges=False,
                                  color=(*color[:3], 0.55), shader="shaded", glOptions="translucent")
            ghost.setDepthValue(1)
            self.view.addItem(solid)
            self.view.addItem(ghost)
            self.solid_items.append((visual, solid))
            self.target_items.append((visual, ghost))
        self.joint_center_items = []
        self.tcp_axis_items = []
        for alpha in (1.0, 0.45):
            centers = gl.GLScatterPlotItem(
                pos=np.zeros((6, 3)), color=(1.0, 0.8, 0.15, alpha),
                size=9, pxMode=True, glOptions="additive")
            axes = gl.GLLinePlotItem(
                pos=np.zeros((6, 3)),
                color=np.repeat(np.array([(*color, alpha) for color in AXIS_COLORS]), 2, axis=0),
                width=3, mode="lines", glOptions="additive")
            # Draw overlays after the meshes so centers remain visible.
            centers.setDepthValue(2)
            axes.setDepthValue(2)
            self.view.addItem(centers)
            self.view.addItem(axes)
            self.joint_center_items.append(centers)
            self.tcp_axis_items.append(axes)
        self.update_poses()

    def _add_world_axes(self):
        """Fixed positive world directions at the ground grid's (-X, -Y) corner."""
        origin = np.array([-0.6, -0.6, 0.003])
        self.world_axis_items = []
        directions = np.eye(3)
        for index, (label, rgb) in enumerate(zip("XYZ", AXIS_COLORS)):
            direction = directions[index]
            tip = origin + direction * 0.16
            base = tip - direction * 0.03
            shaft = gl.GLLinePlotItem(
                pos=np.array([origin, base]), color=(*rgb, 1.0),
                width=3, mode="lines")
            # A solid cone makes the arrowhead readable from any camera angle.
            angles = np.linspace(0, 2 * np.pi, 16, endpoint=False)
            u, v = directions[(index + 1) % 3], directions[(index + 2) % 3]
            ring = base + 0.009 * (np.cos(angles)[:, None] * u + np.sin(angles)[:, None] * v)
            vertices = np.vstack([tip, ring, base])
            faces = np.array(
                [[0, i + 1, (i + 1) % 16 + 1] for i in range(16)] +
                [[17, (i + 1) % 16 + 1, i + 1] for i in range(16)])
            head = gl.GLMeshItem(vertexes=vertices, faces=faces, color=(*rgb, 1.0),
                                 smooth=False, shader="balloon")
            text = gl.GLTextItem(pos=tip + direction * 0.025, text=label,
                                 color=QColor.fromRgbF(*rgb), font=QFont("Segoe UI", 11, QFont.Bold))
            for item in (shaft, head, text):
                self.view.addItem(item)
                self.world_axis_items.append(item)

    def set_joint_centers_visible(self, visible):
        for item in self.joint_center_items:
            item.setVisible(visible)

    def set_tcp_axes_visible(self, visible):
        for item in self.tcp_axis_items:
            item.setVisible(visible)

    def reset_camera(self):
        self.view.opts.update(distance=0.9, elevation=22, azimuth=42, center=QVector3D(0.0, 0.0, 0.28))
        self.view.update()

    def set_current(self, joints):
        self.current = {f"joint{i + 1}": float(v) for i, v in enumerate(joints[:6])}
        self.update_poses()

    def set_target(self, joints):
        self.target = {f"joint{i + 1}": float(v) for i, v in enumerate(joints[:6])}
        self.update_poses()

    def update_poses(self):
        current = self.model.forward_kinematics(self.current)
        target = self.model.forward_kinematics(self.target)
        for visual, item in self.solid_items:
            item.setTransform(pg.Transform3D(np.asarray(current[visual.link] @ visual.origin, dtype=float)))
        for visual, item in self.target_items:
            item.setTransform(pg.Transform3D(np.asarray(target[visual.link] @ visual.origin, dtype=float)))
        for poses, centers, axes in zip(
                (current, target), self.joint_center_items, self.tcp_axis_items):
            centers.setData(pos=np.array([
                (poses[joint.parent] @ joint.origin)[:3, 3]
                for joint in self.model.arm_joints
            ]))
            tcp = poses.get("tool0", poses["link6"])
            origin = tcp[:3, 3]
            segments = np.empty((6, 3))
            segments[::2] = origin
            segments[1::2] = origin + 0.06 * tcp[:3, :3].T
            axes.setData(pos=segments)

    def target_tcp_mm(self):
        return self.model.tcp_pose(self.target)[:3, 3] * 1000.0

    def solve_target_xyz_mm(self, xyz_mm, down_axis=None):
        solution = self.model.solve_tcp_ik(np.asarray(xyz_mm, dtype=float) / 1000.0, self.target, down_axis=down_axis)
        self.target = solution.joint_deg
        self.update_poses()
        return [self.target[f"joint{i}"] for i in range(1, 7)], solution
