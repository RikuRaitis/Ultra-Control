from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys
import time

import numpy as np
import pyqtgraph as pg
from PySide6 import QtCore, QtGui, QtWidgets
import pyqtgraph.opengl as gl

from assets import SOURCE_PAGE, ensure_model
from robot_model import VP6242Model, Visual, rotation_to_rpy_deg
from tool_meshes import ToolPart, build_tool_meshes


LINK_COLORS = {
    "base_link": (0.28, 0.30, 0.32, 1.0),
    "link1": (0.82, 0.84, 0.86, 1.0),
    "link2": (0.88, 0.89, 0.90, 1.0),
    "link3": (0.82, 0.84, 0.86, 1.0),
    "link4": (0.34, 0.36, 0.38, 1.0),
    "link5": (0.82, 0.84, 0.86, 1.0),
    "link6": (0.20, 0.20, 0.21, 1.0),
}


def _to_gl_transform(matrix: np.ndarray) -> pg.Transform3D:
    return pg.Transform3D(np.asarray(matrix, dtype=float))


def _with_alpha(color, alpha: float) -> tuple[float, float, float, float]:
    return (float(color[0]), float(color[1]), float(color[2]), alpha)


class JointControl(QtWidgets.QWidget):
    valueChanged = QtCore.Signal(float)

    def __init__(self, name: str, minimum: float, maximum: float, parent=None):
        super().__init__(parent)
        self.name = name
        self.minimum = minimum
        self.maximum = maximum

        label = QtWidgets.QLabel(name.upper())
        label.setMinimumWidth(26)
        self.slider = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        self.slider.setRange(round(minimum * 10), round(maximum * 10))
        self.slider.setSingleStep(1)
        self.slider.setPageStep(50)

        self.spin = QtWidgets.QDoubleSpinBox()
        self.spin.setDecimals(1)
        self.spin.setSingleStep(0.1)
        self.spin.setSuffix(" deg")
        self.spin.setRange(minimum, maximum)
        self.spin.setMinimumWidth(92)

        row = QtWidgets.QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        row.addWidget(label)
        row.addWidget(self.slider, 1)
        row.addWidget(self.spin)

        self.slider.valueChanged.connect(self._from_slider)
        self.spin.valueChanged.connect(self._from_spin)

    def _from_slider(self, raw: int) -> None:
        value = raw / 10.0
        with QtCore.QSignalBlocker(self.spin):
            self.spin.setValue(value)
        self.valueChanged.emit(value)

    def _from_spin(self, value: float) -> None:
        with QtCore.QSignalBlocker(self.slider):
            self.slider.setValue(round(value * 10))
        self.valueChanged.emit(value)

    def set_value(self, value: float) -> None:
        value = max(self.minimum, min(self.maximum, float(value)))
        with QtCore.QSignalBlocker(self.slider), QtCore.QSignalBlocker(self.spin):
            self.slider.setValue(round(value * 10))
            self.spin.setValue(value)

    def value(self) -> float:
        return float(self.spin.value())


class CartesianControl(QtWidgets.QWidget):
    valueChanged = QtCore.Signal(float)

    def __init__(self, name: str, minimum: float, maximum: float, parent=None):
        super().__init__(parent)
        self.name = name
        self.minimum = minimum
        self.maximum = maximum

        label = QtWidgets.QLabel(name.upper())
        label.setMinimumWidth(26)
        self.slider = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        self.slider.setRange(round(minimum), round(maximum))
        self.slider.setSingleStep(1)
        self.slider.setPageStep(10)

        self.spin = QtWidgets.QDoubleSpinBox()
        self.spin.setDecimals(1)
        self.spin.setSingleStep(1.0)
        self.spin.setSuffix(" mm")
        self.spin.setRange(minimum, maximum)
        self.spin.setMinimumWidth(96)

        row = QtWidgets.QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        row.addWidget(label)
        row.addWidget(self.slider, 1)
        row.addWidget(self.spin)

        self.slider.valueChanged.connect(self._from_slider)
        self.spin.valueChanged.connect(self._from_spin)

    def _from_slider(self, raw: int) -> None:
        value = float(raw)
        with QtCore.QSignalBlocker(self.spin):
            self.spin.setValue(value)
        self.valueChanged.emit(value)

    def _from_spin(self, value: float) -> None:
        with QtCore.QSignalBlocker(self.slider):
            self.slider.setValue(round(value))
        self.valueChanged.emit(value)

    def set_value(self, value: float) -> None:
        value = max(self.minimum, min(self.maximum, float(value)))
        with QtCore.QSignalBlocker(self.slider), QtCore.QSignalBlocker(self.spin):
            self.slider.setValue(round(value))
            self.spin.setValue(value)

    def value(self) -> float:
        return float(self.spin.value())


class VP6242Viewer(QtWidgets.QMainWindow):
    def __init__(self, model: VP6242Model):
        super().__init__()
        self.model = model
        self.visual_sets: dict[str, list[Visual]] = {
            "original": self.model.visuals,
            "simplified": self.model.simplified_visuals,
        }
        self.mesh_quality = "original"
        self.mesh_items: list[tuple[Visual, gl.GLMeshItem]] = []
        self.target_mesh_items: list[tuple[Visual, gl.GLMeshItem]] = []
        self.tool_meshes = build_tool_meshes()
        self.current_tool_key = "none"
        self.tool_items: list[tuple[ToolPart, gl.GLMeshItem]] = []
        self.target_tool_items: list[tuple[ToolPart, gl.GLMeshItem]] = []
        self.tool_actions: dict[str, QtGui.QAction] = {}
        self.tool_combo: QtWidgets.QComboBox | None = None
        self.joint_points = gl.GLScatterPlotItem(pos=np.zeros((6, 3)), size=8, pxMode=True)
        self.tcp_axes: list[gl.GLLinePlotItem] = []
        self.controls: dict[str, JointControl] = {}
        self.cartesian_controls: dict[str, CartesianControl] = {}
        self.keep_tcp_z_down: QtWidgets.QCheckBox | None = None
        self._updating_cartesian_controls = False
        self.current_angles: dict[str, float] = {}
        self.target_angles: dict[str, float] = {}
        self.move_timer = QtCore.QTimer(self)
        self.move_timer.timeout.connect(self._advance_move)
        self.move_started_at = 0.0
        self.move_last_time = 0.0
        self.move_button: QtWidgets.QPushButton | None = None
        self.speed_spin: QtWidgets.QDoubleSpinBox | None = None

        self.setWindowTitle("Ultra Control")
        self.resize(1250, 780)
        self._build_ui()
        self._build_scene()
        self._build_menus()
        self.reset_pose()

    def _build_ui(self) -> None:
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        layout = QtWidgets.QHBoxLayout(central)
        layout.setContentsMargins(6, 6, 6, 6)

        self.view = gl.GLViewWidget()
        self.view.setBackgroundColor((24, 26, 28))
        self.view.opts["distance"] = 0.9
        self.view.opts["elevation"] = 22
        self.view.opts["azimuth"] = 42
        self.view.opts["center"] = QtGui.QVector3D(0.0, 0.0, 0.28)
        layout.addWidget(self.view, 1)

        panel = QtWidgets.QWidget()
        panel.setMaximumWidth(360)
        panel_layout = QtWidgets.QVBoxLayout(panel)
        layout.addWidget(panel)

        title = QtWidgets.QLabel("Ultra Control")
        font = title.font()
        font.setPointSize(font.pointSize() + 4)
        font.setBold(True)
        title.setFont(font)
        panel_layout.addWidget(title)

        source = QtWidgets.QLabel("DENSO VP-6242 control viewer")
        source.setStyleSheet("color: #888;")
        panel_layout.addWidget(source)

        joint_box = QtWidgets.QGroupBox("Target joint angles")
        joint_layout = QtWidgets.QVBoxLayout(joint_box)
        for joint in self.model.arm_joints:
            control = JointControl(joint.name, joint.lower_deg, joint.upper_deg)
            control.valueChanged.connect(lambda _v, n=joint.name: self._joint_changed(n))
            self.controls[joint.name] = control
            joint_layout.addWidget(control)
        panel_layout.addWidget(joint_box)

        tcp_target_box = QtWidgets.QGroupBox("TCP target")
        tcp_target_layout = QtWidgets.QVBoxLayout(tcp_target_box)
        for axis, minimum, maximum in (("x", -650.0, 650.0), ("y", -650.0, 650.0), ("z", 0.0, 900.0)):
            control = CartesianControl(axis, minimum, maximum)
            control.valueChanged.connect(self._cartesian_target_changed)
            self.cartesian_controls[axis] = control
            tcp_target_layout.addWidget(control)
        self.keep_tcp_z_down = QtWidgets.QCheckBox("Blue axis down")
        self.keep_tcp_z_down.toggled.connect(self._cartesian_constraint_changed)
        tcp_target_layout.addWidget(self.keep_tcp_z_down)
        use_current = QtWidgets.QPushButton("Use current TCP")
        use_current.clicked.connect(self._sync_cartesian_target_to_current)
        tcp_target_layout.addWidget(use_current)
        panel_layout.addWidget(tcp_target_box)

        button_row = QtWidgets.QHBoxLayout()
        reset = QtWidgets.QPushButton("Reset")
        reset.clicked.connect(self.reset_pose)
        center = QtWidgets.QPushButton("Center ranges")
        center.clicked.connect(self.center_pose)
        self.move_button = QtWidgets.QPushButton("Move")
        self.move_button.clicked.connect(self.start_move_to_target)
        button_row.addWidget(reset)
        button_row.addWidget(center)
        button_row.addWidget(self.move_button)
        panel_layout.addLayout(button_row)

        speed_row = QtWidgets.QHBoxLayout()
        speed_label = QtWidgets.QLabel("Speed")
        self.speed_spin = QtWidgets.QDoubleSpinBox()
        self.speed_spin.setRange(1.0, 360.0)
        self.speed_spin.setDecimals(0)
        self.speed_spin.setSingleStep(5.0)
        self.speed_spin.setSuffix(" deg/s")
        self.speed_spin.setValue(45.0)
        speed_row.addWidget(speed_label)
        speed_row.addWidget(self.speed_spin, 1)
        panel_layout.addLayout(speed_row)

        view_box = QtWidgets.QGroupBox("Display")
        view_layout = QtWidgets.QVBoxLayout(view_box)
        mesh_row = QtWidgets.QHBoxLayout()
        mesh_label = QtWidgets.QLabel("Mesh")
        self.mesh_quality_combo = QtWidgets.QComboBox()
        self.mesh_quality_combo.addItem("Original", "original")
        self.mesh_quality_combo.addItem("Simplified", "simplified")
        self.mesh_quality_combo.currentIndexChanged.connect(self._mesh_quality_changed)
        mesh_row.addWidget(mesh_label)
        mesh_row.addWidget(self.mesh_quality_combo, 1)
        view_layout.addLayout(mesh_row)
        tool_row = QtWidgets.QHBoxLayout()
        tool_label = QtWidgets.QLabel("Tool")
        self.tool_combo = QtWidgets.QComboBox()
        for tool in self.tool_meshes.values():
            self.tool_combo.addItem(tool.name, tool.key)
        self.tool_combo.currentIndexChanged.connect(self._tool_combo_changed)
        tool_row.addWidget(tool_label)
        tool_row.addWidget(self.tool_combo, 1)
        view_layout.addLayout(tool_row)
        self.show_joints = QtWidgets.QCheckBox("Show joint centers")
        self.show_joints.setChecked(True)
        self.show_joints.toggled.connect(self.joint_points.setVisible)
        view_layout.addWidget(self.show_joints)
        self.show_tcp = QtWidgets.QCheckBox("Show TCP axes")
        self.show_tcp.setChecked(True)
        self.show_tcp.toggled.connect(self._set_tcp_visible)
        view_layout.addWidget(self.show_tcp)
        home_camera = QtWidgets.QPushButton("Reset camera")
        home_camera.clicked.connect(self.reset_camera)
        view_layout.addWidget(home_camera)
        panel_layout.addWidget(view_box)

        tcp_box = QtWidgets.QGroupBox("tool0 / TCP")
        tcp_layout = QtWidgets.QVBoxLayout(tcp_box)
        self.tcp_position = QtWidgets.QLabel()
        self.tcp_orientation = QtWidgets.QLabel()
        tcp_layout.addWidget(self.tcp_position)
        tcp_layout.addWidget(self.tcp_orientation)
        panel_layout.addWidget(tcp_box)

        api_box = QtWidgets.QGroupBox("External control hook")
        api_layout = QtWidgets.QVBoxLayout(api_box)
        api_text = QtWidgets.QLabel(
            "Sliders edit the translucent target.\n"
            "Press Move to send the solid robot there."
        )
        api_text.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
        api_layout.addWidget(api_text)
        panel_layout.addWidget(api_box)

        panel_layout.addStretch(1)
        source_btn = QtWidgets.QPushButton("Model source")
        source_btn.clicked.connect(lambda: QtWidgets.QMessageBox.information(self, "Model source", SOURCE_PAGE))
        panel_layout.addWidget(source_btn)

        self.statusBar().showMessage("Ready")

    def _build_menus(self) -> None:
        tool_menu = self.menuBar().addMenu("Tool")
        action_group = QtGui.QActionGroup(self)
        action_group.setExclusive(True)
        for tool in self.tool_meshes.values():
            action = tool_menu.addAction(tool.name)
            action.setCheckable(True)
            action.setData(tool.key)
            action.setChecked(tool.key == self.current_tool_key)
            action.triggered.connect(lambda _checked=False, key=tool.key: self._set_tool(key))
            action_group.addAction(action)
            self.tool_actions[tool.key] = action

    def _build_scene(self) -> None:
        grid = gl.GLGridItem()
        grid.setSize(1.2, 1.2)
        grid.setSpacing(0.05, 0.05)
        self.view.addItem(grid)

        world_axes = gl.GLAxisItem()
        world_axes.setSize(0.12, 0.12, 0.12)
        self.view.addItem(world_axes)

        self._rebuild_mesh_items(self.mesh_quality)

        self.view.addItem(self.joint_points)

        # X/Y/Z TCP axes: red, green, blue by convention.
        for color in ((1, 0.2, 0.2, 1), (0.2, 1, 0.2, 1), (0.2, 0.5, 1, 1)):
            line = gl.GLLinePlotItem(pos=np.zeros((2, 3)), color=color, width=3, antialias=True)
            self.view.addItem(line)
            self.tcp_axes.append(line)

        self._rebuild_tool_items(self.current_tool_key)

    def _mesh_quality_changed(self, _index: int) -> None:
        quality = self.mesh_quality_combo.currentData()
        if quality and quality != self.mesh_quality:
            self._rebuild_mesh_items(quality)
            self.update_robot()

    def _rebuild_mesh_items(self, quality: str) -> None:
        for _visual, item in self.mesh_items:
            self.view.removeItem(item)
        for _visual, item in self.target_mesh_items:
            self.view.removeItem(item)
        self.mesh_items.clear()
        self.target_mesh_items.clear()

        self.mesh_quality = quality
        visuals = self.visual_sets[quality]
        smooth = quality == "original"
        for visual in visuals:
            meshdata = gl.MeshData(vertexes=visual.vertices, faces=visual.faces)
            color = LINK_COLORS.get(visual.link, (0.75, 0.77, 0.79, 1.0))
            item = gl.GLMeshItem(
                meshdata=meshdata,
                smooth=smooth,
                drawEdges=False,
                color=color,
                shader="shaded",
            )
            self.view.addItem(item)
            self.mesh_items.append((visual, item))

            target_item = gl.GLMeshItem(
                meshdata=meshdata,
                smooth=smooth,
                drawEdges=False,
                color=_with_alpha(color, 0.28),
                shader="shaded",
                glOptions="translucent",
            )
            target_item.setDepthValue(1)
            self.view.addItem(target_item)
            self.target_mesh_items.append((visual, target_item))

        vertices = sum(len(visual.vertices) for visual in visuals)
        faces = sum(len(visual.faces) for visual in visuals)
        self.statusBar().showMessage(f"{quality.title()} mesh: {vertices:,} vertices / {faces:,} faces")

    def _tool_combo_changed(self, _index: int) -> None:
        if self.tool_combo is None:
            return
        key = self.tool_combo.currentData()
        if key:
            self._set_tool(key)

    def _set_tool(self, key: str) -> None:
        if key == self.current_tool_key:
            return
        self._rebuild_tool_items(key)
        self._sync_tool_selectors()
        self.update_robot()

    def _sync_tool_selectors(self) -> None:
        if self.tool_combo is not None:
            index = self.tool_combo.findData(self.current_tool_key)
            if index >= 0 and index != self.tool_combo.currentIndex():
                with QtCore.QSignalBlocker(self.tool_combo):
                    self.tool_combo.setCurrentIndex(index)
        action = self.tool_actions.get(self.current_tool_key)
        if action is not None and not action.isChecked():
            with QtCore.QSignalBlocker(action):
                action.setChecked(True)

    def _rebuild_tool_items(self, key: str) -> None:
        for _part, item in self.tool_items:
            self.view.removeItem(item)
        for _part, item in self.target_tool_items:
            self.view.removeItem(item)
        self.tool_items.clear()
        self.target_tool_items.clear()

        self.current_tool_key = key
        tool = self.tool_meshes[key]
        for part in tool.parts:
            meshdata = gl.MeshData(vertexes=part.vertices, faces=part.faces)
            item = gl.GLMeshItem(
                meshdata=meshdata,
                smooth=part.smooth,
                drawEdges=False,
                color=part.color,
                shader="shaded",
            )
            self.view.addItem(item)
            self.tool_items.append((part, item))

            target_item = gl.GLMeshItem(
                meshdata=meshdata,
                smooth=part.smooth,
                drawEdges=False,
                color=_with_alpha(part.color, 0.35),
                shader="shaded",
                glOptions="translucent",
            )
            target_item.setDepthValue(1)
            self.view.addItem(target_item)
            self.target_tool_items.append((part, target_item))

        self.statusBar().showMessage(f"Tool: {tool.name}")

    def _set_tcp_visible(self, visible: bool) -> None:
        for item in self.tcp_axes:
            item.setVisible(visible)

    def _default_joint_angles(self) -> dict[str, float]:
        return {
            joint.name: max(joint.lower_deg, min(joint.upper_deg, 0.0))
            for joint in self.model.arm_joints
        }

    def joint_angles_deg(self) -> dict[str, float]:
        return dict(self.target_angles)

    def current_joint_angles_deg(self) -> dict[str, float]:
        return dict(self.current_angles)

    def _control_angles_deg(self) -> dict[str, float]:
        return {name: control.value() for name, control in self.controls.items()}

    def set_joint_angles_deg(self, angles, sync_target: bool = True, update_current: bool = False) -> None:
        """Public hook for later b-CAP/controller integration.

        Angles can be [J1, J2, ... J6] in degrees, or a dict keyed by joint1..joint6.
        This sets the target preview. Pass update_current=True to move the solid robot too.
        """
        if isinstance(angles, dict):
            values = angles
        else:
            values = {f"joint{i + 1}": value for i, value in enumerate(angles)}
        for name, value in values.items():
            if name in self.controls:
                self.controls[name].set_value(float(value))
        self.target_angles = self._control_angles_deg()
        if update_current:
            self.current_angles = dict(self.target_angles)
        self.update_robot(sync_target=sync_target)

    def _stop_move(self) -> None:
        self.move_timer.stop()
        if self.move_button is not None:
            self.move_button.setText("Move")

    def _joint_changed(self, _name: str) -> None:
        self._stop_move()
        self.target_angles = self._control_angles_deg()
        self.update_robot(sync_target=True)

    def _cartesian_target_m(self) -> np.ndarray:
        return np.asarray(
            [
                self.cartesian_controls["x"].value(),
                self.cartesian_controls["y"].value(),
                self.cartesian_controls["z"].value(),
            ],
            dtype=float,
        ) / 1000.0

    def _set_cartesian_target_m(self, xyz: np.ndarray) -> None:
        self._updating_cartesian_controls = True
        try:
            for axis, value in zip(("x", "y", "z"), xyz * 1000.0):
                self.cartesian_controls[axis].set_value(float(value))
        finally:
            self._updating_cartesian_controls = False

    def _sync_cartesian_target_to_current(self) -> None:
        self._stop_move()
        self.target_angles = dict(self.current_angles)
        for name, value in self.target_angles.items():
            if name in self.controls:
                self.controls[name].set_value(value)
        tcp = self.model.tcp_pose(self.current_angles)
        self._set_cartesian_target_m(tcp[:3, 3])
        self.update_robot(sync_target=False)
        self.statusBar().showMessage("TCP target set to current position")

    def _cartesian_constraint_changed(self, _checked: bool) -> None:
        self._stop_move()
        self._solve_cartesian_target()

    def _cartesian_target_changed(self, _value: float) -> None:
        if self._updating_cartesian_controls:
            return
        self._stop_move()
        self._solve_cartesian_target()

    def _solve_cartesian_target(self) -> None:
        if self.keep_tcp_z_down is None:
            return
        solution = self.model.solve_tcp_ik(
            self._cartesian_target_m(),
            self.target_angles,
            keep_z_down=self.keep_tcp_z_down.isChecked(),
        )
        self.set_joint_angles_deg(solution.joint_deg, sync_target=False)

        message = f"TCP target error {solution.position_error * 1000.0:.1f} mm"
        if self.keep_tcp_z_down.isChecked():
            message += f", blue axis error {solution.orientation_error_deg:.1f} deg"
        if not solution.converged:
            message = "Closest reachable: " + message
        self.statusBar().showMessage(message)

    def reset_pose(self) -> None:
        # Zero where legal. J3 in the source URDF has a positive lower limit, so it is clamped.
        self._stop_move()
        self.set_joint_angles_deg(self._default_joint_angles(), update_current=True)

    def center_pose(self) -> None:
        self._stop_move()
        values = []
        for joint in self.model.arm_joints:
            values.append((joint.lower_deg + joint.upper_deg) / 2.0)
        self.set_joint_angles_deg(values)

    def start_move_to_target(self) -> None:
        if not self.current_angles or not self.target_angles:
            return
        self.move_started_at = time.perf_counter()
        self.move_last_time = self.move_started_at
        self.move_timer.start(16)
        if self.move_button is not None:
            self.move_button.setText("Moving")
        self.statusBar().showMessage("Moving to target")

    def _advance_move(self) -> None:
        if self.speed_spin is None:
            return
        now = time.perf_counter()
        dt = max(0.001, min(0.1, now - self.move_last_time))
        self.move_last_time = now
        max_step = self.speed_spin.value() * dt

        reached = True
        next_angles = dict(self.current_angles)
        for joint in self.model.arm_joints:
            name = joint.name
            delta = self.target_angles[name] - self.current_angles[name]
            if abs(delta) > max_step:
                reached = False
                next_angles[name] = self.current_angles[name] + math.copysign(max_step, delta)
            else:
                next_angles[name] = self.target_angles[name]

        self.current_angles = next_angles
        self.update_robot(sync_target=False)

        if reached:
            self.move_timer.stop()
            if self.move_button is not None:
                self.move_button.setText("Move")
            elapsed = now - self.move_started_at
            self.statusBar().showMessage(f"Move complete in {elapsed:.1f} s")

    def reset_camera(self) -> None:
        self.view.opts["distance"] = 0.9
        self.view.opts["elevation"] = 22
        self.view.opts["azimuth"] = 42
        self.view.opts["center"] = QtGui.QVector3D(0.0, 0.0, 0.28)
        self.view.update()

    def update_robot(self, sync_target: bool = False) -> None:
        if not self.current_angles:
            self.current_angles = self._default_joint_angles()
        if not self.target_angles:
            self.target_angles = dict(self.current_angles)

        poses = self.model.forward_kinematics(self.current_angles)
        target_poses = self.model.forward_kinematics(self.target_angles)

        for visual, item in self.mesh_items:
            pose = poses[visual.link] @ visual.origin
            item.setTransform(_to_gl_transform(pose))
        for visual, item in self.target_mesh_items:
            pose = target_poses[visual.link] @ visual.origin
            item.setTransform(_to_gl_transform(pose))

        joint_frames = self.model.joint_frame_poses(self.current_angles)
        joint_xyz = np.asarray([joint_frames[f"joint{i}"][:3, 3] for i in range(1, 7)])
        self.joint_points.setData(pos=joint_xyz, size=8, color=(1.0, 0.75, 0.1, 1.0), pxMode=True)

        tcp = self.model.tcp_pose(self.current_angles)
        target_tcp = self.model.tcp_pose(self.target_angles)
        p = tcp[:3, 3]
        tool_transform = _to_gl_transform(tcp)
        for _part, item in self.tool_items:
            item.setTransform(tool_transform)
        target_tool_transform = _to_gl_transform(target_tcp)
        for _part, item in self.target_tool_items:
            item.setTransform(target_tool_transform)

        axis_len = 0.05
        for axis_index, line in enumerate(self.tcp_axes):
            endpoint = p + tcp[:3, axis_index] * axis_len
            line.setData(pos=np.vstack([p, endpoint]))

        roll, pitch, yaw = rotation_to_rpy_deg(tcp[:3, :3])
        self.tcp_position.setText(f"X {p[0]*1000:8.1f} mm\nY {p[1]*1000:8.1f} mm\nZ {p[2]*1000:8.1f} mm")
        self.tcp_orientation.setText(f"R {roll:8.1f} deg\nP {pitch:8.1f} deg\nY {yaw:8.1f} deg")
        if sync_target:
            self._set_cartesian_target_m(target_tcp[:3, 3])

    def closeEvent(self, event):
        self._stop_move()
        self.view.close()
        super().closeEvent(event)


class DemoMotion(QtCore.QObject):
    def __init__(self, viewer: VP6242Viewer):
        super().__init__(viewer)
        self.viewer = viewer
        self.t = 0.0
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(30)

    def tick(self):
        self.t += 0.03
        j3 = self.viewer.model.joint_by_name["joint3"]
        j3_mid = (j3.lower_deg + j3.upper_deg) / 2
        self.viewer.set_joint_angles_deg(
            [
                70 * math.sin(self.t * 0.7),
                45 * math.sin(self.t * 0.5),
                j3_mid + 45 * math.sin(self.t * 0.4),
                80 * math.sin(self.t * 0.9),
                55 * math.sin(self.t * 0.6),
                150 * math.sin(self.t * 0.8),
            ],
            update_current=True,
        )


def main() -> int:
    parser = argparse.ArgumentParser(description="Ultra Control standalone DENSO VP-6242 control viewer")
    parser.add_argument("--demo-motion", action="store_true", help="Animate joints automatically")
    parser.add_argument("--model-dir", type=Path, default=None, help="Use an existing local model directory")
    args = parser.parse_args()

    app = QtWidgets.QApplication(sys.argv)
    app.setApplicationName("Ultra Control")

    try:
        model_root = args.model_dir or ensure_model()
        model = VP6242Model(Path(model_root) / "vp6242.urdf")
    except Exception as exc:
        QtWidgets.QMessageBox.critical(
            None,
            "Could not load VP-6242 model",
            f"{exc}\n\n"
            "The first launch needs internet access to download the public VP-6242 URDF and DAE files.\n"
            f"Source: {SOURCE_PAGE}",
        )
        return 1

    window = VP6242Viewer(model)
    window.show()
    if args.demo_motion:
        window._demo_motion = DemoMotion(window)
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
