"""Ultra-style RC7 control window. Network work remains in RobotWorker."""
from __future__ import annotations
from collections import deque
import logging
import re
import time
from PySide6.QtCore import QThread, QTimer, QUrl, Signal, Slot, Qt, QSignalBlocker
from PySide6.QtGui import QDesktopServices
import numpy as np
from PySide6.QtWidgets import (QMainWindow, QWidget, QHBoxLayout, QVBoxLayout, QGridLayout,
    QGroupBox, QLabel, QLineEdit, QSpinBox, QDoubleSpinBox, QPushButton, QCheckBox,
    QComboBox, QScrollArea, QSlider, QSplitter, QToolButton, QTabWidget, QTableWidget,
    QTableWidgetItem, QHeaderView, QAbstractItemView)
from .. import config
from ..logging_setup import LOG_FILE
from ..robot.robot_worker import RobotWorker
from ..robot.collision import SelfCollisionChecker
from .robot_view import RobotView
from .reachability import ReachabilityWorker
from .point_paths import tool_path_mm
from .plotter_tab import PlotterTab
from .test_tab import TestTab

LOG = logging.getLogger(__name__)
STATUS_HISTORY = 10
SEQUENCE_REACHED_DEG = 0.1  # Every joint within this of the point before moving on.
# MotionComp can report completion while the servos are still settling; the next
# move is only sent once two consecutive samples agree within SEQUENCE_STILL_DEG.
SEQUENCE_STILL_DEG = 0.01
SEQUENCE_SETTLE_S = 2.0
# Settling needs two samples after MotionComp; polling fast during runs keeps the
# robot from standing still between moves. The Polling setting applies again after.
RUN_POLL_HZ = 20
CONTINUOUS_LOOKAHEAD = 2  # Continuous motion: one move waiting at the RC7, the next being sent.
WARNING_WORDS = re.compile(r"reject|fail|error|blocked|uncertain|unavailable|cancel|lost", re.IGNORECASE)
PATH_TYPES = (("Joint (arc)", "joint"), ("Linear (straight line)", "linear"))


class Light(QLabel):
    def __init__(self, text):
        super().__init__(text)
        self.set(False)
    def set(self, on, unknown=False):
        color = "#e0a000" if unknown else ("#29a34a" if on else "#8a2525")
        self.setStyleSheet(f"color: white; background:{color}; border-radius:8px; padding:3px 8px")


class FeedbackToggle(QPushButton):
    """A toggle whose checked state changes only with controller feedback."""
    def __init__(self, label):
        super().__init__(label)
        self.setCheckable(True)
        self.setStyleSheet("QPushButton { padding: 6px 10px; border-radius: 10px; "
                           "border: 1px solid #777; } "
                           "QPushButton:checked { background: #247c42; color: white; } "
                           "QPushButton:disabled { color: #888; }")

    def nextCheckState(self):
        pass


class UltraWindow(QMainWindow):
    connect_requested = Signal(str, int, int); disconnect_requested = Signal(); rate_requested = Signal(int)
    robs_slave_requested = Signal(bool); motor_requested = Signal(bool)
    # Continuous motion: first move of a chain; also every arc move (last value: via joints or None).
    blend_move_requested = Signal(object, float, str, bool, object, object)  # ..., via, speed share
    # Continuous motion: following moves (target, previous target, speed, path, blend, via).
    queue_move_requested = Signal(object, object, float, str, bool, object, object)
    move_requested = Signal(object, float, str); halt_requested = Signal(); shutdown_requested = Signal()
    collision_guard_requested = Signal(bool)
    acceleration_requested = Signal(object)  # Percent, or None for automatic.
    prechecked_requested = Signal(object)    # Targets whose path was checked in advance.
    spline_prepare_requested = Signal(object)  # Free curve points to define ahead of their move.

    def __init__(self, client, mock=False):
        super().__init__(); self.client = client; self.mock = mock
        self.state = "Disconnected"; self.snapshot = None; self.have_state = False; self.move_pending = False
        self.start_pending = False; self.motor_pending = False; self.closing = False; self.editing_xyz = False; self.targets_initialized = False
        self.reach_thread = None
        self.reach_valid = False
        self._collision_checker = None
        self._collision_setup_error = ""
        self._collision_check_error = ""
        self._collision_pairs = ()
        self.sequence = None  # Active point run: joints, names, index, repeat, phase.
        self.setWindowTitle("Ultra Control — DENSO RC7M VP-6242E" + (" [MOCK]" if mock else "")); self.resize(1450, 900)
        self._build(); self._start_worker()
        # Needs the worker for its signals; built after it.
        self.test_tab = TestTab(self)
        self.tabs.addTab(self.test_tab, "Test")
        self.set_status("Disconnected")

    def _build(self):
        root = QWidget(); layout = QHBoxLayout(root); layout.setContentsMargins(8, 8, 8, 8); self.setCentralWidget(root)
        # Movable divider between the 3D view and the right-hand panel (saved as MAIN_SPLITTER_SIZES).
        self.splitter = QSplitter(Qt.Horizontal); self.splitter.setChildrenCollapsible(False)
        self.splitter.setHandleWidth(6); layout.addWidget(self.splitter)
        self.robot_view = RobotView(); self.splitter.addWidget(self.robot_view)
        try:
            self._collision_checker = SelfCollisionChecker(self.robot_view.model)
        except Exception as exc:
            self._collision_setup_error = str(exc)
        scroll = QScrollArea(); scroll.setWidgetResizable(True); panel = QWidget(); self.right = QVBoxLayout(panel); scroll.setWidget(panel); scroll.setMinimumWidth(440); self.splitter.addWidget(scroll)
        self.splitter.setStretchFactor(0, 3); self.splitter.setStretchFactor(1, 2)
        sizes = getattr(config, "MAIN_SPLITTER_SIZES", None)
        if isinstance(sizes, list) and len(sizes) == 2 and all(isinstance(v, int) and v > 0 for v in sizes):
            self.splitter.setSizes(sizes)
        self._connection_box()
        self.tabs = QTabWidget(); self.right.addWidget(self.tabs)
        self._tool_box(); self._motion_box(); self._joint_box(); self._points_box(); self._view_settings()
        self.right.addWidget(self.motion_box)
        self.right.addStretch()
        self._status_bar()
        # Built last: it reports through the status bar while restoring the saved drawing.
        self.plotter = PlotterTab(self)
        self.tabs.addTab(self.plotter, "Plotter")

    def _status_bar(self):
        """Latest message on the left; controller state and log access on the right."""
        bar = self.statusBar()
        self.recent_messages = deque(maxlen=STATUS_HISTORY)
        self.status_message = QLabel()
        self.status_message.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.status_message.setMinimumWidth(1)
        bar.addWidget(self.status_message, 1)
        self.controller_state = QLabel("Controller: Disconnected")
        bar.addPermanentWidget(self.controller_state)
        self.open_log = QToolButton(); self.open_log.setText("Open log folder")
        self.open_log.setToolTip(f"Full application log (10 MB max): {LOG_FILE}")
        self.open_log.clicked.connect(
            lambda: QDesktopServices.openUrl(QUrl.fromLocalFile(str(LOG_FILE.parent))))
        bar.addPermanentWidget(self.open_log)

    def _connection_box(self):
        box = QGroupBox("Connection and controller state"); g = QGridLayout(box)
        self.ip = QLineEdit(config.CONTROLLER_IP); self.port = QSpinBox(); self.port.setRange(1,65535); self.port.setValue(config.CONTROLLER_PORT)
        self.connection_button = QPushButton("Connect")
        g.addWidget(QLabel("IP / host"),0,0); g.addWidget(self.ip,0,1); g.addWidget(QLabel("Port"),0,2); g.addWidget(self.port,0,3)
        g.addWidget(self.connection_button,0,4)
        self.motor_toggle = FeedbackToggle("Motors: Unknown")
        self.slave_toggle = FeedbackToggle("RobSlave: Unknown")
        self.safety_light = Light("Safety: Unknown")
        row = QHBoxLayout()
        row.addWidget(self.motor_toggle); row.addWidget(self.slave_toggle); row.addWidget(self.safety_light)
        g.addLayout(row,1,0,1,5)
        self.motor_toggle.clicked.connect(lambda: self.request_motor(not self.motor_toggle.isChecked()))
        self.slave_toggle.clicked.connect(lambda: self.request_slave(not self.slave_toggle.isChecked()))
        self.rate=QSpinBox(); self.rate.setRange(1,20); self.rate.setValue(config.POLL_HZ); self.rate.setSuffix(" Hz")
        g.addWidget(QLabel("Polling"),2,0); g.addWidget(self.rate,2,1)
        self.rate.valueChanged.connect(self.rate_requested.emit)
        self.right.addWidget(box); self.connection_button.clicked.connect(self.toggle_connection)

    def _tool_box(self):
        box = QWidget(); g = QGridLayout(box)
        g.addWidget(QLabel("Tool head position on the J6 flange (flange frame)."), 2, 0, 1, 6)
        g.setRowStretch(3, 1)
        self.cartesian_at_tool = QCheckBox("Cartesian target at tool head (off: J6 flange)")
        self.cartesian_at_tool.setChecked(bool(getattr(config, "CARTESIAN_TARGET_AT_TOOL", True)))
        self.cartesian_at_tool.setToolTip(
            "On: X/Y/Z, inverse kinematics and the reachable area use the tool head. "
            "Off: they use the end of J6. Moves are always sent as joint angles.")
        g.addWidget(self.cartesian_at_tool, 0, 0, 1, 6)
        offset = getattr(config, "TOOL_OFFSET_MM", [0.0, 100.0, 50.0])
        self.tool_offset = []
        for i, (axis, value) in enumerate(zip("XYZ", offset)):
            spin = QDoubleSpinBox(); spin.setRange(-500, 500); spin.setDecimals(1); spin.setSuffix(" mm")
            spin.setValue(float(value)); spin.setAccessibleName(f"Tool offset {axis}")
            spin.setToolTip(f"Tool head position along the J6 flange {axis} axis.")
            g.addWidget(QLabel(f"Tool {axis}"), 1, i * 2); g.addWidget(spin, 1, i * 2 + 1)
            self.tool_offset.append(spin)
        self.tabs.addTab(box, "Tool settings")
        self.robot_view.set_tool(self.tool_offset_mm(), self.cartesian_at_tool.isChecked())
        self.cartesian_at_tool.toggled.connect(self._tool_changed)
        for spin in self.tool_offset:
            spin.valueChanged.connect(self._tool_changed)

    def tool_offset_mm(self):
        return [spin.value() for spin in self.tool_offset]

    def _cartesian_reference(self):
        return "tool head" if self.cartesian_at_tool.isChecked() else "J6 flange"

    def _tool_changed(self, *_):
        # Keep the joint target; only the Cartesian reference point moves.
        self.robot_view.set_tool(self.tool_offset_mm(), self.cartesian_at_tool.isChecked())
        self.cartesian_label.setText(f"Cartesian target at {self._cartesian_reference()} (preview / inverse kinematics)")
        self._sync_xyz_from_target()
        self.invalidate_reachable_area()
        self._schedule_points_view()
        if hasattr(self, "plotter"):
            self.plotter.invalidate_track()

    def _joint_box(self):
        box=QWidget(); g=QGridLayout(box); self.joint_spins=[]; self.joint_sliders=[]; self.actual_joint=[]
        for column, title in enumerate(("", "Min", "Slider", "Max", "Target", "Actual")):
            g.addWidget(QLabel(title),0,column)
        for i,(low,high) in enumerate(config.JOINT_LIMITS.values()):
            spin=QDoubleSpinBox(); spin.setRange(low,high); spin.setDecimals(2); spin.setSuffix(" °")
            slider=QSlider(Qt.Horizontal); slider.setRange(round(low*10),round(high*10)); slider.setSingleStep(1); slider.setPageStep(50)
            slider.setValue(round(spin.value()*10)); self.joint_sliders.append(slider)
            actual=QLineEdit("—"); actual.setReadOnly(True)
            slider.valueChanged.connect(lambda value,s=spin: s.setValue(value/10)); spin.valueChanged.connect(lambda value,s=slider: self._sync_slider(s,value))
            spin.valueChanged.connect(self.target_changed); self.joint_spins.append(spin); self.actual_joint.append(actual)
            minimum=QLabel(f"{low:g}°"); minimum.setStyleSheet("color:#777")
            maximum=QLabel(f"{high:g}°"); maximum.setStyleSheet("color:#777")
            g.addWidget(QLabel(f"J{i+1}"),i+1,0); g.addWidget(minimum,i+1,1); g.addWidget(slider,i+1,2); g.addWidget(maximum,i+1,3); g.addWidget(spin,i+1,4); g.addWidget(actual,i+1,5)
        self._cartesian_controls(g)
        self.copy_actual=QPushButton("Copy actual \u2192 target")
        g.addWidget(self.copy_actual,14,0,1,3)
        self.copy_actual.clicked.connect(self.copy_actual_targets)
        g.setRowStretch(15, 1)
        self.tabs.addTab(box, "Angles && target")
        self.robot_view.set_target([spin.value() for spin in self.joint_spins])
        self._sync_xyz_from_target()
        self._refresh_collision_preview()

    def _motion_box(self):
        """Motion settings shared by the Angles & target and Points tabs."""
        self.motion_box=QGroupBox("Motion"); g=QGridLayout(self.motion_box)
        self.path_type=QComboBox()
        for label, value in PATH_TYPES: self.path_type.addItem(label, value)
        index=self.path_type.findData(getattr(config, "PATH_TYPE", "joint"))
        self.path_type.setCurrentIndex(max(0, index))
        self.path_type.setToolTip(
            "Joint (arc): every joint moves together; the tool follows a curve.\n"
            "Linear: the controller moves its active tool point in a straight line "
            "(J6 flange with controller Tool0, not this app's tool offset). "
            "Can be rejected near singularities or joint limits.")
        g.addWidget(QLabel("Path type"),0,0); g.addWidget(self.path_type,0,1,1,3)
        self.speed=QDoubleSpinBox(); self.speed.setRange(.1,config.MAX_MOTION_SPEED_PERCENT); self.speed.setValue(config.DEFAULT_SPEED_PERCENT); self.speed.setSuffix(" %")
        g.addWidget(QLabel("Speed limit"),1,0); g.addWidget(self.speed,1,1)
        self.execute=QPushButton("Move to target")
        g.addWidget(self.execute,1,2,2,2)
        self.acceleration=QSpinBox(); self.acceleration.setRange(0,100); self.acceleration.setSuffix(" %")
        self.acceleration.setSpecialValueText("Auto (speed²/100)")
        self.acceleration.setValue(int(getattr(config, "ACCELERATION_PERCENT", 50)))
        self.acceleration.setToolTip(
            "External acceleration and deceleration for every move, sent with the speed.\n"
            "Auto (0): the controller's default, speed² / 100 — only 1% at 10% speed, which makes\n"
            "short moves very slow. Measured: an 8-move plotter curve at 10% speed took 3.05 s on Auto\n"
            "and 0.78 s at 50%. Higher values make starts and stops more abrupt.")
        g.addWidget(QLabel("Acceleration"),2,0); g.addWidget(self.acceleration,2,1)
        self.readiness=QLabel("Connect to read readiness"); self.readiness.setWordWrap(True)
        g.addWidget(self.readiness,3,0,1,4)
        self.self_collision_guard = QCheckBox("Self-collision guard (approximate)")
        self.self_collision_guard.setChecked(config.SELF_COLLISION_GUARD_ENABLED)
        self.self_collision_guard.setToolTip(
            "Block suspected self-collisions using padded convex link envelopes and a sampled joint path. "
            "Adjacent links, tooling and surroundings are excluded; controller motion may differ. "
            "This is an additional model check, not a safety guarantee.")
        self.self_collision_guard.toggled.connect(self._collision_guard_changed)
        g.addWidget(self.self_collision_guard,4,0,1,4)
        self.collision_status = QLabel()
        self.collision_status.setWordWrap(True)
        g.addWidget(self.collision_status,5,0,1,4)
        self.execute.clicked.connect(self.move_or_stop)

    def _points_box(self):
        # Coalesce edits (typing, add/delete, tool or restriction changes) into one redraw.
        self.points_view_timer = QTimer(self); self.points_view_timer.setSingleShot(True)
        self.points_view_timer.setInterval(80)
        self.points_view_timer.timeout.connect(self.refresh_points_view)
        page=QWidget(); v=QVBoxLayout(page)
        note=QLabel("Tool-head positions in robot coordinates (mm). Orientation follows the "
                    "Restrictions setting on the Angles & target tab.")
        note.setWordWrap(True); note.setStyleSheet("color:#777"); v.addWidget(note)
        self.points_table=QTableWidget(0, 4)
        self.points_table.setHorizontalHeaderLabels(["Name", "X (mm)", "Y (mm)", "Z (mm)"])
        self.points_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.points_table.verticalHeader().setVisible(False)
        self.points_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.points_table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.points_table.setMinimumHeight(170)
        v.addWidget(self.points_table)
        edit=QGridLayout(); v.addLayout(edit)
        self.add_point=QPushButton("Add from target"); self.add_point.setToolTip(
            "Add the current target's tool-head position as a new point.")
        self.update_point=QPushButton("Set selected from target")
        self.preview_point=QPushButton("Show selected as target"); self.preview_point.setToolTip(
            "Solve the selected point with inverse kinematics and show it as the target (no motion).")
        self.delete_point=QPushButton("Delete")
        self.point_up=QPushButton("Move up"); self.point_down=QPushButton("Move down")
        for i, button in enumerate((self.add_point, self.update_point, self.preview_point,
                                    self.delete_point, self.point_up, self.point_down)):
            edit.addWidget(button, i // 3, i % 3)
        run=QGroupBox("Move to points"); r=QGridLayout(run); v.addWidget(run)
        self.go_point=QPushButton("Go to selected")
        self.run_points=QPushButton("Run all once")
        self.cycle_points=QPushButton("Cycle all")
        self.cycle_points.setToolTip("Repeat all points in order until Stop.")
        r.addWidget(self.go_point,0,0); r.addWidget(self.run_points,0,1); r.addWidget(self.cycle_points,0,2)
        self.sequence_status=QLabel("Path type and speed are set under Motion. Stop ends a run.")
        self.sequence_status.setWordWrap(True)
        r.addWidget(self.sequence_status,1,0,1,3)
        v.addStretch()
        self.tabs.addTab(page, "Points")
        for point in getattr(config, "POINTS", []) or []:
            try:
                self._append_point(str(point["name"]), [float(point[k]) for k in ("x", "y", "z")])
            except (KeyError, TypeError, ValueError):
                LOG.warning("Ignoring invalid saved point: %r", point)
        self.add_point.clicked.connect(self.add_point_from_target)
        self.update_point.clicked.connect(self.update_point_from_target)
        self.preview_point.clicked.connect(self.preview_selected_point)
        self.delete_point.clicked.connect(self.delete_selected_point)
        self.point_up.clicked.connect(lambda: self.move_selected_point(-1))
        self.point_down.clicked.connect(lambda: self.move_selected_point(1))
        self.go_point.clicked.connect(lambda: self.start_sequence(selected_only=True))
        self.run_points.clicked.connect(lambda: self.start_sequence())
        self.cycle_points.clicked.connect(self.cycle_or_stop)
        self.points_table.itemSelectionChanged.connect(self._update_controls)
        self.points_table.itemChanged.connect(self._schedule_points_view)  # Renamed point.
        self.points_table.model().rowsRemoved.connect(self._schedule_points_view)
        self.path_type.currentIndexChanged.connect(self._schedule_points_view)
        self.axis_down.currentIndexChanged.connect(self._schedule_points_view)

    # ----- Points -----
    def _append_point(self, name, xyz, row=None):
        table = self.points_table
        row = table.rowCount() if row is None else row
        table.insertRow(row)
        table.setItem(row, 0, QTableWidgetItem(name))
        for column, value in enumerate(xyz, 1):
            spin = QDoubleSpinBox(); spin.setRange(-650, 900); spin.setDecimals(1)
            spin.setFrame(False); spin.setValue(value)
            spin.setAccessibleName(f"Point {name} {'XYZ'[column - 1]}")
            spin.valueChanged.connect(self._schedule_points_view)
            table.setCellWidget(row, column, spin)
        self._schedule_points_view()
        return row

    def points(self):
        """[(name, [x, y, z] mm)] in table order."""
        table = self.points_table
        result = []
        for row in range(table.rowCount()):
            item = table.item(row, 0)
            result.append(((item.text().strip() if item else "") or f"#{row + 1}",
                           [table.cellWidget(row, c).value() for c in (1, 2, 3)]))
        return result

    def _next_point_name(self):
        used = {name for name, _ in self.points()}
        for index in range(1, 10_000):
            name, n = "", index
            while n:
                n, rest = divmod(n - 1, 26)
                name = chr(65 + rest) + name
            if name not in used:
                return name
        return f"P{len(used) + 1}"

    def _target_tool_xyz_mm(self):
        pose = self.robot_view.model.tcp_pose(self.robot_view.target, self.robot_view.tool_offset)
        return [round(float(v), 1) for v in pose[:3, 3] * 1000.0]

    def _selected_point_row(self):
        rows = self.points_table.selectionModel().selectedRows()
        return rows[0].row() if rows else None

    def add_point_from_target(self):
        name = self._next_point_name()
        row = self._append_point(name, self._target_tool_xyz_mm())
        self.points_table.selectRow(row)
        self.message(f"Point {name} added at {self._target_tool_xyz_mm()} mm")

    def update_point_from_target(self):
        row = self._selected_point_row()
        if row is None:
            return
        for column, value in enumerate(self._target_tool_xyz_mm(), 1):
            self.points_table.cellWidget(row, column).setValue(value)
        self.message(f"Point {self.points()[row][0]} set to {self._target_tool_xyz_mm()} mm")

    def delete_selected_point(self):
        row = self._selected_point_row()
        if row is not None:
            name = self.points()[row][0]
            self.points_table.removeRow(row)
            self.message(f"Point {name} deleted")

    def move_selected_point(self, step):
        row = self._selected_point_row()
        if row is None or not 0 <= row + step < self.points_table.rowCount():
            return
        name, xyz = self.points()[row]
        self.points_table.removeRow(row)
        self.points_table.selectRow(self._append_point(name, xyz, row + step))

    def _solve_point(self, name, xyz, start):
        """(joint values, joint dict) for one tool-head point; ValueError if unreachable."""
        solution = self.robot_view.model.solve_tcp_ik(
            np.asarray(xyz, dtype=float) / 1000.0, start,
            down_axis=self.selected_down_axis(), tool_offset=self.robot_view.tool_offset)
        if not solution.converged:
            raise ValueError(f"point {name} is not reachable with '{self.axis_down.currentText()}' "
                             f"({solution.position_error * 1000:.1f} mm, "
                             f"{solution.orientation_error_deg:.1f}° off)")
        values = [solution.joint_deg[f"joint{i}"] for i in range(1, 7)]
        for i, value in enumerate(values, 1):
            low, high = config.JOINT_LIMITS[f"J{i}"]
            if not low <= value <= high:
                raise ValueError(f"point {name} needs J{i} = {value:.1f}° outside [{low:g}, {high:g}]")
        return values, solution.joint_deg

    def _solve_points(self, points, seed):
        """Joint targets for tool-head points; raises ValueError naming an unreachable point."""
        joints, start = [], {f"joint{i}": float(v) for i, v in enumerate(seed[:6], 1)}
        for name, xyz in points:
            values, start = self._solve_point(name, xyz, start)
            joints.append(values)
        return joints

    def _run_seed(self):
        """Start pose for solving points: live feedback, else the target."""
        return self.snapshot.joints if self.snapshot else [s.value() for s in self.joint_spins]

    def _schedule_points_view(self, *_):
        if hasattr(self, "points_view_timer"):
            self.points_view_timer.start()

    def refresh_points_view(self):
        """Draw the points and the model's estimate of the path between consecutive ones.

        Points are solved the same way as a run (same seed chain and restriction); an
        unreachable point is drawn red and the segments to and from it are left out.
        """
        points = self.points()
        start = {f"joint{i}": float(v) for i, v in enumerate(self._run_seed()[:6], 1)}
        solved = []
        for name, xyz in points:
            try:
                values, start = self._solve_point(name, xyz, start)
            except ValueError:
                values = None
            solved.append(values)
        path = self.path_type.currentData()
        segments = []
        for a, b in zip(solved, solved[1:]):
            if a is not None and b is not None:
                try:
                    segments.append(tool_path_mm(self.robot_view.model, a, b, self.robot_view.tool_offset, path))
                except ValueError as exc:
                    LOG.warning("Point path not drawn: %s", exc)
        self.robot_view.set_points([xyz for _, xyz in points], [name for name, _ in points],
                                   [values is not None for values in solved], segments)

    def preview_selected_point(self):
        row = self._selected_point_row()
        if row is None:
            return
        point = self.points()[row]
        try:
            joints = self._solve_points([point], [s.value() for s in self.joint_spins])[0]
        except ValueError as exc:
            self.message(f"Preview rejected: {exc}")
            return
        self._show_joint_target(joints)
        self.message(f"Target set to point {point[0]} (preview only)")

    def _show_joint_target(self, joints):
        """Show joint targets without changing the selected restriction."""
        for spin, slider, value in zip(self.joint_spins, self.joint_sliders, joints):
            with QSignalBlocker(spin):
                spin.setValue(value)
            self._sync_slider(slider, spin.value())
        self.robot_view.set_target([s.value() for s in self.joint_spins])
        self._sync_xyz_from_target()
        self._refresh_collision_preview()
        self._update_controls()

    def start_sequence(self, selected_only=False, repeat=False):
        if self.sequence is not None or not self._can_run:
            return
        points = self.points()
        if selected_only:
            row = self._selected_point_row()
            if row is None:
                self.message("Select a point first")
                return
            points = [points[row]]
        if not points:
            self.message("Add points first")
            return
        try:
            joints = self._solve_points(points, self._run_seed())
        except ValueError as exc:
            self.message(f"Run rejected: {exc}; no move sent")
            return
        self._schedule_points_view()  # Redraw from the same start pose as this run.
        self.plotter.stop_simulation()
        kind = "Cycle" if repeat else "Run" if len(points) > 1 else "Go to"
        self.sequence = {"names": [name for name, _ in points], "joints": joints, "index": 0,
                         "repeat": repeat, "cycle": 1, "phase": "idle", "kind": kind, "moved": False}
        self.message(f"{kind}: {', '.join(self.sequence['names'])} "
                     f"({self.path_type.currentText()}, {self.speed.value():g}%)")
        self._send_sequence_move()

    def start_moves(self, kind, names, joints, paths, status_label, on_move=None, blends=None,
                    prechecked=False, trust_motion_complete=False, vias=None, speed=None,
                    acceleration=None, shares=None, aheads=None):
        """Run joint targets in order, each with its own path type (used by the plotter).
        Path "arc" moves need vias[i]: the joint position the arc passes through. Path
        "spline" moves (Move S) need vias[i]: the joint points of the free curve, from
        the previous target to this one; the next curve is defined while a move runs.

        speed (%) and acceleration (%, 0 = automatic) replace the Speed limit and
        Acceleration settings for this run only. shares[i] (%, linear and arc moves)
        slows move i to speed x share / 100 (None = full speed).

        Uses the same engine as point runs: every move waits until the robot has
        settled on its target, and Stop, a rejected move or lost feedback ends the run.
        on_move(index) is called when the robot starts each move.

        prechecked: the path through moves 1.. was self-collision checked in advance
        (the first move, from the live pose, is still checked by the worker).
        trust_motion_complete: advance as soon as the controller reports the move
        complete (MotionComp), without waiting for the reported pose to settle; the
        pose feedback lags the controller by about 70 ms.

        blends[i] (continuous motion) lets move i pass into move i + 1: the next move
        is sent while move i runs, and at most one move waits behind the running one.
        A chain of blended moves ends with a normal move that settles on its target.
        aheads[i]: move i stops on its target, but move i + 1 is sent while it runs, so
        the arm starts it without waiting for the app.
        """
        if self.sequence is not None or not self._can_run:
            self.message(f"{kind} rejected: controller not ready or another run is active")
            return False
        if not joints:
            return False
        self.plotter.stop_simulation()
        self.sequence = {"names": list(names), "joints": [list(j) for j in joints], "paths": list(paths),
                         "index": 0, "repeat": False, "cycle": 1, "phase": "idle", "kind": kind,
                         "moved": False, "noun": "", "status": status_label, "on_move": on_move,
                         "blends": list(blends) if blends and any(blends) else None,
                         "aheads": list(aheads) if aheads and any(aheads) else None,
                         "trust_comp": trust_motion_complete, "prechecked": prechecked,
                         "vias": list(vias) if vias else [None] * len(joints),
                         "speed": float(speed) if speed is not None else self.speed.value(),
                         "shares": list(shares) if shares and any(v is not None for v in shares) else None,
                         "restore_acceleration": acceleration is not None}
        if acceleration is not None:
            self.acceleration_requested.emit(float(acceleration) if acceleration else None)
        if prechecked:
            self.prechecked_requested.emit([tuple(j) for j in joints[1:]])
        continuous = ", continuous" if self.sequence["blends"] else ""
        self.message(f"{kind}: {len(joints)} moves ({self.sequence['speed']:g}%{continuous})")
        self._send_sequence_move()
        return True

    @staticmethod
    def _step_name(seq):
        return f"{seq.get('noun', 'point ')}{seq['names'][seq['index']]}"

    def _send_sequence_move(self):
        seq = self.sequence
        joints = seq["joints"][seq["index"]]
        if seq.get("on_move"):
            seq["on_move"](seq["index"])
        self._show_joint_target(joints)
        # Already at this point (duplicate point, Go to the current point, one-point
        # cycle): the controller would reject a zero-length move, so count it as reached.
        # A closed free curve ends where it starts but is not a zero-length move.
        closed_curve = (seq.get("paths") or [None] * (seq["index"] + 1))[seq["index"]] == "spline"
        if not closed_curve and self.snapshot and                 max(abs(a - b) for a, b in zip(self.snapshot.joints[:6], joints)) < 0.01:
            self._advance_sequence()
            return
        if not self._can_run:
            self.stop_sequence(f"stopped before {self._step_name(seq)}: controller not ready "
                               f"({self.readiness.text()})")
            return
        if not seq.get("fast_poll") and self.rate.value() < RUN_POLL_HZ:
            seq["fast_poll"] = True
            self.rate_requested.emit(RUN_POLL_HZ)
        seq["phase"] = "sent"
        seq["moved"] = True
        seq["last_joints"] = None
        seq["sent"] = seq["index"]
        self._update_sequence_status()
        self.move_pending = True; self._update_controls()
        path = seq["paths"][seq["index"]] if "paths" in seq else self.path_type.currentData()
        blend = self._blends_after(seq, seq["index"])
        share = self._share(seq, seq["index"])
        speed = seq.get("speed", self.speed.value())
        if blend or path in ("arc", "spline") or share is not None:
            self.blend_move_requested.emit(tuple(joints), speed, path, blend,
                                           self._via(seq, seq["index"]), share)
        else:
            self.move_requested.emit(tuple(joints), speed, path)
        self._prepare_next_spline(seq, seq["index"])

    def _prepare_next_spline(self, seq, sent):
        """After move `sent` went out, define the next free curve while the arm runs, so
        it is ready when its move is sent. One curve ahead at most: the controller keeps
        three curves, and one may still be running while the next waits behind it."""
        paths = seq.get("paths") or ()
        following = next((i for i in range(sent + 1, len(paths)) if paths[i] == "spline"), None)
        if following is not None and following > seq.get("prepared", -1):
            seq["prepared"] = following
            self.spline_prepare_requested.emit(self._via(seq, following))

    @staticmethod
    def _via(seq, index):
        via = seq.get("vias", [None] * (index + 1))[index]
        if via is None:
            return None
        if (seq.get("paths") or [None] * (index + 1))[index] == "spline":
            return [tuple(point) for point in via]
        return tuple(via)

    @staticmethod
    def _share(seq, index):
        shares = seq.get("shares")
        return shares[index] if shares else None

    @staticmethod
    def _blends_after(seq, index):
        blends = seq.get("blends")
        return bool(blends and blends[index] and index + 1 < len(seq["joints"]))

    @classmethod
    def _queues_after(cls, seq, index):
        """Move index + 1 is sent while move `index` runs (blended or sent ahead)."""
        aheads = seq.get("aheads")
        return cls._blends_after(seq, index) or bool(aheads and aheads[index] and index + 1 < len(seq["joints"]))

    def _continue_chain(self):
        """Continuous motion: send the next move while the current one runs."""
        seq = self.sequence
        if seq is None or seq["phase"] not in ("moving", "settling") or self.move_pending:
            return
        sent = seq["sent"]
        # The RC7 holds one move behind the running one. The next is handed to the worker
        # already, which resends it while the controller is busy, so it goes out the
        # moment there is room, without waiting for a poll.
        if sent - seq["index"] >= CONTINUOUS_LOOKAHEAD or not self._queues_after(seq, sent):
            return
        following = sent + 1
        seq["sent"] = following
        seq["queue"] = "sending"
        self.move_pending = True; self._update_controls()
        self.queue_move_requested.emit(tuple(seq["joints"][following]), tuple(seq["joints"][sent]),
                                       seq.get("speed", self.speed.value()), seq["paths"][following],
                                       self._blends_after(seq, following), self._via(seq, following),
                                       self._share(seq, following))
        self._prepare_next_spline(seq, following)

    def _track_chain(self, joints):
        """Follow the robot through queued moves: it has started the next move once it
        is no farther from that move's target than the previous target is."""
        seq = self.sequence
        while seq["index"] < seq["sent"]:
            here, following = (np.asarray(seq["joints"][i][:6], float) for i in (seq["index"], seq["index"] + 1))
            if np.linalg.norm(np.asarray(joints[:6], float) - following) > np.linalg.norm(following - here) + 0.05:
                break
            seq["index"] += 1
            if seq.get("on_move"):
                seq["on_move"](seq["index"])
            self._show_joint_target(seq["joints"][seq["index"]])
            self._update_sequence_status()

    @Slot(bool)
    def move_result(self, accepted):
        seq = self.sequence
        if seq is None:
            return
        if seq.get("queue") == "sending":
            seq["queue"] = None
            if not accepted:
                # The running move still ends on its own target.
                self.stop_sequence(f"continuous move to {seq['names'][seq['sent']]} was rejected")
            return
        if seq["phase"] != "sent":
            return
        if accepted:
            seq["phase"] = "moving"
        else:
            self.stop_sequence(f"move to {self._step_name(seq)} was rejected")

    def _sequence_feedback(self, joints):
        """Advance once the robot has settled on the point after MotionComp."""
        seq = self.sequence
        if seq.get("trust_comp"):
            self._advance_sequence()  # MotionComp is the controller's completion signal.
            return
        target = seq["joints"][seq["index"]]
        error = max(abs(a - b) for a, b in zip(joints[:6], target))
        last, seq["last_joints"] = seq.get("last_joints"), tuple(joints[:6])
        still = last is not None and max(abs(a - b) for a, b in zip(joints[:6], last)) < SEQUENCE_STILL_DEG
        if error <= SEQUENCE_REACHED_DEG and still:
            self._advance_sequence()
            return
        if seq["phase"] == "moving":
            seq["phase"] = "settling"
            seq["settle_deadline"] = time.monotonic() + SEQUENCE_SETTLE_S
        elif time.monotonic() >= seq["settle_deadline"]:
            state = "still moving" if not still else f"off by {error:.2f}°"
            self.stop_sequence(f"{self._step_name(seq)} was not reached ({state})")

    def _advance_sequence(self):
        seq = self.sequence
        seq["index"] += 1
        if seq["index"] >= len(seq["joints"]):
            if not seq["repeat"]:
                self.stop_sequence("complete", warning=False)
                return
            if not seq["moved"]:
                # Every point equals the current pose: cycling would never move.
                self.stop_sequence("stopped: all points are at the current position")
                return
            seq["index"] = 0
            seq["cycle"] += 1
            seq["moved"] = False
        self._send_sequence_move()

    def stop_sequence(self, reason, warning=True):
        seq, self.sequence = self.sequence, None
        if seq is not None:
            if seq.get("fast_poll"):
                self.rate_requested.emit(self.rate.value())
            if seq.get("prechecked"):
                self.prechecked_requested.emit(None)
            if seq.get("restore_acceleration"):
                self._acceleration_changed(self.acceleration.value())
            text = f"{seq['kind']} {reason}"
            seq.get("status", self.sequence_status).setText(text)
            self.message(text, logging.WARNING if warning else logging.INFO)
            if hasattr(self, "plotter"):
                self.plotter.run_ended(seq["kind"], text, warning and reason != "stopped by user")
        self._update_controls()

    def _update_sequence_status(self):
        seq = self.sequence
        cycle = f", cycle {seq['cycle']}" if seq["repeat"] else ""
        seq.get("status", self.sequence_status).setText(
            f"{seq['kind']}: moving to {seq['names'][seq['index']]} "
            f"({seq['index'] + 1}/{len(seq['names'])}{cycle})")

    def _collision_guard_changed(self, enabled):
        self.invalidate_reachable_area()
        self._refresh_collision_preview()
        self.collision_guard_requested.emit(enabled)
        self._update_controls()

    def _refresh_collision_preview(self):
        self._collision_pairs = ()
        self._collision_check_error = ""
        if self.self_collision_guard.isChecked():
            try:
                if self._collision_checker is None:
                    raise ValueError(self._collision_setup_error or "Collision geometry unavailable")
                self._collision_pairs = self._collision_checker.collisions(
                    [spin.value() for spin in self.joint_spins])
            except Exception as exc:
                self._collision_check_error = str(exc)
            if self._collision_check_error:
                text = f"Move blocked: collision check unavailable ({self._collision_check_error})"
            elif self._collision_pairs:
                pairs = ", ".join(f"{a} / {b}" for a, b in self._collision_pairs)
                text = f"Move blocked: possible self-collision ({pairs})"
            else:
                text = "Target envelopes clear; path checked before Move. Tool / surroundings excluded."
        else:
            text = "Self-collision guard off."
        self.collision_status.setText(text)
        self.collision_status.setStyleSheet(
            "color: #e45b4a" if self._collision_pairs or self._collision_check_error else "")
        self.robot_view.set_target_collisions({link for pair in self._collision_pairs for link in pair})

    def _cartesian_controls(self, g):
        self.xyz=[]; self.xyz_sliders=[]
        self.cartesian_label = QLabel(f"Cartesian target at {self._cartesian_reference()} (preview / inverse kinematics)")
        g.addWidget(self.cartesian_label,7,0,1,6)
        for i,(axis,lo,hi) in enumerate((("X",-650,650),("Y",-650,650),("Z",-650,900))):
            spin=QDoubleSpinBox(); spin.setRange(lo,hi); spin.setDecimals(1); spin.setSuffix(" mm")
            slider=QSlider(Qt.Horizontal); slider.setRange(round(lo),round(hi)); slider.setSingleStep(1); slider.setPageStep(10)
            self.xyz_sliders.append(slider)
            slider.valueChanged.connect(lambda value,s=spin: s.setValue(float(value)))
            spin.valueChanged.connect(lambda value,s=slider: self._sync_cartesian_slider(s,value))
            spin.valueChanged.connect(self.cartesian_changed); self.xyz.append(spin)
            minimum=QLabel(f"{lo:g}"); minimum.setStyleSheet("color:#777")
            maximum=QLabel(f"{hi:g}"); maximum.setStyleSheet("color:#777")
            g.addWidget(QLabel(axis),i+8,0); g.addWidget(minimum,i+8,1); g.addWidget(slider,i+8,2); g.addWidget(maximum,i+8,3); g.addWidget(spin,i+8,4)
        self.axis_down=QComboBox(); self.axis_down.addItems(["None", "Tool Z down", "Tool X down", "Tool Y down"]); self.axis_down.currentIndexChanged.connect(self.cartesian_changed)
        with QSignalBlocker(self.axis_down):
            self.axis_down.setCurrentIndex(config.TOOL_DOWN_AXIS)
        g.addWidget(QLabel("Restrictions"),11,0,1,2); g.addWidget(self.axis_down,11,2,1,4)
        self.draw_reach = QPushButton("Draw reachable area")
        self.draw_reach.setToolTip(
            "Scan X/Y at the entered Z with the selected restriction. When the self-collision guard "
            "is enabled, include only poses that pass it. Paths are checked separately at Move.")
        self.clear_reach = QPushButton("Clear area")
        self.clear_reach.setEnabled(False)
        g.addWidget(self.draw_reach,12,0,1,4); g.addWidget(self.clear_reach,12,4,1,2)
        self.reach_status = QLabel("Reach preview: fixed Z, variable X/Y")
        self.reach_status.setWordWrap(True)
        g.addWidget(self.reach_status,13,0,1,6)
        self.draw_reach.clicked.connect(self.draw_reachable_area)
        self.clear_reach.clicked.connect(self.invalidate_reachable_area)
        self.xyz[2].valueChanged.connect(self.invalidate_reachable_area)
        self.axis_down.currentIndexChanged.connect(self.invalidate_reachable_area)

    def selected_down_axis(self):
        return (None, 2, 0, 1)[self.axis_down.currentIndex()]

    def invalidate_reachable_area(self, *_):
        self.reach_valid = False
        if self.reach_thread is not None:
            self.reach_thread.requestInterruption()
        self.robot_view.clear_reach_surface()
        self.clear_reach.setEnabled(False)
        self.reach_status.setText("Reach preview cleared. Draw again for the current Z / restriction / tool / collision guard.")

    def draw_reachable_area(self):
        if self.reach_thread is not None:
            self.invalidate_reachable_area()
            self.reach_status.setText("Cancelling reach calculation...")
            return
        self.robot_view.clear_reach_surface()
        self.clear_reach.setEnabled(False)
        check_collision = self.self_collision_guard.isChecked()
        if check_collision and self._collision_checker is None:
            self.reach_valid = False
            self.reach_status.setText(
                "Reach calculation blocked: self-collision guard unavailable. " + self._collision_setup_error)
            return
        self.reach_valid = True
        collision_mode = "self-collision guard ON" if check_collision else "self-collision guard OFF"
        self.reach_description = (f"{self._cartesian_reference()} Z = {self.xyz[2].value():.1f} mm / "
                                  f"{self.axis_down.currentText()} / {collision_mode}")
        self.reach_thread = ReachabilityWorker(
            self.robot_view.model, dict(config.JOINT_LIMITS), self.xyz[2].value(),
            self.robot_view.target, self.selected_down_axis(),
            tuple((spin.minimum(), spin.maximum()) for spin in self.xyz[:2]), self,
            check_self_collision=check_collision,
            collision_checker=self._collision_checker if check_collision else None,
            tool_offset=self.robot_view.cartesian_offset())
        self.reach_thread.progress.connect(self.reach_progress)
        self.reach_thread.result.connect(self.show_reachable_area)
        self.reach_thread.failed.connect(self.reach_failed)
        self.reach_thread.finished.connect(self.reach_finished)
        self.draw_reach.setText("Cancel calculation")
        self.reach_progress(0)
        self.reach_thread.start()

    @Slot(int)
    def reach_progress(self, percent):
        if self.reach_valid:
            self.reach_status.setText(f"Calculating {percent}%: {self.reach_description}")

    @Slot(object)
    def show_reachable_area(self, surface):
        if not self.reach_valid or self.closing:
            return
        self.robot_view.set_reach_surface(surface)
        count = int(surface.reachable.sum())
        self.clear_reach.setEnabled(bool(count))
        result = "Approximate reachable surface" if len(surface.faces) else (
            "Isolated reachable samples only" if count else "No reachable samples found")
        collision_note = ("pose self-collision checked; paths checked separately at Move; tool / surroundings excluded"
                          if surface.self_collision_checked else "collisions not checked")
        self.reach_status.setText(
            f"{result}: {self.reach_description}. "
            f"{surface.spacing_mm:g} mm grid; joint limits applied; {collision_note}.")

    @Slot(str)
    def reach_failed(self, message):
        if self.reach_valid and not self.closing:
            self.reach_status.setText(f"Reach calculation failed: {message}")

    @Slot()
    def reach_finished(self):
        thread = self.reach_thread
        self.reach_thread = None
        thread.deleteLater()
        self.draw_reach.setText("Draw reachable area")
        if self.reach_status.text() == "Cancelling reach calculation...":
            self.reach_status.setText("Reach calculation cancelled.")
        if self.closing:
            self.close()

    def _view_settings(self):
        self.show_joint_centers = QCheckBox("Show joint centers")
        self.show_tcp_axes = QCheckBox("Show TCP axes")
        self.show_joint_centers.setChecked(config.SHOW_JOINT_CENTERS)
        self.show_tcp_axes.setChecked(config.SHOW_TCP_AXES)
        self.robot_view.set_joint_centers_visible(config.SHOW_JOINT_CENTERS)
        self.robot_view.set_tcp_axes_visible(config.SHOW_TCP_AXES)
        self.show_joint_centers.setToolTip("Joint centers for the live robot and the dimmer target preview.")
        self.show_tcp_axes.setToolTip("Model TCP axes: X red, Y green, Z blue. Target preview axes are dimmer.")
        self.show_joint_centers.toggled.connect(self.robot_view.set_joint_centers_visible)
        self.show_tcp_axes.toggled.connect(self.robot_view.set_tcp_axes_visible)
        self.show_tool_axes = QCheckBox("Show tool axes")
        self.show_tool_axes.setChecked(bool(getattr(config, "SHOW_TOOL_AXES", True)))
        self.robot_view.set_tool_axes_visible(self.show_tool_axes.isChecked())
        self.show_tool_axes.setToolTip("Tool head axes (X red, Y green, Z blue) and a line from the J6 flange. "
                                       "Target preview axes are dimmer.")
        self.show_tool_axes.toggled.connect(self.robot_view.set_tool_axes_visible)
        self.robot_view.overlay_layout.insertWidget(0, self.show_joint_centers)
        self.robot_view.overlay_layout.insertWidget(1, self.show_tcp_axes)
        self.robot_view.overlay_layout.insertWidget(2, self.show_tool_axes)
        self.show_points = QCheckBox("Show points and path")
        self.show_points.setChecked(bool(getattr(config, "SHOW_POINTS", True)))
        self.robot_view.set_points_visible(self.show_points.isChecked())
        self.show_points.setToolTip("Points from the Points tab (orange; red if unreachable) and the model's "
                                    "estimate of the tool-head path between them for the selected path type.")
        self.show_points.toggled.connect(self.robot_view.set_points_visible)
        self.robot_view.overlay_layout.insertWidget(3, self.show_points)
        opacity_controls = QWidget()
        opacity_layout = QGridLayout(opacity_controls)
        opacity_layout.setContentsMargins(0, 0, 0, 0)
        self.live_opacity = QSlider(Qt.Horizontal)
        self.target_opacity = QSlider(Qt.Horizontal)
        for row, (name, slider, initial, setter) in enumerate((
                ("Live robot opacity", self.live_opacity, config.LIVE_ROBOT_OPACITY,
                 self.robot_view.set_live_opacity),
                ("Target preview opacity", self.target_opacity, config.TARGET_ROBOT_OPACITY,
                 self.robot_view.set_target_opacity))):
            slider.setRange(0, 100)
            slider.setValue(round(initial * 100))
            slider.setAccessibleName(name)
            slider.setToolTip("0% = invisible; 100% = opaque.")
            value_label = QLabel()
            value_label.setMinimumWidth(38)
            value_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)

            def update_opacity(value, apply=setter, label=value_label):
                label.setText(f"{value}%")
                apply(value / 100.0)

            slider.valueChanged.connect(update_opacity)
            update_opacity(slider.value())
            opacity_layout.addWidget(QLabel(name), row * 2, 0)
            opacity_layout.addWidget(value_label, row * 2, 1)
            opacity_layout.addWidget(slider, row * 2 + 1, 0, 1, 2)
        self.robot_view.overlay_layout.insertWidget(3, opacity_controls)

    def _acceleration_changed(self, value):
        # Applied when the next move or run sets the external speed.
        self.acceleration_requested.emit(float(value) if value else None)

    def _start_worker(self):
        self.thread=QThread(self); self.worker=RobotWorker(
            self.client, self._collision_checker, self.self_collision_guard.isChecked()); self.worker.moveToThread(self.thread)
        self.collision_guard_requested.connect(self.worker.set_collision_guard)
        self.acceleration_requested.connect(self.worker.set_acceleration)
        self.prechecked_requested.connect(self.worker.set_prechecked)
        self.spline_prepare_requested.connect(self.worker.prepare_spline)
        self.acceleration.valueChanged.connect(self._acceleration_changed)
        self._acceleration_changed(self.acceleration.value())
        self.move_requested.connect(self.worker.prepare_move, Qt.DirectConnection)
        self.blend_move_requested.connect(self.worker.prepare_move, Qt.DirectConnection)
        self.queue_move_requested.connect(self.worker.prepare_move, Qt.DirectConnection)
        self.blend_move_requested.connect(self.worker.move)
        self.queue_move_requested.connect(self.worker.queue_move)
        self.halt_requested.connect(self.worker.cancel_pending_move, Qt.DirectConnection)
        self.shutdown_requested.connect(self.worker.cancel_pending_move, Qt.DirectConnection)
        self.connect_requested.connect(self.worker.connect_robot); self.disconnect_requested.connect(self.worker.disconnect_robot); self.rate_requested.connect(self.worker.set_poll_hz); self.robs_slave_requested.connect(self.worker.set_robs_slave); self.motor_requested.connect(self.worker.set_motors); self.move_requested.connect(self.worker.move); self.halt_requested.connect(self.worker.halt); self.shutdown_requested.connect(self.worker.shutdown)
        self.worker.status.connect(self.set_status);self.worker.state.connect(self.show_state);self.worker.stale.connect(self.clear_state);self.worker.message.connect(self.message);self.worker.request_finished.connect(self.move_done);self.worker.move_result.connect(self.move_result);self.worker.robs_slave_finished.connect(self.slave_done);self.worker.motor_finished.connect(self.motor_done);self.thread.finished.connect(self.worker.deleteLater);self.thread.start()

    def _sync_slider(self, slider, value):
        with QSignalBlocker(slider): slider.setValue(round(value*10))
    def _sync_cartesian_slider(self, slider, value):
        with QSignalBlocker(slider): slider.setValue(round(value))
    def _sync_xyz_from_target(self):
        self.editing_xyz = True
        try:
            for spin, value in zip(self.xyz, self.robot_view.target_tcp_mm()):
                spin.setValue(float(value))
        finally:
            self.editing_xyz = False

    def target_changed(self):
        self.robot_view.set_target([s.value() for s in self.joint_spins])
        restriction_changed = self.axis_down.currentIndex() != 0
        with QSignalBlocker(self.axis_down):
            self.axis_down.setCurrentIndex(0)
        self._sync_xyz_from_target()
        if restriction_changed:
            self.invalidate_reachable_area()
        self._refresh_collision_preview()
        self._update_controls()

    def _copy_joint_targets(self, joints):
        for spin, slider, value in zip(self.joint_spins, self.joint_sliders, joints):
            with QSignalBlocker(spin):
                spin.setValue(value)
            self._sync_slider(slider, spin.value())
        self.target_changed()

    def cartesian_changed(self):
        if self.editing_xyz:return
        joints, solution=self.robot_view.solve_target_xyz_mm([x.value() for x in self.xyz], self.selected_down_axis())
        for spin,slider,value in zip(self.joint_spins,self.joint_sliders,joints):
            with QSignalBlocker(spin):spin.setValue(value)
            self._sync_slider(slider, spin.value())
        # Frequent while dragging sliders: shown in the status bar, kept out of the log file.
        if not solution.converged:self.message(f"Closest IK target: {solution.position_error*1000:.1f} mm residual", logging.DEBUG)
        self._refresh_collision_preview()
        self._update_controls()
    def toggle_connection(self):
        if self.state == "Connected":
            self.disconnect_robot()
        elif self.state in ("Disconnected", "Error"):
            self.connect_robot()
    def connect_robot(self): self.clear_state();self.set_status("Connecting");self.connect_requested.emit(self.ip.text().strip(),self.port.value(),self.rate.value())
    def disconnect_robot(self): self.set_status("Disconnecting");self.disconnect_requested.emit()
    def request_slave(self, enabled):
        self.start_pending=True;self._update_controls();self.robs_slave_requested.emit(enabled)
    def request_motor(self,on):
        self.motor_pending=True;self._update_controls();self.motor_requested.emit(on)
    def move_or_stop(self):
        if self.sequence is not None or self.move_pending or (
                self.snapshot and self.snapshot.motion and self.snapshot.motion.moving):
            self.stop()
        else:
            self.execute_target()

    def cycle_or_stop(self):
        if self.sequence is not None and self.sequence["repeat"]:
            self.stop()
        else:
            self.start_sequence(repeat=True)

    def execute_target(self):
        if self.execute.isEnabled():
            joints=tuple(s.value() for s in self.joint_spins)
            LOG.info("Move requested: target %s, %s, speed %g%%", [round(j, 2) for j in joints],
                     self.path_type.currentData(), self.speed.value())
            self.move_pending=True;self._update_controls();self.move_requested.emit(joints,self.speed.value(),self.path_type.currentData())
    def stop(self):
        self.stop_sequence("stopped by user")
        LOG.info("Stop requested by user")
        self.halt_requested.emit()
    def copy_actual_targets(self):
        if self.snapshot:
            self._copy_joint_targets(self.snapshot.joints)
    @Slot(str)
    def set_status(self,status):
        self.state=status;self.controller_state.setText(f"Controller: {status}")
        self.message(f"Controller {status.lower()}", logging.WARNING if status == "Error" else logging.INFO)
        if status != "Connected":
            self.stop_sequence(f"stopped: controller {status.lower()}")
        self._update_controls()
    @Slot(object)
    def show_state(self,state):
        self.snapshot=state;self.have_state=True; self.robot_view.set_current(state.joints)
        for field,value in zip(self.actual_joint,state.joints):field.setText(f"{value:.2f} °")
        if not self.targets_initialized:
            self._copy_joint_targets(state.joints)
            self.targets_initialized=True
            self._schedule_points_view()  # Solve points from the live pose, as a run does.
        m=state.motion
        self.readiness.setText(m.reason if m else "No motion readiness data");self._update_controls()
        seq=self.sequence
        if seq is not None and seq["phase"] in ("moving", "settling") and m:
            if seq["index"] < seq.get("sent", seq["index"]):
                self._track_chain(state.joints)
            if not m.moving and not self.move_pending:
                if seq["index"] < seq.get("sent", seq["index"]):
                    # Stopped with moves sent: every sent move has finished.
                    while seq["index"] < seq["sent"]:
                        seq["index"] += 1
                        if seq.get("on_move"):
                            seq["on_move"](seq["index"])
                self._sequence_feedback(state.joints)
            else:
                self._continue_chain()
    @Slot()
    def clear_state(self):
        self.stop_sequence("stopped: controller feedback lost")
        self.have_state=False;self.snapshot=None;self.targets_initialized=False;self.readiness.setText("No current readiness data");self._update_controls()
    @Slot(str)
    def message(self, text, level=None):
        """Show the latest message in the status bar and write it to the log file."""
        if level is None:
            level = logging.WARNING if WARNING_WORDS.search(text) else logging.INFO
        LOG.log(level, text)
        stamped = f"{time.strftime('%H:%M:%S')}  {text}"
        self.recent_messages.append(stamped)
        self.status_message.setText(stamped)
        self.status_message.setStyleSheet("color: #e45b4a" if level >= logging.WARNING else "")
        self.status_message.setToolTip("Recent messages:\n" + "\n".join(self.recent_messages))
    @Slot()
    def move_done(self):
        self.move_pending=False;self._update_controls()
        self._continue_chain()
    @Slot()
    def slave_done(self):self.start_pending=False;self._update_controls()
    @Slot()
    def motor_done(self):self.motor_pending=False;self._update_controls()
    def _update_controls(self):
        ready=bool(self.snapshot and self.snapshot.motion and self.snapshot.motion.can_execute); connected=self.state=="Connected"
        busy=self.move_pending or self.start_pending or self.motor_pending
        idle = self.state in ("Disconnected", "Error")
        self.connection_button.setText("Disconnect" if connected else {"Connecting": "Connecting...", "Disconnecting": "Disconnecting..."}.get(self.state, "Connect"))
        self.connection_button.setEnabled(idle or connected)
        self.ip.setEnabled(idle);self.port.setEnabled(idle)
        feedback = self.snapshot.motion if connected and self.have_state and self.snapshot else None
        motors = feedback.motors_on if feedback else None
        slave = feedback.robs_slave_running if feedback else None
        safety = feedback.safety_ok if feedback else None
        moving = bool(feedback and feedback.moving)
        running = self.sequence is not None
        self.self_collision_guard.setEnabled(not busy and not moving and not running)
        self.path_type.setEnabled(not busy and not moving and not running)
        for toggle, value, label, on, off, pending in (
                (self.motor_toggle, motors, "Motors", "ON", "OFF", self.motor_pending),
                (self.slave_toggle, slave, "RobSlave", "STARTED", "STOPPED", self.start_pending)):
            with QSignalBlocker(toggle): toggle.setChecked(value is True)
            text = "Unknown" if value is None else (on if value else off)
            toggle.setText(f"{label}: {text}" + (" (pending...)" if pending else ""))
        self.motor_toggle.setEnabled(connected and self.have_state and not busy and
                                     motors is not None and slave is True and (motors or not moving))
        self.slave_toggle.setEnabled(connected and self.have_state and not busy and
                                     slave is not None and not moving and
                                     (not slave or motors is False))
        self.motor_toggle.setToolTip("Turn motors ON or OFF; requires RobSlave running.")
        self.slave_toggle.setToolTip("Start or stop RobSlave. Stop requires motors OFF and no active motion.")
        self.safety_light.setText("Safety: " + ("Unknown" if safety is None else "OK" if safety else "Blocked"))
        self.safety_light.set(safety is True, unknown=safety is None)
        self.safety_light.setToolTip("Read-only feedback: Auto Enable and Protective Stop inputs.")
        self.copy_actual.setEnabled(self.have_state and not busy)
        stopping = connected and (self.move_pending or moving or running)
        collision_blocked = self.self_collision_guard.isChecked() and bool(
            self._collision_pairs or self._collision_check_error)
        # Point runs check each move's path in the worker, so the current target
        # preview's collision state does not block them.
        self._can_run = connected and self.have_state and ready and not busy
        enabled = self._can_run and not collision_blocked
        self.execute.setText("Stop" if stopping else "Move to target")
        self.execute.setEnabled(stopping or enabled)
        self.execute.setToolTip("Stop the current motion" if stopping else
                               self.collision_status.text() if collision_blocked else
                               "Move to target (turns motors ON if needed)" if enabled else
                               "Requires fresh feedback and ready controller state")
        has_points = self.points_table.rowCount() > 0
        selected = self._selected_point_row() is not None
        can_start = self._can_run and not running and not moving and has_points
        self.go_point.setEnabled(can_start and selected)
        self.run_points.setEnabled(can_start)
        cycling = connected and running and self.sequence["repeat"]
        self.cycle_points.setText("Stop" if cycling else "Cycle all")
        self.cycle_points.setToolTip("Stop the cycle" if cycling else "Repeat all points in order until Stop.")
        self.cycle_points.setEnabled(cycling or can_start)
        for button in (self.update_point, self.preview_point, self.delete_point,
                       self.point_up, self.point_down):
            button.setEnabled(selected and not running)
        self.add_point.setEnabled(not running)
        if hasattr(self, "plotter"):
            self.plotter._update_buttons()
        if hasattr(self, "test_tab"):
            self.test_tab._update_buttons()
    def closeEvent(self,event):
        self.plotter.stop_simulation()
        if self.thread.isRunning() or self.reach_thread is not None or self.plotter.worker is not None:
            if not self.closing:
                self.closing=True
                self.centralWidget().setEnabled(False)
                self.plotter.shutdown()  # Its worker closes the window again when it finishes.
                if self.reach_thread is not None:
                    self.reach_valid = False
                    self.reach_thread.requestInterruption()
                if self.thread.isRunning():
                    self.thread.finished.connect(self.close)
                    self.shutdown_requested.emit()
            event.ignore();return
        event.accept()

    def save_settings(self):
        config.save_settings(
            CONTROLLER_IP=self.ip.text().strip(),
            CONTROLLER_PORT=self.port.value(),
            POLL_HZ=self.rate.value(),
            DEFAULT_SPEED_PERCENT=self.speed.value(),
            ACCELERATION_PERCENT=self.acceleration.value(),
            SHOW_JOINT_CENTERS=self.show_joint_centers.isChecked(),
            SHOW_TCP_AXES=self.show_tcp_axes.isChecked(),
            LIVE_ROBOT_OPACITY=self.live_opacity.value() / 100.0,
            TARGET_ROBOT_OPACITY=self.target_opacity.value() / 100.0,
            SELF_COLLISION_GUARD_ENABLED=self.self_collision_guard.isChecked(),
            TOOL_DOWN_AXIS=self.axis_down.currentIndex(),
            SHOW_TOOL_AXES=self.show_tool_axes.isChecked(),
            SHOW_POINTS=self.show_points.isChecked(),
            CARTESIAN_TARGET_AT_TOOL=self.cartesian_at_tool.isChecked(),
            TOOL_OFFSET_MM=self.tool_offset_mm(),
            PATH_TYPE=self.path_type.currentData(),
            MAIN_SPLITTER_SIZES=[int(v) for v in self.splitter.sizes()],
            POINTS=[{"name": name, "x": x, "y": y, "z": z} for name, (x, y, z) in self.points()],
            **self.plotter.settings(),
            **self.test_tab.settings(),
        )
