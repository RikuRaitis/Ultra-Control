"""The Points tab: a table of tool-head points (mm, robot coordinates) with the buttons that edit
them, preview one as the target and run through them. The runs themselves are the window's run
engine (run_engine.py); this widget solves the points and draws them."""
from __future__ import annotations
import logging
import numpy as np
from PySide6.QtCore import QCoreApplication, Qt, QTimer
from PySide6.QtGui import QKeySequence, QShortcut
from PySide6.QtWidgets import (QAbstractItemView, QDoubleSpinBox, QGridLayout, QGroupBox, QHeaderView,
                               QLabel, QPushButton, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)
from .. import config
from .flow_layout import FlowLayout
from .point_paths import tool_path_mm

LOG = logging.getLogger(__name__)
# Same translation context as when these buttons belonged to the window (translations/*.ts).
translate = QCoreApplication.translate


class PointsTab(QWidget):
    """Reads the target, the live pose, the path type and the restriction from `window`."""

    def __init__(self, window):
        super().__init__()
        self.window = window
        # Coalesce edits (typing, add/delete, tool or restriction changes) into one redraw.
        self.view_timer = QTimer(self)
        self.view_timer.setSingleShot(True)
        self.view_timer.setInterval(80)
        self.view_timer.timeout.connect(self.refresh_view)
        v = QVBoxLayout(self)
        note = QLabel("Tool-head positions in robot coordinates (mm). Orientation follows the "
                      "Restrictions setting on the Angles & target tab.")
        note.setWordWrap(True)
        note.setStyleSheet("color:#777")
        v.addWidget(note)
        self.table = QTableWidget(0, 4)
        self.table.setHorizontalHeaderLabels(["Name", "X (mm)", "Y (mm)", "Z (mm)"])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.horizontalHeader().setMinimumSectionSize(40)
        self.table.horizontalHeader().setSectionResizeMode(0, QHeaderView.Interactive)
        self.table.setColumnWidth(0, 70)
        self.table.verticalHeader().setVisible(False)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.setMinimumHeight(170)
        v.addWidget(self.table)
        edit = QGridLayout()
        v.addLayout(edit)
        self.add_button = QPushButton("Add from target")
        self.add_button.setToolTip("Add the current target's tool-head position as a new point.")
        self.update_button = QPushButton("Set selected from target")
        self.preview_button = QPushButton("Show selected as target")
        self.preview_button.setToolTip(
            "Solve the selected point with inverse kinematics and show it as the target (no motion).")
        self.delete_button = QPushButton("Delete")
        self.up_button = QPushButton("Move up")
        self.down_button = QPushButton("Move down")
        for i, button in enumerate((self.add_button, self.update_button, self.preview_button,
                                    self.delete_button, self.up_button, self.down_button)):
            edit.addWidget(button, i // 2, i % 2)
        run = QGroupBox("Move to points")
        r = QGridLayout(run)
        v.addWidget(run)
        self.go_button = QPushButton("Go to selected")
        self.run_button = QPushButton(translate("UltraWindow", "Run once"))
        self.cycle_button = QPushButton(translate("UltraWindow", "Repeat"))
        self.cycle_button.setToolTip("Repeat all points in order until Stop.")
        run_buttons = FlowLayout()
        for button in (self.go_button, self.run_button, self.cycle_button):
            run_buttons.addWidget(button)
        r.addLayout(run_buttons, 0, 0, 1, 3)
        self.status = QLabel("Path type and speed are set under Execute. Stop ends a run.")
        self.status.setWordWrap(True)
        r.addWidget(self.status, 1, 0, 1, 3)
        v.addStretch()
        for point in getattr(config, "POINTS", []) or []:
            try:
                self.append_point(str(point["name"]), [float(point[k]) for k in ("x", "y", "z")])
            except (KeyError, TypeError, ValueError):
                LOG.warning("Ignoring invalid saved point: %r", point)
        self._connect()

    def _connect(self):
        window = self.window
        self.add_button.clicked.connect(self.add_from_target)
        self.update_button.clicked.connect(self.update_from_target)
        self.preview_button.clicked.connect(self.preview_selected)
        self.delete_button.clicked.connect(self.delete_selected)
        self.up_button.clicked.connect(lambda: self.move_selected(-1))
        self.down_button.clicked.connect(lambda: self.move_selected(1))
        self.go_button.clicked.connect(lambda: window.start_sequence(selected_only=True))
        self.run_button.clicked.connect(lambda: window.start_sequence())
        self.cycle_button.clicked.connect(window.cycle_or_stop)
        self.table.itemSelectionChanged.connect(window._update_controls)
        self.table.itemChanged.connect(self.schedule_view)  # Renamed point.
        self.table.model().rowsRemoved.connect(self.schedule_view)
        window.path_type.currentIndexChanged.connect(self.schedule_view)
        window.orientation.currentIndexChanged.connect(self.schedule_view)
        window.cartesian_surface.currentIndexChanged.connect(self.schedule_view)
        QShortcut(QKeySequence.Delete, self.table, self.delete_selected, context=Qt.WidgetShortcut)

    def append_point(self, name, xyz, row=None):
        table = self.table
        row = table.rowCount() if row is None else row
        table.insertRow(row)
        table.setItem(row, 0, QTableWidgetItem(name))
        for column, value in enumerate(xyz, 1):
            spin = QDoubleSpinBox()
            spin.setRange(-650, 900)
            spin.setDecimals(1)
            spin.setFrame(False)
            spin.setValue(value)
            spin.setButtonSymbols(QDoubleSpinBox.NoButtons)  # Numbers stay readable in narrow columns.
            spin.setAccessibleName(f"Point {name} {'XYZ'[column - 1]}")
            spin.valueChanged.connect(self.schedule_view)
            table.setCellWidget(row, column, spin)
        self.schedule_view()
        return row

    def points(self):
        """[(name, [x, y, z] mm)] in table order."""
        table = self.table
        result = []
        for row in range(table.rowCount()):
            item = table.item(row, 0)
            result.append(((item.text().strip() if item else "") or f"#{row + 1}",
                           [table.cellWidget(row, c).value() for c in (1, 2, 3)]))
        return result

    def _next_name(self):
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
        view = self.window.robot_view
        pose = view.model.tcp_pose(view.target, view.tool_offset)
        return [round(float(v), 1) for v in pose[:3, 3] * 1000.0]

    def selected_row(self):
        rows = self.table.selectionModel().selectedRows()
        return rows[0].row() if rows else None

    def add_from_target(self):
        name = self._next_name()
        row = self.append_point(name, self._target_tool_xyz_mm())
        self.table.selectRow(row)
        self.window.message(f"Point {name} added at {self._target_tool_xyz_mm()} mm")

    def update_from_target(self):
        row = self.selected_row()
        if row is None:
            return
        for column, value in enumerate(self._target_tool_xyz_mm(), 1):
            self.table.cellWidget(row, column).setValue(value)
        self.window.message(f"Point {self.points()[row][0]} set to {self._target_tool_xyz_mm()} mm")

    def delete_selected(self):
        row = self.selected_row()
        if row is not None:
            name, xyz = self.points()[row]
            self.table.removeRow(row)
            self.window.deleted(lambda: self.put_back(name, xyz, row))
            self.window.message(f"Point {name} deleted; Ctrl+Z in the 3D view brings it back")

    def put_back(self, name, xyz, row):
        """Undo of a deleted point (Ctrl+Z in the 3D view)."""
        row = self.append_point(name, xyz, min(row, self.table.rowCount()))
        self.table.selectRow(row)
        self.window.message(f"Point {name} is back")
        return True

    def move_selected(self, step):
        row = self.selected_row()
        if row is None or not 0 <= row + step < self.table.rowCount():
            return
        name, xyz = self.points()[row]
        picked = self.window.picked == ("point", row)
        self.table.removeRow(row)
        row = self.append_point(name, xyz, row + step)
        self.table.selectRow(row)
        if picked:
            self.window.pick(("point", row))

    def _solve_point(self, name, xyz, start):
        """(joint values, joint dict) for one tool-head point; ValueError if unreachable."""
        window = self.window
        solution = window.robot_view.model.solve_tcp_ik(
            np.asarray(xyz, dtype=float) / 1000.0, start,
            down_axis=window.selected_down_axis(), tool_offset=window.robot_view.tool_offset,
            down_vector=window.down_vector())
        if not solution.converged:
            raise ValueError(f"point {name} is not reachable with '{window.orientation_text()}' "
                             f"({solution.position_error * 1000:.1f} mm, "
                             f"{solution.orientation_error_deg:.1f}° off)")
        values = [solution.joint_deg[f"joint{i}"] for i in range(1, 7)]
        for i, value in enumerate(values, 1):
            low, high = config.JOINT_LIMITS[f"J{i}"]
            if not low <= value <= high:
                raise ValueError(f"point {name} needs J{i} = {value:.1f}° outside [{low:g}, {high:g}]")
        return values, solution.joint_deg

    def solve_points(self, points, seed):
        """Joint targets for tool-head points; raises ValueError naming an unreachable point."""
        joints, start = [], {f"joint{i}": float(v) for i, v in enumerate(seed[:6], 1)}
        for name, xyz in points:
            values, start = self._solve_point(name, xyz, start)
            joints.append(values)
        return joints

    def run_seed(self):
        """Start pose for solving points: live feedback, else the target."""
        window = self.window
        return window.snapshot.joints if window.snapshot else [s.value() for s in window.joint_spins]

    def schedule_view(self, *_):
        self.view_timer.start()

    def refresh_view(self):
        """Draw the points and the model's estimate of the path between consecutive ones.

        Points are solved the same way as a run (same seed chain and restriction); an
        unreachable point is drawn red and the segments to and from it are left out.
        """
        window = self.window
        points = self.points()
        start = {f"joint{i}": float(v) for i, v in enumerate(self.run_seed()[:6], 1)}
        solved = []
        for name, xyz in points:
            try:
                values, start = self._solve_point(name, xyz, start)
            except ValueError:
                values = None
            solved.append(values)
        path = window.path_type.currentData()
        view = window.robot_view
        segments = []
        for a, b in zip(solved, solved[1:]):
            if a is not None and b is not None:
                try:
                    segments.append(tool_path_mm(view.model, a, b, view.tool_offset, path))
                except ValueError as exc:
                    LOG.warning("Point path not drawn: %s", exc)
        view.set_points([xyz for _, xyz in points], [name for name, _ in points],
                        [values is not None for values in solved], segments)
        window.points_changed()

    def preview_selected(self):
        window = self.window
        row = self.selected_row()
        if row is None:
            return
        point = self.points()[row]
        try:
            joints = self.solve_points([point], [s.value() for s in window.joint_spins])[0]
        except ValueError as exc:
            window.message(f"Preview rejected: {exc}")
            return
        window._show_joint_target(joints)
        window.message(f"Target set to point {point[0]} (preview only)")

    def update_buttons(self, can_run, running, moving, connected, sequence):
        """Enabled state of the buttons from the window's run and controller state."""
        has_points = self.table.rowCount() > 0
        selected = self.selected_row() is not None
        can_start = can_run and not running and not moving and has_points
        self.go_button.setEnabled(can_start and selected)
        self.run_button.setEnabled(can_start)
        cycling = connected and running and sequence["repeat"]
        self.cycle_button.setText(translate("UltraWindow", "Stop") if cycling else translate("UltraWindow", "Repeat"))
        self.cycle_button.setToolTip("Stop the cycle" if cycling else "Repeat all points in order until Stop.")
        self.cycle_button.setEnabled(cycling or can_start)
        for button in (self.update_button, self.preview_button, self.delete_button,
                       self.up_button, self.down_button):
            button.setEnabled(selected and not running)
        self.add_button.setEnabled(not running)
