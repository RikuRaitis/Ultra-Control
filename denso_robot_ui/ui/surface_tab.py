"""The Surface tab (user, 2026-12-30): flat surfaces taught with the pen tip.

The *Ground* (level, Z 0 mm) is always there. Every other surface is a list of points: the user jogs the calibrated pen tip onto the surface and stores
it (Execute: the robot's pen tip; Simulate: the target's, as Calibrate). Points can be typed,
deleted, reordered and added later. The best-fit plane through them (plotter/surface.py) is shown in
the 3D view, and the Plotter can plot on it (Plotter tab, Plot to)."""
from __future__ import annotations

import logging

import numpy as np
from PySide6.QtCore import QSignalBlocker, Qt, QTimer, Signal
from PySide6.QtGui import QKeySequence, QShortcut
from PySide6.QtWidgets import (QAbstractItemView, QCheckBox, QDoubleSpinBox, QGridLayout, QGroupBox, QHBoxLayout,
                               QHeaderView, QLabel, QListWidget, QListWidgetItem, QMessageBox, QPushButton,
                               QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)

from .. import config
from ..plotter.surface import (FLAT_WARNING_MM, Surface, SurfaceError, SurfacePoint, next_name, surface_to_dict,
                               surfaces_from_settings, with_ground)
from .flow_layout import FlowLayout

LOG = logging.getLogger(__name__)
STEPS_MM = (10.0, 1.0, -1.0, -10.0)


class SurfaceTab(QWidget):
    changed = Signal()  # A surface, its points or the selection changed.
    picked = Signal(object, object)  # The user chose (surface, point or None) in this tab.

    def __init__(self, window):
        super().__init__()
        self.window = window
        self._filling = False
        self.surfaces, problems = surfaces_from_settings(getattr(config, "SURFACES", None))
        for problem in problems:
            LOG.warning("Saved surface left out: %s", problem)
        names = [(s, s.name) for s in self.surfaces]
        self.surfaces = with_ground(self.surfaces, bool(getattr(config, "COLLISION_GROUND_CHECK", True)))
        # A taught "Ground" that does not lie at Z 0 got another name: what was set to it follows.
        self.renamed = {old: s.name for s, old in names if s.name != old}
        self._reach_job = None  # (future, surface, cancel flag) of Generate reach line.
        self._reach_percent = 0.0
        self._reach_timer = QTimer(self)
        self._reach_timer.setInterval(200)
        self._reach_timer.timeout.connect(self._poll_reach)
        self._view_timer = QTimer(self)
        self._view_timer.setSingleShot(True)
        self._view_timer.setInterval(80)
        self._view_timer.timeout.connect(self._emit_changed)
        v = QVBoxLayout(self)
        note = QLabel(self.tr("Flat surfaces to plot on: jog the calibrated pen tip onto the surface and store "
                              "at least 3 points, spread over the area. Execute stores the robot's pen tip, "
                              "Simulate the target's. Ground (level, Z 0 mm) is always there."))
        note.setWordWrap(True)
        note.setStyleSheet("color:#777")
        v.addWidget(note)
        v.addWidget(self._build_surfaces())
        v.addWidget(self._build_points())
        v.addWidget(self._build_jog())
        v.addStretch()
        selected = getattr(config, "SURFACE_SELECTED", None)
        self._fill_list(self.renamed.get(selected, selected))

    # ----- Building -----
    def _build_surfaces(self):
        box = QGroupBox(self.tr("Surfaces"))
        grid = QGridLayout(box)
        self.list = QListWidget()
        self.list.setMaximumHeight(110)
        self.list.setAccessibleName("Surfaces")
        self.list.setToolTip(self.tr("Double-click a name to rename it."))
        grid.addWidget(self.list, 0, 0, 1, 2)
        buttons = FlowLayout()
        self.add_surface_button = QPushButton(self.tr("Add surface"))
        self.delete_surface_button = QPushButton(self.tr("Delete surface"))
        self.surface_up_button = QPushButton(self.tr("Move up"))
        self.surface_down_button = QPushButton(self.tr("Move down"))
        for button in (self.add_surface_button, self.delete_surface_button, self.surface_up_button,
                       self.surface_down_button):
            buttons.addWidget(button)
        grid.addLayout(buttons, 1, 0, 1, 2)
        self.flip = QCheckBox(self.tr("Flip normal"))
        self.flip.setToolTip(self.tr("The normal points to the side the pen comes from: up for a surface facing "
                                     "up, towards the robot for a steep one. Flip it if it points the wrong way."))
        grid.addWidget(self.flip, 2, 0)
        self.fit_label = QLabel()
        self.fit_label.setWordWrap(True)
        self.fit_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        grid.addWidget(self.fit_label, 3, 0, 1, 2)
        self.list.currentRowChanged.connect(self._surface_selected)
        self.list.itemChanged.connect(self._renamed)
        self.list.itemClicked.connect(lambda *_: self.picked.emit(self.selected(), None))
        QShortcut(QKeySequence.Delete, self.list, self.delete_surface, context=Qt.WidgetShortcut)
        self.add_surface_button.clicked.connect(self.add_surface)
        self.delete_surface_button.clicked.connect(self.delete_surface)
        self.surface_up_button.clicked.connect(lambda: self.move_surface(-1))
        self.surface_down_button.clicked.connect(lambda: self.move_surface(1))
        self.flip.toggled.connect(self._flip_toggled)
        return box

    def _build_points(self):
        box = QGroupBox(self.tr("Points"))
        grid = QGridLayout(box)
        self.table = QTableWidget(0, 4)
        self.table.setHorizontalHeaderLabels([self.tr("Name"), "X (mm)", "Y (mm)", "Z (mm)"])
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(QHeaderView.Stretch)
        header.setMinimumSectionSize(40)
        header.setSectionResizeMode(0, QHeaderView.Interactive)
        self.table.setColumnWidth(0, 70)
        self.table.verticalHeader().setVisible(False)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.setMinimumHeight(150)
        grid.addWidget(self.table, 0, 0, 1, 2)
        self.add_point_button = QPushButton(self.tr("Add from pen tip"))
        self.add_point_button.setToolTip(self.tr("Store the pen tip as a new point of the selected surface "
                                                 "(Execute: the robot's; Simulate: the target's)."))
        self.update_point_button = QPushButton(self.tr("Set selected from pen tip"))
        self.preview_point_button = QPushButton(self.tr("Show selected as target"))
        self.preview_point_button.setToolTip(self.tr("Put the target's pen tip on the selected point, the pen "
                                                     "perpendicular to the surface (no motion)."))
        self.delete_point_button = QPushButton(self.tr("Delete point"))
        self.point_up_button = QPushButton(self.tr("Move up"))
        self.point_down_button = QPushButton(self.tr("Move down"))
        self.recompute_button = QPushButton(self.tr("Recompute from joints"))
        self.recompute_button.setToolTip(self.tr("After a new calibration or tool: put every point that was "
                                                 "stored from the pen tip where the pen tip is now at its joints."))
        self.reach_button = QPushButton(self.tr("Generate reach line"))
        self.reach_button.setToolTip(self.tr(
            "Work out where the loaded tool's pen tip reaches the selected surface, the pen perpendicular to it, and "
            "show it as a line in the 3D view. Takes some minutes in the background; press again to cancel. A guide "
            "only: Generate toolpath checks every drawing."))
        self.reach_label = QLabel()
        self.reach_label.setWordWrap(True)
        buttons = FlowLayout()
        for button in (self.add_point_button, self.update_point_button, self.preview_point_button,
                       self.delete_point_button, self.point_up_button, self.point_down_button, self.recompute_button,
                       self.reach_button):
            buttons.addWidget(button)
        grid.addLayout(buttons, 1, 0, 1, 2)
        self.add_point_button.clicked.connect(self.add_point_from_pen)
        self.update_point_button.clicked.connect(self.update_point_from_pen)
        self.preview_point_button.clicked.connect(self.preview_point)
        self.delete_point_button.clicked.connect(self.delete_point)
        self.point_up_button.clicked.connect(lambda: self.move_point(-1))
        self.point_down_button.clicked.connect(lambda: self.move_point(1))
        self.recompute_button.clicked.connect(self.recompute_from_joints)
        self.reach_button.clicked.connect(self.generate_reach_line)
        grid.addWidget(self.reach_label, 2, 0, 1, 2)
        self.table.cellClicked.connect(lambda *_: self.picked.emit(self.selected(), self.selected_point()))
        QShortcut(QKeySequence.Delete, self.table, self.delete_point, context=Qt.WidgetShortcut)
        self.table.itemChanged.connect(self._point_renamed)
        self.table.itemSelectionChanged.connect(self.update_buttons)
        return box

    def _build_jog(self):
        box = QGroupBox(self.tr("Jog along the normal"))
        row = QHBoxLayout(box)
        label = QLabel(self.tr("Pen tip"))
        label.setToolTip(self.tr("Moves the pen tip straight towards (−) or away from (+) the selected surface, "
                                 "keeping the tool's orientation: for touching the surface."))
        row.addWidget(label)
        self.jog_buttons = []
        for step in STEPS_MM:
            button = QPushButton(f"{step:+g}".replace("-", "−"))
            button.setAccessibleName(f"Jog along the normal {step:+g} mm")
            button.setToolTip(self.tr("{0:+g} mm along the surface's normal").format(step))
            button.setMaximumWidth(48)
            button.clicked.connect(lambda _=False, s=step: self.jog_along_normal(s))
            row.addWidget(button)
            self.jog_buttons.append(button)
        row.addStretch()
        return box

    # ----- Surfaces -----
    def selected(self):
        """The selected Surface, or None."""
        row = self.list.currentRow()
        return self.surfaces[row] if 0 <= row < len(self.surfaces) else None

    def surface(self, name):
        return next((s for s in self.surfaces if s.name == name), None)

    def plane(self, surface=None):
        """(Plane, None) for the surface (default: the selected one), or (None, why not)."""
        surface = surface or self.selected()
        if surface is None:
            return None, self.tr("no surface")
        try:
            return surface.plane(), None
        except SurfaceError as exc:
            return None, str(exc)

    def _fill_list(self, select=None):
        self._filling = True
        try:
            with QSignalBlocker(self.list):
                self.list.clear()
                for surface in self.surfaces:
                    item = QListWidgetItem(surface.name)
                    if not surface.fixed:
                        item.setFlags(item.flags() | Qt.ItemIsEditable)
                    self.list.addItem(item)
                names = [s.name for s in self.surfaces]
                row = names.index(select) if select in names else (0 if names else -1)
                self.list.setCurrentRow(row)
        finally:
            self._filling = False
        self._surface_selected()

    def _surface_selected(self, *_):
        if self._filling:
            return
        surface = self.selected()
        with QSignalBlocker(self.flip):
            self.flip.setChecked(bool(surface and surface.flip))
        self._fill_table()
        self._changed()

    def _renamed(self, item):
        row = self.list.row(item)
        if not 0 <= row < len(self.surfaces):
            return
        name = item.text().strip()
        others = {s.name for i, s in enumerate(self.surfaces) if i != row}
        if not name or name in others:
            self.window.message(f"Surface name {name!r} is empty or already used", logging.WARNING)
            with QSignalBlocker(self.list):
                item.setText(self.surfaces[row].name)
            return
        old, self.surfaces[row].name = self.surfaces[row].name, name
        if old != name:
            self.window.message(f"Surface {old} renamed {name}")
            self._changed()

    def add_surface(self):
        name = next_name({s.name for s in self.surfaces}, self.tr("Surface "))
        self.surfaces.append(Surface(name))
        self._fill_list(name)
        self.window.message(f"{name} added: jog the pen tip onto it and add at least 3 points")

    def add(self, surface):
        """Add a ready surface, keeping the selection."""
        self.surfaces.append(surface)
        chosen = self.selected()
        self._fill_list(chosen.name if chosen else surface.name)

    def select(self, surface, point=None):
        """Show `surface` (and its `point`) as the selected one (picked in the 3D view)."""
        if surface in self.surfaces:
            self.list.setCurrentRow(self.surfaces.index(surface))
            if point in surface.points:
                self.table.selectRow(surface.points.index(point))
            else:
                self.table.clearSelection()

    def selected_point(self):
        surface, row = self.selected(), self.selected_point_row()
        return surface.points[row] if surface is not None and row is not None and row < len(surface.points) else None

    def put_back(self, surface, row):
        """Undo of a deleted surface (Ctrl+Z in the 3D view)."""
        if surface.name in {s.name for s in self.surfaces}:
            surface.name = next_name({s.name for s in self.surfaces}, surface.name + " ")
        self.surfaces.insert(min(row, len(self.surfaces)), surface)
        self._fill_list(surface.name)
        self.window.message(f"{surface.name} is back")
        return True

    def put_point_back(self, surface, point, row):
        if surface not in self.surfaces:
            return False
        surface.points.insert(min(row, len(surface.points)), point)
        self.select(surface)
        self._fill_table()
        self.table.selectRow(surface.points.index(point))
        self.window.message(f"{surface.name}: point {point.name} is back")
        self._changed()
        return True

    def delete_surface(self, ask=True):
        surface = self.selected()
        if surface is None:
            return
        if surface.fixed:
            self.window.message(f"{surface.name} is always there: it can't be deleted", logging.WARNING)
            return
        if ask and surface.points and QMessageBox.question(
                self, self.tr("Delete surface"),
                self.tr("Delete {0} and its {1} points?").format(surface.name, len(surface.points))) != QMessageBox.Yes:
            return
        row = self.surfaces.index(surface)
        self.surfaces.remove(surface)
        self.window.deleted(lambda: self.put_back(surface, row))
        self._fill_list(self.surfaces[min(row, len(self.surfaces) - 1)].name if self.surfaces else None)
        self.window.message(f"{surface.name} deleted; Ctrl+Z in the 3D view brings it back")

    def move_surface(self, step):
        surface = self.selected()
        if surface is None:
            return
        row = self.surfaces.index(surface)
        if 0 <= row + step < len(self.surfaces):
            self.surfaces.insert(row + step, self.surfaces.pop(row))
            self._fill_list(surface.name)

    def _flip_toggled(self, on):
        surface = self.selected()
        if surface is not None:
            surface.flip = bool(on)
            surface.reach = None
            self._changed()

    # ----- Points -----
    def _fill_table(self):
        surface = self.selected()
        table = self.table
        with QSignalBlocker(table):
            table.setRowCount(0)
            for point in (surface.points if surface else []):
                self._add_row(point)
        self.update_buttons()

    def _add_row(self, point, row=None):
        table = self.table
        row = table.rowCount() if row is None else row
        with QSignalBlocker(table):
            table.insertRow(row)
            table.setItem(row, 0, QTableWidgetItem(point.name))
            for column, value in enumerate(point.xyz, 1):
                spin = QDoubleSpinBox()
                spin.setRange(-1000.0, 1000.0)
                spin.setDecimals(2)
                spin.setFrame(False)
                spin.setValue(float(value))
                spin.setButtonSymbols(QDoubleSpinBox.NoButtons)
                spin.setAccessibleName(f"Surface point {point.name} {'XYZ'[column - 1]}")
                spin.valueChanged.connect(lambda value, p=point, c=column - 1: self._point_typed(p, c, value))
                table.setCellWidget(row, column, spin)
        return row

    def _point_typed(self, point, axis, value):
        point.xyz[axis] = float(value)
        point.joints = None  # Typed by hand: no longer where the joints put the pen tip.
        self._changed()

    def _point_renamed(self, item):
        surface = self.selected()
        if surface is None or item.column() != 0 or not 0 <= item.row() < len(surface.points):
            return
        point = surface.points[item.row()]
        name = item.text().strip()
        if not name or name in {p.name for p in surface.points if p is not point}:
            with QSignalBlocker(self.table):
                item.setText(point.name)
            return
        point.name = name
        self._changed()

    def selected_point_row(self):
        rows = self.table.selectionModel().selectedRows()
        return rows[0].row() if rows else None

    def pen_tip(self):
        """(pen tip xyz mm, joints) from the robot (Execute) or the target (Simulate); None without
        a robot position in Execute."""
        window = self.window
        if window._sends_moves():
            if not window.snapshot:
                return None
            joints = [float(v) for v in window.snapshot.joints[:6]]
        else:
            joints = [float(s.value()) for s in window.joint_spins]
        view = window.robot_view
        pose = view.model.tcp_pose({f"joint{i}": v for i, v in enumerate(joints, 1)}, view.tool_offset)
        return [round(float(v), 2) for v in pose[:3, 3] * 1000.0], joints

    def _pen_tip_or_say(self, what):
        tip = self.pen_tip()
        if tip is None:
            self.window.message(f"{what}: no position from the robot yet (Execute)", logging.WARNING)
        return tip

    def add_point_from_pen(self):
        surface = self.selected()
        if surface is None or surface.fixed:
            self.add_surface()
            surface = self.selected()
        tip = self._pen_tip_or_say("Add point")
        if tip is None:
            return
        point = SurfacePoint(next_name({p.name for p in surface.points}, "P"), tip[0], tip[1])
        surface.points.append(point)
        row = self._add_row(point)
        self.table.selectRow(row)
        self.window.message(f"{surface.name}: point {point.name} stored at {tip[0]} mm "
                            f"({'robot' if self.window._sends_moves() else 'target'} pen tip)")
        self._changed()

    def update_point_from_pen(self):
        surface, row = self.selected(), self.selected_point_row()
        if surface is None or row is None:
            return
        tip = self._pen_tip_or_say("Set point")
        if tip is None:
            return
        point = surface.points[row]
        point.xyz, point.joints = list(tip[0]), tip[1]
        with QSignalBlocker(self.table):
            for column, value in enumerate(point.xyz, 1):
                spin = self.table.cellWidget(row, column)
                with QSignalBlocker(spin):
                    spin.setValue(value)
        self.window.message(f"{surface.name}: point {point.name} set to {tip[0]} mm")
        self._changed()

    def delete_point(self):
        surface, row = self.selected(), self.selected_point_row()
        if surface is None or row is None:
            return
        point = surface.points.pop(row)
        self.table.removeRow(row)
        if self.table.rowCount():
            self.table.selectRow(min(row, self.table.rowCount() - 1))
        self.window.deleted(lambda: self.put_point_back(surface, point, row))
        self.window.message(f"{surface.name}: point {point.name} deleted; Ctrl+Z in the 3D view brings it back")
        self._changed()

    def move_point(self, step):
        surface, row = self.selected(), self.selected_point_row()
        if surface is None or row is None or not 0 <= row + step < len(surface.points):
            return
        surface.points.insert(row + step, surface.points.pop(row))
        self._fill_table()
        self.table.selectRow(row + step)
        self._changed()

    def recompute_from_joints(self):
        surface = self.selected()
        if surface is None:
            return
        view = self.window.robot_view
        moved, largest = 0, 0.0
        for point in surface.points:
            if point.joints is None:
                continue
            pose = view.model.tcp_pose({f"joint{i}": v for i, v in enumerate(point.joints, 1)}, view.tool_offset)
            xyz = [round(float(v), 2) for v in pose[:3, 3] * 1000.0]
            largest = max(largest, float(np.linalg.norm(np.subtract(xyz, point.xyz))))
            point.xyz = xyz
            moved += 1
        self._fill_table()
        skipped = len(surface.points) - moved
        self.window.message(f"{surface.name}: {moved} points recomputed from their joints (moved up to "
                            f"{largest:.2f} mm)" + (f"; {skipped} typed points kept" if skipped else ""))
        self._changed()

    def preview_point(self):
        surface, row = self.selected(), self.selected_point_row()
        if surface is None or row is None:
            return
        plane, why = self.plane(surface)
        down = None if plane is None else -plane.normal
        point = surface.points[row]
        self.window.show_pen_tip_target(point.xyz, down, f"{surface.name} point {point.name}",
                                        seeds=[point.joints] if point.joints else [])

    def jog_along_normal(self, step_mm):
        plane, why = self.plane()
        if plane is None:
            self.window.message(f"Jog along the normal: {why}", logging.WARNING)
            return
        self.window.jog_pen_tip(plane.normal * step_mm, f"Jog {step_mm:+g} mm along the normal")

    # ----- Reach line -----
    def reach_line(self, surface):
        """(N, 3) mm of the surface's reach line, or None without one for the loaded tool and this plane."""
        reach = surface.reach if surface is not None else None
        plane = self.plane(surface)[0] if reach else None
        if plane is None or reach.get("tool") != self.window.tool_tab.tool.name:
            return None
        line = np.array(reach["line"], float)
        return line if np.abs((line - plane.centre) @ plane.normal).max() < 1.0 else None  # The points moved.

    def generate_reach_line(self):
        """Work the selected surface's reach line out in the background; a second press cancels."""
        from concurrent.futures import ThreadPoolExecutor
        from ..plotter.reach_map import surface_reach
        window, surface = self.window, self.selected()
        if self._reach_job is not None:
            self._reach_job[2]["stop"] = True
            return
        plane, why = self.plane(surface)
        if plane is None or window.tool_tab.tool.folder is None:
            window.message(f"Generate reach line: {why or 'no tool is loaded (Tool tab)'}", logging.WARNING)
            return
        checker = window.collision_checker()
        if checker is None:
            window.message("Generate reach line: the self-collision guard is not available", logging.WARNING)
            return
        stop = {"stop": False}
        self._reach_percent = 0.0
        pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="surface-reach")
        future = pool.submit(surface_reach, window.robot_view.model, checker,
                             np.asarray(window.robot_view.tool_offset, float).copy(),
                             window.plotter.pen_axis.currentData(), plane, dict(config.JOINT_LIMITS),
                             cancelled=lambda: stop["stop"],
                             progress=lambda percent: setattr(self, "_reach_percent", percent))
        pool.shutdown(wait=False)
        self._reach_job = (future, surface, stop, window.tool_tab.tool.name)
        self._reach_timer.start()
        self._poll_reach()

    def _poll_reach(self):
        from datetime import datetime
        from ..plotter.reach import Cancelled
        if self._reach_job is None:
            self._reach_timer.stop()
            return
        future, surface, stop, tool = self._reach_job
        if not future.done():
            self.reach_button.setText(self.tr("Cancel reach line ({0:.0f} %)").format(self._reach_percent))
            return
        self._reach_job = None
        self._reach_timer.stop()
        self.reach_button.setText(self.tr("Generate reach line"))
        try:
            line = future.result()
        except Cancelled:
            self.window.message("Reach line cancelled")
        except Exception as exc:  # Shown to the user.
            self.window.message(f"Reach line of {surface.name} failed: {exc}", logging.WARNING)
        else:
            surface.reach = {"tool": tool, "generated": datetime.now().strftime("%Y-%m-%d %H:%M"),
                             "line": np.round(line, 2).tolist()}
            self.window.message(f"Reach line of {surface.name} ready ({tool})")
        self._changed()

    def shutdown(self):
        if self._reach_job is not None:
            self._reach_job[2]["stop"] = True

    # ----- State -----
    def _changed(self):
        self._show_fit()
        self.update_buttons()
        self._view_timer.start()

    def _emit_changed(self):
        self.changed.emit()

    def _show_fit(self):
        surface = self.selected()
        if surface is None:
            self.fit_label.setText(self.tr("No surface: Add surface, then store its points."))
            return
        plane, why = self.plane(surface)
        if plane is None:
            self.fit_label.setText(self.tr("Not a plane yet: {0}.").format(why))
            return
        n = plane.normal
        if surface.fixed:
            self.fit_label.setText(self.tr("Level at Z 0 mm of the robot. Always there; it has no points."))
            return
        text = self.tr("Plane through {0} points: tilt {1:.1f}°, normal ({2:.3f}, {3:.3f}, {4:.3f}); "
                       "flatness {5:.2f} mm (largest point distance from the plane).").format(
            len(surface.points), plane.tilt_deg, *n, plane.flatness_mm)
        if plane.flatness_mm > FLAT_WARNING_MM:
            worst = surface.points[int(np.argmax(np.abs(plane.distances)))].name
            text += self.tr(" ⚠ Not flat: point {0} is {1:.2f} mm off (warning above {2:g} mm).").format(
                worst, float(np.abs(plane.distances).max()), FLAT_WARNING_MM)
        self.fit_label.setText(text)

    def update_buttons(self):
        surface = self.selected()
        has_point = surface is not None and self.selected_point_row() is not None
        for button in (self.update_point_button, self.preview_point_button, self.delete_point_button,
                       self.point_up_button, self.point_down_button):
            button.setEnabled(has_point)
        taught = surface is not None and not surface.fixed
        for button in (self.delete_surface_button, self.flip):
            button.setEnabled(taught)
        for button in (self.surface_up_button, self.surface_down_button):
            button.setEnabled(surface is not None)
        self.recompute_button.setEnabled(surface is not None and any(p.joints is not None for p in surface.points))
        plane_ok = self.plane()[0] is not None
        for button in self.jog_buttons:
            button.setEnabled(plane_ok)
        self.reach_button.setEnabled(self._reach_job is not None or plane_ok)
        reach = surface.reach if surface is not None else None
        if reach is None:
            text = self.tr("No reach line for this surface yet.")
        elif self.reach_line(surface) is None:
            text = self.tr("The reach line was made for {0} or before the points changed: generate it again.").format(
                reach.get("tool", "?"))
        else:
            text = self.tr("Reach line of {0} ({1}).").format(reach["tool"], reach.get("generated", "?"))
        self.reach_label.setText(text)

    def view_data(self):
        """For the 3D view: one dict per surface."""
        chosen = self.selected()
        result = []
        for surface in self.surfaces:
            plane, _ = self.plane(surface)
            points = surface.xyz()
            result.append({"surface": surface, "name": surface.name, "selected": surface is chosen,
                           "visible": surface.visible, "points": points, "items": list(surface.points), "names": [p.name for p in surface.points],
                           "outline": plane.outline(points) if plane is not None and len(points) else None,
                           "disc": plane.disc() if plane is not None else None,
                           "centre": None if plane is None else plane.centre,
                           "normal": None if plane is None else plane.normal,
                           "reach": self.reach_line(surface)})
        return result

    def settings(self):
        selected = self.selected()
        return {"SURFACES": [surface_to_dict(s) for s in self.surfaces],
                "SURFACE_SELECTED": selected.name if selected else None}
