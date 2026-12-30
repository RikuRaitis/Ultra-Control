"""The Surface tab (user, 2026-12-30): flat surfaces taught with the pen tip.

Each surface is a list of points: the user jogs the calibrated pen tip onto the surface and stores
it (Execute: the robot's pen tip; Simulate: the target's, as Calibrate). Points can be typed,
deleted, reordered and added later. The best-fit plane through them (plotter/surface.py) is shown in
the 3D view, and the Plotter can plot on it (Plotter tab, Paper: the surface)."""
from __future__ import annotations

import logging

import numpy as np
from PySide6.QtCore import QSignalBlocker, Qt, QTimer, Signal
from PySide6.QtWidgets import (QAbstractItemView, QCheckBox, QDoubleSpinBox, QGridLayout, QGroupBox, QHBoxLayout,
                               QHeaderView, QLabel, QListWidget, QListWidgetItem, QMessageBox, QPushButton,
                               QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)

from .. import config
from ..plotter.surface import (FLAT_WARNING_MM, Surface, SurfaceError, SurfacePoint, fit_plane, next_name,
                               surface_to_dict, surfaces_from_settings)
from .flow_layout import FlowLayout

LOG = logging.getLogger(__name__)
STEPS_MM = (10.0, 1.0, -1.0, -10.0)


class SurfaceTab(QWidget):
    changed = Signal()  # A surface, its points or the selection changed.

    def __init__(self, window):
        super().__init__()
        self.window = window
        self._filling = False
        self.surfaces, problems = surfaces_from_settings(getattr(config, "SURFACES", None))
        for problem in problems:
            LOG.warning("Saved surface left out: %s", problem)
        self._view_timer = QTimer(self)
        self._view_timer.setSingleShot(True)
        self._view_timer.setInterval(80)
        self._view_timer.timeout.connect(self._emit_changed)
        v = QVBoxLayout(self)
        note = QLabel(self.tr("Flat surfaces to plot on: jog the calibrated pen tip onto the surface and store "
                              "at least 3 points, spread over the area. Execute stores the robot's pen tip, "
                              "Simulate the target's."))
        note.setWordWrap(True)
        note.setStyleSheet("color:#777")
        v.addWidget(note)
        v.addWidget(self._build_surfaces())
        v.addWidget(self._build_points())
        v.addWidget(self._build_jog())
        v.addStretch()
        self._fill_list(getattr(config, "SURFACE_SELECTED", None))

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
        buttons = FlowLayout()
        for button in (self.add_point_button, self.update_point_button, self.preview_point_button,
                       self.delete_point_button, self.point_up_button, self.point_down_button, self.recompute_button):
            buttons.addWidget(button)
        grid.addLayout(buttons, 1, 0, 1, 2)
        self.add_point_button.clicked.connect(self.add_point_from_pen)
        self.update_point_button.clicked.connect(self.update_point_from_pen)
        self.preview_point_button.clicked.connect(self.preview_point)
        self.delete_point_button.clicked.connect(self.delete_point)
        self.point_up_button.clicked.connect(lambda: self.move_point(-1))
        self.point_down_button.clicked.connect(lambda: self.move_point(1))
        self.recompute_button.clicked.connect(self.recompute_from_joints)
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
            return fit_plane(surface.xyz(), surface.flip), None
        except SurfaceError as exc:
            return None, str(exc)

    def _fill_list(self, select=None):
        self._filling = True
        try:
            with QSignalBlocker(self.list):
                self.list.clear()
                for surface in self.surfaces:
                    item = QListWidgetItem(surface.name)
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

    def delete_surface(self):
        surface = self.selected()
        if surface is None:
            return
        if surface.points and QMessageBox.question(
                self, self.tr("Delete surface"),
                self.tr("Delete {0} and its {1} points?").format(surface.name, len(surface.points))) != QMessageBox.Yes:
            return
        row = self.surfaces.index(surface)
        self.surfaces.remove(surface)
        self._fill_list(self.surfaces[min(row, len(self.surfaces) - 1)].name if self.surfaces else None)
        self.window.message(f"{surface.name} deleted")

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
        if surface is None:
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
        self.window.message(f"{surface.name}: point {point.name} deleted")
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
        for button in (self.delete_surface_button, self.surface_up_button, self.surface_down_button, self.flip):
            button.setEnabled(surface is not None)
        self.recompute_button.setEnabled(surface is not None and any(p.joints is not None for p in surface.points))
        plane_ok = self.plane()[0] is not None
        for button in self.jog_buttons:
            button.setEnabled(plane_ok)

    def view_data(self):
        """For the 3D view: [(outline mm or None, points mm, names, selected, centre, normal)]."""
        chosen = self.selected()
        result = []
        for surface in self.surfaces:
            plane, _ = self.plane(surface)
            points = surface.xyz()
            outline = plane.outline(points) if plane is not None else None
            result.append((outline, points, [p.name for p in surface.points], surface is chosen,
                           None if plane is None else plane.centre, None if plane is None else plane.normal))
        return result

    def settings(self):
        selected = self.selected()
        return {"SURFACES": [surface_to_dict(s) for s in self.surfaces],
                "SURFACE_SELECTED": selected.name if selected else None}
