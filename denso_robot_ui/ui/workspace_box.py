"""Plotter tab: the Workspace (user, 2026-12-29). Several objects (SVG / DXF drawings and texts),
each with its own X, Y, Rotation and Scale, plotted together with the same settings
(plotter/workspace.py merges them into one drawing).

The X, Y, Rotation and Scale fields edit the selected object; Paper height and Tilt are the whole
workspace's. In the 3D / 2D view: a click selects the object under the cursor (empty space: none),
Shift + drag moves or turns the object under the cursor, Shift + wheel scales it; Del deletes the
selected object, Ctrl+Z brings back the last deleted one, Esc clears the selection.

The paper plane: the workspace's coordinates are the robot's X and Y on the paper; Tilt turns the
plane about the paper sheet's centre (Paper X / Y) at Paper height.
"""
from __future__ import annotations

import json
import logging
import math
from pathlib import Path

import numpy as np
from PySide6.QtCore import Qt
from PySide6.QtGui import QKeySequence, QShortcut
from PySide6.QtWidgets import QFileDialog, QHBoxLayout, QListWidget, QPushButton

from ..plotter.drawing import DrawingError, parse_drawing
from ..plotter.track import Placement, place, place_paths
from ..plotter.surface import next_name, surface_from_dict, surface_to_dict
from ..plotter.workspace import (FILE_FILTER, FILE_SUFFIX, WorkObject, beside, combine, object_at,
                                 workspace_from_dict, workspace_to_dict)
from ..robot.tool import folder_from_setting, path_setting

LOG = logging.getLogger("denso_robot_ui.ui.plotter_tab")
LIST_ROWS = 4  # Object list height, rows.


class WorkspaceMixin:
    """Mixed into PlotterTab (plotter_tab.py)."""

    # ----- Widgets -----
    def _build_workspace(self, grid):
        """The object list and its buttons in the Workspace box, rows 0–2 of `grid`."""
        self.object_list = QListWidget()
        self.object_list.setAccessibleName("Workspace objects")
        self.object_list.setToolTip(self.tr(
            "The workspace's objects, plotted in this order with the same settings. Select one to place it with "
            "X, Y, Rotation and Scale, or click it in the 3D view. Del deletes the selected object; Ctrl+Z "
            "brings it back."))
        self.object_list.setMaximumHeight(self.object_list.sizeHintForRow(0) * LIST_ROWS + 30
                                          if self.object_list.sizeHintForRow(0) > 0 else 110)
        self.load_button = QPushButton(self.tr("Add drawing…"))
        self.load_button.setToolTip(self.tr("Add an SVG or DXF drawing to the workspace. Texts come from the "
                                            "Text plotting tab (Add to workspace)."))
        self.remove_button = QPushButton(self.tr("Delete"))
        self.remove_button.setToolTip(self.tr("Delete the selected object (Del). Ctrl+Z brings it back."))
        self.up_button = QPushButton(self.tr("Up"))
        self.up_button.setToolTip(self.tr("Plot the selected object earlier."))
        self.down_button = QPushButton(self.tr("Down"))
        self.down_button.setToolTip(self.tr("Plot the selected object later."))
        self.edit_text_button = QPushButton(self.tr("Edit text"))
        self.edit_text_button.setToolTip(self.tr("Open the selected text in the Text plotting tab to change it."))
        self.open_button = QPushButton(self.tr("Open workspace…"))
        self.open_button.setToolTip(self.tr("Open a saved workspace (its objects, their placements, paper height "
                                            "and tilt), replacing this one. Plot settings are not in it."))
        self.save_button = QPushButton(self.tr("Save workspace…"))
        self.save_button.setToolTip(self.tr("Save the objects, their placements, paper height and tilt to a file "
                                            "(*.workspace.json). Plot settings are not saved in it."))
        rows = (QHBoxLayout(), QHBoxLayout())
        for button in (self.load_button, self.remove_button, self.up_button, self.down_button, self.edit_text_button):
            rows[0].addWidget(button)
        for button in (self.open_button, self.save_button):
            rows[1].addWidget(button)
        for row in rows:
            row.setContentsMargins(0, 0, 0, 0)
            row.addStretch()
        grid.addWidget(self.object_list, 0, 0, 1, 3)
        grid.addLayout(rows[0], 1, 0, 1, 3)
        grid.addLayout(rows[1], 2, 0, 1, 3)
        self.load_button.clicked.connect(lambda: self.add_file())
        self.remove_button.clicked.connect(lambda: self.remove_object())
        self.up_button.clicked.connect(lambda: self.move_object(-1))
        self.down_button.clicked.connect(lambda: self.move_object(1))
        self.edit_text_button.clicked.connect(self.edit_text_object)
        self.open_button.clicked.connect(lambda: self.open_workspace())
        self.save_button.clicked.connect(lambda: self.save_workspace())
        self.object_list.currentRowChanged.connect(self._list_selected)
        for keys, action in ((QKeySequence.Delete, lambda: self.remove_object()), (QKeySequence.Undo, self.undo_remove)):
            QShortcut(keys, self.object_list, action, context=Qt.WidgetShortcut)

    def _show_objects(self):
        """The list and the buttons follow the objects and the selection."""
        self._listing = True
        try:
            self.object_list.clear()
            for number, obj in enumerate(self.objects, 1):
                width, height = obj.size * obj.scale
                kind = self.tr("text") if obj.kind == "text" else Path(obj.name).suffix.lstrip(".").upper()
                self.object_list.addItem(f"{number}. {obj.name} ({kind}, {width:.0f} × {height:.0f} mm)")
            self.object_list.setCurrentRow(self.objects.index(self.selected) if self.selected in self.objects else -1)
        finally:
            self._listing = False
        index = self.objects.index(self.selected) if self.selected in self.objects else None
        self.remove_button.setEnabled(index is not None)
        self.up_button.setEnabled(bool(index))
        self.down_button.setEnabled(index is not None and index < len(self.objects) - 1)
        self.edit_text_button.setEnabled(index is not None and self.selected.kind == "text")
        self.save_button.setEnabled(bool(self.objects))
        for key in ("x", "y", "rz"):
            self.place_spins[key].setEnabled(index is not None)
        self.scale.setEnabled(index is not None)

    def _list_selected(self, row):
        if not getattr(self, "_listing", False):
            self.select_object(self.objects[row] if 0 <= row < len(self.objects) else None)

    # ----- Objects -----
    @property
    def file_path(self):
        """The selected object's file ("" for a text, a restored copy or nothing selected)."""
        selected = getattr(self, "selected", None)
        return selected.file_path if selected is not None else ""

    @file_path.setter
    def file_path(self, value):
        if getattr(self, "selected", None) is not None:
            self.selected.file_path = str(value or "")

    def plot_name(self):
        """The plot's name in recordings: the one object's file or name, else "workspace"."""
        if len(self.objects) == 1:
            return self.objects[0].file_path or self.objects[0].name
        return "workspace"

    def select_object(self, obj):
        """Select `obj` (None: none): its placement goes to X, Y, Rotation and Scale."""
        self.selected = obj if obj in self.objects else None
        if self.selected is not None:
            self._showing_object = True
            try:
                self.place_spins["x"].setValue(obj.x)
                self.place_spins["y"].setValue(obj.y)
                self.place_spins["rz"].setValue((obj.rotation + 180.0) % 360.0 - 180.0)
                self.scale.setValue(obj.scale * 100.0)
            finally:
                self._showing_object = False
        self._show_objects()
        self._show_file()
        self._show_workspace()

    def _set_objects(self, objects, selected=None):
        """Replace the workspace's objects (the undo list is cleared)."""
        self.objects = list(objects)
        self._deleted = []
        self.selected = None
        self._workspace_changed()
        self.select_object(selected if selected in self.objects else (self.objects[0] if self.objects else None))

    def _parse(self, name, data, text=None):
        """A Drawing of a file or a text's SVG; None after telling the user why not."""
        try:
            drawing = parse_drawing("Text.svg" if text is not None else name, data)
        except DrawingError as exc:
            self.window.message(f"Drawing load failed: {exc}")
            return None
        drawing.name = name
        return drawing

    def add_object(self, obj):
        """Add `obj` at the end, beside the selected object, and select it."""
        x, y = beside(self.objects, self.selected, obj.drawing)
        if x is not None:
            obj.x, obj.y = x, y
        self.objects.append(obj)
        self._workspace_changed()
        self.select_object(obj)
        return obj

    def add_object_data(self, name, data, text=None):
        """Add a drawing from bytes (with `text`: a text from the Text plotting tab); the new object."""
        self._startup_restored = True  # Added now: the saved workspace is not restored over it.
        drawing = self._parse(name, data, text)
        if drawing is None:
            return None
        obj = WorkObject(name, data, drawing, "text" if text is not None else "drawing", text,
                         x=self.place_spins["x"].value(), y=self.place_spins["y"].value())
        self._loaded_message(obj)
        return self.add_object(obj)

    def add_file(self, path=None):
        """Add an SVG / DXF file (a dialog without `path`); the new object or None."""
        if path is None:
            start = str(Path(self.file_path).parent) if self.file_path else ""
            path, _ = QFileDialog.getOpenFileName(self, "Add drawing", start,
                                                  "Drawings (*.svg *.dxf);;SVG (*.svg);;DXF (*.dxf)")
            if not path:
                return None
        try:
            data = Path(path).read_bytes()
        except OSError as exc:
            self.window.message(f"Drawing load failed: {exc}")
            return None
        obj = self.add_object_data(Path(path).name, data)
        if obj is not None:
            obj.file_path = str(path)
            self._show_file()
        return obj

    def update_object_data(self, obj, name, data, text=None):
        """Replace an object's drawing (Edit text, or a new file for it), keeping its placement."""
        if obj not in self.objects:
            return False
        drawing = self._parse(name, data, text)
        if drawing is None:
            return False
        obj.name, obj.data, obj.drawing, obj.text = name, data, drawing, text
        self._workspace_changed()
        self.select_object(obj)
        return True

    def _loaded_message(self, obj):
        skipped = ", ".join(f"{count} {kind}" for kind, count in obj.drawing.skipped.items())
        self.window.message(f"{obj.name} added: {len(obj.drawing.strokes)} lines, {obj.drawing.length_mm:.0f} mm of "
                            "line" + (f"; skipped {skipped}" if skipped else ""))

    def remove_object(self, obj=None):
        """Delete `obj` (the selected one); Ctrl+Z brings it back."""
        obj = obj or self.selected
        if obj not in self.objects or self._locked():
            return False
        index = self.objects.index(obj)
        self.objects.remove(obj)
        self._deleted.append((index, obj))
        self._workspace_changed()
        self.select_object(self.objects[min(index, len(self.objects) - 1)] if self.objects else None)
        self.window.message(f"{obj.name} deleted from the workspace; Ctrl+Z brings it back")
        return True

    def undo_remove(self):
        """Bring back the last deleted object, where it was."""
        if not self._deleted or self._locked():
            return False
        index, obj = self._deleted.pop()
        self.objects.insert(min(index, len(self.objects)), obj)
        self._workspace_changed()
        self.select_object(obj)
        self.window.message(f"{obj.name} back in the workspace")
        return True

    def move_object(self, step):
        """Move the selected object `step` places in the plot order."""
        if self.selected not in self.objects:
            return
        index = self.objects.index(self.selected)
        target = min(max(index + step, 0), len(self.objects) - 1)
        if target != index:
            self.objects.insert(target, self.objects.pop(index))
            self._workspace_changed()
            self._show_objects()

    def edit_text_object(self):
        if self.selected is not None and self.selected.kind == "text":
            self.window.text_tab.edit_object(self.selected)
            self.window.tabs.setCurrentWidget(self.window.text_tab)

    def _locked(self):
        return self.sim is not None or self.plotting

    # ----- The merged drawing and the view -----
    def frame(self):
        """The paper plane as a Placement: at Paper height through the paper sheet's centre, tilted by
        Tilt X / Y (scale 1, no turn). Workspace coordinates (mm) map onto it with place(..., center, frame),
        center = (frame.x, frame.y): untilted, they are the robot's X and Y."""
        x, y = self.paper_spins["x"].value(), self.paper_spins["y"].value()
        plane = self.surface_plane()[0] if hasattr(self, "surface_plane") else None
        if plane is not None:  # On a surface (Surface tab): its plane under the paper sheet's centre.
            return plane.frame(x, y)
        return Placement(x=x, y=y, z=self.place_spins["z"].value(), rx=self.place_spins["rx"].value(),
                         ry=self.place_spins["ry"].value())

    @staticmethod
    def frame_center(frame):
        return np.array([frame.x, frame.y])

    def to_workspace(self, point_mm, frame=None):
        """A point (mm) on the paper plane to workspace coordinates (mm)."""
        frame = frame or self.frame()
        local = frame.rotation().T @ (np.asarray(point_mm, float) - [frame.x, frame.y, frame.z])
        return local[:2] + self.frame_center(frame)

    def _workspace_changed(self):
        """The objects or the paper plane changed: merge again, drop the toolpath, redraw."""
        self.drawing = combine(self.objects)
        self.invalidate_track()
        self._show_workspace()

    def _show_workspace(self):
        if self.drawing is None:
            self.view.clear_plotter_layers("drawing", "outline", "outlines")
            self.file_label.setText(self.tr("No drawing loaded"))
            self._show_objects()
            return
        frame = self.frame()
        center = self.frame_center(frame)
        runs = [run for path in place_paths(self.drawing.paths, center, frame) for run in path]
        self.view.set_plotter_layer("drawing", runs)
        others = [place([obj.outline()], center, frame)[0] for obj in self.objects if obj is not self.selected]
        self.view.set_plotter_layer("outlines", others or None)
        self.view.set_plotter_layer("outline", None if self.selected is None else
                                    place([self.selected.outline()], center, frame)[0])
        obj = self.selected
        if obj is None:
            text = self.tr("{n} objects; none selected").format(n=len(self.objects))
        else:
            width, height = obj.size * obj.scale
            scaled = "" if abs(obj.scale - 1.0) < 1e-9 else self.tr(" at {0:g} %").format(obj.scale * 100)
            skipped = ", ".join(f"{count} {kind}" for kind, count in obj.drawing.skipped.items())
            text = (f"{obj.name}: {len(obj.drawing.strokes)} lines, {width:.1f} × {height:.1f} mm{scaled}"
                    + (f"\n{self.tr('Skipped (not supported)')}: {skipped}" if skipped else ""))
        if len(self.objects) > 1:
            text += "\n" + self.tr("Workspace: {n} objects, {l:.0f} mm of line").format(
                n=len(self.objects), l=self.drawing.length_mm)
        self.file_label.setText(text)
        self._show_objects()

    def _object_under(self, ev):
        """The object under the mouse, or None."""
        frame = self.frame()
        hit = self._plane_hit(ev, frame)
        return None if hit is None else object_at(self.objects, self.to_workspace(hit, frame))

    def handle_view_click(self, ev):
        """A click (no drag) in the 3D / 2D view: select the object under it; empty space: none."""
        if self._locked() or not self.objects:
            return
        self.select_object(self._object_under(ev))

    def handle_view_key(self, ev):
        """Del, Ctrl+Z and Esc in the 3D / 2D view; True when used."""
        if self._locked():
            return False
        if ev.key() == Qt.Key_Delete and self.selected is not None:
            return self.remove_object()
        if ev.matches(QKeySequence.Undo) and self._deleted:
            return self.undo_remove()
        if ev.key() == Qt.Key_Escape and self.selected is not None:
            self.select_object(None)
            return True
        return False

    def _drag_object(self, kind, ev):
        """Shift + mouse on an object: left-drag moves it, right-drag turns it about its centre,
        the wheel scales it (the object under the cursor, else the selected one)."""
        if kind == "wheel":
            obj = self._object_under(ev) or self.selected
            if obj is None:
                return False
            if obj is not self.selected:
                self.select_object(obj)
            notches = ev.angleDelta().y() / 120.0 or ev.angleDelta().x() / 120.0
            self.scale.setValue(self.scale.value() * self.WHEEL_SCALE_STEP ** notches)
            return True
        if kind == "press":
            if ev.button() not in (Qt.LeftButton, Qt.RightButton):
                return False
            frame = self.frame()
            hit = self._plane_hit(ev, frame)
            obj = None if hit is None else object_at(self.objects, self.to_workspace(hit, frame))
            if obj is None:
                return False
            self.select_object(obj)
            self._drag = {"mode": "move" if ev.button() == Qt.LeftButton else "rotate", "frame": frame,
                          "hit": self.to_workspace(hit, frame), "start": (obj.x, obj.y, obj.rotation)}
            return True
        if kind == "move" and self._drag is not None:
            frame = self._drag["frame"]
            hit = self._plane_hit(ev, frame)
            if hit is None or self.selected is None:
                return True
            a, b = self._drag["hit"], self.to_workspace(hit, frame)
            x, y, rotation = self._drag["start"]
            if self._drag["mode"] == "move":
                self.place_spins["x"].setValue(x + b[0] - a[0])
                self.place_spins["y"].setValue(y + b[1] - a[1])
            else:
                u, v = a - (x, y), b - (x, y)
                angle = math.degrees(math.atan2(u[0] * v[1] - u[1] * v[0], float(u @ v)))
                self.place_spins["rz"].setValue((rotation + angle + 180.0) % 360.0 - 180.0)
            return True
        if kind == "release":
            self._drag = None
            return True
        return False

    # ----- Settings and files -----
    def workspace_setting(self):
        saved = workspace_to_dict(self.objects, self.selected, self._paper_plane(), self.MAX_STORED_BYTES,
                                  path_setting)
        # On a surface (Plotter: Paper on): its name and a copy of its points, so a workspace file
        # opened elsewhere still knows the surface.
        name = self.on_surface() if hasattr(self, "on_surface") else None
        tab = getattr(self.window, "surface_tab", None)
        surface = tab.surface(name) if name and tab is not None else None
        if surface is not None:
            saved["surface"] = surface_to_dict(surface)
        return saved

    def _paper_plane(self):
        return {key: self.place_spins[key].value() for key in ("z", "rx", "ry")}

    def restore_workspace(self, saved, paper=False):
        """Objects from workspace_to_dict (settings or a file); `paper`: also its paper height and
        tilt. False when it held no object."""
        try:
            objects, selected, plane, problems = workspace_from_dict(saved, folder_from_setting)
        except DrawingError as exc:
            self.window.message(f"Workspace not loaded: {exc}", logging.WARNING)
            return False
        for problem in problems:
            self.window.message(f"Workspace object left out: {problem}", logging.WARNING)
        if paper:
            self._restore_surface(saved.get("surface"))
        if paper and plane:
            self._showing_object = True  # Set the plane once, below.
            try:
                for key, value in plane.items():
                    self.place_spins[key].setValue(value)
            finally:
                self._showing_object = False
            self.z_row.sync_slider()
        self._set_objects(objects, selected)
        return bool(objects)

    def _restore_surface(self, saved):
        """A workspace file's surface: drawn on again. A surface with its name and the same points is
        used; otherwise it is added to the Surface tab (renamed if the name is taken)."""
        tab = getattr(self.window, "surface_tab", None)
        if tab is None or not hasattr(self, "paper_on"):
            return
        if not isinstance(saved, dict):
            self.paper_on.setCurrentIndex(0)
            return
        try:
            surface = surface_from_dict(saved)
        except ValueError as exc:
            self.window.message(f"Workspace surface left out: {exc}", logging.WARNING)
            return
        same = tab.surface(surface.name)
        if same is None or surface_to_dict(same) != surface_to_dict(surface):
            if same is not None:
                surface.name = next_name({s.name for s in tab.surfaces}, surface.name + " ")
            tab.surfaces.append(surface)
            tab._fill_list(tab.selected().name if tab.selected() else surface.name)
            self.window.message(f"Surface {surface.name} added from the workspace file (Surface tab)")
        self.surfaces_changed()
        self.paper_on.setCurrentIndex(max(0, self.paper_on.findData(surface.name)))

    def save_workspace(self, path=None):
        if path is None:
            path, _ = QFileDialog.getSaveFileName(self, self.tr("Save workspace"), "plot" + FILE_SUFFIX, FILE_FILTER)
            if not path:
                return False
        if not str(path).endswith(FILE_SUFFIX):
            path = str(Path(path).with_suffix("")) + FILE_SUFFIX
        try:
            Path(path).write_text(json.dumps(self.workspace_setting(), indent=1), encoding="utf-8")
        except OSError as exc:
            self.window.message(f"Workspace not saved: {exc}", logging.WARNING)
            return False
        self.window.message(f"Workspace saved as {path}")
        return True

    def open_workspace(self, path=None):
        if self._locked():
            return False
        if path is None:
            path, _ = QFileDialog.getOpenFileName(self, self.tr("Open workspace"), "", FILE_FILTER)
            if not path:
                return False
        try:
            saved = json.loads(Path(path).read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            self.window.message(f"Workspace not opened: {exc}", logging.WARNING)
            return False
        self._startup_restored = True
        if self.restore_workspace(saved, paper=True):
            self.window.message(f"Workspace {Path(path).name} opened: {len(self.objects)} objects")
            return True
        return False
