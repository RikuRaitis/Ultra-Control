"""Plotter tab: the Workspace (user, 2026-12-29). Several objects (SVG / DXF drawings and texts),
each with its own X, Y, Rotation and Scale, plotted together with the same settings
(plotter/workspace.py merges them into one drawing).

The X, Y, Rotation and Scale fields edit the selected object. In the 3D / 2D view: a click selects the object under the cursor (empty space: none),
Shift + drag moves or turns the object under the cursor, Shift + wheel scales it; Del deletes the
selected object, Ctrl+Z brings back the last deleted one, Esc clears the selection.

The plane: the surface plotted on (Plot to, Surface). The workspace's coordinates are the robot's X
and Y, tilted onto the surface about the paper sheet's centre (Paper X / Y).
"""
from __future__ import annotations

import json
import logging
import math
from pathlib import Path

import numpy as np
from PySide6.QtCore import Qt
from PySide6.QtGui import QKeySequence, QShortcut
from PySide6.QtWidgets import QFileDialog, QHBoxLayout, QListWidget

from ..plotter.drawing import DrawingError, Piece, parse_drawing
from ..plotter.track import Placement, place, place_paths
from ..plotter.surface import next_name, same_place, surface_from_dict, surface_to_dict
from ..plotter.workspace import (FILE_FILTER, FILE_SUFFIX, WorkObject, beside, combine, object_at,
                                 workspace_from_dict, workspace_to_dict)
from ..robot.tool import folder_from_setting, path_setting
from .icons import icon_button

LOG = logging.getLogger("denso_robot_ui.ui.plotter_tab")
MAX_LIST_ROWS = 10  # The object list grows with its objects up to this many rows, then scrolls.
DISPLAY_STRIDE = 5  # Curve samples are 0.02 mm apart; every 5th (0.1 mm) is plenty on screen.


def _display_paths(paths):
    """The drawing's paths with only the points worth showing: thinned before they are placed."""
    def thin(points):
        return np.vstack([points[:-1:DISPLAY_STRIDE], points[-1:]]) if len(points) > DISPLAY_STRIDE + 1 else points
    return [[Piece(piece.kind, thin(piece.points)) for piece in path] for path in paths]


class WorkspaceMixin:
    """Mixed into PlotterTab (plotter_tab.py)."""

    # ----- Widgets -----
    def _build_workspace(self, grid):
        """The object list and its buttons in the Workspace box, rows 0–1 of `grid`."""
        self.object_list = QListWidget()
        self.object_list.setAccessibleName("Workspace objects")
        self.object_list.setToolTip(self.tr(
            "The workspace's objects, plotted in this order with the same settings. Select one to place it with "
            "X, Y, Rotation and Scale, or click it in the 3D view. Del deletes the selected object; Ctrl+Z "
            "brings it back."))
        # One row of icons (user, 2026-12-31; two rows of texts before): the texts are in the tooltips.
        self.load_button = icon_button("add", self.tr("Add drawing…"), self.tr(
            "An SVG or DXF drawing. Texts come from the Text plotting tab (Add to workspace)."))
        self.remove_button = icon_button("delete", self.tr("Delete"), self.tr(
            "The selected object (Del). Ctrl+Z brings it back."))
        self.up_button = icon_button("up", self.tr("Up"), self.tr("Plot the selected object earlier."))
        self.down_button = icon_button("down", self.tr("Down"), self.tr("Plot the selected object later."))
        self.edit_text_button = icon_button("edit_text", self.tr("Edit text"), self.tr(
            "Open the selected text in the Text plotting tab to change it."))
        self.open_button = icon_button("open", self.tr("Open workspace…"), self.tr(
            "A saved workspace (its objects, their placements and its surface), replacing this one. Plot settings "
            "are not in it."))
        self.save_button = icon_button("save", self.tr("Save workspace…"), self.tr(
            "The objects, their placements and the surface, to a file (*.workspace.json). Plot settings are not "
            "saved in it."))
        row = QHBoxLayout()
        row.setContentsMargins(0, 0, 0, 0)
        for button in (self.load_button, self.remove_button, self.up_button, self.down_button, self.edit_text_button):
            row.addWidget(button)
        row.addStretch()
        for button in (self.open_button, self.save_button):
            row.addWidget(button)
        grid.addWidget(self.object_list, 0, 0, 1, 3)
        grid.addLayout(row, 1, 0, 1, 3)
        self.load_button.clicked.connect(lambda: self.add_file())
        self.remove_button.clicked.connect(lambda: self.remove_object())
        self.up_button.clicked.connect(lambda: self.move_object(-1))
        self.down_button.clicked.connect(lambda: self.move_object(1))
        self.edit_text_button.clicked.connect(self.edit_text_object)
        self.open_button.clicked.connect(lambda: self.open_workspace())
        self.save_button.clicked.connect(lambda: self.save_workspace())
        self.object_list.currentRowChanged.connect(self._list_selected)
        for keys, action in ((QKeySequence.Delete, lambda: self.remove_object()), (QKeySequence.Undo, lambda: self.window.undo_delete())):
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
        row = self.object_list.sizeHintForRow(0) if self.objects else self.object_list.fontMetrics().height() + 6
        self.object_list.setFixedHeight(row * min(max(len(self.objects), 1), MAX_LIST_ROWS)
                                        + 2 * self.object_list.frameWidth() + 2)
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
        if self.selected is not None and hasattr(self.window, "_undo_deleted"):
            self.window.object_selected()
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
        self.window.deleted(lambda: self.undo_remove(obj))
        self._workspace_changed()
        self.select_object(self.objects[min(index, len(self.objects) - 1)] if self.objects else None)
        self.window.message(f"{obj.name} deleted from the workspace; Ctrl+Z brings it back")
        return True

    def undo_remove(self, obj=None):
        """Bring back `obj` (the last deleted object), where it was; False when it can't be."""
        entry = next((e for e in reversed(self._deleted) if obj is None or e[1] is obj), None)
        if entry is None or self._locked():
            return False
        self._deleted.remove(entry)
        index, obj = entry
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
        return self.sim is not None or self.plotting or self.plot_paused

    # ----- The merged drawing and the view -----
    def frame(self):
        """The surface plotted on as a Placement: through its point under the paper sheet's centre, tilted
        as it is (scale 1, no turn). Workspace coordinates (mm) map onto it with place(..., center, frame),
        center = (frame.x, frame.y): untilted, they are the robot's X and Y."""
        x, y = self.paper_spins["x"].value(), self.paper_spins["y"].value()
        plane = self.surface_plane()[0]
        if plane is None:
            return Placement(x=x, y=y, z=0.0)  # Only to show the drawing: Generate refuses.
        frame = plane.frame(x, y)
        frame.z += self.surface_lift_mm / float(plane.normal[2])  # surface_lift_mm along the normal.
        return frame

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
            self.view.clear_plotter_layers("drawing", "outline", "outlines", "selected")
            self.file_label.setText(self.tr("No drawing loaded"))
            self._show_objects()
            return
        frame = self.frame()
        center = self.frame_center(frame)
        shown = (self.drawing, frame)  # Selecting an object changes only the outlines.
        if getattr(self, "_shown_drawing", None) != shown or not self.view.has_plotter_layer("drawing"):
            runs = [run for path in place_paths(_display_paths(self.drawing.paths), center, frame) for run in path]
            self.view.set_plotter_layer("drawing", runs)
            self._shown_drawing = shown
        others = [place([obj.outline()], center, frame)[0] for obj in self.objects if obj is not self.selected]
        self.view.set_plotter_layer("outlines", others or None)
        ring = None if self.selected is None else place([self.selected.outline()], center, frame)[0]
        self.view.set_plotter_layer("outline", ring)
        self.view.set_plotter_layer("selected", ring)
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

    def handle_view_key(self, ev):
        """Esc in the 3D / 2D view with an object selected; True when used. Del and Ctrl+Z: selection.py."""
        if ev.key() == Qt.Key_Escape and self.selected is not None and not self._locked():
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
        # The surface with a copy of its points, so a file opened elsewhere still knows it.
        surface = self.window.surface_tab.surface(self.on_surface())
        if surface is not None:
            saved["surface"] = surface_to_dict(surface)
        return saved

    def _paper_plane(self):
        """The height and tilt, as in files from before every plot had a surface (2026-12-31)."""
        frame = self.frame()
        return {key: getattr(frame, key) for key in ("z", "rx", "ry")}

    def restore_workspace(self, saved, paper=False):
        """Objects from workspace_to_dict (settings or a file); `paper`: also its surface. False when it held no object."""
        try:
            objects, selected, plane, problems = workspace_from_dict(saved, folder_from_setting)
        except DrawingError as exc:
            self.window.message(f"Workspace not loaded: {exc}", logging.WARNING)
            return False
        for problem in problems:
            self.window.message(f"Workspace object left out: {problem}", logging.WARNING)
        if paper:
            self._restore_surface(saved.get("surface"), plane)
        self._set_objects(objects, selected)
        return bool(objects)

    def _restore_surface(self, saved, plane):
        """Plot on a workspace file's surface. The Surface tab's own is used when it is the same plane;
        otherwise the file's is added there (renamed if the name is taken). Files from before 2026-12-31
        may have only a paper height and tilt (`plane`)."""
        tab = self.window.surface_tab
        if not isinstance(saved, dict):
            self.plot_at_height(*(float((plane or {}).get(key, 0.0)) for key in ("z", "rx", "ry")))
            return
        try:
            surface = surface_from_dict(saved)
        except ValueError as exc:
            self.window.message(f"Workspace surface left out: {exc}", logging.WARNING)
            return
        same = tab.surface(surface.name)
        if same is None or not same_place(same, surface):
            if same is not None:
                surface.name = next_name({s.name for s in tab.surfaces}, surface.name + " ")
            surface.fixed = False
            tab.add(surface)
            self.window.message(f"Surface {surface.name} added from the workspace file (Surface tab)")
        self.surfaces_changed()
        self.plot_on(surface.name)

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
