"""Tool tab: the tool on the J6 flange, loaded from a tool folder (robot/tool.py).

Every edit here is written to the loaded tool's tool.json (0.5 s after the last change, and
on exit); settings.json keeps only which tool was loaded (TOOL_PATH).
"""
import hashlib
import logging

import numpy as np
from PySide6.QtCore import QSignalBlocker, QTimer
from PySide6.QtWidgets import (QCheckBox, QDoubleSpinBox, QFileDialog, QGridLayout, QLabel, QListWidget,
                               QPushButton, QWidget)

from .. import config
from ..robot.collision import tool_box_corners_mm
from ..robot.tool import (DEFAULT_TOOL, SCALE_RANGE, TOOLS_DIR, Tool, ToolError, box_volume,
                          collision_shapes_mm, folder_from_setting, load_tool, path_setting, save_tool,
                          tool_meshes)

LOG = logging.getLogger(__name__)
SAVE_DELAY_MS = 500
BOX_FIELDS = [("x_up", "X up", "Length behind the flange axis, away from the pen tip (flange −X).", 0, 500),
              ("x_down", "X down", "Length from the flange axis towards the pen tip (flange +X).", 0, 500),
              ("y", "Y", "Width across the pen (flange Y), centred.", 0, 500),
              ("z", "Z", "Height out from the flange face (flange +Z).", 0, 500),
              ("x_offset", "Position X", "Moves the box along the flange X axis.", -500, 500),
              ("y_offset", "Position Y", "Moves the box along the flange Y axis.", -500, 500),
              ("z_offset", "Position Z", "Moves the box along the flange Z axis.", -500, 500)]


def _spin(low, high, decimals, suffix, name, tip):
    spin = QDoubleSpinBox()
    spin.setRange(low, high)
    spin.setDecimals(decimals)
    spin.setSuffix(suffix)
    spin.setAccessibleName(name)
    spin.setToolTip(tip)
    return spin


def _title(text):
    label = QLabel(text)
    label.setStyleSheet("font-weight: 600;")
    return label


def no_tool():
    """No tool on the flange: the TCP is the flange, nothing is drawn or checked."""
    return Tool(None, "No tool", [0.0, 0.0, 0.0])


def _startup_tool():
    """The tool loaded last (settings TOOL_PATH; "" is no tool), else tools/PenPlotter;
    (tool, error text). A tool that cannot be loaded gives no tool and the reason."""
    saved = getattr(config, "TOOL_PATH", None)
    if saved == "":
        return no_tool(), ""
    try:
        return load_tool(folder_from_setting(saved) if saved else DEFAULT_TOOL), ""
    except ToolError as exc:
        LOG.warning("Tool not loaded: %s", exc)
        return no_tool(), str(exc)


class ToolTab(QWidget):
    """The Tool tab. The window keeps its old names for the TCP spins (tool_offset) and the
    tool box spins (tool_box)."""
    AUTOSAVE = True  # Edits are written to tool.json (tests turn it off: tests/__init__.py).

    def __init__(self, window):
        super().__init__()
        self.window = window
        self.tool, error = _startup_tool()
        self.shapes_mm = []  # Collision envelopes (mm, flange frame), robot/tool.py.
        self.has_parts = False  # Parts loaded and shown (otherwise the box stands for the tool).
        self._save_timer = QTimer(self)
        self._save_timer.setSingleShot(True)
        self._save_timer.setInterval(SAVE_DELAY_MS)
        self._save_timer.timeout.connect(self.save_now)
        self._build()
        self._show_tool()
        if error:
            self.status.setText(self.tr("Tool not loaded: ") + error)

    # ----- UI -----
    def _build(self):
        header = QGridLayout(self)
        header.setColumnStretch(3, 1)
        self.name_label = QLabel()
        self.name_label.setStyleSheet("font-weight: 600;")
        self.load_button = QPushButton(self.tr("Load…"))
        self.load_button.setToolTip(self.tr("Load a tool folder (tool.json and its 3D files). A folder "
                                            "without tool.json gets one, with every 3D file in it as a part."))
        self.load_button.clicked.connect(self.choose_tool)
        self.none_button = QPushButton(self.tr("No tool"))
        self.none_button.setToolTip(self.tr("Work without a tool: the TCP is the J6 flange (DENSO tool 0), "
                                            "and no tool is drawn or checked for collisions."))
        self.none_button.clicked.connect(self.select_none)
        header.addWidget(self.name_label, 0, 0); header.addWidget(self.load_button, 0, 1)
        header.addWidget(self.none_button, 0, 2)
        self.status = QLabel()
        self.status.setWordWrap(True)
        header.addWidget(self.status, 1, 0, 1, 4)
        # Everything below is the loaded tool's; hidden with no tool.
        self.body = QWidget()
        header.addWidget(self.body, 2, 0, 1, 4)
        header.setRowStretch(3, 1)
        g = QGridLayout(self.body)
        g.setContentsMargins(0, 0, 0, 0)
        g.setColumnStretch(2, 1)
        row = 0
        g.addWidget(_title(self.tr("TCP")), row, 0, 1, 2)
        row += 1
        self.tcp = []
        for axis in "XYZ":
            spin = _spin(-500, 500, 1, " mm", f"Tool offset {axis}",
                         f"Tool head position along the J6 flange {axis} axis.")
            g.addWidget(QLabel(f"Tool {axis}"), row, 0); g.addWidget(spin, row, 1)
            self.tcp.append(spin)
            row += 1
        hint = QLabel(self.tr("Tool head position on the J6 flange (flange frame)."))
        hint.setWordWrap(True)
        g.addWidget(hint, row, 0, 1, 2)
        row += 1
        g.addWidget(_title(self.tr("Mounting")), row, 0, 1, 2)
        row += 1
        self.mounting_position, self.mounting_rotation, row = self._placement_spins(
            g, row, "Mounting", "the whole tool on the flange")
        self.part_labels = [_title(self.tr("Parts"))]  # Shown only for a tool with parts.
        g.addWidget(self.part_labels[0], row, 0, 1, 2)
        row += 1
        self.parts = QListWidget()
        self.parts.setAccessibleName(self.tr("Parts"))
        self.parts.setToolTip(self.tr("The tool's 3D files. Select one to move, turn or scale it."))
        self.parts.setMaximumHeight(90)
        self.parts.currentRowChanged.connect(self._show_part)
        g.addWidget(self.parts, row, 0, 1, 2)
        row += 1
        self.part_position, self.part_rotation, row = self._placement_spins(
            g, row, "Part", "the selected part within the tool", self.part_labels)
        self.part_scale = []
        for axis in "XYZ":
            spin = _spin(*SCALE_RANGE, 3, "", f"Part scale {axis}",
                         f"Stretches the selected part along its own {axis} axis (1 = as in the file); "
                         "for example a longer or wider pen.")
            spin.setSingleStep(0.05)
            label = QLabel(f"Scale {axis}")
            g.addWidget(label, row, 0); g.addWidget(spin, row, 1)
            self.part_scale.append(spin)
            self.part_labels.append(label)
            row += 1
        self.part_collision = QCheckBox(self.tr("Collision"))
        self.part_collision.setToolTip(self.tr("The self-collision guard checks this part against the arm "
                                               "(as its convex envelope)."))
        g.addWidget(self.part_collision, row, 0, 1, 2)
        row += 1
        self.part_widgets = [self.parts, *self.part_position, *self.part_rotation, *self.part_scale,
                             self.part_collision]
        self.box_title = _title(self.tr("Tool box"))
        g.addWidget(self.box_title, row, 0, 1, 2)
        row += 1
        self.box = {}
        self.box_widgets = [self.box_title]
        for key, label, tip, low, high in BOX_FIELDS:
            spin = _spin(low, high, 1, " mm", f"Tool box {label}",
                         tip + " The box stands for a tool without 3D parts in the collision checks.")
            text = QLabel(label)
            g.addWidget(text, row, 0); g.addWidget(spin, row, 1)
            self.box[key] = spin
            self.box_widgets += [text, spin]
            row += 1
        self.box_hint = QLabel(self.tr("A tool without 3D parts as a box on the flange (flange frame, pen "
                                       "along +X). Checked against the arm and, on the way to the start, "
                                       "against the paper."))
        self.box_hint.setWordWrap(True)
        g.addWidget(self.box_hint, row, 0, 1, 2)
        self.box_widgets.append(self.box_hint)
        g.setRowStretch(row + 1, 1)
        for spin in self.tcp:
            spin.valueChanged.connect(self._tcp_edited)
        for spin in (*self.mounting_position, *self.mounting_rotation, *self.box.values()):
            spin.valueChanged.connect(self._geometry_edited)
        for spin in (*self.part_position, *self.part_rotation, *self.part_scale):
            spin.valueChanged.connect(self._part_edited)
        self.part_collision.toggled.connect(self._part_edited)

    def _placement_spins(self, g, row, who, what, labels=None):
        positions, rotations = [], []
        for axis in "XYZ":
            spin = _spin(-1000, 1000, 1, " mm", f"{who} position {axis}",
                         f"Moves {what} along the flange {axis} axis.")
            label = QLabel(f"Position {axis}")
            g.addWidget(label, row, 0); g.addWidget(spin, row, 1)
            positions.append(spin)
            if labels is not None:
                labels.append(label)
            row += 1
        for axis in "XYZ":
            spin = _spin(-360, 360, 1, "°", f"{who} rotation {axis}",
                         f"Turns {what} about the flange {axis} axis (turns apply X, then Y, then Z).")
            label = QLabel(f"Rotation {axis}")
            g.addWidget(label, row, 0); g.addWidget(spin, row, 1)
            rotations.append(spin)
            if labels is not None:
                labels.append(label)
            row += 1
        return positions, rotations, row

    # ----- Showing a tool -----
    def _show_tool(self):
        tool = self.tool
        self.name_label.setText(tool.name)
        self.name_label.setToolTip(str(tool.folder) if tool.folder else self.tr("The TCP is the J6 flange."))
        self.status.setText("" if tool.folder is not None else
                            self.tr("No tool: the TCP is the J6 flange; no tool is drawn or checked for collisions."))
        self.body.setVisible(tool.folder is not None)
        self.none_button.setEnabled(tool.folder is not None)
        for spins, values in ((self.tcp, tool.tcp_mm), (self.mounting_position, tool.mounting_position_mm),
                              (self.mounting_rotation, tool.mounting_rotation_deg)):
            for spin, value in zip(spins, values):
                with QSignalBlocker(spin):
                    spin.setValue(float(value))
        for key, spin in self.box.items():
            with QSignalBlocker(spin):
                spin.setValue(float(tool.box_mm[key]))
        with QSignalBlocker(self.parts):
            self.parts.clear()
            self.parts.addItems([part.file for part in tool.parts])
            self.parts.setCurrentRow(0 if tool.parts else -1)
        self._show_part(self.parts.currentRow())
        self.apply_geometry()

    def _show_part(self, index):
        part = self.tool.parts[index] if 0 <= index < len(self.tool.parts) else None
        for spins, values in ((self.part_position, part.position_mm if part else [0, 0, 0]),
                              (self.part_rotation, part.rotation_deg if part else [0, 0, 0]),
                              (self.part_scale, part.scale if part else [1, 1, 1])):
            for spin, value in zip(spins, values):
                with QSignalBlocker(spin):
                    spin.setValue(float(value))
        with QSignalBlocker(self.part_collision):
            self.part_collision.setChecked(bool(part.collision) if part else False)
        for widget in self.part_widgets[1:]:
            widget.setEnabled(part is not None)

    def apply_geometry(self):
        """Show the tool in the 3D view and give it to the self-collision guard."""
        tool, view, window = self.tool, self.window.robot_view, self.window
        try:
            meshes = tool_meshes(tool)
        except ToolError as exc:
            meshes = None
            self.status.setText(self.tr("3D parts not shown; the tool box stands for the tool: ") + str(exc))
        self.has_parts = bool(meshes)
        box = None if self.has_parts or tool.folder is None else tool_box_corners_mm(box_volume(tool.box_mm))
        if self.has_parts:
            self.shapes_mm = collision_shapes_mm(tool, meshes)
        else:
            self.shapes_mm = [] if box is None else [box]
        view.set_tool_parts([(m.vertices_mm, m.faces, m.part.color) for m in meshes or []])
        view.set_tool_box(box)
        for widget in self.box_widgets + list(self.box.values()):
            widget.setVisible(not tool.parts or not self.has_parts)
        for widget in self.part_widgets + self.part_labels:
            widget.setVisible(bool(tool.parts))
        if not hasattr(window, "tool_tab"):
            return  # Still building the window: it gives the checker the tool when it builds it.
        checker = getattr(window, "_collision_checker", None)
        if checker is not None:
            checker.set_tool_shapes(self.shapes_mm)
        window._schedule_collision_preview()
        if hasattr(window, "plotter"):
            window.plotter.invalidate_track()

    # ----- Edits -----
    def _tcp_edited(self, *_):
        self.tool.tcp_mm = [spin.value() for spin in self.tcp]
        self._save_later()

    def _geometry_edited(self, *_):
        tool = self.tool
        tool.mounting_position_mm = [spin.value() for spin in self.mounting_position]
        tool.mounting_rotation_deg = [spin.value() for spin in self.mounting_rotation]
        tool.box_mm = {key: spin.value() for key, spin in self.box.items()}
        self.apply_geometry()
        self._save_later()

    def _part_edited(self, *_):
        index = self.parts.currentRow()
        if not 0 <= index < len(self.tool.parts):
            return
        part = self.tool.parts[index]
        part.position_mm = [spin.value() for spin in self.part_position]
        part.rotation_deg = [spin.value() for spin in self.part_rotation]
        part.scale = [spin.value() for spin in self.part_scale]
        part.collision = self.part_collision.isChecked()
        self.apply_geometry()
        self._save_later()

    def _save_later(self):
        if self.tool.folder is not None and self.AUTOSAVE:
            self._save_timer.start()

    def save_now(self):
        """Write the tool's tool.json."""
        self._save_timer.stop()
        try:
            save_tool(self.tool)
        except OSError as exc:
            LOG.error("Tool not saved: %s", exc)
            self.status.setText(self.tr("Tool not saved: ") + str(exc))

    def flush(self):
        """Save a waiting edit (on exit and before loading another tool)."""
        if self._save_timer.isActive():
            self.save_now()

    # ----- Loading -----
    def choose_tool(self):
        start = str(self.tool.folder.parent if self.tool.folder else TOOLS_DIR)
        folder = QFileDialog.getExistingDirectory(self, self.tr("Load tool"), start)
        if folder:
            self.load(folder)

    def load(self, folder):
        """Load a tool folder; False (with the reason shown) when it cannot be used."""
        try:
            tool = load_tool(folder)
        except ToolError as exc:
            self.status.setText(self.tr("Tool not loaded: ") + str(exc))
            return False
        self.flush()
        self.tool = tool
        self._show_tool()
        self.window._tool_changed()
        LOG.info("Tool loaded: %s", tool.folder)
        return True

    def select_none(self):
        """No tool: the TCP is the flange; nothing is drawn or checked for a tool."""
        self.flush()
        self.tool = no_tool()
        self._show_tool()
        self.window._tool_changed()
        LOG.info("No tool")

    # ----- For the rest of the app -----
    def box_mm(self):
        """The tool box when it stands for the tool (no 3D parts shown) and has a volume, else None."""
        if self.has_parts or self.tool.folder is None:
            return None
        return box_volume({key: spin.value() for key, spin in self.box.items()})

    def points_mm(self):
        """Every collision point of the tool (mm, flange frame), or None without a tool."""
        return np.vstack(self.shapes_mm) if self.shapes_mm else None

    def key(self):
        """A fingerprint of the tool's collision geometry (toolpath cache)."""
        digest = hashlib.sha256()
        for shape in self.shapes_mm:
            digest.update(np.ascontiguousarray(np.round(shape, 4)).tobytes())
        return digest.hexdigest()

    def path_setting(self):
        """TOOL_PATH for settings.json; "" for no tool."""
        return path_setting(self.tool.folder) if self.tool.folder is not None else ""
