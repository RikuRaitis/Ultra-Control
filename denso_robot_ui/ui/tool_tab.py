"""Tool tab: the tool on the J6 flange, loaded from a tool folder (robot/tool.py).

Every edit here is written to the loaded tool's tool.json (0.5 s after the last change, and
on exit); settings.json keeps only which tool was loaded (TOOL_PATH).

A part value can be computed by a formula from the tool's parameters (ƒ after the value), and
Calibrate (Plotter tab) can move one part with the TCP (Moved by Calibrate); robot/tool.py.
"""
import hashlib
import logging

import numpy as np
from PySide6.QtCore import QSignalBlocker, QTimer
from PySide6.QtWidgets import (QAbstractItemView, QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog,
                               QGridLayout, QGroupBox, QHBoxLayout, QHeaderView, QLabel, QLineEdit, QListWidget,
                               QPushButton, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)

from .. import config
from ..robot.collision import tool_box_corners_mm
from ..robot.tool import (CONSTANTS, DEFAULT_TOOL, FIELDS, FUNCTIONS, SCALE_RANGE, TOOLS_DIR, Parameter, Tool,
                          ToolError, anchor_tcp_mm, apply_formulas, box_volume, collision_shapes_mm, folder_from_setting,
                          load_tool, parameter_name_error, path_setting, save_tool, tool_meshes)

from .form_grid import align_columns

LOG = logging.getLogger(__name__)
SAVE_DELAY_MS = 500
BOX_FIELDS = [("x_up", "X up", "Length behind the flange axis, away from the pen tip (flange −X).", 0, 500),
              ("x_down", "X down", "Length from the flange axis towards the pen tip (flange +X).", 0, 500),
              ("y", "Y", "Width across the pen (flange Y), centred.", 0, 500),
              ("z", "Z", "Height out from the flange face (flange +Z).", 0, 500),
              ("x_offset", "Position X", "Moves the box along the flange X axis.", -500, 500),
              ("y_offset", "Position Y", "Moves the box along the flange Y axis.", -500, 500),
              ("z_offset", "Position Z", "Moves the box along the flange Z axis.", -500, 500)]
PARAMETER_COLUMNS = ("Name", "Value", "Unit", "Min", "Max")
FORMULA_HELP = ("Formula from the tool's parameters: + − * / ** %, numbers, parameter names, "
                + ", ".join(sorted(FUNCTIONS)) + " and " + ", ".join(CONSTANTS) + " (angles in radians).")
ERROR_STYLE = "QLineEdit { border: 1px solid #ef3340; }"


def _spin(low, high, decimals, suffix, name, tip):
    spin = QDoubleSpinBox()
    spin.setRange(low, high)
    spin.setDecimals(decimals)
    spin.setSuffix(suffix)
    spin.setAccessibleName(name)
    spin.setToolTip(tip)
    return spin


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
        self.formula_errors = {}  # (part index, FIELDS key) -> reason; robot/tool.py apply_formulas.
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
        # Boxes (2026-12-14): two label + field pairs per row where the values pair up (X | Y), the
        # part values one per row with their formula beside them. Columns line up across boxes.
        body = QVBoxLayout(self.body)
        body.setContentsMargins(0, 0, 0, 0)

        def group(title):
            box = QGroupBox(title); grid = QGridLayout(box)
            body.addWidget(box)
            return box, grid

        # TCP: typed, or on a part (robot/tool.py tcp_anchor: a point in the part file's coordinates).
        _, tg = group(self.tr("TCP"))
        self.anchor_on = QCheckBox(self.tr("TCP on a part"))
        self.anchor_on.setToolTip(self.tr(
            "Put the TCP on a point of one of the tool's 3D parts (for example the pen tip). The TCP then "
            "follows the part: its formulas, the mounting and Calibrate. Off: the TCP is typed (Tool X, Y, Z)."))
        self.anchor_part = QComboBox()
        self.anchor_part.setAccessibleName(self.tr("TCP part"))
        self.anchor_part.setToolTip(self.tr("The part the TCP is on."))
        tg.addWidget(self.anchor_on, 0, 0, 1, 2); tg.addWidget(self.anchor_part, 0, 2, 1, 2)
        self.tcp, self.anchor_point, self.anchor_labels = [], [], []
        for index, axis in enumerate("XYZ"):
            spin = _spin(-500, 500, 1, " mm", f"Tool offset {axis}",
                         f"Tool head position along the J6 flange {axis} axis.")
            tg.addWidget(QLabel(f"Tool {axis}"), 1 + index, 0); tg.addWidget(spin, 1 + index, 1)
            self.tcp.append(spin)
            spin = _spin(-1000, 1000, 2, " mm", f"TCP point {axis}",
                         f"The TCP's {axis} on the part, in the part file's own coordinates (as in the 3D file, "
                         "before the part's scale, turn and position).")
            label = QLabel(f"Point {axis}")
            label.setToolTip(spin.toolTip())
            tg.addWidget(label, 1 + index, 2); tg.addWidget(spin, 1 + index, 3)
            self.anchor_point.append(spin); self.anchor_labels.append(label)
        hint = QLabel(self.tr("Tool X–Z: the tool head on the J6 flange (flange frame). Point X–Z: the TCP on "
                              "the part, in the part file's coordinates."))
        hint.setWordWrap(True); hint.setStyleSheet("color: #888;")
        tg.addWidget(hint, 4, 0, 1, 4)

        _, mg = group(self.tr("Mounting"))
        self.mounting_position, self.mounting_rotation = self._placement_spins(
            mg, "Mounting", "the whole tool on the flange")

        # Parts: the selected part's values, each with ƒ and its formula.
        parts_box, pg = group(self.tr("Parts"))
        self.part_labels = [parts_box]  # Shown only for a tool with parts.
        self.parts = QListWidget()
        self.parts.setAccessibleName(self.tr("Parts"))
        self.parts.setToolTip(self.tr("The tool's 3D files. Select one to move, turn or scale it."))
        self.parts.setMaximumHeight(90)
        self.parts.currentRowChanged.connect(self._show_part)
        pg.addWidget(self.parts, 0, 0, 1, 4)
        self.part_position, self.part_rotation, self.part_scale = [], [], []
        row = 1
        for values, what, low, high, decimals, suffix in ((self.part_position, "Position", -1000, 1000, 1, " mm"),
                                                         (self.part_rotation, "Rotation", -360, 360, 1, "°"),
                                                         (self.part_scale, "Scale", *SCALE_RANGE, 3, "")):
            for axis in "XYZ":
                tip = {"Position": f"Moves the selected part within the tool along the flange {axis} axis.",
                       "Rotation": f"Turns the selected part about the flange {axis} axis (turns apply X, then "
                                   "Y, then Z).",
                       "Scale": f"Stretches the selected part along its own {axis} axis (1 = as in the file); "
                                "for example a longer or wider pen."}[what]
                spin = _spin(low, high, decimals, suffix, f"Part {what.lower()} {axis}", tip)
                if what == "Scale":
                    spin.setSingleStep(0.05)
                label = QLabel(f"{what} {axis}")
                pg.addWidget(label, row, 0); pg.addWidget(spin, row, 1)
                values.append(spin); self.part_labels.append(label)
                row += 1
        # ƒ after each part value: the value is computed by the formula beside it.
        self.formula_checks, self.formula_edits = {}, {}
        spins = [*self.part_position, *self.part_rotation, *self.part_scale]
        for (key, _, _), spin in zip(FIELDS, spins):
            spin_row = pg.getItemPosition(pg.indexOf(spin))[0]
            check = QCheckBox("ƒ")
            check.setAccessibleName(self.tr("Formula on: ") + key)
            check.setToolTip(self.tr("Compute this value with the formula beside it (from the tool's "
                                     "parameters) instead of typing it."))
            edit = QLineEdit()
            edit.setAccessibleName(self.tr("Formula: ") + key)
            edit.setPlaceholderText(self.tr("formula, e.g. pen_length / 170"))
            edit.setToolTip(self.tr(FORMULA_HELP))
            cell = QHBoxLayout(); cell.setContentsMargins(0, 0, 0, 0)
            cell.addWidget(check); cell.addWidget(edit, 1)
            pg.addLayout(cell, spin_row, 2, 1, 2)
            check.toggled.connect(lambda on, key=key: self._formula_edited(key))
            edit.textEdited.connect(lambda _text, key=key: self._formula_edited(key))
            self.formula_checks[key], self.formula_edits[key] = check, edit
        self.part_collision = QCheckBox(self.tr("Collision"))
        self.part_collision.setToolTip(self.tr("The self-collision guard checks this part against the arm "
                                               "(as its convex envelope)."))
        pg.addWidget(self.part_collision, row, 0, 1, 2)
        row += 1
        self.formula_status = QLabel()
        self.formula_status.setWordWrap(True)
        self.formula_status.setStyleSheet("color: #ef3340;")
        pg.addWidget(self.formula_status, row, 0, 1, 4)
        row += 1
        # Calibrate moves one part with the TCP; how far is the calibration shift (flange frame).
        cg = QGridLayout(); cg.setContentsMargins(0, 0, 0, 0)
        pg.addLayout(cg, row, 0, 1, 4)
        calibration_label = QLabel(self.tr("Moved by Calibrate"))
        self.calibration_part = QComboBox()
        self.calibration_part.setAccessibleName(self.tr("Moved by Calibrate"))
        self.calibration_part.setToolTip(self.tr(
            "The part that Calibrate (Plotter tab) moves with the TCP: when Calibrate changes the TCP along the "
            "pen axis, this part moves the same distance (Shift X–Z, the calibration shift)."))
        cg.addWidget(calibration_label, 0, 0, 1, 2); cg.addWidget(self.calibration_part, 0, 2, 1, 2)
        self.calibration_shift = []
        shift_labels = [calibration_label]
        for index, axis in enumerate("XYZ"):
            spin = _spin(-500, 500, 1, " mm", f"Calibration shift {axis}",
                         f"Calibration shift: how far Calibrate has moved the part along the flange {axis} axis "
                         "(added after the mounting and the part's own values).")
            label = QLabel(f"Shift {axis}")
            label.setToolTip(spin.toolTip())
            cg.addWidget(label, 1 + index // 2, (index % 2) * 2); cg.addWidget(spin, 1 + index // 2, (index % 2) * 2 + 1)
            self.calibration_shift.append(spin); shift_labels.append(label)
        self.part_labels += shift_labels
        self.part_widgets = [self.parts, *self.part_position, *self.part_rotation, *self.part_scale,
                             self.part_collision, *self.formula_checks.values(), *self.formula_edits.values()]

        # Parameters: the measurements the formulas use, 0 or more per tool.
        self.parameter_title, ag = group(self.tr("Parameters"))
        self.parameter_table = QTableWidget(0, len(PARAMETER_COLUMNS))
        self.parameter_table.setHorizontalHeaderLabels([self.tr(text) for text in PARAMETER_COLUMNS])
        self.parameter_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.parameter_table.verticalHeader().hide()
        self.parameter_table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.parameter_table.setAccessibleName(self.tr("Parameters"))
        self.parameter_table.setToolTip(self.tr("The tool's measurements (for example the pen's length). Formulas "
                                                "use them by name; the value stays between min and max."))
        self.parameter_table.setMaximumHeight(130)
        self.parameter_table.itemChanged.connect(self._parameter_edited)
        ag.addWidget(self.parameter_table, 0, 0, 1, 4)
        self.add_parameter_button = QPushButton(self.tr("Add parameter"))
        self.add_parameter_button.clicked.connect(self.add_parameter)
        self.remove_parameter_button = QPushButton(self.tr("Remove parameter"))
        self.remove_parameter_button.setToolTip(self.tr("Remove the selected parameter."))
        self.remove_parameter_button.clicked.connect(self.remove_parameter)
        ag.addWidget(self.add_parameter_button, 1, 0, 1, 2); ag.addWidget(self.remove_parameter_button, 1, 2, 1, 2)
        self.part_widgets += [self.parameter_title, self.parameter_table, self.add_parameter_button,
                              self.remove_parameter_button, self.calibration_part, *self.calibration_shift,
                              self.anchor_on, self.anchor_part, *self.anchor_point]
        self.part_labels += self.anchor_labels

        self.box_title, bg = group(self.tr("Tool box"))
        self.box = {}
        self.box_widgets = [self.box_title]
        for index, (key, label, tip, low, high) in enumerate(BOX_FIELDS):
            spin = _spin(low, high, 1, " mm", f"Tool box {label}",
                         tip + " The box stands for a tool without 3D parts in the collision checks.")
            text = QLabel(label)
            bg.addWidget(text, index // 2, (index % 2) * 2); bg.addWidget(spin, index // 2, (index % 2) * 2 + 1)
            self.box[key] = spin
            self.box_widgets += [text, spin]
        self.box_hint = QLabel(self.tr("A tool without 3D parts as a box on the flange (flange frame, pen "
                                       "along +X). Checked against the arm and, on the way to the start, "
                                       "against the paper."))
        self.box_hint.setWordWrap(True); self.box_hint.setStyleSheet("color: #888;")
        bg.addWidget(self.box_hint, 4, 0, 1, 4)
        self.box_widgets.append(self.box_hint)
        body.addStretch(1)
        align_columns([tg, mg, pg, cg, bg])
        for spin in self.tcp:
            spin.valueChanged.connect(self._tcp_edited)
        for spin in (*self.mounting_position, *self.mounting_rotation, *self.box.values()):
            spin.valueChanged.connect(self._geometry_edited)
        for spin in (*self.part_position, *self.part_rotation, *self.part_scale):
            spin.valueChanged.connect(self._part_edited)
        self.part_collision.toggled.connect(self._part_edited)
        self.calibration_part.currentIndexChanged.connect(self._calibration_edited)
        self.anchor_on.toggled.connect(self._anchor_edited)
        self.anchor_part.currentIndexChanged.connect(self._anchor_edited)
        for spin in self.anchor_point:
            spin.valueChanged.connect(self._anchor_edited)
        for spin in self.calibration_shift:
            spin.valueChanged.connect(self._calibration_edited)

    def _placement_spins(self, g, who, what):
        """Position X–Z (left) and rotation X–Z (right), one axis per row."""
        positions, rotations = [], []
        for index, axis in enumerate("XYZ"):
            spin = _spin(-1000, 1000, 1, " mm", f"{who} position {axis}",
                         f"Moves {what} along the flange {axis} axis.")
            g.addWidget(QLabel(f"Position {axis}"), index, 0); g.addWidget(spin, index, 1)
            positions.append(spin)
            spin = _spin(-360, 360, 1, "°", f"{who} rotation {axis}",
                         f"Turns {what} about the flange {axis} axis (turns apply X, then Y, then Z).")
            g.addWidget(QLabel(f"Rotation {axis}"), index, 2); g.addWidget(spin, index, 3)
            rotations.append(spin)
        return positions, rotations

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
        with QSignalBlocker(self.calibration_part):
            self.calibration_part.clear()
            self.calibration_part.addItem(self.tr("None"), None)
            for part in tool.parts:
                self.calibration_part.addItem(part.file, part.file)
            self.calibration_part.setCurrentIndex(max(0, self.calibration_part.findData(tool.calibration_part)))
        for spin, value in zip(self.calibration_shift, tool.calibration_shift_mm):
            with QSignalBlocker(spin):
                spin.setValue(float(value))
        anchor = tool.tcp_anchor or {}
        with QSignalBlocker(self.anchor_part):
            self.anchor_part.clear()
            for part in tool.parts:
                self.anchor_part.addItem(part.file, part.file)
            self.anchor_part.setCurrentIndex(max(0, self.anchor_part.findData(anchor.get("part"))))
        with QSignalBlocker(self.anchor_on):
            self.anchor_on.setChecked(bool(anchor.get("on")))
        for spin, value in zip(self.anchor_point, anchor.get("point_mm", [0.0, 0.0, 0.0])):
            with QSignalBlocker(spin):
                spin.setValue(float(value))
        self._show_parameters()
        self.formula_errors = apply_formulas(tool)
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
        for widget in (*self.part_position, *self.part_rotation, *self.part_scale, self.part_collision,
                       *self.formula_checks.values(), *self.formula_edits.values()):
            widget.setEnabled(part is not None)
        spins = [*self.part_position, *self.part_rotation, *self.part_scale]
        for (key, _, _), spin in zip(FIELDS, spins):
            formula = (part.formulas.get(key) if part else None) or {}
            check, edit = self.formula_checks[key], self.formula_edits[key]
            with QSignalBlocker(check):
                check.setChecked(bool(formula.get("on")))
            if edit.text() != formula.get("expr", ""):
                edit.setText(formula.get("expr", ""))
            if part is not None:
                spin.setEnabled(not formula.get("on"))
        self._show_formula_errors()

    def _show_formula_errors(self):
        index = self.parts.currentRow()
        for key, edit in self.formula_edits.items():
            error = self.formula_errors.get((index, key))
            edit.setStyleSheet(ERROR_STYLE if error else "")
            edit.setToolTip(self.tr(FORMULA_HELP) if not error else self.tr("Not used: ") + error)
        lines = [f"{self.tool.parts[i].file} {key.replace('_', ' ')}: {reason}"
                 for (i, key), reason in sorted(self.formula_errors.items())]
        self.formula_status.setText(self.tr("Formula not used, value kept: ") + "; ".join(lines) if lines else "")
        self.formula_status.setVisible(bool(lines))

    def _show_parameters(self):
        table = self.parameter_table
        with QSignalBlocker(table):
            table.setRowCount(len(self.tool.parameters))
            for row, parameter in enumerate(self.tool.parameters):
                for column, value in enumerate((parameter.name, f"{parameter.value:g}", parameter.unit,
                                                f"{parameter.minimum:g}", f"{parameter.maximum:g}")):
                    table.setItem(row, column, QTableWidgetItem(value))

    def apply_geometry(self):
        """Show the tool in the 3D view and give it to the self-collision guard."""
        tool, view, window = self.tool, self.window.robot_view, self.window
        self._sync_anchor_tcp()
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
        view.panel.set_tool_part_colors([m.part.color for m in meshes or []])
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
        self._formulas_changed()

    def _formulas_changed(self):
        """Recompute the formula values, show them and the tool, and save."""
        self.formula_errors = apply_formulas(self.tool)
        self._show_part(self.parts.currentRow())
        self.apply_geometry()
        self._save_later()

    def _formula_edited(self, key):
        index = self.parts.currentRow()
        if not 0 <= index < len(self.tool.parts):
            return
        part = self.tool.parts[index]
        expr = self.formula_edits[key].text()  # As typed (a trailing space while typing stays).
        on = self.formula_checks[key].isChecked()
        if expr.strip() or on:
            part.formulas[key] = {"expr": expr, "on": on}
        else:
            part.formulas.pop(key, None)
        self._formulas_changed()

    def _parameter_edited(self, item):
        row = item.row()
        if not 0 <= row < len(self.tool.parameters):
            return
        table = self.parameter_table
        text = [table.item(row, column).text().strip() if table.item(row, column) else ""
                for column in range(len(PARAMETER_COLUMNS))]
        others = [p.name for i, p in enumerate(self.tool.parameters) if i != row]
        error = parameter_name_error(text[0], others)
        try:
            value, low, high = (float(text[1]), float(text[3]), float(text[4]))
        except ValueError:
            error = error or "value, min and max must be numbers"
        if not error and low > high:
            error = "min must be at most max"
        if error:
            self.status.setText(self.tr("Parameter not changed: ") + error)
            self._show_parameters()
            return
        self.status.setText("")
        self.tool.parameters[row] = Parameter(text[0], min(max(value, low), high), text[2], low, high)
        self._show_parameters()  # Shows the value kept within min and max.
        self._formulas_changed()

    def add_parameter(self):
        names = {p.name for p in self.tool.parameters}
        number = 1
        while f"p{number}" in names:
            number += 1
        self.tool.parameters.append(Parameter(f"p{number}", 0.0))
        self._show_parameters()
        self.parameter_table.setCurrentCell(len(self.tool.parameters) - 1, 0)
        self._formulas_changed()

    def remove_parameter(self):
        row = self.parameter_table.currentRow()
        if 0 <= row < len(self.tool.parameters):
            del self.tool.parameters[row]
            self._show_parameters()
            self._formulas_changed()

    def _calibration_edited(self, *_):
        self.tool.calibration_part = self.calibration_part.currentData()
        self.tool.calibration_shift_mm = [spin.value() for spin in self.calibration_shift]
        self.apply_geometry()
        self._save_later()

    def _anchor_edited(self, *_):
        if not self.tool.parts:
            return
        self.tool.tcp_anchor = {"part": self.anchor_part.currentData(),
                                "point_mm": [spin.value() for spin in self.anchor_point],
                                "on": self.anchor_on.isChecked()}
        self.apply_geometry()
        self._save_later()

    def _sync_anchor_tcp(self):
        """With the TCP on a part: show the TCP where the part puts it (the TCP spins are then
        read-only). Their change reaches the window like a typed TCP."""
        tcp = anchor_tcp_mm(self.tool)
        for spin in self.tcp:
            spin.setEnabled(tcp is None)
        if tcp is None:
            return
        for spin, value in zip(self.tcp, tcp):
            if abs(spin.value() - value) > 0.5 * 10 ** -spin.decimals():
                spin.setValue(value)
        self.tool.tcp_mm = tcp

    def calibrate_blocked(self):
        """Why Calibrate cannot set the TCP, or "": a TCP on a part moves only with that part."""
        anchor = self.tool.tcp_anchor
        if anchor_tcp_mm(self.tool) is not None and self.tool.calibration_part != anchor["part"]:
            return (f"the TCP is on {anchor['part']} (Tool tab); set Moved by Calibrate to {anchor['part']} "
                    "so Calibrate can move it")
        return ""

    def calibration_moved(self, axis, delta_mm):
        """Calibrate moved the TCP by delta_mm along the flange axis (0–2): move the part marked
        Moved by Calibrate the same way. Returns the part's file name, or None."""
        if self.tool.folder is None or not self.tool.calibration_part or not delta_mm:
            return None
        spin = self.calibration_shift[axis]
        spin.setValue(spin.value() + delta_mm)  # _calibration_edited shows and saves it.
        return self.tool.calibration_part

    def part_colors(self):
        """[(file name, colour)] of the tool's parts (View panel: Tool)."""
        return [(part.file, part.color) for part in self.tool.parts]

    def set_part_color(self, index, color):
        """A part's colour from the View panel; saved in tool.json."""
        if 0 <= index < len(self.tool.parts):
            self.tool.parts[index].color = color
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
