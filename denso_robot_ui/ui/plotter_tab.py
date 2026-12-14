"""Plotter tab: load an SVG/DXF drawing, place it, generate a pen track, simulate it and plot it."""
from __future__ import annotations

import base64
import hashlib
import json
import logging
import math
import time
from pathlib import Path

import numpy as np
from PySide6.QtCore import QThread, QTimer, Qt, Signal, QSignalBlocker
from PySide6.QtWidgets import (QCheckBox, QComboBox, QDialog, QDoubleSpinBox, QFileDialog, QGridLayout,
                               QGroupBox, QHBoxLayout, QLabel, QLineEdit, QMessageBox, QPushButton, QSpinBox,
                               QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)

from ..robot.denso_client import CORNER_PASS_MM_PER_N, MAX_PASS_N, pass_text
from .form_grid import align_columns
from .. import config
from .axis_row import JOG_STEPS, AxisRow
from .plot_progress import PlotProgressOverlay
from ..plotter.drawing import DrawingError, parse_drawing
from ..robot.command_list import controller_commands
from ..logging_setup import LOG_DIR
from ..plotter.recording import recording_folder, save_recording
from ..plotter.start_path import NoSafeStart, start_moves
from ..plotter.timing import (accel_mm_s2, accel_percent, path_acceleration, plot_timeline,
                              run_acceleration_mm_s2, speed_mm_s, speed_percent)
from ..plotter.track import (place_paths, MAX_BLEND_CORNER_DEG, SIMPLIFY_MM, Placement, build_track, outline, place,
                             robot_moves, solve_track_best, pen_turn_indices, check_track_collisions, display_path, smooth_points,
                             MIN_MOVE_DEG, RobotMove, TrackSolution, line_ends, matches_ends, path_ends,
                             stroke_ends, without_lines)

LOG = logging.getLogger(__name__)
PEN_AXES = (("Tool Z", 2), ("Tool X", 0), ("Tool Y", 1))
PEN_AXIS_MATCH_DEG = 30.0  # Calibrate picks the tool axis within this of straight into the paper.
PAPER_HEIGHT_MM = 0.0      # Default paper height (the pen tip's Z on the paper), given by hand.
SIM_FRAME_MS = 30
# A saved toolpath (PLOTTER_TOOLPATH) is reused only while these source files are unchanged:
# a change to the solver, the robot model or the self-collision check means solving again.
SOLVER_SOURCES = tuple(Path(__file__).resolve().parents[1] / name for name in
                       ("plotter/track.py", "ui/robot_model.py", "robot/collision.py"))
WHEEL_SCALE_STEP = 1.05  # Per wheel notch with Shift.
MAX_STORED_BYTES = 5_000_000  # Larger drawings are not copied into settings.json.
PLOT_KINDS = ("Plot", "Move to plot start")
# Show search: the worker pauses so each step of the pen-angle search can be seen.
SEARCH_FRAME_S = 0.04          # At most one 3D update per frame while solving.
SEARCH_SCREEN_POINT_S = 0.004  # Pause per move target in the quick check of an angle.
SEARCH_SOLVE_POINT_S = 0.003   # Pause per waypoint in the full solve.
SEARCH_START_S = 0.25          # Pause on each start pose.
SEARCH_RESULT_S = 0.4          # Pause on each angle's outcome.
SKIP_ROUNDS = 5  # Skip unreachable lines: at most this many solves again without the bad lines.
SEARCH_STAGES = {"screen": "quick check of the move targets", "solve": "full solve of every waypoint",
                 "turn": "full solve, lines only, the pen angle may change"}


def _search_name(angle, wrist):
    return f"{angle:.0f}° J5{'+' if wrist > 0 else '−'}"


class TrackWorker(QThread):
    """Solves every track waypoint with inverse kinematics off the UI thread."""
    progress = Signal(int)
    solved = Signal(object)
    failed = Signal(str)

    checking = Signal()  # Solving done; the self-collision check of the track starts.
    trying = Signal(float)  # Screening this pen angle about the pen's own axis.
    watched = Signal(object)  # Show search: one step of the search (dict, see solve_track_best).
    skipping = Signal(int)  # Skip unreachable lines: solving again without this many lines.

    def __init__(self, model, track, tool_offset_m, pen_axis, pen_direction, parent=None,
                 collision_checker=None, show_search=False, turn_track=None, rebuild=None):
        super().__init__(parent)
        self.model = model
        self.common = (np.array(tool_offset_m), pen_axis, np.array(pen_direction), dict(config.JOINT_LIMITS))
        self.track = track
        self.turn_track = turn_track  # Let the pen angle change: the lines-only track.
        # Skip unreachable lines: rebuild(ends) gives (track, turn_track) without the lines whose
        # (start, end) are in `ends`, or (None, None) when no line is left.
        self.rebuild = rebuild
        self.collision_checker = collision_checker
        self.show_search = show_search
        self._solved = []
        self._last_frame = 0.0

    def _pause(self, seconds):
        end = time.monotonic() + seconds
        while not self.isInterruptionRequested() and time.monotonic() < end:
            time.sleep(min(0.02, max(0.0, end - time.monotonic())))

    def _watch(self, event, **info):
        """Pass a search step to the 3D view, slowed down so it can be followed."""
        info["event"] = event
        if event == "point":
            if info["joints"] is not None:
                self._solved.append(info["index"])
            now = time.monotonic()
            if info["problem"] is not None or now - self._last_frame >= SEARCH_FRAME_S:
                self._last_frame = now
                self.watched.emit({**info, "indices": np.array(self._solved, dtype=int)})
            self._pause(SEARCH_SCREEN_POINT_S if info["stage"] == "screen" else SEARCH_SOLVE_POINT_S)
            return
        if event == "start":
            self._solved = []
        self.watched.emit(info)
        self._pause(SEARCH_RESULT_S if event == "result" else SEARCH_START_S if event == "start" else 0.1)

    def _solve(self, track, turn_track):
        def check_collisions(solution):
            self.checking.emit()
            return check_track_collisions(self.collision_checker, turn_track if solution.lines_only else track,
                                          solution, cancelled=self.isInterruptionRequested,
                                          progress=self.progress.emit)
        check = check_collisions if self.collision_checker is not None else None
        return solve_track_best(self.model, track, *self.common, cancelled=self.isInterruptionRequested,
                                progress=self.progress.emit, check=check, trying=self.trying.emit,
                                watch=self._watch if self.show_search else None, turn_track=turn_track)

    def run(self):
        try:
            track, turn_track, skipped = self.track, self.turn_track, []
            for round_ in range(SKIP_ROUNDS + 1):
                solution = self._solve(track, turn_track)
                if solution is None:
                    return  # Cancelled.
                if solution.reachable or self.rebuild is None or round_ == SKIP_ROUNDS:
                    break  # The solution always belongs to `track` / `turn_track`.
                # Skip unreachable lines: drop every line with a problem waypoint and solve again,
                # so what is plotted (travel included) is always checked as a whole.
                used = turn_track if solution.lines_only else track
                lines = sorted({int(line) for line in used.stroke[solution.failed]})
                if not lines:
                    break
                ends = skipped + line_ends(used, lines)
                rebuilt, rebuilt_turn = self.rebuild(ends)
                if rebuilt is None:
                    solution.nothing_left = True
                    skipped = ends
                    break
                track, turn_track, skipped = rebuilt, rebuilt_turn, ends
                self.skipping.emit(len(skipped))
            solution.track, solution.turn_track, solution.skipped = track, turn_track, skipped
            self.solved.emit(solution)
        except Exception as exc:  # Reported to the user; never crash the UI thread.
            LOG.exception("Track generation failed")
            self.failed.emit(str(exc))


class StatusLine(QLabel):
    """A plotter message line that is not shown on the tab: each new text goes to the
    window's status bar and the log file (`report`, UltraWindow.message). text() keeps
    the latest, for the code and tests that read it."""

    def __init__(self, report, text=""):
        super().__init__(text)
        self._report = report
        self._warning = False

    def setText(self, text):
        changed = text != self.text()
        super().setText(text)
        if changed and text:
            self._report(" · ".join(line for line in text.splitlines() if line.strip()),
                         logging.WARNING if self._warning else None)

    def show_progress(self, text):
        """A progress text (solve %, simulation time): status bar only, not logged."""
        super().setText(text)
        show = getattr(self._report, "__self__", None)
        if show is not None and hasattr(show, "show_progress"):
            show.show_progress(text)

    def setStyleSheet(self, style):
        """Plot messages mark problems in red; here that makes them warnings."""
        self._warning = "#e45b4a" in style
        super().setStyleSheet(style)


def _runs(points, down, want_down):
    """Polylines of consecutive track segments that draw (want_down) or travel."""
    runs, current = [], None
    for i in range(1, len(points)):
        if bool(down[i]) == want_down:
            if current is None:
                current = [points[i - 1]]
                runs.append(current)
            current.append(points[i])
        else:
            current = None
    return [np.array(r) for r in runs]


class PlotterTab(QWidget):
    def __init__(self, window):
        super().__init__()
        self.window = window
        self.view = window.robot_view
        self.drawing = None
        self.file_path = ""
        self.drawing_data = None  # (file name, bytes) of the loaded drawing, saved in settings.
        self._run_moves = []
        self.track = None
        self.solution = None
        self.worker = None
        self.sim = None
        self._drag = None
        self.sim_rate = 1.0  # Simulation runs in real time (tests speed it up).
        self.timeline = None
        self._plot_started = None
        self._recording = None  # (start time, moves, shares, speed) while a real plot records feedback.
        self.actual_trail = []  # Pen tip positions (mm) from the robot's feedback during a plot.
        self.sim_timer = QTimer(self)
        self.sim_timer.setInterval(SIM_FRAME_MS)
        self.sim_timer.timeout.connect(self._sim_step)
        self._search_results = []
        self._search_shown = False
        self._build()
        self.view.view.shift_handler = self.handle_view_mouse
        self._restored = False
        self._solution_key = None
        self._turn_track = None  # Let the pen angle change: the lines-only track of the solve.
        self._skipped_strokes = []  # Skip unreachable lines: the placed lines left out of the toolpath.
        # Plot progress over the bottom of the 3D view (robot runs and Simulate).
        self.progress = PlotProgressOverlay(self.view.view)
        self._progress_plan = None  # (planned end time of each run move, total) of the running plot.
        self._progress_move = None  # (move index, monotonic time it started).
        self.progress_timer = QTimer(self)
        self.progress_timer.setInterval(250)
        self.progress_timer.timeout.connect(self._update_progress)
        # The saved drawing and toolpath load after the window is shown (restore_saved, called by
        # the window), so the window appears sooner.
        self._startup_restored = False
        self._update_buttons()

    def restore_saved(self):
        """Load the saved drawing, then show the saved toolpath if nothing has changed since it was
        generated (nothing is solved). Runs once, after the window has set the tool offset and guard."""
        if self._startup_restored:
            return
        self._startup_restored = True
        self._restore_drawing()
        self._update_buttons()
        self.generate_track(saved_only=True)

    # ----- UI -----
    def _spin(self, low, high, value, suffix, decimals=1, step=1.0, name=""):
        spin = QDoubleSpinBox()
        spin.setRange(low, high); spin.setDecimals(decimals); spin.setSingleStep(step)
        spin.setSuffix(suffix); spin.setValue(value); spin.setAccessibleName(name)
        return spin

    def _pairs(self, grid, pairs, start_row=0):
        """Two label + widget pairs per row (a compact settings grid)."""
        for index, item in enumerate(pairs):
            row, column = start_row + index // 2, (index % 2) * 2
            if item is None:
                continue  # An empty place.
            label, widget = item
            if label is None:
                grid.addWidget(widget, row, column, 1, 2)
            else:
                grid.addWidget(QLabel(label), row, column); grid.addWidget(widget, row, column + 1)
        grid.setColumnStretch(1, 1); grid.setColumnStretch(3, 1)

    def _build(self):
        layout = QVBoxLayout(self)
        # Layout: the drawing, where it goes on the paper and how it becomes moves.
        file_box = QGroupBox(self.tr("Layout")); g = QGridLayout(file_box)
        file_box.setToolTip(self.tr(
            "Drawing center in robot coordinates, its rotation about Z and its scale. In the 3D view: "
            "Shift + drag moves the drawing, Shift + right-drag rotates it, Shift + wheel scales it."))
        # Drawing file: its path (Enter loads a typed or pasted path) and Browse; the drawing's size
        # on the next row (2026-12-14, replaced the Load SVG / DXF button).
        self.file_edit = QLineEdit()
        self.file_edit.setPlaceholderText(self.tr("SVG or DXF file"))
        self.file_edit.setAccessibleName("Drawing file")
        self.file_edit.setToolTip(self.tr("The drawing's file. Type or paste a path and press Enter to load it."))
        self.file_edit.setMinimumWidth(60)
        self.load_button = QPushButton(self.tr("Browse…"))
        self.load_button.setToolTip(self.tr("Choose an SVG or DXF drawing"))
        file_row = QHBoxLayout(); file_row.setContentsMargins(0, 0, 0, 0)
        file_row.addWidget(self.file_edit, 1); file_row.addWidget(self.load_button)
        self.file_label = QLabel(self.tr("No drawing loaded")); self.file_label.setWordWrap(True)
        g.addWidget(QLabel(self.tr("Drawing")), 0, 0); g.addLayout(file_row, 0, 1, 1, 3)
        g.addWidget(self.file_label, 1, 0, 1, 4)
        layout.addWidget(file_box)

        saved = getattr(config, "PLOTTER_PLACEMENT", {}) or {}
        default = Placement()
        self.place_spins = {}
        for key in ("x", "y", "z", "rx", "ry", "rz"):
            value = float(saved.get(key, PAPER_HEIGHT_MM if key == "z" else getattr(default, key)))
            if key == "z":
                # Paper height: the pen tip's Z on the paper.
                name = self.tr("Paper height")
                self.z_row = AxisRow(name, -900, 900, decimals=1, suffix=" mm", scale=10, small_step=0.1,
                                     big_step=5.0, name_width=self.fontMetrics().horizontalAdvance(name) + 8,
                                     linked=True)
                spin = self.z_row.spin
                spin.setValue(value); self.z_row.sync_slider(); spin.setAccessibleName("Drawing Z")
                spin.setToolTip(self.tr("Paper height: the pen tip's Z on the paper, given by hand. Calibrate "
                                        "sets the pen length so that the pen tip is here when it touches the paper."))
                self.z_row.actual.hide(); self.z_row.reset.hide()  # Given by hand, not from the robot.
            elif key in ("x", "y"):
                spin = self._spin(-900, 900, value, " mm", name=f"Drawing {key.upper()}")
            else:
                spin = self._spin(-180, 180, value, " °", step=5, name=f"Drawing rotation {key[1].upper()}")
                spin.setWrapping(True)
            self.place_spins[key] = spin

        self.scale = self._spin(1, 2000, float(saved.get("scale", 1.0)) * 100, " %", step=5,
                                name="Drawing scale")
        self.pen_axis = QComboBox()
        for label, value in PEN_AXES:
            self.pen_axis.addItem(label, value)
        self.pen_axis.setCurrentIndex(max(0, self.pen_axis.findData(int(getattr(config, "PLOTTER_PEN_AXIS", 2)))))
        self.pen_axis.setToolTip(self.tr("Tool axis that points into the paper. The pen tip is the TCP set on the "
                                         "Tool tab. Calibrate sets it."))
        self.tolerance = self._spin(0, 2, float(getattr(config, "PLOTTER_SIMPLIFY_MM", SIMPLIFY_MM)), " mm",
                                    decimals=2, step=0.05, name="Tolerance")
        self.tolerance.setToolTip(self.tr("How far the robot's lines and arcs may deviate from the drawing. Larger "
                                          "values give fewer, longer moves and a steadier pen; 0 keeps every point."))
        self._pairs(g, (("X", self.place_spins["x"]), ("Y", self.place_spins["y"]),
                        (self.tr("Rotation"), self.place_spins["rz"]), (self.tr("Scale"), self.scale),
                        (self.tr("Tolerance"), self.tolerance), (self.tr("Pen axis"), self.pen_axis)), start_row=2)

        # Paper height, given by hand (Touch off set it from the pen until 2026-12-11).
        g.addWidget(self.z_row, 5, 0, 1, 4)
        # Pen Z: the pen tip's Z target, as the Cartesian Z row on the Angles & target tab (with
        # the jog steps); used to lower the pen onto the paper before Calibrate.
        name = self.tr("Pen Z")
        self.pen_row = AxisRow(name, -650, 900, decimals=1, suffix=" mm", scale=1, small_step=1.0,
                               big_step=10.0, name_width=self.z_row.name_label.width(), linked=True,
                               steps=JOG_STEPS)
        self.pen_row.spin.setAccessibleName("Pen Z target")
        self.pen_row.spin.setToolTip(self.tr("The pen tip's Z target (the Cartesian Z of the pen tip). "
                                             "Lower the pen onto the paper with it, then Calibrate."))
        self.calibrate_button = QPushButton(self.tr("Calibrate"))
        self.calibrate_button.setToolTip(self.tr(
            "Lower the pen onto the paper (Pen Z or its jog steps), then press: the tool offset along the pen "
            "axis (Tool tab) is set so that the pen tip is at the paper height (actual robot when connected, "
            "otherwise the target), and the pen axis to the tool axis that points into the paper."))
        # Two rows, to keep the panel narrow (2026-12-14): "Pen Z" and Calibrate, then the row's
        # slider, value and jog steps.
        label = self.pen_row.name_label
        self.pen_row.layout().removeWidget(label)
        label.setMinimumWidth(0); label.setMaximumWidth(16777215)
        c = QHBoxLayout()
        c.addWidget(label); c.addStretch(1); c.addWidget(self.calibrate_button)
        g.addLayout(c, 6, 0, 1, 4)
        g.addWidget(self.pen_row, 7, 0, 1, 4)
        self._syncing_pen = False

        self.travel_lift = self._spin(0, 100, float(getattr(config, "PLOTTER_TRAVEL_LIFT_MM", 5.0)), " mm",
                                      name="Pen-up height")
        self.travel_lift.setToolTip(self.tr("Height of the pen above the paper on travel moves between lines."))
        self.start_lift = self._spin(0, 200, float(getattr(config, "PLOTTER_START_LIFT_MM", 30.0)), " mm",
                                     name="Safe height")
        self.start_lift.setToolTip(self.tr("Height above the paper where the plot starts and ends."))

        # Plot speeds: in the Toolpath box, under its buttons.
        plot_box = QWidget(); q = QGridLayout(plot_box); q.setContentsMargins(0, 0, 0, 0)
        # Speeds in mm/s and acceleration in mm/s²; the controller takes % of its maximum, converted
        # with this robot's calibration (timing.py). Settings saved in % before are read once.
        speed = float(getattr(config, "DEFAULT_SPEED_PERCENT", 100.0))
        draw = getattr(config, "PLOTTER_DRAW_SPEED_MM_S", None)
        travel = getattr(config, "PLOTTER_TRAVEL_SPEED_MM_S", None)
        accel = getattr(config, "PLOTTER_ACCELERATION_MM_S2", None)
        draw = speed_mm_s(getattr(config, "PLOTTER_DRAW_SPEED_PERCENT", speed)) if draw is None else draw
        travel = speed_mm_s(getattr(config, "PLOTTER_TRAVEL_SPEED_PERCENT", speed)) if travel is None else travel
        if accel is None:
            accel = accel_mm_s2(getattr(config, "PLOTTER_ACCELERATION_PERCENT",
                                        getattr(config, "ACCELERATION_PERCENT", 50)))
        top = speed_mm_s(100)
        self.draw_speed = self._spin(speed_mm_s(1), top, float(draw), " mm/s", decimals=0, step=10,
                                     name="Draw speed")
        conversion = self.tr("Sent to the controller as % of its top speed: {per:g} mm/s per % (100% = {top:g} "
                             "mm/s), measured on this robot at 10% on lines and curves; an estimate at other "
                             "speeds.").format(per=speed_mm_s(1), top=top)
        self.draw_speed.setToolTip(self.tr(
            "Top pen speed on the paper; curves and corners may be slower. Arcs are most accurate slowly: "
            "within 0.5 mm at 80 mm/s, while at 400 mm/s small arcs (10–20 mm radius) cut inside by "
            "2.5–3.6 mm.") + " " + conversion)
        self.travel_speed = self._spin(speed_mm_s(1), top, float(travel), " mm/s", decimals=0, step=10,
                                       name="Travel speed")
        # Below its lowest speed the field shows "Draw speed": travel then uses the draw speed.
        self.travel_speed.setSpecialValueText(self.tr("Draw speed"))
        self.travel_speed.setToolTip(self.tr(
            "Speed of travel moves (pen up) between lines, and to the start and end. Turn it down below its "
            "lowest speed for Draw speed: travel then uses the draw speed, the external speed is set once and "
            "lines go through Robot_Move (different speeds send every line and arc through RobSlave).")
            + " " + conversion)
        self.plot_acceleration = self._spin(0, accel_mm_s2(100), float(accel), " mm/s²", decimals=0, step=250,
                                            name="Plot acceleration")
        self.plot_acceleration.setSpecialValueText(self.tr("Auto"))
        self.plot_acceleration.setToolTip(self.tr(
            "Acceleration and deceleration while plotting. Lower is smoother and keeps arcs and corners "
            "closer to the drawing; higher is quicker. Auto (0) is the controller's own (speed % squared "
            "/ 100, very slow at low speeds). Sent as % of the robot's maximum: {per:g} mm/s² per %, fitted "
            "to the Suunto logo plots; an estimate.").format(per=accel_mm_s2(1)))
        # The fields always hold mm/s on start; the units box can show them as % instead.
        self._units = "mm/s"
        self.speed_units = QComboBox()
        self.speed_units.addItem("mm/s", "mm/s"); self.speed_units.addItem("%", "%")
        self.speed_units.setAccessibleName("Speed units")
        self.speed_units.setToolTip(self.tr(
            "Show speeds and acceleration in mm/s and mm/s², or as % of the robot's maximum (what the "
            "controller takes). Switching converts the values.") + " " + conversion)
        # Draw speed for travel by default, unless saved settings already have two different speeds.
        self._travel_at_draw = bool(getattr(config, "PLOTTER_SAME_SPEED", float(draw) == float(travel)))
        self._pairs(q, ((self.tr("Draw speed"), self.draw_speed), (self.tr("Travel speed"), self.travel_speed),
                        (self.tr("Acceleration"), self.plot_acceleration), (self.tr("Units"), self.speed_units)))
        self.speed_units.setCurrentIndex(max(0, self.speed_units.findData(
            getattr(config, "PLOTTER_SPEED_UNITS", "mm/s"))))
        self._set_units()
        self.speed_units.currentIndexChanged.connect(lambda *_: self._set_units())

        run_box = QGroupBox(self.tr("Toolpath")); t = QGridLayout(run_box)
        self.generate_button = QPushButton(self.tr("Generate toolpath"))
        self.generate_button.setToolTip(self.tr(
            "Order the lines, add travel moves and solve every waypoint, choosing the pen angle with the "
            "least wrist travel. Nothing moves. Then Simulate or Execute (Motion box) plays or plots it."))
        self.start_button = QPushButton(self.tr("Go to start"))
        self.start_button.setToolTip(self.tr(
            "Move to the toolpath start, at the safe height above the first line: the pen first rises "
            "straight up, crosses at a safe height and comes straight down, so it never sweeps below the "
            "paper. Simulate mode: sets the target to the start; nothing is sent to the robot."))
        self.commands_button = QPushButton(self.tr("Command list"))
        self.commands_button.setToolTip(self.tr(
            "Show every request the plot will send to the controller, in order, with all its values: "
            "speed set-up, moves, arc via poses and free-curve pass points. Nothing is sent."))
        self.show_search = QCheckBox(self.tr("Show pen-angle search"))
        self.show_search.setChecked(bool(getattr(config, "PLOTTER_SHOW_SEARCH", False)))
        self.show_search.setToolTip(self.tr(
            "Watch Generate try the pen angles in the 3D view: the target robot takes each start pose, the "
            "solved waypoints are drawn in turquoise and the first unreachable one in red. First every angle "
            "gets a quick check of the move targets; the one with the least wrist travel is then solved at "
            "every waypoint. Much slower than normal."))
        # Speeds first, the buttons at the bottom of the box (2026-12-14).
        t.addWidget(plot_box, 0, 0, 1, 2)
        t.addWidget(self.generate_button, 1, 0); t.addWidget(self.start_button, 1, 1)
        # Toolpath messages (status, pen-angle search, plot time estimate) go to the status bar
        # and the log file; the latest stays readable in these (hidden) lines.
        self.track_status = StatusLine(self.window.message, self.tr("Load a drawing to start."))
        self.search_label = StatusLine(self.window.message)
        self.estimate_label = StatusLine(self.window.message)
        layout.addWidget(run_box)

        self.advanced = QGroupBox(self.tr("Advanced settings")); a = QGridLayout(self.advanced)
        angle = getattr(config, "PLOTTER_SHARP_CORNER_DEG",  # Older name of the same angle.
                        getattr(config, "PLOTTER_BLEND_CORNER_DEG", MAX_BLEND_CORNER_DEG))
        self.sharp_corner = self._spin(5, 179, float(angle), " °",
                                       decimals=0, step=5, name="Sharp corner angle")
        self.sharp_corner.setToolTip(self.tr(
            "A join in the drawing that turns more than this is a sharp corner. Free curves end there (a "
            "free curve would smooth the corner over); with Stop at sharp corners the arm also stops there."))
        self.corner_stops = QCheckBox(self.tr("Stop at sharp corners"))
        self.corner_stops.setChecked(bool(getattr(config, "PLOTTER_STOP_AT_CORNERS", False)))
        self.corner_stops.setToolTip(self.tr(
            "Off (normal): the pen keeps moving through every join on the paper; the controller rounds "
            "sharp corners a little (more at higher speed). On: the arm stops at corners sharper than the "
            "Sharp corner angle, exact but slower. Pen down and pen up always stop. Used with Blend moves."))
        # Corner rounding (2026-12-14, for testing on the robot): DENSO numeric pass @n at sharp
        # corners instead of a stop or @P: the arm blends from n mm before the corner and passes
        # about 0.354 × n mm from a 90° corner (T10, 2026-12-08, linear moves at 10%).
        self.corner_rounding = QCheckBox(self.tr("Corner rounding"))
        self.corner_rounding.setChecked(bool(getattr(config, "PLOTTER_CORNER_ROUNDING", False)))
        self.corner_rounding.setToolTip(self.tr(
            "Off (normal): sharp corners blend with pass motion @P (or stop, with Stop at sharp corners). On: "
            "they are sent with DENSO numeric pass @n: the arm starts the blend n mm before the corner and "
            "keeps closer to it, without stopping (no ink dot). Works on lines, arcs and free curves (T20, "
            "2026-12-14)."))
        # Pass in mm (2026-12-14): how far the pen passes from a 90° corner, in steps of one n
        # (0.354 mm, T10; on paper 1.0 mm at @3 and 3.5 mm at @10). Saved as n.
        n = min(max(int(getattr(config, "PLOTTER_CORNER_PASS_N", 3)), 1), MAX_PASS_N)
        self.corner_pass = self._spin(CORNER_PASS_MM_PER_N, CORNER_PASS_MM_PER_N * MAX_PASS_N,
                                      n * CORNER_PASS_MM_PER_N, " mm", decimals=2, step=CORNER_PASS_MM_PER_N,
                                      name="Corner rounding")
        self.corner_pass.setToolTip(self.tr(
            "How far the pen passes from a 90° corner, in steps of 0.35 mm (DENSO numeric pass @n, n = 1–100; "
            "measured on paper at 10%: 1.0 mm at @3, 3.5 mm at @10). 0.35 mm (@1) is the smallest the "
            "controller takes. Plain blending (Corner rounding off) passed 1.4 mm from the corner at 10%."))
        self.corner_pass.editingFinished.connect(self._snap_corner_pass)
        self.corner_pass_n = QLabel()
        self.corner_pass_n.setToolTip(self.tr("The numeric pass sent to the controller"))
        self.corner_pass_box = QWidget(); box_row = QHBoxLayout(self.corner_pass_box)
        box_row.setContentsMargins(0, 0, 0, 0)
        box_row.addWidget(self.corner_pass, 1); box_row.addWidget(self.corner_pass_n)
        self.corner_pass_scope = QComboBox()
        self.corner_pass_scope.addItem(self.tr("Sharp corners"), False)
        self.corner_pass_scope.addItem(self.tr("Every join"), True)
        self.corner_pass_scope.setCurrentIndex(1 if getattr(config, "PLOTTER_CORNER_PASS_ALL", False) else 0)
        self.corner_pass_scope.setAccessibleName("Corner rounding at")
        self.corner_pass_scope.setToolTip(self.tr(
            "Sharp corners: @n only where the drawing turns more than Sharp corner; gentler joins keep @P. "
            "Every join: @n at every join on the paper (also between the parts of a free curve)."))
        self._show_corner_pass()
        # Move types: one checkbox per robot move. Settings from before the checkboxes kept one
        # PLOTTER_CURVES mode ("spline", "arc" or "line"); it is read when the new ones are missing.
        old_mode = getattr(config, "PLOTTER_CURVES", "spline")
        self.free_curves = QCheckBox(self.tr("Free curves (S)"))
        self.free_curves.setChecked(bool(getattr(config, "PLOTTER_FREE_CURVES", old_mode == "spline")))
        self.free_curves.setToolTip(self.tr(
            "On (normal): drawing curves become smooth Move S through points on the curve, within 0.05 mm. "
            "Off: curves become lines (and arcs, if Arcs is on) within Tolerance."))
        self.arc_moves = QCheckBox(self.tr("Arcs (C)"))
        self.arc_moves.setChecked(bool(getattr(config, "PLOTTER_ARC_MOVES", old_mode in ("spline", "arc"))))
        self.arc_moves.setToolTip(self.tr(
            "On (normal): circular arcs become Move C. Off with Free curves: arcs are part of the free curve "
            "(fewer stops, within 0.05 mm). Off without Free curves: arcs become lines."))
        self.line_moves = QCheckBox(self.tr("Lines (L)"))
        self.line_moves.setChecked(bool(getattr(config, "PLOTTER_LINE_MOVES", True)))
        self.line_moves.setToolTip(self.tr(
            "On (normal): straight lines in the drawing become Move L. Off (for testing, needs Free curves): "
            "they are drawn as free curves (Move S) too. Pen down, pen up and travel are always Move L."))
        self.curves = QWidget()
        move_types = QHBoxLayout(self.curves)
        move_types.setContentsMargins(0, 0, 0, 0)
        for box in (self.free_curves, self.arc_moves, self.line_moves):
            move_types.addWidget(box)
        move_types.addStretch()
        self.continuous = QCheckBox(self.tr("Blend moves"))
        self.continuous.setChecked(bool(getattr(config, "PLOTTER_CONTINUOUS", True)))
        self.continuous.setToolTip(self.tr("On (normal): moves along a line blend into each other (pass motion). "
                                           "Off stops after every move, only for troubleshooting."))
        self.turn_pen = QCheckBox(self.tr("Let the pen angle change"))
        self.turn_pen.setChecked(bool(getattr(config, "PLOTTER_TURN_PEN", False)))
        self.turn_pen.setToolTip(self.tr(
            "Off (normal): the pen keeps one angle about its own axis for the whole drawing. On: when no "
            "single angle reaches every waypoint, Generate solves again letting the pen turn about its axis "
            "where it must (as jogging does). That toolpath draws with lines (Move L) only: arcs and free "
            "curves keep the pen on the line only at one angle."))
        self.skip_unreachable = QCheckBox(self.tr("Skip unreachable lines"))
        self.skip_unreachable.setChecked(bool(getattr(config, "PLOTTER_SKIP_UNREACHABLE", False)))
        self.skip_unreachable.setToolTip(self.tr(
            "Off (normal): a drawing with any unreachable line cannot be plotted. On: Generate leaves out every "
            "line with a waypoint the robot cannot reach (or that the self-collision guard refuses) and solves "
            f"the rest again, up to {SKIP_ROUNDS} times. Only a toolpath that passes every check as a whole is "
            "plotted; the skipped lines are shown in the 3D view (View panel: Skipped lines)."))
        self.return_to_start = QCheckBox(self.tr("Return to start after plot"))
        self.return_to_start.setChecked(bool(getattr(config, "PLOTTER_RETURN_TO_START", True)))
        self.return_to_start.setToolTip(self.tr(
            "On (normal): after the last line the arm makes a joint move back to the start position, at the "
            "safe height above the first line. Not in the estimated plot time; Simulate plays it after the plot at "
            "Travel speed."))
        self._pairs(a, ((self.tr("Pen-up height"), self.travel_lift), (self.tr("Safe height"), self.start_lift),
                        (self.tr("Tilt X"), self.place_spins["rx"]), (self.tr("Tilt Y"), self.place_spins["ry"]),
                        (self.tr("Sharp corner"), self.sharp_corner), (None, self.corner_stops),
                        (None, self.corner_rounding), (self.tr("Corner distance"), self.corner_pass_box),
                        (self.tr("Apply at"), self.corner_pass_scope), None,
                        (None, self.continuous), (None, self.return_to_start),
                        (None, self.show_search), (None, self.turn_pen), (None, self.skip_unreachable),
                        (None, self.commands_button)))
        a.addWidget(QLabel(self.tr("Move types")), 8, 0); a.addWidget(self.curves, 8, 1, 1, 3)
        layout.addWidget(self.advanced)
        self.continuous.toggled.connect(lambda *_: self._update_buttons())
        for widget in (self.draw_speed, self.travel_speed, self.plot_acceleration):
            widget.valueChanged.connect(lambda *_: self.show_moves() if self.solution is not None else None)
        # Free curves end at sharp corners, so the angle shapes their track; otherwise it only
        # decides the stops.
        self.sharp_corner.valueChanged.connect(
            lambda *_: self.invalidate_track() if self.curve_mode() == "spline"
            else self.show_moves() if self.solution is not None else None)
        for box in (self.continuous, self.corner_stops, self.corner_rounding):
            box.toggled.connect(lambda *_: self.show_moves() if self.solution is not None else None)
            box.toggled.connect(lambda *_: self._update_buttons())
        self.corner_pass.valueChanged.connect(lambda *_: self._show_corner_pass())
        for signal in (self.corner_pass.valueChanged, self.corner_pass_scope.currentIndexChanged):
            signal.connect(lambda *_: self.show_moves() if self.solution is not None else None)
        self.corner_pass_scope.currentIndexChanged.connect(lambda *_: self._update_buttons())
        self.setup_boxes = (file_box, plot_box, self.advanced)  # Locked while plotting.
        # Labels and fields start at the same place in every box.
        align_columns([g, q, a])
        layout.addStretch()
        self.pen_row.spin.valueChanged.connect(self._pen_z_changed)
        self.pen_row.step_requested.connect(lambda step: self.window.jog_step(self.window.xyz_rows[2], step))
        self.pen_row.reset_requested.connect(self.window.xyz_rows[2].reset_requested.emit)

        self.load_button.clicked.connect(lambda: self.load_file())
        self.file_edit.returnPressed.connect(self._file_typed)
        self.calibrate_button.clicked.connect(self.calibrate_pen)
        for spin in (*self.place_spins.values(), self.scale):
            spin.valueChanged.connect(self._placement_changed)
        for widget in (self.start_lift, self.travel_lift, self.tolerance):
            widget.valueChanged.connect(lambda *_: self.invalidate_track())
        self.pen_axis.currentIndexChanged.connect(lambda *_: self.invalidate_track())
        self.turn_pen.toggled.connect(lambda *_: self.invalidate_track())
        self.skip_unreachable.toggled.connect(lambda *_: self.invalidate_track())
        self.free_curves.toggled.connect(self._line_moves_state)
        self._line_moves_state()
        for box in (self.free_curves, self.arc_moves, self.line_moves):
            box.toggled.connect(lambda *_: self.invalidate_track())
            box.toggled.connect(self._accuracy_state)
            box.toggled.connect(lambda *_: self._update_buttons())
        self._accuracy_state()
        self.generate_button.clicked.connect(self.generate_or_cancel)
        self.commands_button.clicked.connect(self.show_commands)
        self.start_button.clicked.connect(self.go_to_start)
        # Simulate and Plot are the Motion box's Simulate / Execute button on this tab.

    def _line_moves_state(self, *_):
        """Lines (L) can be off only with Free curves: something has to draw the straight lines."""
        if not self.free_curves.isChecked():
            self.line_moves.setChecked(True)
        self.line_moves.setEnabled(self.free_curves.isChecked())

    def curve_mode(self):
        """The toolpath mode from the Move types: "spline" with free curves, else "arc" with
        arcs, else "line"."""
        if self.free_curves.isChecked():
            return "spline"
        return "arc" if self.arc_moves.isChecked() else "line"

    def _placed_paths(self, placement):
        """The drawing's own segments for an exact free-curve track (None in other modes)."""
        if self.curve_mode() != "spline" or not getattr(self.drawing, "paths", None):
            return None
        return place_paths(self.drawing.paths, self.drawing.center, placement)

    def _accuracy_state(self, *_):
        exact = self.curve_mode() == "spline"
        self.tolerance.setEnabled(not exact)
        self.tolerance.setToolTip(
            "Free curves follow the drawing's own lines, arcs and curves (curves within 0.05 mm); "
            "Tolerance applies when Free curves is off." if exact else
            "How far the robot's lines and arcs may deviate from the drawing. Larger values give fewer, "
            "longer moves and a steadier pen; 0 keeps every point.")

    def corner_pass_value(self):
        """(n, at every join) for Corner rounding, or (None, False) when it is off."""
        if not (self.continuous.isChecked() and self.corner_rounding.isChecked()):
            return None, False
        return self.corner_pass_n_value(), bool(self.corner_pass_scope.currentData())

    def corner_pass_n_value(self):
        """The numeric pass n for the Pass field's mm (nearest step, 1–MAX_PASS_N)."""
        return min(max(round(self.corner_pass.value() / CORNER_PASS_MM_PER_N), 1), MAX_PASS_N)

    def _snap_corner_pass(self):
        """A typed value goes to the nearest step the controller can do."""
        snapped = round(self.corner_pass_n_value() * CORNER_PASS_MM_PER_N, 2)
        if abs(self.corner_pass.value() - snapped) > 1e-6:
            self.corner_pass.setValue(snapped)

    def _show_corner_pass(self):
        self.corner_pass_n.setText(f"@{self.corner_pass_n_value()}")

    def robot_moves(self, solution):
        # Moves still split at sharp corners (build_track); without corner stops they all blend.
        # Corner rounding sends @n at sharp corners (or every join) instead.
        n, every_join = self.corner_pass_value()
        sharp = not every_join if n is not None else self.corner_stops.isChecked()  # Rounding replaces stops.
        corner = self.sharp_corner.value() if sharp else 180.0
        return robot_moves(self.track, solution, continuous=self.continuous.isChecked(), max_corner_deg=corner,
                           corner_pass=n, pass_all=every_join)

    # ----- Drawing and placement -----
    def placement(self):
        values = {key: spin.value() for key, spin in self.place_spins.items()}
        return Placement(scale=self.scale.value() / 100.0, **values)

    def set_placement(self, placement):
        spins = list(self.place_spins.values()) + [self.scale]
        blockers = [QSignalBlocker(spin) for spin in spins]
        for key, spin in self.place_spins.items():
            spin.setValue(getattr(placement, key))
        self.scale.setValue(placement.scale * 100.0)
        del blockers
        self.z_row.sync_slider()
        self._placement_changed()

    def load_file(self, path=None, quiet=False):
        if not quiet:
            self._startup_restored = True  # A drawing loaded now replaces the saved one that is still to be restored.
        if path is None:
            start = str(Path(self.file_path).parent) if self.file_path else ""
            path, _ = QFileDialog.getOpenFileName(self, "Load drawing", start,
                                                  "Drawings (*.svg *.dxf);;SVG (*.svg);;DXF (*.dxf)")
            if not path:
                return
        try:
            data = Path(path).read_bytes()
        except OSError as exc:
            self.window.message(f"Drawing load failed: {exc}")
            return
        if self._set_drawing(Path(path).name, data, quiet):
            self.file_path = str(path)
            self._show_file()
            if len(data) > MAX_STORED_BYTES:
                self.window.message(f"Drawing is larger than {MAX_STORED_BYTES // 1_000_000} MB; "
                                    "only its file path is saved in settings")

    def _file_typed(self):
        """Enter in the file field: load that path (a changed one), or show the current file again."""
        text = self.file_edit.text().strip().strip('"')
        if text and text != self.file_path:
            if Path(text).is_file():
                self.load_file(text)
            else:
                self.window.message(f"Drawing file not found: {text}")
        self._show_file()

    def _show_file(self):
        """The file field shows the drawing's path (only its name when restored from settings without it)."""
        name = self.drawing.name if self.drawing is not None else ""
        shown = self.file_path if self.file_path and Path(self.file_path).name == name else name
        self.file_edit.setText(shown)
        self.file_edit.setCursorPosition(len(shown))  # The file name end stays in view.
        self.file_edit.setToolTip(shown or self.tr("The drawing's file. Type or paste a path and press Enter "
                                                   "to load it."))

    def _restore_drawing(self):
        """Load the drawing saved in settings; older settings only have the file path."""
        self.file_path = getattr(config, "PLOTTER_FILE", "") or ""
        stored = getattr(config, "PLOTTER_DRAWING", None)
        if isinstance(stored, dict) and stored.get("name") and isinstance(stored.get("text"), str):
            try:
                data = stored["text"].encode(stored.get("encoding", "utf-8"))
            except (LookupError, UnicodeError) as exc:
                self.window.message(f"Saved drawing could not be restored: {exc}")
            else:
                self._set_drawing(stored["name"], data, quiet=True)
                self._show_file()
                return
        if self.file_path and Path(self.file_path).is_file():
            self.load_file(self.file_path, quiet=True)

    def _set_drawing(self, name, data, quiet=False):
        try:
            drawing = parse_drawing(name, data)
        except DrawingError as exc:
            self.window.message(f"Drawing load failed: {exc}")
            return False
        self.drawing, self.drawing_data = drawing, (name, data)
        skipped = ", ".join(f"{count} {kind}" for kind, count in drawing.skipped.items())
        self._skipped_text = skipped
        if not quiet or skipped:
            self.window.message(f"Drawing {drawing.name} loaded: {len(drawing.strokes)} lines, "
                                f"{drawing.length_mm:.0f} mm of line"
                                + (f"; skipped {skipped}" if skipped else ""))
        self._placement_changed()
        return True

    def _placement_changed(self, *_):
        self.invalidate_track()
        if self.drawing is None:
            self.view.clear_plotter_layers("drawing", "outline")
            return
        placement = self.placement()
        width, height = self.drawing.size * placement.scale
        # The drawing as placed: its size on the paper (and the scale when not 100%).
        scaled = "" if abs(placement.scale - 1.0) < 1e-9 else self.tr(" at {0:g} %").format(placement.scale * 100)
        skipped = getattr(self, "_skipped_text", "")
        self.file_label.setText(f"{self.drawing.name}: {len(self.drawing.strokes)} lines, "
                                f"{width:.1f} × {height:.1f} mm{scaled}"
                                + (f"\n{self.tr('Skipped (not supported)')}: {skipped}" if skipped else ""))
        if self.drawing.paths:  # Each segment with its type (line, arc, curve), coloured by type.
            runs = [run for path in place_paths(self.drawing.paths, self.drawing.center, placement) for run in path]
        else:
            runs = place(self.drawing.strokes, self.drawing.center, placement)
        self.view.set_plotter_layer("drawing", runs)
        self.view.set_plotter_layer("outline", outline(self.drawing.size, placement))

    def _tool_pose(self):
        window = self.window
        joints = window.snapshot.joints if window.snapshot else [s.value() for s in window.joint_spins]
        names = (f"joint{i}" for i in range(1, 7))
        return self.view.model.tcp_pose(dict(zip(names, joints)), self.view.tool_offset)

    def pen_target_z(self):
        """The pen tip's Z target (mm): the target joints with the tool offset."""
        return float(self.view.model.tcp_pose(self.view.target, self.view.tool_offset)[2, 3] * 1000.0)

    def sync_pen_row(self):
        """Show the pen tip's Z target in the Pen Z row (after any target change)."""
        self._syncing_pen = True
        try:
            self.pen_row.spin.setValue(self.pen_target_z())
        finally:
            self._syncing_pen = False

    def _pen_z_changed(self, value):
        """Pen Z edited: move the Cartesian Z target by the difference (whichever the Cartesian
        point is). The IK may turn the wrist a little (free orientation), so up to three passes."""
        if self._syncing_pen:
            return
        cartesian_z = self.window.xyz[2]
        for _ in range(3):
            error = value - self.pen_target_z()
            if abs(error) < 0.05:
                break
            before = cartesian_z.value()
            cartesian_z.setValue(before + error)
            if cartesian_z.value() == before:
                break  # At the row's limit or below its 0.1 mm step.
        self.sync_pen_row()

    def calibrate_pen(self):
        """The pen touches the paper: set the tool offset along the pen axis so that the pen tip
        is at the paper height, and the pen axis to the tool axis that points into the paper. The
        tool's part marked Moved by Calibrate (Tool tab) moves with the TCP."""
        blocked = self.window.tool_tab.calibrate_blocked()
        if blocked:
            self.window.message("Calibrate: " + blocked, logging.WARNING)
            return
        source = "live robot" if self.window.snapshot else "target"
        pose = self._tool_pose()
        placement = self.placement()
        normal = placement.normal()
        # The pen is on the paper now, so the tool axis pointing into the paper is the pen
        # axis. A wrong pen axis turns the tool during the track and drives it into the paper.
        into_paper = pose[:3, :3].T @ -normal
        axis = int(np.argmax(into_paper))
        if into_paper[axis] < math.cos(math.radians(PEN_AXIS_MATCH_DEG)):
            self.window.message("Calibrate: no tool axis points into the paper; check the pen and the pen axis",
                                logging.WARNING)
            return
        paper = np.array([placement.x, placement.y, placement.z]) / 1000.0
        above = float(normal @ (pose[:3, 3] - paper))  # Pen tip above the paper (m).
        spin = self.window.tool_offset[axis]
        old = spin.value()
        spin.setValue(old + above / into_paper[axis] * 1000.0)  # Along the pen axis, into the paper.
        text = (f"Pen calibrated from the {source} pen tip: tool {'XYZ'[axis]} {old:.1f} → {spin.value():.1f} mm "
                f"(pen tip was {above * 1000:+.1f} mm from the paper height {placement.z:.1f} mm)")
        moved = self.window.tool_tab.calibration_moved(axis, spin.value() - old)
        if moved:
            text += f"; {moved} moved {spin.value() - old:+.1f} mm"
        index = self.pen_axis.findData(axis)
        if index != self.pen_axis.currentIndex():
            self.pen_axis.setCurrentIndex(index)
            text += f"; pen axis set to {self.pen_axis.currentText()}"
        self.window.message(text)

    # ----- 3D view mouse (Shift held) -----
    def _plane_hit(self, ev, placement):
        pos = ev.position()
        origin, direction = self.view.view.ray(pos.x(), pos.y())
        normal = placement.normal()
        center = np.array([placement.x, placement.y, placement.z]) / 1000.0
        denominator = float(normal @ direction)
        if abs(denominator) < 1e-6:
            return None
        distance = float(normal @ (center - origin)) / denominator
        return None if distance <= 0 else (origin + distance * direction) * 1000.0

    def handle_view_mouse(self, kind, ev):
        """Shift + mouse in the 3D view; returns True when the event was used."""
        if self.drawing is None or self.sim is not None:
            return False
        if kind == "wheel":
            notches = ev.angleDelta().y() / 120.0 or ev.angleDelta().x() / 120.0
            self.scale.setValue(self.scale.value() * WHEEL_SCALE_STEP ** notches)
            return True
        if kind == "press":
            if ev.button() not in (Qt.LeftButton, Qt.RightButton):
                return False
            placement = self.placement()
            hit = self._plane_hit(ev, placement)
            if hit is None:
                return False
            self._drag = {"mode": "move" if ev.button() == Qt.LeftButton else "rotate",
                          "start": placement, "hit": hit}
            return True
        if kind == "move" and self._drag is not None:
            start = self._drag["start"]
            hit = self._plane_hit(ev, start)
            if hit is None:
                return True
            if self._drag["mode"] == "move":
                delta = hit - self._drag["hit"]
                moved = Placement(**{**start.as_dict(), "x": start.x + delta[0], "y": start.y + delta[1],
                                     "z": start.z + delta[2]})
                self.set_placement(moved)
            else:
                center = np.array([start.x, start.y, start.z])
                normal = start.normal()
                a, b = self._drag["hit"] - center, hit - center
                angle = math.atan2(float(normal @ np.cross(a, b)), float(a @ b))
                from scipy.spatial.transform import Rotation  # Imported here: scipy is slow to load.
                rotation = Rotation.from_rotvec(normal * angle) * Rotation.from_matrix(start.rotation())
                rx, ry, rz = rotation.as_euler("xyz", degrees=True)
                self.set_placement(Placement(**{**start.as_dict(), "rx": rx, "ry": ry, "rz": rz}))
            return True
        if kind == "release":
            self._drag = None
            return True
        return False

    # ----- Track -----
    def invalidate_track(self, reason=None):
        """Drop the generated track (settings changed); cancels a running solve and plot."""
        self.stop_simulation()
        if self.plotting:
            self.window.stop()
        if self.worker is not None:
            self.worker.requestInterruption()
        had_track = self.track is not None
        self.track = self.solution = None
        self._skipped_strokes = []
        self.view.clear_plotter_layers("track_up", "track_down", "track_bad", "sim_trail", "sim_pen",
                                       "track_moves", "pen_down", "pen_up", "stops", "joins", "waypoints", "actual_trail",
                                       "pen_turns", "skipped")
        self._clear_search_view()
        self._search_results = []
        self.search_label.setText("")
        self.timeline = None
        self.estimate_label.setText("")
        if had_track or reason:
            self.track_status.setText(reason or "Settings changed; generate the toolpath again.")
        elif self.drawing is not None and self.worker is None:
            self.track_status.setText("Generate the toolpath to check reachability.")
        self._update_buttons()

    def collision_guard_changed(self, enabled):
        """A toolpath generated with the guard off was never collision-checked; with the
        guard on, its free curves and arcs would be refused during the plot (2026-12-10,
        line 4/4 rejected after part of the drawing). Drop it so Generate checks it."""
        if enabled and self.solution is not None and not self.solution.collision_checked:
            self.invalidate_track("Self-collision guard turned on: generate the toolpath again to check it.")

    def generate_or_cancel(self):
        if self.worker is not None:
            self.worker.requestInterruption()
            self.track_status.setText("Cancelling track generation…")
            return
        self.generate_track()

    def generate_track(self, saved_only=False):
        """Build the track and solve it. A toolpath saved in settings for the same track and
        solver inputs is used at once instead of solving again. With `saved_only` (at startup),
        nothing is solved when there is no matching saved toolpath."""
        if saved_only and (self.worker is not None or self.track is not None or self.plotting):
            return  # Never replaces a toolpath or a solve already started.
        if self.drawing is None:
            if not saved_only:
                self.window.message("Load a drawing first")
            return
        if saved_only and not isinstance(getattr(config, "PLOTTER_TOOLPATH", None), dict):
            return  # Nothing saved: skip build_track (about 0.85 s at startup).
        self.invalidate_track()
        placement = self.placement()
        tracks = self._tracks = self._track_builder(placement)
        self.track, self._turn_track = tracks()
        guard = self.window.self_collision_guard.isChecked()
        # Keys of the whole drawing's tracks: a toolpath with skipped lines is saved under them too.
        self._solution_key = self._solve_key(self.track, placement, guard)
        self._turn_key = (None if self._turn_track is None else
                          self._solve_key(self._turn_track, placement, guard, lines_only=True))
        saved = self._restore_saved(self._solution_key, tracks, lines_only=False)
        if saved is None and self._turn_track is not None:
            saved = self._restore_saved(self._turn_key, tracks, lines_only=True)
        if saved is not None:
            LOG.info("Plotter toolpath restored from settings: drawing and settings unchanged since it was generated")
            self._restored = True
            self._track_solved(saved)
            self._update_buttons()
            return
        if saved_only:
            self.track = None
            return
        self.view.set_plotter_layer("track_up", _runs(self.track.points, self.track.down, False))
        checker = self.window.collision_checker() if guard else None
        if guard and checker is None:
            self.track_status.setText("Self-collision guard unavailable; switch it off to generate.")
            return
        self.worker = TrackWorker(self.view.model, self.track, self.view.tool_offset,
                                  self.pen_axis.currentData(), -placement.normal(), self,
                                  collision_checker=checker, show_search=self.show_search.isChecked(),
                                  turn_track=self._turn_track,
                                  rebuild=tracks if self.skip_unreachable.isChecked() else None)
        worker = self.worker
        self.worker.skipping.connect(lambda count: self.track_status.setText(
            f"Some lines are not reachable: solving again without {count} line{'s' if count != 1 else ''}…"))
        self.worker.watched.connect(lambda info: self._show_search_step(worker, info))
        self._work = "Solving"
        self.worker.checking.connect(lambda: setattr(self, "_work", "Checking self-collision on"))
        self.worker.trying.connect(lambda angle: self.track_status.show_progress(
            f"Choosing the pen angle: trying {angle:.0f}° about the pen's axis…"))
        # Progress can still arrive after the toolpath was dropped (settings changed while solving).
        self.worker.progress.connect(lambda percent: self.track is not None and self.track_status.show_progress(
            f"{self._work} {len(self.track.points)} waypoints… {percent}%"))
        self.worker.solved.connect(self._track_solved)
        self.worker.failed.connect(lambda text: self.window.message(f"Track generation failed: {text}"))
        self.worker.finished.connect(self._worker_finished)
        self.track_status.setText("Choosing the pen angle…")
        LOG.info("Generating plotter track: %d waypoints, %d lines", len(self.track.points), self.track.stroke_count)
        self.worker.start()
        self._update_buttons()

    def _track_builder(self, placement):
        """tracks(ends=()) -> (track, lines-only track or None) of the placed drawing without
        the lines whose (start, end) are in `ends`; (None, None) when no line is left. Safe to
        call from the solve worker: it uses only values read here."""
        strokes = place(self.drawing.strokes, self.drawing.center, placement)
        paths = self._placed_paths(placement)
        normal, start_lift, travel_lift = placement.normal(), self.start_lift.value(), self.travel_lift.value()
        tolerance, corner, mode = self.tolerance.value(), self.sharp_corner.value(), self.curve_mode()
        arc_moves, line_moves, turn = self.arc_moves.isChecked(), self.line_moves.isChecked(), self.turn_pen.isChecked()

        def tracks(ends=()):
            kept = without_lines(strokes, ends, stroke_ends) if len(ends) else strokes
            kept_paths = paths if paths is None or not len(ends) else without_lines(paths, ends, path_ends)
            if not kept or (paths is not None and not kept_paths):
                return None, None
            track = build_track(kept, normal, start_lift, travel_lift, tolerance=tolerance, arcs=mode == "arc",
                                splines=mode == "spline", arc_moves=arc_moves, line_moves=line_moves,
                                corner_deg=corner, paths3d=kept_paths)
            turn_track = None
            if turn:  # Lines only (Move L): the pen may turn along every move.
                turn_track = track if mode == "line" else build_track(
                    kept, normal, start_lift, travel_lift, tolerance=tolerance, corner_deg=corner)
            return track, turn_track
        tracks.strokes = strokes  # The whole drawing's lines: the skipped ones are drawn from these.
        return tracks

    def _restore_saved(self, key, tracks, lines_only):
        """The toolpath saved in settings for `key`, its tracks rebuilt without the lines it
        skipped; None when there is none (or it no longer fits)."""
        saved = getattr(config, "PLOTTER_TOOLPATH", None)
        if not isinstance(saved, dict) or saved.get("key") != key or bool(saved.get("lines_only")) != lines_only:
            return None
        try:
            skipped = [(np.array(s, float), np.array(e, float)) for s, e in saved.get("skipped") or []]
        except (TypeError, ValueError):
            return None
        track, turn_track = tracks(skipped) if skipped else (self.track, self._turn_track)
        target = turn_track if lines_only else track
        if target is None:
            return None
        solution = self._saved_solution(key, len(target.points))
        if solution is not None:
            self.track, self._turn_track = target, turn_track
            solution.skipped = skipped
            self._skipped_strokes = [s for s in tracks.strokes if matches_ends(*stroke_ends(s), skipped)]
        return solution

    def _solve_key(self, track, placement, guard, lines_only=False):
        """Fingerprint of everything the solve depends on (the solve does not depend on
        the arm's current pose): the built track, tool, pen axis and direction, joint
        limits, the self-collision guard and the solver's source files."""
        digest = hashlib.sha256()
        for values in (track.points, track.down, track.key, track.stroke, track.via, track.curve):
            digest.update(b"none" if values is None else np.ascontiguousarray(values).tobytes())
        inputs = [track.stroke_count, np.asarray(self.view.tool_offset, float).tolist(), self.pen_axis.currentData(),
                  (-placement.normal()).tolist(), repr(sorted(dict(config.JOINT_LIMITS).items(), key=repr)),
                  bool(guard), self.window.tool_key()]
        if lines_only:  # Let the pen angle change: a toolpath solved with the pen turning.
            inputs.append("lines only, pen turns")
        if self.skip_unreachable.isChecked():
            inputs.append("skip unreachable lines")
        digest.update(json.dumps(inputs).encode())
        for source in SOLVER_SOURCES:
            digest.update(source.read_bytes() if source.is_file() else b"missing")
        return digest.hexdigest()

    @staticmethod
    def _saved_solution(key, count):
        saved = getattr(config, "PLOTTER_TOOLPATH", None)
        if not isinstance(saved, dict) or saved.get("key") != key:
            return None
        try:
            joints = np.frombuffer(base64.b64decode(saved["joints"]), dtype="<f8").reshape(-1, 6).copy()
        except (KeyError, TypeError, ValueError) as exc:
            LOG.warning("Saved plotter toolpath ignored: %s", exc)
            return None
        if len(joints) != count or not np.isfinite(joints).all():
            return None
        return TrackSolution(joints, np.ones(count, bool), np.zeros(count, bool), [],
                             collision_checked=bool(saved.get("collision_checked")),
                             pen_angle_deg=saved.get("pen_angle_deg"), wrist_travel_deg=saved.get("wrist_travel_deg"),
                             lines_only=bool(saved.get("lines_only")),
                             pen_angle_change_deg=saved.get("pen_angle_change_deg"),
                             extra_keys=np.asarray(saved.get("extra_keys") or [], dtype=int))

    def _toolpath_setting(self):
        """The current reachable toolpath for settings.json, or None."""
        solution, key = self.solution, getattr(self, "_solution_key", None)
        if solution is None or key is None or not solution.reachable:
            return None
        return {"key": key,
                "joints": base64.b64encode(np.asarray(solution.joints, dtype="<f8").tobytes()).decode("ascii"),
                "collision_checked": bool(solution.collision_checked),
                "pen_angle_deg": solution.pen_angle_deg, "wrist_travel_deg": solution.wrist_travel_deg,
                "lines_only": bool(solution.lines_only), "pen_angle_change_deg": solution.pen_angle_change_deg,
                "extra_keys": [] if solution.extra_keys is None else [int(i) for i in solution.extra_keys],
                "skipped": [[np.round(s, 6).tolist(), np.round(e, 6).tolist()]
                            for s, e in getattr(solution, "skipped", None) or []]}

    def _worker_finished(self):
        worker, self.worker = self.worker, None
        if worker is not None:
            self._clear_search_view()
            worker.deleteLater()
        if self.solution is None and self.track is not None:
            self.track = None
            self.view.clear_plotter_layers("track_up")
            self.track_status.setText("Toolpath generation cancelled.")
        self._update_buttons()
        if self.window.closing:
            self.window.close()

    def _track_solved(self, solution):
        if self.track is None:
            return
        if getattr(solution, "track", None) is not None:  # From the worker: the tracks it solved last.
            self._turn_track = solution.turn_track
            self.track = solution.turn_track if solution.lines_only else solution.track
            skipped = solution.skipped
            self._skipped_strokes = ([s for s in self._tracks.strokes if matches_ends(*stroke_ends(s), skipped)]
                                     if skipped else [])
        if solution.lines_only and getattr(self, "_turn_key", None) is not None:
            # Let the pen angle change: the solution belongs to the lines-only track.
            self._solution_key = self._turn_key
        if solution.extra_keys is not None and len(solution.extra_keys):
            self.track.key[solution.extra_keys] = True  # Where the pen turns: short moves.
        self.solution = solution
        track = self.track
        self.view.set_plotter_layer("track_down", _runs(track.points, track.down, True))
        self.view.set_plotter_layer("track_up", _runs(track.points, track.down, False))
        self.view.set_plotter_layer("track_bad", track.points[solution.failed])
        self.view.set_plotter_layer("skipped", self._skipped_strokes or None)
        moves = self.robot_moves(solution) if solution.reachable else []
        kinds = [m.path for m in moves[1:]]
        counted = ", ".join(f"{kinds.count(path)} {name}" for path, name in
                            (("spline", "free curves"), ("arc", "arcs"), ("linear", "lines")) if kinds.count(path))
        summary = (f"{track.stroke_count} lines, {len(kinds)} robot moves ({counted or 'none'}), "
                   f"{len(track.points)} waypoints, "
                   f"{track.draw_length_mm / 1000:.2f} m drawing + {track.travel_length_mm / 1000:.2f} m pen-up.")
        if solution.reachable and solution.lines_only:
            summary += (f" No single pen angle reaches the whole drawing: the pen angle changes by "
                        f"{solution.pen_angle_change_deg or 0:.0f}° along it, starting at {solution.pen_angle_deg:.0f}°; "
                        "lines (Move L) only.")
        elif solution.reachable and solution.pen_angle_deg is not None:
            summary += (f" Pen angle {solution.pen_angle_deg:.0f}° about its axis (least wrist travel: "
                        f"{solution.wrist_travel_deg:.0f}°).")
        skipped = len(getattr(solution, "skipped", None) or [])
        if getattr(solution, "nothing_left", False):
            summary += " No line of the drawing can be plotted."
        elif skipped:
            total = skipped + track.stroke_count
            summary = (f"{skipped} of {total} lines skipped (not reachable; shown in the 3D view as Skipped lines). "
                       + summary)
        self.show_moves()
        if solution.reachable:
            restored, self._restored = self._restored, False
            ready = "Toolpath restored from settings" if restored else "Toolpath ready"
            self.track_status.setText(f"{ready}: {summary}")
            self.window.message(f"Plotter {ready[0].lower()}{ready[1:]}: {summary}")
        else:
            bad = int(solution.failed.sum())
            self.track_status.setText(f"Toolpath not reachable: {bad} problem waypoints (red): "
                                      + "; ".join(solution.problems) + f"\n{summary}")
            self.window.message(f"Plotter toolpath rejected: {bad} waypoints not reachable")
        self._update_buttons()

    # ----- Show search (3D view while Generate runs) -----
    def _clear_search_view(self):
        if not self._search_shown:
            return
        self._search_shown = False
        self.view.clear_plotter_layers("search_trail", "search_fail", "sim_pen")
        if self.sim is None:
            self.view.set_target([spin.value() for spin in self.window.joint_spins])

    def _show_search_step(self, worker, info):
        """One step of the pen-angle search: start pose, solved waypoints, outcome."""
        if worker is not self.worker or self.track is None:
            return  # A cancelled run's late steps.
        self._search_shown = True
        event, points = info["event"], self.track.points
        if info.get("stage") == "turn" and self._turn_track is not None:
            points = self._turn_track.points
        name = _search_name(info["angle"], info["wrist"])
        if event == "no_start":
            if not info["same"]:
                self._search_results.append(("screen", name, "✗ start"))
                self._show_search_results(f"Pen angle {name}: the first waypoint is out of reach.")
            return
        stage = SEARCH_STAGES[info["stage"]]
        if event == "start":
            self.view.clear_plotter_layers("search_trail", "search_fail")
            self.view.set_target(info["joints"])
            self.view.set_plotter_layer("sim_pen", points[:1])
            self._show_search_results(f"Trying pen angle {name}: {stage}…")
        elif event == "point":
            if info["joints"] is not None:
                self.view.set_target(info["joints"])
            indices = info["indices"]
            self.view.set_plotter_layer("search_trail", points[indices] if len(indices) >= 2 else None)
            self.view.set_plotter_layer("sim_pen", points[info["index"]][None, :])
            if info["problem"] is not None:
                self.view.set_plotter_layer("search_fail", points[info["index"]][None, :])
                self._show_search_results(f"Pen angle {name}: {info['problem']}.")
            else:
                self._show_search_results(f"Trying pen angle {name}: {stage}… waypoint {info['index'] + 1} "
                                          f"of {len(points)}")
        elif event == "result":
            outcome = f"✓ {info['travel']:.0f}°" if info["ok"] else "✗"
            self._search_results.append((info["stage"], name, outcome))
            text = (f"Pen angle {name}: works, wrist travel {info['travel']:.0f}°." if info["ok"] else
                    f"Pen angle {name}: {info['problem'] or 'not reachable'}.")
            self._show_search_results(text)

    def _show_search_results(self, current):
        lines = [current]
        for stage, title in (("screen", "Quick checks (✓ wrist travel, ✗ not reachable)"),
                             ("solve", "Full solves, least wrist travel first"),
                             ("turn", "Pen angle may change, lines only")):
            done = [f"{name} {outcome}" for kind, name, outcome in self._search_results if kind == stage]
            if done:
                lines.append(f"{title}: " + " · ".join(done))
        self.search_label.setText("\n".join(lines))

    # ----- Simulation (3D preview only) -----
    def simulate_or_stop(self):
        if self.sim is not None:
            self.stop_simulation("Simulation stopped.", keep=True)
        else:
            self.start_simulation()

    def show_moves(self):
        """Colour the drawing moves by command in the 3D view, mark pen down, pen up and full
        stops, and estimate the plot time with the same timeline the simulation plays."""
        track, solution = self.track, self.solution
        if track is None or solution is None or not solution.reachable:
            self.view.clear_plotter_layers("track_moves", "pen_down", "pen_up", "stops", "joins", "waypoints",
                                           "acceleration", "pen_turns")
            self.timeline = None
            self.estimate_label.setText("")
            return
        moves = self.robot_moves(solution)
        runs, downs, ups, waypoints = [], [], [], []
        for previous, move in zip(moves, moves[1:]):
            a, b = previous.point_index, move.point_index
            if move.label.startswith("pen down"):
                downs.append(track.points[b])
            elif not move.drawing and track.down[a]:
                ups.append(track.points[a])  # Leaving the paper (pen up or the final lift).
            elif move.drawing and track.down[b]:
                runs.append((move.path, smooth_points(move.path, track.points[a:b + 1])[0]))  # Curves as drawn.
                # Points sent with the move: Move S every pass point (its start is the previous
                # target), Move C its via and end, Move L its end.
                if move.path == "spline":
                    waypoints.extend(range(max(move.spline_start, a) + 1, b + 1))
                elif move.via_index >= 0:
                    waypoints.extend((move.via_index, b))
                else:
                    waypoints.append(b)
        self.display, self.display_index = display_path(track, moves)
        self.view.set_plotter_layer("track_down", None)
        self.view.set_plotter_moves(runs)
        self.view.set_plotter_layer("pen_down", np.array(downs) if downs else None)
        self.view.set_plotter_layer("pen_up", np.array(ups) if ups else None)
        self.view.set_plotter_layer("waypoints", track.points[waypoints] if waypoints else None)
        turns = pen_turn_indices(self.view.model, solution.joints, self.pen_axis.currentData(),
                                 -self.placement().normal()) if solution.lines_only else []
        self.view.set_plotter_layer("pen_turns", track.points[turns] if len(turns) else None)
        self.timeline = plot_timeline(track, moves, *self.speed_percents())
        on_paper = [i for i in self.timeline.stops if track.down[i] or (i + 1 < len(track.down) and track.down[i + 1])]
        self.view.set_plotter_layer("stops", track.points[on_paper] if on_paper else None)
        # Moves that flow into the next one on the paper (blended joins, split free curves).
        stopped = set(self.timeline.stops)
        joins = [m.point_index for m, n in zip(moves[1:], moves[2:])
                 if m.point_index not in stopped and m.drawing and n.drawing and track.down[m.point_index]]
        self.view.set_plotter_layer("joins", track.points[joins] if joins else None)
        self.acceleration = path_acceleration(track, self.timeline, self.display, self.display_index)
        draw, travel, accel = self.speed_percents()
        full = run_acceleration_mm_s2(accel, max(draw, travel))
        self.view.set_plotter_gradient(self.display, self.acceleration, full)
        self.estimate_label.setText(
            f"Estimated plot time {self.timeline.total_s:.1f} s at these Plot settings; "
            f"{len(self.timeline.stops)} full stops, {len(on_paper)} of them with the pen on the paper.")

    def start_simulation(self):
        if self.solution is None or not self.solution.reachable:
            self.window.message("Generate a reachable toolpath first")
            return
        if self.window.sequence is not None:
            self.window.message("Simulation unavailable while a point run is active")
            return
        self.show_moves()
        self.sim = {"t": 0.0, "last": time.monotonic(), "timeline": self.timeline}
        self.view.set_plotter_layer("sim_trail", None)
        self.sim_timer.start()
        self._update_buttons()
        self._sim_step()

    def _sim_step(self):
        """Move the target preview along the plot's timeline: the same moves, speeds,
        acceleration, stops and pauses as on the robot (see plotter/timing.py)."""
        sim = self.sim
        if sim is None:
            return
        now = time.monotonic()
        sim["t"] += self.sim_rate * (now - sim["last"])
        sim["last"] = now
        timeline = sim["timeline"]
        elapsed = min(sim["t"], timeline.total_s)
        position = timeline.position(elapsed)
        count = len(self.track.points)
        index = min(max(int(math.floor(position)) + 1, 1), count - 1)
        fraction = min(max(position - (index - 1), 0.0), 1.0)
        joints = self.solution.joints[index - 1] + (self.solution.joints[index] - self.solution.joints[index - 1]) * fraction
        self.window.show_simulated_pose(joints)
        # The pen follows the curves as drawn (free curves and arcs), not straight chords.
        at = min(max(position, 0.0), count - 1.0)
        pen = np.array([np.interp(at, self.display_index, self.display[:, k]) for k in range(3)])
        self.view.set_plotter_layer("sim_pen", pen[None, :])
        self.view.set_plotter_layer("sim_trail", self._drawn_until(at, pen))
        self.track_status.show_progress(f"Simulating… {elapsed:.1f} of {timeline.total_s:.1f} s")
        self.progress.set_progress(self.tr("Simulation"), elapsed / max(timeline.total_s, 1e-9),
                                   (timeline.total_s - elapsed) / max(self.sim_rate, 1e-9))
        if sim["t"] >= timeline.total_s:
            # The target stays at the plot's end, as the arm does, then returns to the start (2026-12-14).
            self.stop_simulation(f"Simulation complete in {timeline.total_s:.1f} s (estimated plot time).",
                                 keep=True)
            self._simulate_return()

    def _simulate_return(self):
        """Simulate, after the plot: with Return to start, the target travels back to the start
        on the same moves as on the robot (up, across, down) at Travel speed; nothing is sent."""
        if not self.return_to_start.isChecked() or self.solution is None:
            return
        end = [float(v) for v in self.solution.joints[-1]]
        start = self.robot_moves(self.solution)[0]
        if np.abs(np.subtract(start.joints, end)).max() < MIN_MOVE_DEG:
            return
        try:
            legs = self._start_legs(end, start, "return to start")
        except NoSafeStart as exc:
            self.window.message(f"No safe way back to the start position: {exc}")
            return
        self.window._copy_joint_targets(start.joints)
        self.window._start_preview([(m.joints, m.path) for m in legs], end, speed=self.speed_percents()[1],
                                   what="the return to start")

    def stop_simulation(self, text=None, keep=False):
        """`keep`: Stop pressed, the target stays where the simulation stopped, as the real arm does."""
        if self.sim is None:
            return
        self.sim = None
        self.sim_timer.stop()
        self.progress.hide()
        self.view.clear_plotter_layers("sim_pen")
        # Angles & target and the target preview show the target the user set again (or, on Stop,
        # where the simulation stopped).
        self.window.end_simulated_pose(keep=keep)
        if text:
            self.track_status.setText(text)
        self._update_buttons()

    # ----- Robot -----
    @property
    def plotting(self):
        sequence = self.window.sequence
        return sequence is not None and sequence["kind"] in PLOT_KINDS

    def plot_or_stop(self):
        if self.plotting:
            self.window.stop()
        else:
            self.run_on_robot()

    def go_to_start(self):
        """Execute mode: move the robot to the toolpath start. Simulate mode: the target robot
        travels from the previous target to the start on the same path; nothing is sent."""
        if not self.window.simulate_mode.isChecked():
            self.run_on_robot(start_only=True)
            return
        if not self.can_simulate():
            self.window.message("Generate a reachable toolpath first")
            return
        self.stop_simulation()
        window = self.window
        previous = [spin.value() for spin in window.joint_spins]
        start = self.robot_moves(self.solution)[0]
        try:  # The same way as on the robot: up, across at a safe height, down.
            legs = self._start_legs(previous, start)
        except NoSafeStart as exc:
            window.message(f"No safe way to the start position: {exc}")
            return
        if window._preview_move is not None:
            window._stop_preview()
        window._copy_joint_targets(start.joints)
        self.track_status.setStyleSheet("")
        self.track_status.setText(self.tr("Target set to the plot start (Simulate: nothing sent to the robot)."))
        window._start_preview([(m.joints, m.path) for m in legs], previous, speed=self.speed_percents()[1],
                              what="the move to the plot start")

    def _set_units(self):
        """Show the speed fields in the chosen units, converting their values."""
        units = self.speed_units.currentData()
        draw, travel, accel = self.speeds_mm_s()
        same = self._travel_at_draw if not hasattr(self, "_units_set") else self.travel_at_draw_speed()
        self._units_set = True
        self._units = units
        percent = units == "%"
        spins = (self.draw_speed, self.travel_speed, self.plot_acceleration)
        for spin in spins:
            spin.blockSignals(True)
        for spin, value in ((self.draw_speed, draw), (self.travel_speed, travel)):
            # Travel speed goes one step lower than draw speed: that value is "Draw speed".
            below = 0.1 if spin is self.travel_speed else 0.0
            if percent:
                spin.setDecimals(1); spin.setRange(1 - below, 100); spin.setSingleStep(5); spin.setSuffix(" %")
                spin.setValue(speed_percent(value))
            else:
                spin.setDecimals(0); spin.setRange(speed_mm_s(1) - 10 * below, speed_mm_s(100))
                spin.setSingleStep(10); spin.setSuffix(" mm/s"); spin.setValue(value)
        if same:
            self.travel_speed.setValue(self.travel_speed.minimum())
        spin = self.plot_acceleration
        if percent:
            spin.setDecimals(0); spin.setRange(0, 100); spin.setSingleStep(5); spin.setSuffix(" %")
            spin.setValue(accel_percent(accel) if accel else 0)
        else:
            spin.setDecimals(0); spin.setRange(0, accel_mm_s2(100)); spin.setSingleStep(250)
            spin.setSuffix(" mm/s²"); spin.setValue(accel)
        for spin in spins:
            spin.blockSignals(False)

    def travel_at_draw_speed(self):
        """True when the Travel speed field shows "Draw speed" (turned below its lowest speed)."""
        return self.travel_speed.value() <= self.travel_speed.minimum()

    def _lowest_speed(self):
        return 1.0 if self._units == "%" else speed_mm_s(1)

    def speeds_mm_s(self):
        """(draw mm/s, travel mm/s, acceleration mm/s², 0 = Auto) from the fields in either units."""
        draw, travel, accel = (self.draw_speed.value(), self.travel_speed.value(),
                               self.plot_acceleration.value())
        if self.travel_at_draw_speed():
            travel = draw
        if self._units == "%":
            draw, travel = speed_mm_s(draw), speed_mm_s(travel)
            accel = accel_mm_s2(accel) if accel else 0
        return draw, travel, accel

    def speed_percents(self):
        """(draw %, travel %, acceleration %) for the controller; acceleration 0 is Auto."""
        draw, travel, accel = self.speeds_mm_s()
        return speed_percent(draw), speed_percent(travel), accel_percent(accel) if accel else 0

    def _start_legs(self, from_joints, start, last_label="start position"):
        """Moves from `from_joints` to the start move `start`: straight up, across at a safe
        height, straight down (plotter/start_path.py), so the pen never sweeps below the
        paper as one joint move can. Raises NoSafeStart."""
        placement = self.placement()
        legs = start_moves(self.view.model, self.view.tool_offset, from_joints, start.joints, placement.normal(),
                           (placement.x, placement.y, placement.z), dict(config.JOINT_LIMITS),
                           self.start_lift.value(), self.window.tool_points_mm())
        moves = [RobotMove(list(joints), path, label, start.point_index) for joints, path, label in legs]
        moves[-1].label = last_label
        return moves

    def _arm_joints(self):
        """The arm's pose from controller feedback (mock included), None without it."""
        snapshot = getattr(self.window, "snapshot", None)
        return list(snapshot.joints[:6]) if snapshot is not None else None

    def run_plan(self, start_only=False, from_joints=None):
        """The moves a plot (or Go to start) sends: `(moves, shares, speed)`. The external
        speed is set once per run; shares[i] is move i's % of it (None: all at full speed).
        With `from_joints` (the arm's pose) the way to the start goes up, across and down;
        the return to the start always does. Raises NoSafeStart."""
        planned = self.robot_moves(self.solution)
        start, rest = planned[0], planned[1:]
        lead = [start] if from_joints is None else self._start_legs(from_joints, start)
        self._plan_lead = len(lead)  # Run move lead + k - 1 is the plot's move k (plot_durations).
        if start_only:
            moves = lead
            for move in moves:
                move.blend = False
        else:
            moves = lead + rest
            if self.return_to_start.isChecked() and \
                    np.abs(np.subtract(start.joints, moves[-1].joints)).max() >= MIN_MOVE_DEG:
                # Back to the start pose (safe height above the first line) after the final lift.
                # Its path is not in the precheck, so the worker checks it for self-collision.
                moves[-1].blend = moves[-1].ahead = False
                end = moves[-1]
                back = self._start_legs(end.joints, start, "return to start")
                for move in back:
                    move.point_index = end.point_index
                moves += back
        draw, travel, _ = self.speed_percents()
        speed = max(draw, travel)
        if draw == travel:
            shares = None
        else:
            shares = [None if move.path == "joint" else round((draw if move.drawing else travel) / speed * 100, 3)
                      for move in moves]
        return moves, shares, speed

    def plot_durations(self, moves):
        """Planned duration (s) of each move of a run_plan() just made, from the plot's
        timeline; None for the way to the start and back, and without a timeline."""
        durations = [None] * len(moves)
        if self.timeline is None or not self.timeline.durations:
            return durations
        lead = getattr(self, "_plan_lead", 1)
        for number, duration in enumerate(self.timeline.durations[1:], 1):
            if lead + number - 1 < len(moves):
                durations[lead + number - 1] = duration
        return durations

    def show_commands(self):
        """Command list: every controller request the plot will send, in order, as a table."""
        if self.solution is None or not self.solution.reachable:
            self.window.message("Generate a reachable toolpath first")
            return
        try:
            moves, shares, speed = self.run_plan(from_joints=self._arm_joints())
        except NoSafeStart as exc:
            self.window.message(f"No safe way to the start position: {exc}")
            return
        rows = controller_commands([m.label for m in moves], [m.joints for m in moves], [m.path for m in moves],
                                   blends=[m.blend for m in moves],
                                   vias=[m.points if m.path == "spline" else m.via for m in moves],
                                   shares=shares, speed=speed, acceleration=self.speed_percents()[2])
        dialog = QDialog(self)
        dialog.setWindowTitle(self.tr("Command list"))
        dialog.setAttribute(Qt.WA_DeleteOnClose)
        layout = QVBoxLayout(dialog)
        address = f"{getattr(config, 'CONTROLLER_IP', '?')}:{getattr(config, 'CONTROLLER_PORT', '?')}"
        intro = QLabel(self.tr(
            "{count} requests for {moves} moves, sent in this order over b-CAP (DENSO's binary protocol on TCP) "
            "to the RC7 at {address}. Robot_Move moves the arm directly. Variable_PutValue writes poses into "
            "J2–J4 and a command into T0; the RobSlave program on the controller runs it as Move L, Move C or "
            "Move S. Not known in advance: moves to where the arm already is are skipped, a free curve "
            "already defined is not defined again, and curve numbers 1–20 continue from the last run.").format(
                count=len(rows), moves=len(moves), address=address))
        intro.setWordWrap(True)
        layout.addWidget(intro)
        headers = (self.tr("Move"), self.tr("Name"), self.tr("b-CAP request"), self.tr("Target"),
                   self.tr("Meaning"), self.tr("Value sent"))
        table = QTableWidget(len(rows), len(headers))
        table.setHorizontalHeaderLabels(headers)
        table.setEditTriggers(QTableWidget.NoEditTriggers)
        table.verticalHeader().setVisible(False)
        for row, command in enumerate(rows):
            cells = (str(command.move) if command.move else "", command.label, command.request, command.name,
                     command.meaning, command.value)
            for column, text in enumerate(cells):
                table.setItem(row, column, QTableWidgetItem(text))
        table.resizeColumnsToContents()
        table.setColumnWidth(4, min(table.columnWidth(4), 360))  # Meaning wraps; the values stay on one line.
        table.setWordWrap(True)
        table.resizeRowsToContents()
        table.horizontalHeader().setStretchLastSection(True)
        layout.addWidget(table)
        dialog.resize(1200, 600)
        dialog.show()

    def run_on_robot(self, start_only=False):
        if self.solution is None or not self.solution.reachable:
            self.window.message("Generate a reachable toolpath first")
            return
        try:
            moves, shares, speed = self.run_plan(start_only, self._arm_joints())
        except NoSafeStart as exc:
            self.window.message(f"No safe way to the start position: {exc}")
            return
        self.stop_simulation()
        self.view.clear_plotter_layers("sim_trail", "sim_pen", "actual_trail")
        self.actual_trail = []
        self._run_moves = moves
        kind = PLOT_KINDS[1] if start_only else PLOT_KINDS[0]
        self.track_status.setStyleSheet("")
        if not self.window.start_moves(kind, [m.label for m in moves], [m.joints for m in moves],
                                [m.path for m in moves], self.track_status, self._robot_move_sent,
                                blends=[m.blend for m in moves], aheads=[m.ahead for m in moves], vias=[m.points if m.path == "spline" else m.via for m in moves],
                                prechecked=self.solution.collision_checked, trust_motion_complete=True,
                                speed=speed, acceleration=self.speed_percents()[2], shares=shares,
                                durations=None if start_only else self.plot_durations(moves)):
            return  # Rejected (the window says why): no progress, no recording.
        self._plot_started = time.monotonic()
        self._start_progress(None if start_only else moves)
        self._recording = None
        worker = getattr(self.window, "worker", None)
        live = not getattr(self.window, "mock", True)
        if not start_only and live and worker is not None and hasattr(worker, "start_recording"):
            worker.start_recording()  # Feedback of every real plot is saved for robot tests.
            self._recording = (self._plot_started, moves, shares, speed)

    def record_actual(self, joints):
        """Feedback while plotting: extend the pen tip's actual track."""
        if not self.plotting:
            return
        names = (f"joint{i}" for i in range(1, 7))
        tip = self.view.model.tcp_pose(dict(zip(names, joints[:6])), self.view.tool_offset)[:3, 3] * 1000.0
        if self.actual_trail and np.linalg.norm(tip - self.actual_trail[-1]) < 0.05:
            return
        self.actual_trail.append(tip)
        if len(self.actual_trail) >= 2:
            self.view.set_plotter_layer("actual_trail", np.array(self.actual_trail))

    def run_ended(self, kind, text, problem):
        """A run ended. A plot that stopped on a problem (not the user's Stop) is shown
        in red and in a dialog, so it does not look like a freeze."""
        if kind not in PLOT_KINDS:
            return
        if kind == PLOT_KINDS[0] and self._plot_started is not None and text.endswith("complete"):
            self.track_status.setText(f"{text} in {time.monotonic() - self._plot_started:.1f} s")
        if kind == PLOT_KINDS[0]:
            self._save_recording(text)
        self._plot_started = None
        self._start_progress(None)
        self.track_status.setStyleSheet("color: #e45b4a; font-weight: bold" if problem else "")
        if problem:
            box = QMessageBox(QMessageBox.Warning, kind, text, QMessageBox.Ok, self)
            box.setInformativeText("The robot stopped. Check the message, then start again.")
            box.setModal(False)
            box.open()
            self._stop_box = box

    def _save_recording(self, result):
        """Save the plot's feedback with its plan (plotter/recording.py) under logs/plots."""
        recording, self._recording = getattr(self, "_recording", None), None
        worker = getattr(self.window, "worker", None)
        if recording is None or worker is None:
            return
        samples = worker.stop_recording()
        if not samples or self.track is None or self.timeline is None:
            return
        started, moves, shares, speed = recording
        try:
            track, index = self.track, self.display_index
            low = np.floor(index).astype(int)
            high = np.minimum(low + 1, len(track.down) - 1)
            down = track.down[low] & track.down[high]
            planned = np.interp(index, self.timeline.index, self.timeline.times)
            names = [f"joint{i}" for i in range(1, 7)]
            model, offset = self.view.model, self.view.tool_offset

            def tip_of(joints):
                return model.tcp_pose(dict(zip(names, joints[:6])), offset)[:3, 3] * 1000.0

            draw, travel, accel = self.speeds_mm_s()
            info = {
                "result": result, "drawing": self.file_path, "started": time.strftime("%Y-%m-%d %H:%M:%S"),
                "measured_wall_s": round(time.monotonic() - started, 3),
                "estimate_s": round(self.timeline.total_s, 3),
                "note": "estimate_s excludes the move to the start position; feedback t starts at Plot.",
                "draw_speed_mm_s": draw, "travel_speed_mm_s": travel, "acceleration_mm_s2": accel,
                "percents": dict(zip(("draw", "travel", "acceleration"), self.speed_percents())),
                "external_speed_percent": speed, "move_types": self.curve_mode(),
                "free_curves": self.free_curves.isChecked(), "arc_moves": self.arc_moves.isChecked(),
                "line_moves": self.line_moves.isChecked(), "blend_moves": self.continuous.isChecked(),
                "stop_at_sharp_corners": self.corner_stops.isChecked(),
                "corner_rounding_n": self.corner_pass_value()[0],
                "corner_rounding_every_join": self.corner_pass_value()[1],
                "sharp_corner_deg": self.sharp_corner.value(),
                "placement": self.placement().as_dict(),
                "pen_angle_deg": getattr(self.solution, "pen_angle_deg", None),
                "moves": [{"label": m.label, "path": m.path, "blend": bool(m.blend), "pass": pass_text(m.blend),
                           "share": None if shares is None else shares[i]} for i, m in enumerate(moves)],
            }
            folder = save_recording(recording_folder(LOG_DIR / "plots", self.file_path), samples, started,
                                    tip_of, self.display, down, planned, info)
            LOG.info("Plot feedback saved: %s (%d samples)", folder, len(samples))
        except Exception:
            LOG.exception("Saving the plot feedback failed")

    def _robot_move_sent(self, index):
        """Draw the lines finished so far while the robot runs the track."""
        if self._progress_plan is not None:
            self._progress_move = (index, time.monotonic())
            self._update_progress()
        if index == 0 or self.track is None:
            return
        done = self._run_moves[index - 1].point_index
        self.view.set_plotter_layer("sim_trail", self._drawn_until(float(done)))

    def _start_progress(self, moves):
        """Show plot progress for a run of `moves` (None hides it). Planned times come from
        the plot time estimate; the move to the start position and the return to the start
        are not in it."""
        self.progress_timer.stop()
        self.progress.hide()
        self._progress_plan = self._progress_move = None
        timeline = self.timeline
        if moves is None or timeline is None or len(timeline.times) == 0:
            return
        reached = np.searchsorted(timeline.index, [m.point_index - 1e-9 for m in moves])
        ends = np.asarray(timeline.times, float)[np.minimum(reached, len(timeline.times) - 1)]
        ends[0] = 0.0
        ends = np.maximum.accumulate(ends)  # The return to start ends with the plot.
        self._progress_plan = (ends, float(timeline.total_s))
        self._progress_move = (0, time.monotonic())
        self._update_progress()
        self.progress_timer.start()

    def _update_progress(self):
        """Planned time reached: the start of the running move plus the time since it
        started, at most its planned end (when the robot is slower than the estimate)."""
        if self._progress_plan is None or self._progress_move is None:
            return
        ends, total = self._progress_plan
        index, started = self._progress_move
        index = min(index, len(ends) - 1)
        begin = ends[index - 1] if index > 0 else 0.0
        reached = min(begin + time.monotonic() - started, ends[index], total)
        self.progress.set_progress(self.tr("Plot"), reached / max(total, 1e-9), total - reached)

    def _drawn_until(self, at, pen=None):
        """Pen-down polylines of the track as drawn, up to fractional waypoint index `at`."""
        shown = self.display_index <= at + 1e-9
        points, index = self.display[shown], self.display_index[shown]
        if pen is not None:
            points, index = np.vstack([points, pen]), np.append(index, at)
        # A point is drawn when the segment ending at its next waypoint has the pen down.
        down = self.track.down[np.minimum(np.ceil(index - 1e-9).astype(int), len(self.track.down) - 1)]
        return _runs(points, down, True)

    def _update_buttons(self):
        """Refresh this tab's buttons and, through the window, the Motion box button."""
        self.refresh_buttons()
        if hasattr(self.window, "plotter"):
            self.window._update_controls()  # The Motion box button simulates or plots this toolpath.

    def refresh_buttons(self):
        """Enabled state of this tab's own buttons (the window's _update_controls calls this)."""
        busy = self.worker is not None
        self.generate_button.setText(self.tr("Cancel") if busy else self.tr("Generate toolpath"))
        plotting = self.plotting
        simulating = getattr(self.window, "simulate_mode", None) is not None and self.window.simulate_mode.isChecked()
        self.start_button.setEnabled(self.can_simulate() and self.sim is None if simulating else self.can_plot())
        for box in self.setup_boxes:
            box.setEnabled(not plotting)
        blending = not plotting and self.continuous.isChecked()  # Without blending all stop.
        rounding = blending and self.corner_rounding.isChecked()
        self.corner_rounding.setEnabled(blending)
        self.corner_stops.setEnabled(blending and not rounding)  # Corner rounding replaces the stops.
        self.corner_pass.setEnabled(rounding); self.corner_pass_scope.setEnabled(rounding)
        # Used by free curves (where they end) and, with corner stops or rounding, by blending.
        sharp_rounding = rounding and not self.corner_pass_scope.currentData()
        self.sharp_corner.setEnabled(not plotting and (self.curve_mode() == "spline" or (
            self.continuous.isChecked() and (sharp_rounding or not rounding and self.corner_stops.isChecked()))))
        self.generate_button.setEnabled(self.drawing is not None and not plotting)
        self.commands_button.setEnabled(self.solution is not None and self.solution.reachable and not busy)

    def can_simulate(self):
        """Simulate (Motion box, Simulate mode) can play the toolpath now."""
        reachable = self.solution is not None and self.solution.reachable
        return reachable and self.window.sequence is None

    def can_plot(self):
        """Plot (Motion box, Execute mode) and Go to start can run now."""
        return (self.can_simulate() and self.sim is None and getattr(self.window, "_can_run", False))

    def shutdown(self):
        """Stop background work before the window closes; True if a worker is still running."""
        self.stop_simulation()
        if self.worker is not None:
            self.worker.requestInterruption()
            return True
        return False

    def settings(self):
        self.restore_saved()  # Saved before the deferred restore ran: keep the saved drawing.
        stored = None
        if self.drawing_data is not None and len(self.drawing_data[1]) <= MAX_STORED_BYTES:
            name, data = self.drawing_data
            try:
                stored = {"name": name, "encoding": "utf-8", "text": data.decode("utf-8")}
            except UnicodeDecodeError:  # Older DXF code pages; latin-1 keeps every byte.
                stored = {"name": name, "encoding": "latin-1", "text": data.decode("latin-1")}
        return {"PLOTTER_FILE": self.file_path,
                "PLOTTER_DRAWING": stored,
                "PLOTTER_PLACEMENT": {k: round(v, 3) for k, v in self.placement().as_dict().items()},
                "PLOTTER_PEN_AXIS": self.pen_axis.currentData(),
                "PLOTTER_START_LIFT_MM": self.start_lift.value(),
                "PLOTTER_TRAVEL_LIFT_MM": self.travel_lift.value(),
                "PLOTTER_DRAW_SPEED_MM_S": round(self.speeds_mm_s()[0], 3),
                "PLOTTER_TRAVEL_SPEED_MM_S": round(self.speeds_mm_s()[1], 3),
                "PLOTTER_ACCELERATION_MM_S2": round(self.speeds_mm_s()[2], 3),
                "PLOTTER_SPEED_UNITS": self.speed_units.currentData(),
                "PLOTTER_SAME_SPEED": self.travel_at_draw_speed(),
                "PLOTTER_CONTINUOUS": self.continuous.isChecked(),
                "PLOTTER_RETURN_TO_START": self.return_to_start.isChecked(),
                "PLOTTER_SHOW_SEARCH": self.show_search.isChecked(),
                "PLOTTER_SIMPLIFY_MM": self.tolerance.value(),
                "PLOTTER_FREE_CURVES": self.free_curves.isChecked(),
                "PLOTTER_ARC_MOVES": self.arc_moves.isChecked(),
                "PLOTTER_LINE_MOVES": self.line_moves.isChecked(),
                "PLOTTER_STOP_AT_CORNERS": self.corner_stops.isChecked(),
                "PLOTTER_CORNER_ROUNDING": self.corner_rounding.isChecked(),
                "PLOTTER_CORNER_PASS_N": self.corner_pass_n_value(),
                "PLOTTER_CORNER_PASS_ALL": bool(self.corner_pass_scope.currentData()),
                "PLOTTER_SHARP_CORNER_DEG": self.sharp_corner.value(),
                "PLOTTER_TURN_PEN": self.turn_pen.isChecked(),
                "PLOTTER_SKIP_UNREACHABLE": self.skip_unreachable.isChecked(),
                "PLOTTER_TOOLPATH": self._toolpath_setting()}
