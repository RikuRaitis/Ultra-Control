"""Plotter tab: SVG / DXF drawings and texts placed in a workspace (workspace_box.py), a pen track
generated for them, simulated and plotted."""
from __future__ import annotations

import logging
import math
import time
from pathlib import Path

import numpy as np
from PySide6.QtCore import QThread, QTimer, Qt, Signal, QSignalBlocker
from PySide6.QtWidgets import (QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QGridLayout, QGroupBox,
                               QHBoxLayout, QLabel, QLineEdit, QPushButton, QSpinBox, QTabWidget, QVBoxLayout, QWidget)

from ..robot.denso_client import CORNER_PASS_MM_PER_N, MAX_PASS_N
from .form_grid import align_columns
from .path_edit import PathEdit
from .setting_help import LabelledSpin, NotApplicableSpin, SettingsForm, help_html, set_usable
from .. import config
from .axis_row import JOG_STEPS, AxisRow
from .spin_slider import add_sliders
from .plot_progress import PlotProgressOverlay
from .plot_run import ACCEL_SAME, SPEED_LIMIT_PERCENT, PlotRunMixin, _runs
from .toolpath_store import ToolpathStoreMixin
from .workspace_box import WorkspaceMixin
from ..plotter.pen_estimate import estimate_pen_track
from ..plotter.workspace import WorkObject, object_at
from ..plotter.start_path import NoSafeStart
from ..plotter.surface import GROUND_NAME, MAX_TILT_DEG, next_name, surface_at
from ..robot.collision import GROUND_TOLERANCE_M
from ..robot.tool import folder_from_setting
from ..plotter.timing import (accel_mm_s2, move_turns, path_acceleration, plot_timeline, run_acceleration_mm_s2,
                              speed_mm_s)
from ..plotter.track import (place_paths, MAX_BLEND_CORNER_DEG, SIMPLIFY_MM, Placement, build_track, outline,
                             place, robot_moves, nearest_wrist, shift_wrist, display_path, smooth_points, MIN_MOVE_DEG)
from ..plotter.reach import (Cancelled, QuickCollisions, ReachPlanner, cut_path, joined, left_out, solve_reachable, turns)
from ..plotter.solve import (TrackSolution, along_line_track, solve_track_best, pen_turn_indices,
                             check_track_collisions)

LOG = logging.getLogger(__name__)
PEN_AXES = (("Tool Z", 2), ("Tool X", 0), ("Tool Y", 1))
# Paper sheet (a visual aid in the 3D view): name, (short side, long side) in mm.
PAPER_SIZES = (("None", None), ("A5", (148.0, 210.0)), ("A4", (210.0, 297.0)), ("A3", (297.0, 420.0)),
               ("A2", (420.0, 594.0)), ("A1", (594.0, 841.0)), ("Letter", (215.9, 279.4)),
               ("Legal", (215.9, 355.6)))
PEN_AXIS_MATCH_DEG = 30.0  # Calibrate picks the tool axis within this of straight into the paper.
PERPENDICULAR_DEG = 1.0    # Pen Z steps (Execute) and Calibrate need the pen this near perpendicular.
PEN_CHANGE_PASS_N = 1  # Blend pen down and up: numeric pass @1 (0.35 mm, the smallest the RC7 takes).
SIM_FRAME_MS = 30
WHEEL_SCALE_STEP = 1.05  # Per wheel notch with Shift.
MAX_STORED_BYTES = 5_000_000  # Larger drawings are not copied into settings.json.
# Show search: the worker pauses so each step of the pen-angle search can be seen.
SEARCH_FRAME_S = 0.04          # At most one 3D update per frame while solving.
SEARCH_SCREEN_POINT_S = 0.004  # Pause per move target in the quick check of an angle.
SEARCH_SOLVE_POINT_S = 0.003   # Pause per waypoint in the full solve.
SEARCH_START_S = 0.25          # Pause on each start pose.
SEARCH_RESULT_S = 0.4          # Pause on each angle's outcome.
SEARCH_STAGES = {"screen": "quick check of the move targets", "solve": "full solve of every waypoint",
}


def _search_name(angle, wrist):
    return f"{angle:.0f}° J5{'+' if wrist > 0 else '−'}"


COLLISION_LOOK = 10  # Generate's quick look for collisions tries every 10th waypoint...
COLLISION_TRIES = 5   # ...and in each batch this many of those found, with the guard itself.


class TrackWorker(QThread):
    """Solves every track waypoint with inverse kinematics off the UI thread."""
    progress = Signal(int)
    solved = Signal(object)
    failed = Signal(str)

    checking = Signal()  # Solving done; the self-collision check of the track starts.
    trying = Signal(float)  # Screening this pen angle about the pen's own axis.
    watched = Signal(object)  # Show search: one step of the search (dict, see solve_track_best).
    planning = Signal()  # Skip unreachable lines: finding the parts of the lines within reach.

    def __init__(self, model, track, tool_offset_m, pen_axis, pen_direction, parent=None,
                 collision_checker=None, show_search=False, turn_track=None, rebuild=None, along=False,
                 skip=False, turn_up=False, turn_drawing=False, change_config=False):
        super().__init__(parent)
        self.model = model
        self.common = (np.array(tool_offset_m), pen_axis, np.array(pen_direction), dict(config.JOINT_LIMITS))
        self.track = track
        self.turn_track = turn_track  # Rotate pen along line: the lines-only track.
        self.along = along  # Rotate pen along line: solve only turn_track, its pen angles following the line.
        self.rebuild = rebuild  # _track_builder's tracks, also given a plan (reach.py).
        self.skip, self.turn_up, self.turn_drawing = skip, turn_up, turn_drawing  # What a plan may do.
        self.change_config = change_config and not along  # Lift pen to change arm configuration.
        self.collision_checker = collision_checker
        self.show_search = show_search
        self._solved = []
        self._last_frame = 0.0
        self._quick = None  # QuickCollisions of the checker, once needed (_collides).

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

    def _collides(self, joints):
        """True when one of these poses certainly collides: every COLLISION_LOOK-th is tried with the
        planner's quick test, and what that finds with the guard itself."""
        poses = joints[::COLLISION_LOOK]
        poses = poses[np.isfinite(poses).all(axis=1)]
        if self._quick is None:
            self._quick = QuickCollisions(self.collision_checker)
        for start in range(0, len(poses), 512):
            if self.isInterruptionRequested():
                return False
            part = poses[start:start + 512]
            for pose in part[self._quick(part)][:COLLISION_TRIES]:
                if self.collision_checker.collisions(pose):
                    return True
        return False

    def _solve(self, track, turn_track, report=True):
        def check_collisions(solution, first_only=False):
            self.checking.emit()
            return check_track_collisions(self.collision_checker, turn_track if solution.lines_only else track,
                                          solution, cancelled=self.isInterruptionRequested,
                                          progress=self.progress.emit, first_only=first_only)
        check = check_collisions if self.collision_checker is not None else None
        extra = {"report": report, "collides": self._collides if hasattr(self.collision_checker, "_geometry") else None}
        if self.along and turn_track is not None:
            return solve_track_best(self.model, turn_track, *self.common, cancelled=self.isInterruptionRequested,
                                    progress=self.progress.emit, check=check, trying=self.trying.emit,
                                    watch=self._watch if self.show_search else None, along=turn_track.pen_angle, **extra)
        return solve_track_best(self.model, track, *self.common, cancelled=self.isInterruptionRequested,
                                progress=self.progress.emit, check=check, trying=self.trying.emit,
                                watch=self._watch if self.show_search else None, **extra)

    def run(self):
        try:
            planned = self.skip or self.turn_up or self.turn_drawing or self.change_config
            solution = self._planned() if planned else self._whole()
            if solution is not None:
                self.solved.emit(solution)
        except Cancelled:
            pass
        except Exception as exc:  # Reported to the user; never crash the UI thread.
            LOG.exception("Track generation failed")
            self.failed.emit(str(exc))

    def _whole(self, report=True):
        solution = self._solve(self.track, self.turn_track, report)
        if solution is not None:
            solution.track, solution.turn_track = self.track, self.turn_track
        return solution

    def _planned(self):
        """The whole drawing when one pen angle draws it, else a plan: the pen turning (Turn pen
        while up / while drawing), and only the parts within reach (Skip unreachable lines).
        None when cancelled."""
        tracks = self.rebuild
        whole = self._whole(report=False)  # Seconds, also when it fails: before the planner maps the drawing.
        if whole is None or whole.reachable:
            return whole
        self.planning.emit()
        planner = ReachPlanner(self.model, tracks.source, tracks.normal, *tracks.lifts, *self.common,
                               checker=self.collision_checker, cancelled=self.isInterruptionRequested,
                               progress=self.progress.emit)

        def check(track, solution):
            self.checking.emit()
            return check_track_collisions(self.collision_checker, track, solution,
                                          cancelled=self.isInterruptionRequested, progress=self.progress.emit)
        solution, track = solve_reachable(
            planner, lambda plan: tracks(plan)[0], self.common, turn_up=self.turn_up,
            turn_drawing=self.turn_drawing, along=self.along, whole=not self.skip,
            check=check if self.collision_checker is not None else None, round_started=self.planning.emit,
            change_config=self.change_config)
        if solution is None and not self.skip:
            return self._whole()  # Not the whole drawing even so: what is wrong at one pen angle.
        if solution is None:  # Nothing within reach.
            count = len(self.track.points)
            solution = TrackSolution(np.full((count, 6), np.nan), np.zeros(count, bool), np.ones(count, bool),
                                     ["no part of any line is within reach"])
            solution.nothing_left, track = True, self.track
        solution.track = solution.turn_track = track
        return solution


class TrackBuilder(QThread):
    """Builds the tracks off the UI thread (Generate's first step, about 1 s on a large
    drawing): tracks() and, when the saved toolpath left parts out, tracks(plan) for its
    restore. Read `built`, `rebuilt` and `error` once it has finished."""

    def __init__(self, tracks, plan, parent=None):
        super().__init__(parent)
        self.tracks, self.plan = tracks, plan
        self.built = self.rebuilt = self.error = None
        self.dropped = False  # Cancelled or settings changed: also after run() returned, which Qt's flag misses.

    def requestInterruption(self):
        self.dropped = True
        super().requestInterruption()

    def run(self):
        try:
            self.built = self.tracks()
            if self.plan and not self.isInterruptionRequested():
                try:
                    self.rebuilt = self.tracks(self.plan)
                except (KeyError, IndexError, TypeError, ValueError) as exc:  # Of another drawing: not used.
                    LOG.info("Saved plotter toolpath not rebuilt: %r", exc)
        except Exception as exc:  # Reported to the user; never crash the UI thread.
            LOG.exception("Track build failed")
            self.error = str(exc)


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


class PlotterTab(WorkspaceMixin, ToolpathStoreMixin, PlotRunMixin, QWidget):
    WHEEL_SCALE_STEP = WHEEL_SCALE_STEP
    MAX_STORED_BYTES = MAX_STORED_BYTES

    def __init__(self, window):
        super().__init__()
        self.window = window
        self.view = window.robot_view
        self.drawing = None  # All workspace objects merged (plotter/workspace.combine), workspace mm.
        self.objects = []  # The workspace (WorkObject), in plot order.
        self.selected = None  # The object X, Y, Rotation and Scale edit.
        self._deleted = []  # (index, object) of deleted objects, the last one first back on Ctrl+Z.
        self._showing_object = False  # The fields are being set from an object, not edited.
        self._run_moves = []
        self._run, self._run_index = {}, 0  # The last run sent (plot_run.py) and its move under way.
        self.interrupted = None  # A plot that stopped on an error and can go on (Continue).
        self.continuing = None  # When Continue was pressed, while the robot gets ready.
        self.track = None
        self.solution = None
        self.worker = None
        self._failed = False  # The last Generate ended with an error.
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
        self._turn_track = None  # Rotate pen along line: the lines-only track of the solve.
        self._rebuilt = (None, None)  # (plan, its tracks) from TrackBuilder, for the restore.
        self._skipped_strokes = []  # Skip unreachable lines: the parts of the lines left out of the toolpath.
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
        self._show_paper_on()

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
    def _spin(self, low, high, value, suffix, decimals=1, step=1.0, name="", spin_type=QDoubleSpinBox):
        spin = spin_type()
        spin.setRange(low, high); spin.setDecimals(decimals); spin.setSingleStep(step)
        spin.setSuffix(suffix); spin.setValue(value); spin.setAccessibleName(name)
        return spin

    def _build(self):
        layout = QVBoxLayout(self)
        # Layout: the drawing, where it goes on the paper and how it becomes moves.
        file_box = QGroupBox(self.tr("Workspace")); g = QGridLayout(file_box)
        file_box.setToolTip(self.tr(
            "The drawings and texts to plot, each placed with its own X, Y, Rotation and Scale (the selected "
            "object's). In the 3D view: click an object to select it, Shift + drag moves it, Shift + right-drag "
            "rotates it, Shift + wheel scales it, Del deletes it, Ctrl+Z brings it back."))
        self._build_workspace(g)  # Rows 0–1: the object list and its buttons.
        # The selected object's file: its path (Enter loads a typed or pasted path in its place); its
        # size on the next row.
        self.file_edit = PathEdit()  # The whole file name, the folders shortened (user, 2026-12-18).
        self.file_edit.setPlaceholderText(self.tr("SVG or DXF file"))
        self.file_edit.setAccessibleName("Drawing file")
        self.file_edit.setToolTip(self.tr("The selected object's file. Type or paste a path and press Enter to load "
                                          "it in its place."))
        self.file_edit.setMinimumWidth(60)
        self.file_label = QLabel(self.tr("No drawing loaded")); self.file_label.setWordWrap(True)
        g.addWidget(QLabel(self.tr("File")), 3, 0); g.addWidget(self.file_edit, 3, 1, 1, 2)
        g.addWidget(self.file_label, 4, 1, 1, 2)  # Under the path; wraps onto more lines.

        saved = getattr(config, "PLOTTER_PLACEMENT", {}) or {}
        default = Placement()
        self.place_spins = {}
        for key in ("x", "y", "rz"):
            value = float(saved.get(key, getattr(default, key)))
            if key == "rz":
                spin = self._spin(-180, 180, value, " °", step=5, name="Drawing rotation Z")
                spin.setWrapping(True)
            else:
                spin = self._spin(-900, 900, value, " mm", name=f"Drawing {key.upper()}")
            self.place_spins[key] = spin
        self.surface_lift_mm = 0.0  # Draw this far above the surface (tools/robot_plot_check.py --lift).

        self.scale = self._spin(1, 2000, float(saved.get("scale", 1.0)) * 100, " %", step=5,
                                name="Drawing scale")
        self.pen_axis = QComboBox()
        for label, value in PEN_AXES:
            self.pen_axis.addItem(label, value)
        self.pen_axis.setCurrentIndex(max(0, self.pen_axis.findData(int(getattr(config, "PLOTTER_PEN_AXIS", 2)))))
        self.pen_axis.setToolTip(self.tr("Tool axis that points into the paper. The pen tip is the TCP set on the "
                                         "Tool tab. Set and locked by the tool's Orientation (Tool tab); with "
                                         "Free it is chosen here, and Calibrate sets it."))
        self.apply_tool_orientation()
        self.tolerance = self._spin(0, 2, float(getattr(config, "PLOTTER_SIMPLIFY_MM", SIMPLIFY_MM)), " mm",
                                    decimals=2, step=0.05, name="Tolerance", spin_type=NotApplicableSpin)
        self.tolerance.setToolTip(self.tr("How far the robot's lines and arcs may deviate from the drawing where "
                                          "curves are fitted with them. Larger values give fewer, longer moves and a "
                                          "steadier pen; 0 keeps every point. N/A: nothing uses it now."))
        # One setting per row with its effect and a ? (2026-12-17; were two pairs per row).
        layout_form = SettingsForm(g, tags=False); layout_form.row = 5  # Fields end with the other boxes'.
        for label, widget, key in (("X", self.place_spins["x"], "x"), ("Y", self.place_spins["y"], "y"),
                                   (self.tr("Rotation"), self.place_spins["rz"], "rotation"),
                                   (self.tr("Scale"), self.scale, "scale")):
            layout_form.add(label, widget, key)
        self.forms = [layout_form]

        # Pen Z: the pen tip's height above the surface, along its normal, with jog steps; to lower the
        # pen onto the paper for Calibrate.
        self.pen_row = AxisRow(self.tr("Pen Z"), -900, 900, decimals=1, suffix=" mm", scale=1, small_step=1.0,
                               big_step=10.0, linked=True, steps=JOG_STEPS)
        self.pen_row.spin.setAccessibleName("Pen Z target")
        self.calibrate_button = QPushButton(self.tr("Calibrate"))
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
        self.travel_speed.setToolTip(self.tr(
            "Speed of travel moves (pen up) between lines, and to the start and end. Below its lowest speed: "
            "Same as draw speed (normal; the external speed is set once and lines go through Robot_Move). A "
            "different speed sends every line and arc through RobSlave with a speed share.") + " " + conversion)
        # Same as draw speed: the Travel speed field turned below its lowest speed (user, 2026-12-18;
        # a checkbox of its own 2026-12-17).
        self.travel_speed.setSpecialValueText(self.tr("Draw"))  # Same as draw speed (user, 2026-12-18: "Draw").
        # Same as draw speed unless saved settings already have two different speeds.
        self._travel_same = bool(getattr(config, "PLOTTER_SAME_SPEED", float(draw) == float(travel)))
        # Below its lowest value: Auto (0, the controller's own), then Same as draw speed (-1: the
        # draw speed's %; user, 2026-12-18).
        self.plot_acceleration = self._spin(-1, accel_mm_s2(100), float(accel), " mm/s²", decimals=0, step=250,
                                            name="Plot acceleration", spin_type=LabelledSpin)
        self.plot_acceleration.labels = {ACCEL_SAME: self.tr("Draw"), 0.0: self.tr("Auto")}  # Draw: as the draw speed's %.
        self.plot_acceleration.setValue(float(accel))
        self._accel_same = bool(getattr(config, "PLOTTER_SAME_ACCELERATION", False))
        self.plot_acceleration.setToolTip(self.tr(
            "Acceleration and deceleration while plotting. Lower is smoother and keeps arcs and corners "
            "closer to the drawing; higher is quicker. Auto (0) is the controller's own (speed % squared "
            "/ 100, very slow at low speeds); Same as draw speed is the draw speed's % (draw 5%: 5%). Sent as % of the robot's maximum: {per:g} mm/s² per %, fitted "
            "to the Suunto logo plots; an estimate.").format(per=accel_mm_s2(1)))
        # The fields always hold mm/s on start; the units box can show them as % instead.
        self._units = "mm/s"
        self.speed_units = QComboBox()
        self.speed_units.addItem("mm/s", "mm/s"); self.speed_units.addItem("%", "%")
        self.speed_units.setAccessibleName("Speed units")
        self.speed_units.setToolTip(self.tr(
            "Show speeds and acceleration in mm/s and mm/s², or as % of the robot's maximum (what the "
            "controller takes). Switching converts the values.") + " " + conversion)
        speed_form = SettingsForm(q, tags=False)
        speed_form.section(self.tr("Speed and smoothness"))
        for label, widget, key in ((self.tr("Draw speed"), self.draw_speed, "draw_speed"),
                                   (self.tr("Travel speed"), self.travel_speed, "travel_speed"),
                                   (self.tr("Acceleration"), self.plot_acceleration, "acceleration"),
                                   (self.tr("Units"), self.speed_units, "units")):
            speed_form.add(label, widget, key)
        self.forms.append(speed_form)
        self.speed_units.setCurrentIndex(max(0, self.speed_units.findData(
            getattr(config, "PLOTTER_SPEED_UNITS", "mm/s"))))
        # Limits (user, 2026-12-18): speed and acceleration at most SPEED_LIMIT_PERCENT, on
        # by default; the fields and their sliders end there.
        self.speed_limit = QCheckBox(self.tr("Limit speed and acceleration to {limit:g}%").format(
            limit=SPEED_LIMIT_PERCENT))
        self.speed_limit.setChecked(bool(getattr(config, "PLOTTER_LIMIT_SPEED", True)))
        self.speed_limit.setToolTip(self.tr(
            "On (normal): Draw speed, Travel speed and Acceleration go up to {limit:g}% of the robot's "
            "maximum ({speed:g} mm/s, {accel:g} mm/s²). Off: up to 100%.").format(
            limit=SPEED_LIMIT_PERCENT, speed=speed_mm_s(SPEED_LIMIT_PERCENT), accel=accel_mm_s2(SPEED_LIMIT_PERCENT)))
        self._set_units()
        self.speed_units.currentIndexChanged.connect(lambda *_: self._set_units())
        self.speed_limit.toggled.connect(lambda *_: self._speed_limit_changed())

        # The Toolpath page: no frame, no nested boxes (user, 2026-12-17).
        run_box = QWidget(); t = QGridLayout(run_box); t.setContentsMargins(10, 4, 10, 4)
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
        # Generate toolpath and Go to start stay in view under every sub-tab (user, 2026-12-18):
        # the window shows `footer` under the tab's scrolling page (ScrollTabs).
        self.footer = QWidget(); f = QHBoxLayout(self.footer); f.setContentsMargins(10, 6, 10, 6)
        f.addWidget(self.commands_button); f.addWidget(self.generate_button); f.addWidget(self.start_button)
        self.commands_button.setToolTip(help_html("command_list"))  # Left of Generate (user, 2026-12-18).
        t.addWidget(plot_box, 0, 0, 1, 2)
        # Toolpath messages (status, pen-angle search, plot time estimate) go to the status bar
        # and the log file; the latest stays readable in these (hidden) lines.
        self.track_status = StatusLine(self.window.message, self.tr("Load a drawing to start."))
        self.search_label = StatusLine(self.window.message)
        self.estimate_label = StatusLine(self.window.message)

        # The Toolpath page's other settings, under the speeds (a box of its own until 2026-12-17).
        self.advanced = QWidget(); a = QGridLayout(self.advanced); a.setContentsMargins(0, 0, 0, 0)
        angle = getattr(config, "PLOTTER_SHARP_CORNER_DEG",  # Older name of the same angle.
                        getattr(config, "PLOTTER_BLEND_CORNER_DEG", MAX_BLEND_CORNER_DEG))
        self.sharp_corner = self._spin(5, 179, float(angle), " °",
                                       decimals=0, step=5, name="Sharp corner angle")
        self.sharp_corner.setToolTip(self.tr(
            "A join in the drawing that turns more than this is a sharp corner. Free curves end there (a "
            "free curve would smooth the corner over); with Stop at sharp corners the arm also stops there."))
        # Split free curves at (user, 2026-12-18): where a free curve ends, apart from the stop
        # angle; the same angle before. A radius rule for tight bends may join it later (10.1 #32).
        self.split_curve = self._spin(5, 179, float(getattr(config, "PLOTTER_SPLIT_CURVE_DEG", angle)), " °",
                                      decimals=0, step=5, name="Split free curves at")
        self.corner_stops = QCheckBox(self.tr("Stop corners sharper"))  # Shorter: a narrower tab (user, 2026-12-18).
        self.corner_stops.setChecked(bool(getattr(config, "PLOTTER_STOP_AT_CORNERS", False)))
        self.corner_stops.setToolTip(self.tr(
            "Off (normal): the pen keeps moving through every join on the paper; the controller rounds "
            "sharp corners a little (more at higher speed). On: the arm stops at corners sharper than the "
            "Sharp corner angle, exact but slower. Pen down and pen up always stop. Used with Blend moves."))
        # Corner rounding (2026-12-14, for testing on the robot): DENSO numeric pass @n at sharp
        # corners instead of a stop or @P: the arm blends from n mm before the corner and passes
        # about 0.354 × n mm from a 90° corner (T10, 2026-12-08, linear moves at 10%).
        self.corner_rounding = QCheckBox(self.tr("Round corners with"))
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
            "In a drawing with more than 20 of them, the shortest (under 20 mm) become arcs and lines within "
            "0.05 mm: the controller keeps 20 and the arm would wait for the rest. "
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
        self.continuous = QCheckBox(self.tr("Blend moves"))
        self.continuous.setChecked(bool(getattr(config, "PLOTTER_CONTINUOUS", True)))
        self.continuous.setToolTip(self.tr("On (normal): moves along a line blend into each other (pass motion). "
                                           "Off stops after every move, only for troubleshooting."))
        # Two settings since 2026-12-16 (Let the pen angle change before, PLOTTER_TURN_PEN).
        before = bool(getattr(config, "PLOTTER_TURN_PEN", False))
        self.turn_up = QCheckBox(self.tr("Turn pen while up"))
        self.turn_up.setChecked(bool(getattr(config, "PLOTTER_TURN_PEN_UP", before)))
        self.turn_up.setToolTip(self.tr(
            "Off (normal): the pen keeps one angle about its own axis for the whole drawing. On: where no single "
            "angle reaches everything, the pen turns between lines, so each line gets an angle that reaches it. "
            "Arcs and free curves stay. Turning takes time, and lines drawn at different angles meet exactly only "
            "if the tool offset is exact. Not used with Rotate pen along line."))
        self.turn_drawing = QCheckBox(self.tr("Turn pen while drawing"))
        self.turn_drawing.setChecked(bool(getattr(config, "PLOTTER_TURN_PEN_DRAWING", before)))
        self.turn_drawing.setToolTip(self.tr(
            "Off (normal): the pen never turns while it draws. On: where no single angle reaches a whole line, the "
            "pen turns while drawing it instead of lifting. That line is drawn with lines (Move L) only, more "
            "slowly: arcs and free curves keep the pen on the line only at one angle. Not used with Rotate pen "
            "along line."))
        # Ink dots (logo, robot 2026-12-15): the pen rested on the paper while the arm stopped at
        # every pen down and pen up. Off until a robot test with the pen on the paper confirms it.
        self.pen_change_blend = QCheckBox(self.tr("Blend pen down and up"))
        self.pen_change_blend.setChecked(bool(getattr(config, "PLOTTER_BLEND_PEN_CHANGES", False)))
        self.pen_change_blend.setToolTip(self.tr(
            "Off (normal): the arm stops when the pen touches the paper and again before it lifts. On: the pen "
            "lands and lifts while it moves (DENSO numeric pass @1, about 0.35 mm), so it does not rest on the "
            "paper and leave an ink dot. Used with Blend moves."))
        self.rotate_along = QCheckBox(self.tr("Rotate pen along line"))
        self.rotate_along.setChecked(bool(getattr(config, "PLOTTER_ROTATE_ALONG_LINE", False)))
        self.rotate_along.setToolTip(self.tr(
            "Off (normal): the pen keeps one angle about its own axis. On, for a pen whose tip is not round: "
            "the pen turns about its own axis so it keeps the same angle to the line being drawn (a line drawn "
            "either way gives the same angle). Gentle bends turn it while it moves; at sharp corners (Sharp corner) "
            "the arm stops and turns the pen on the spot. Generate picks the pen's angle to the line. Lines "
            "(Move L) only. Not yet tested on the robot: a fast-turning wrist may slow the pen down, which the "
            "estimate and Simulate do not show."))
        self.skip_unreachable = QCheckBox(self.tr("Skip unreachable lines"))
        self.skip_unreachable.setChecked(bool(getattr(config, "PLOTTER_SKIP_UNREACHABLE", False)))
        self.skip_unreachable.setToolTip(self.tr(
            "Off (normal): a drawing with any unreachable part cannot be plotted. On: every line is drawn as far "
            "as the robot reaches, also when that is in the middle of it, and goes on where it comes back within "
            "reach; the pen stops 1-2 mm before the limit. Generate picks the pen angle that draws the most. With "
            "Turn pen while up and Turn pen while drawing the pen also turns to draw more. Only a "
            "toolpath that passes every check as a whole is plotted; the parts left out are red in the 3D view "
            "(View panel: Skipped lines)."))
        self.change_config = QCheckBox(self.tr("Lift pen to change arm configuration"))
        self.change_config.setChecked(bool(getattr(config, "PLOTTER_CHANGE_CONFIG", False)))
        self.change_config.setToolTip(self.tr(
            "Off (normal): the arm keeps one configuration (wrist side, J6 turn) for the whole drawing. On: where "
            "a line can't go on in the arm's configuration (for example J5 would pass 0°, which the robot refuses "
            "in a line), the pen lifts, the arm changes configuration with a joint move (PTP) at the Pen-up height "
            "and the pen comes down again. Costs a pen lift and time each; the pieces meet exactly only if the "
            "tool offset is exact. Where no configuration reaches (J5 near 0° in both), the line still can't be "
            "drawn: use Skip unreachable lines. Not used with Rotate pen along line."))
        self.return_to_start = QCheckBox(self.tr("Return to start after plot"))
        self.return_to_start.setChecked(bool(getattr(config, "PLOTTER_RETURN_TO_START", True)))
        self.return_to_start.setToolTip(self.tr(
            "On (normal): after the last line the arm makes a joint move back to the start position, at the "
            "safe height above the first line. Not in the estimated plot time; Simulate plays it after the plot at "
            "Travel speed."))
        # The window's High path accuracy (Settings tab), shown here too: one setting (link_high_path_accuracy).
        self.high_path_accuracy = QCheckBox(self.tr("High path accuracy"))
        # The Toolpath page's settings by purpose (2026-12-17; were one Settings page).
        form = SettingsForm(a, tags=False)  # No effect tags: narrower (user, 2026-12-18); in the cards.
        # Blending and what happens at corners together (user, 2026-12-18).
        # A checkbox with a field: the box in the label column, so the field starts where the
        # others do (user, 2026-12-18). Round corners: distance, @n and where on one row.
        round_row = QWidget(); h = QHBoxLayout(round_row); h.setContentsMargins(0, 0, 0, 0)
        h.addWidget(self.corner_pass_box, 1); h.addWidget(QLabel(self.tr("at"))); h.addWidget(self.corner_pass_scope, 1)
        for label, widget, key in ((None, self.continuous, "blend_moves"),
                                   (None, self.pen_change_blend, "blend_pen_changes"),
                                   (self.corner_stops, self.sharp_corner, "corner_stops"),
                                   (self.corner_rounding, round_row, "corner_rounding"),
                                   (None, self.return_to_start, "return_to_start")):
            form.add(label, widget, key)
        # The row's card follows its checkbox (set_usable).
        for box, field in ((self.corner_stops, self.sharp_corner), (self.corner_rounding, round_row)):
            form.tags[box] = form.tags.pop(field)
        form.section(self.tr("Accuracy"))
        # Move types, one row each (2026-12-17; were one row).
        for label, widget, key in ((None, self.free_curves, "free_curves"), (None, self.arc_moves, "arc_moves"),
                                   (None, self.line_moves, "line_moves"),
                                   (self.tr("Split free curves at"), self.split_curve, "split_curve"),
                                   (self.tr("Tolerance"), self.tolerance, "tolerance"),
                                   (None, self.high_path_accuracy, "high_path_accuracy")):
            form.add(label, widget, key)
        form.section(self.tr("Reach"))
        for widget, key in ((self.skip_unreachable, "skip_unreachable"), (self.turn_up, "turn_up"),
                            (self.turn_drawing, "turn_drawing"), (self.change_config, "change_config")):
            form.add(None, widget, key)
        form.section(self.tr("Other"))  # Special pens and Diagnostics until 2026-12-18 (user).
        form.add(None, self.rotate_along, "rotate_along")
        form.add(None, self.show_search, "show_search")
        self.forms.append(form)
        t.addWidget(self.advanced, 1, 0, 1, 2)
        plot_to_box = self._build_plot_to()
        # Sub-tabs (2026-12-16; were boxes one under the other; three since 2026-12-17, the
        # Settings page's settings moved to where they are used). The window's tab scrolls them
        # (ScrollTabs: up and down only, its minimum width from the widest page).
        # One page (user, 2026-12-18; Layout, Paper and Toolpath sub-tabs 2026-12-16 to 2026-12-18):
        # Workspace, Plot to (Paper sheet, Paper height and pen, and Calibration until 2026-12-31),
        # Toolpath, Limits. The window's tab scrolls it (ScrollTabs: up and down only, its minimum width from the page).
        toolpath_box = QGroupBox(self.tr("Toolpath")); QVBoxLayout(toolpath_box).addWidget(run_box)
        toolpath_box.layout().setContentsMargins(0, 0, 0, 0)
        limits_box, start_box = self._build_limits(), self._build_start_from()
        for box in (file_box, plot_to_box, toolpath_box, start_box, limits_box):
            layout.addWidget(box)
        layout.addStretch()
        self.page_boxes = {"workspace": file_box, "plot_to": plot_to_box, "toolpath": toolpath_box,
                           "start_from": start_box, "limits": limits_box}
        self.continuous.toggled.connect(lambda *_: self._update_buttons())
        for widget in (self.draw_speed, self.travel_speed, self.plot_acceleration):
            widget.valueChanged.connect(lambda *_: self.show_moves() if self.solution is not None else None)
        # Rotate pen along line turns the pen on the spot at sharp corners, so the angle shapes its
        # track; otherwise it only decides the stops. Split free curves at shapes the free curves.
        self.sharp_corner.valueChanged.connect(
            lambda *_: self.invalidate_track() if self.rotate_along.isChecked()
            else self.show_moves() if self.solution is not None else None)
        self.split_curve.valueChanged.connect(
            lambda *_: self.invalidate_track() if self.curve_mode() == "spline" and not self.rotate_along.isChecked()
            else None)
        for box in (self.continuous, self.corner_stops, self.corner_rounding, self.pen_change_blend):
            box.toggled.connect(lambda *_: self.show_moves() if self.solution is not None else None)
            box.toggled.connect(lambda *_: self._update_buttons())
        self.corner_pass.valueChanged.connect(lambda *_: self._show_corner_pass())
        for signal in (self.corner_pass.valueChanged, self.corner_pass_scope.currentIndexChanged):
            signal.connect(lambda *_: self.show_moves() if self.solution is not None else None)
        self.corner_pass_scope.currentIndexChanged.connect(lambda *_: self._update_buttons())
        self.setup_boxes = (file_box, plot_box, self.advanced, plot_to_box, start_box)  # Locked while plotting.
        # A slider left of every number field, the field editable on its right (user, 2026-12-18; the
        # AxisRow Pen Z keeps its own row).
        self.spin_sliders = add_sliders(self, skip=(self.pen_row.spin, self.corner_pass))
        # Round corners with: no slider, the field as wide as its value (user, 2026-12-18).
        self.corner_pass.setFixedWidth(self.corner_pass.sizeHint().width())
        # Labels and fields start at the same place in every box.
        align_columns([form.grid for form in self.forms], label_columns=(SettingsForm.LABEL, SettingsForm.TAG),
                      field_columns=(SettingsForm.FIELD,), kinds=(QLabel, QCheckBox))
        self.pen_row.spin.valueChanged.connect(self._pen_z_changed)
        self.pen_row.step_requested.connect(self.pen_step)

        self.file_edit.returnPressed.connect(self._file_typed)
        self.calibrate_button.clicked.connect(self.calibrate_pen)
        for spin in (*self.place_spins.values(), self.scale):
            spin.valueChanged.connect(self._placement_changed)
        for widget in (self.start_lift, self.travel_lift, self.tolerance):
            widget.valueChanged.connect(lambda *_: self.invalidate_track())
        self.pen_axis.currentIndexChanged.connect(lambda *_: self.invalidate_track())
        self.turn_up.toggled.connect(lambda *_: self.invalidate_track())
        self.turn_drawing.toggled.connect(lambda *_: self.invalidate_track())
        self.rotate_along.toggled.connect(lambda *_: self.invalidate_track())
        self.rotate_along.toggled.connect(self._usable_state)
        self.skip_unreachable.toggled.connect(lambda *_: self.invalidate_track())
        for box in (self.skip_unreachable, self.turn_drawing):
            box.toggled.connect(self._usable_state)
        self.change_config.toggled.connect(lambda *_: self.invalidate_track())
        self.free_curves.toggled.connect(self._line_moves_state)
        self._line_moves_state()
        for box in (self.free_curves, self.arc_moves, self.line_moves):
            box.toggled.connect(lambda *_: self.invalidate_track())
            box.toggled.connect(self._usable_state)
            box.toggled.connect(lambda *_: self._update_buttons())
        self._usable_state()
        self.generate_button.clicked.connect(self.generate_or_cancel)
        self.commands_button.clicked.connect(self.show_commands)
        self.start_button.clicked.connect(self.go_to_start)
        # Simulate and Plot are the Motion box's Simulate / Execute button on this tab.

    def _line_moves_state(self, *_):
        """Lines (L) can be off only with Free curves: something has to draw the straight lines."""
        if not self.free_curves.isChecked():
            self.line_moves.setChecked(True)
        self._usable_state()

    PAUSED_REASON = "Needs a new toolpath: press Stop first"

    def _lock_while_paused(self, tags):
        """A paused plot (user, 2026-12-31): what changes the toolpath is locked, so that Continue is not lost
        by accident; speeds, blending, corners and Return to start can change (plot_run.py _with_new_settings)."""
        free = not self.plot_paused
        for widget in (self.rotate_along, self.skip_unreachable, self.paper_on, *self.paper_spins.values(),
                       self.calibrate_button):
            set_usable(tags, widget, free, self.PAUSED_REASON)
        if free:
            return  # The others are as _usable_state and refresh_buttons left them.
        for widget in (self.free_curves, self.arc_moves, self.line_moves, self.tolerance, self.split_curve, self.turn_up,
                       self.turn_drawing, self.change_config, self.travel_lift, self.start_lift):
            set_usable(tags, widget, False, self.PAUSED_REASON)
        if self.rotate_along.isChecked():
            set_usable(tags, self.sharp_corner, False, self.PAUSED_REASON)

    def _usable_state(self, *_):
        """Settings that do nothing with the others as they are are greyed out, their tag saying
        why (2026-12-17; one place for every such rule)."""
        if not hasattr(self, "forms"):
            return
        tags = {widget: entry for form in self.forms for widget, entry in form.tags.items()}
        along, free = self.rotate_along.isChecked(), self.free_curves.isChecked()
        blending = self.continuous.isChecked()
        rounding = blending and self.corner_rounding.isChecked()
        sharp_rounding = rounding and not self.corner_pass_scope.currentData()
        not_along = "Rotate pen along line is on"
        set_usable(tags, self.free_curves, not along, not_along)
        set_usable(tags, self.arc_moves, not along, not_along)
        set_usable(tags, self.line_moves, free and not along, not_along if along else "Needs Free curves")
        # Tolerance: where curves are fitted with lines and arcs. Rotate pen along line draws with
        # lines within it, also with Free curves on; so are the parts drawn while the pen turns
        # (Turn pen while drawing with Skip unreachable lines; build_track). Free curves otherwise
        # take the drawing's own lines and arcs exactly.
        turning = self.turn_drawing.isChecked() and self.skip_unreachable.isChecked()
        set_usable(tags, self.tolerance, along or not free or turning, "Free curves are on")
        for box in (self.turn_up, self.turn_drawing, self.change_config):
            set_usable(tags, box, not along, not_along)
        set_usable(tags, self.corner_rounding, blending, "Needs Blend moves")
        set_usable(tags, self.pen_change_blend, blending, "Needs Blend moves")
        set_usable(tags, self.corner_stops, blending and not rounding,
                   "Needs Blend moves" if not blending else "Round corners is on")
        set_usable(tags, self.corner_pass_box, rounding, "Needs Round corners")
        self.corner_pass.setEnabled(rounding)
        set_usable(tags, self.corner_pass_scope, rounding, "Needs Round corners")
        # Used by free curves (where they end), Rotate pen along line (where the pen turns on the
        # spot) and, with corner stops or rounding at sharp corners, by blending.
        set_usable(tags, self.split_curve, free and not along, not_along if along else "Needs Free curves")
        set_usable(tags, self.sharp_corner, along or (blending and (
            sharp_rounding or not rounding and self.corner_stops.isChecked())), "Not used now")
        for widget in (self.travel_lift, self.start_lift):
            set_usable(tags, widget, not self.plotting)
        self._lock_while_paused(tags)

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
        return place_paths(self.drawing.paths, self.frame_center(placement), placement)

    def turning(self):
        """(Turn pen while up, Turn pen while drawing) as used: neither with Rotate pen along line."""
        along = self.rotate_along.isChecked()
        return self.turn_up.isChecked() and not along, self.turn_drawing.isChecked() and not along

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

    def robot_moves(self, solution, from_joints=None):
        """The plot's moves. With `from_joints` (where the arm or the Simulate target is), the
        wrist is set to the equivalent configuration that starts nearest the arm: J6 turned by
        whole turns and the wrist flipped where that is nearer and every pose stays within the
        limits (nearest_wrist). `self._wrist_flipped` says whether it was flipped."""
        # Moves still split at sharp corners (build_track); without corner stops they all blend.
        # Corner rounding sends @n at sharp corners (or every join) instead.
        n, every_join = self.corner_pass_value()
        sharp = not every_join if n is not None else self.corner_stops.isChecked()  # Rounding replaces stops.
        corner = self.sharp_corner.value() if sharp else 180.0
        blending = self.continuous.isChecked()
        pen_pass = PEN_CHANGE_PASS_N if blending and self.pen_change_blend.isChecked() else None
        moves = robot_moves(self.track, solution, continuous=blending, max_corner_deg=corner,
                            corner_pass=n, pass_all=every_join, pen_pass=pen_pass)
        if from_joints is not None and moves:  # Only a run's plan sets _wrist_flipped (run_plan).
            self._wrist_flipped = False
            flip, j4_offset, j6_offset = nearest_wrist(moves, from_joints, config.JOINT_LIMITS,
                                                       allow_flip=getattr(self, "_allow_flip", True))
            self._wrist_offsets = (flip, j4_offset, j6_offset)
            if flip or j6_offset:
                LOG.info("Plot wrist set near the arm (J4 %.1f°, J5 %.1f°, J6 %.1f°): %sJ4 %+g°, J6 %+g°",
                         *from_joints[3:6], "flipped, " if flip else "", j4_offset, j6_offset)
                shift_wrist(moves, flip, j4_offset, j6_offset)
                self._wrist_flipped = flip
        return moves

    # ----- Drawing and placement -----
    def placement(self):
        """The fields' placement on the surface plotted on (its height and tilt)."""
        frame = self.frame()
        return Placement(x=self.place_spins["x"].value(), y=self.place_spins["y"].value(), z=frame.z, rx=frame.rx,
                         ry=frame.ry, rz=self.place_spins["rz"].value(), scale=self.scale.value() / 100.0)

    def set_placement(self, placement):
        """The fields, and the surface at the placement's height and tilt."""
        blockers = [QSignalBlocker(spin) for spin in (*self.place_spins.values(), self.scale)]
        for key, spin in self.place_spins.items():
            spin.setValue(getattr(placement, key))
        self.scale.setValue(placement.scale * 100.0)
        del blockers
        self.plot_at_height(placement.z, placement.rx, placement.ry)
        self._placement_changed()

    def load_file(self, path=None, quiet=False):
        """Make the workspace this one drawing, placed where X, Y, Rotation and Scale say (as one
        drawing was loaded before the workspace; scripts use it). The buttons add objects instead."""
        if not quiet:
            self._startup_restored = True  # A drawing loaded now replaces the saved one that is still to be restored.
        if path is None:
            path, _ = QFileDialog.getOpenFileName(self, "Load drawing", "",
                                                  "Drawings (*.svg *.dxf);;SVG (*.svg);;DXF (*.dxf)")
            if not path:
                return
        try:
            data = Path(path).read_bytes()
        except OSError as exc:
            self.window.message(f"Drawing load failed: {exc}")
            return
        if self._set_drawing(Path(path).name, data, quiet, file_path=str(path)):
            if len(data) > MAX_STORED_BYTES:
                self.window.message(f"Drawing is larger than {MAX_STORED_BYTES // 1_000_000} MB; "
                                    "only its file path is saved in settings")

    def load_drawing_data(self, name, data):
        """Make the workspace one drawing made in the app (no file); saved in settings."""
        self._startup_restored = True
        return self._set_drawing(name, data)

    def _file_typed(self):
        """Enter in the file field: load that path (a changed one) in the selected object's place, or
        as a new object with none selected; or show the current file again."""
        text = self.file_edit.text().strip().strip('"')
        if text and text != self.file_path:
            if not Path(text).is_file():
                self.window.message(f"Drawing file not found: {text}")
            elif self.selected is None:
                self.add_file(text)
            else:
                try:
                    data = Path(text).read_bytes()
                except OSError as exc:
                    self.window.message(f"Drawing load failed: {exc}")
                else:
                    obj = self.selected
                    if self.update_object_data(obj, Path(text).name, data):
                        obj.kind, obj.file_path = "drawing", text
                        self._loaded_message(obj)
        self._show_file()

    def _show_file(self):
        """The file field shows the selected object's path (only its name without a file)."""
        name = self.selected.name if self.selected is not None else ""
        shown = self.file_path if self.file_path and Path(self.file_path).name == name else name
        self.file_edit.setText(shown)
        self.file_edit.setCursorPosition(len(shown))  # The file name end stays in view.
        self.file_edit.setToolTip(shown or self.tr("The selected object's file. Type or paste a path and press "
                                                   "Enter to load it in its place."))

    def _restore_drawing(self):
        """Load the workspace saved in settings; older settings have one drawing (or only its path)."""
        workspace = getattr(config, "PLOTTER_WORKSPACE", None)
        if isinstance(workspace, dict) and self.restore_workspace(workspace):
            return
        saved = getattr(config, "PLOTTER_FILE", "") or ""
        file_path = str(folder_from_setting(saved)) if saved else ""  # Relative: to the repository.
        stored = getattr(config, "PLOTTER_DRAWING", None)
        if isinstance(stored, dict) and stored.get("name") and isinstance(stored.get("text"), str):
            try:
                data = stored["text"].encode(stored.get("encoding", "utf-8"))
            except (LookupError, UnicodeError) as exc:
                self.window.message(f"Saved drawing could not be restored: {exc}")
            else:
                same = file_path and Path(file_path).name == stored["name"]
                self._set_drawing(stored["name"], data, quiet=True, file_path=file_path if same else "")
                return
        if file_path and Path(file_path).is_file():
            self.load_file(file_path, quiet=True)

    def _set_drawing(self, name, data, quiet=False, file_path=""):
        """The workspace becomes this one drawing, at the placement in the fields."""
        drawing = self._parse(name, data)
        if drawing is None:
            return False
        obj = WorkObject(name, data, drawing, file_path=file_path, x=self.place_spins["x"].value(),
                         y=self.place_spins["y"].value(), rotation=self.place_spins["rz"].value(),
                         scale=self.scale.value() / 100.0)
        skipped = ", ".join(f"{count} {kind}" for kind, count in drawing.skipped.items())
        if not quiet or skipped:
            self.window.message(f"Drawing {drawing.name} loaded: {len(drawing.strokes)} lines, "
                                f"{drawing.length_mm:.0f} mm of line"
                                + (f"; skipped {skipped}" if skipped else ""))
        self._set_objects([obj], obj)
        return True

    def _placement_changed(self, *_):
        """A placement field changed: X, Y, Rotation and Scale go to the selected object."""
        if self._showing_object:
            return
        obj = self.selected
        if obj is not None:
            obj.x, obj.y = self.place_spins["x"].value(), self.place_spins["y"].value()
            obj.rotation, obj.scale = self.place_spins["rz"].value(), self.scale.value() / 100.0
        self._workspace_changed()

    def _tool_pose(self):
        window = self.window
        joints = window.snapshot.joints if window._sends_moves() and window.snapshot else \
            [s.value() for s in window.joint_spins]
        names = (f"joint{i}" for i in range(1, 7))
        return self.view.model.tcp_pose(dict(zip(names, joints)), self.view.tool_offset)

    def above_surface(self, xyz_mm):
        """How far a point (mm) is in front of the surface plotted on, along its normal."""
        frame = self.frame()
        return float(frame.normal() @ (np.asarray(xyz_mm, float) - [frame.x, frame.y, frame.z]))

    def pen_target_z(self):
        """Pen Z of the target: the pen tip's height above the surface (mm)."""
        return self.above_surface(self.view.model.tcp_pose(self.view.target, self.view.tool_offset)[:3, 3] * 1000.0)

    def sync_pen_row(self):
        """Show the target's height above the surface in the Pen Z row (after any target change)."""
        self._syncing_pen = True
        try:
            self.pen_row.spin.setValue(self.pen_target_z())
        finally:
            self._syncing_pen = False

    def _build_plot_to(self):
        """Plot to (user, 2026-12-31; Paper sheet, Paper height and pen, and Calibration before): the
        surface (Surface tab), the paper sheet shown on it (a visual aid only), and the pen: Pen Z with
        its jog steps, and Calibrate."""
        box = QGroupBox(self.tr("Plot to")); grid = QGridLayout(box)
        box.setToolTip(self.tr("In the 3D view: Shift + drag on the paper, outside the drawing, moves the paper; "
                               "Shift + right-drag rotates it."))
        saved = getattr(config, "PLOTTER_PAPER", None) or {}
        self.paper_size = QComboBox()
        for name, size in PAPER_SIZES:
            self.paper_size.addItem(self.tr(name) if size is None else
                                    f"{name} ({size[0]:g} × {size[1]:g} mm)", name)
        self.paper_size.setCurrentIndex(max(0, self.paper_size.findData(saved.get("size", "None"))))
        self.paper_spins = {
            "x": self._spin(-900, 900, float(saved.get("x", self.place_spins["x"].value())), " mm", name="Paper X"),
            "y": self._spin(-900, 900, float(saved.get("y", self.place_spins["y"].value())), " mm", name="Paper Y"),
            "rz": self._spin(-180, 180, float(saved.get("rz", 0.0)), " °", step=90, name="Paper rotation")}
        self.paper_spins["rz"].setWrapping(True)
        self.paper_on = QComboBox()
        self.paper_on.setAccessibleName("Surface to plot on")
        tab = self.window.surface_tab
        self._saved_surface = getattr(config, "PLOTTER_SURFACE", None)
        self._saved_surface = tab.renamed.get(self._saved_surface, self._saved_surface) or GROUND_NAME
        self._fill_paper_on()
        self.paper_on.currentIndexChanged.connect(self._paper_on_changed)
        self.surface_info = QLabel()
        self.surface_info.setWordWrap(True)
        self.surface_info.setVisible(False)
        form = SettingsForm(grid, tags=False)
        form.add(self.tr("Surface"), self.paper_on, "paper_on")
        grid.addWidget(self.surface_info, form.row, 0, 1, 3)
        form.row += 1
        self.paper_label = QLabel(self.tr("Paper"))  # Marked while the paper is selected in the 3D view.
        for label, widget, key in ((self.paper_label, self.paper_size, "paper"),
                                   (self.tr("Paper X"), self.paper_spins["x"], "paper_x"),
                                   (self.tr("Paper Y"), self.paper_spins["y"], "paper_y"),
                                   (self.tr("Paper rotation"), self.paper_spins["rz"], "paper_rotation")):
            form.add(label, widget, key)
        # Pen Z on one line: the height, the jog steps, Calibrate.
        pen = self.pen_row
        for widget in (pen.slider, pen.reset, pen.actual):
            widget.hide()
        row = pen.layout()
        row.insertStretch(row.indexOf(pen.spin), 1)
        row.addWidget(self.calibrate_button)
        form.add(self._take_name(pen), pen, "pen_z")
        self.calibrate_button.setToolTip(help_html("calibrate"))
        self.pen_axis.setParent(self); self.pen_axis.hide()  # Kept: the toolpath uses its value.
        self.forms.append(form)
        self.paper_size.currentIndexChanged.connect(lambda *_: self._show_paper())
        for spin in self.paper_spins.values():
            spin.valueChanged.connect(lambda *_: self._show_paper())
        for spin in (self.paper_spins["x"], self.paper_spins["y"]):  # A tilted workspace turns about the paper.
            spin.valueChanged.connect(lambda *_: self._paper_moved())
        # Settings before 2026-12-31: a paper height and tilt of its own instead of a surface.
        old = getattr(config, "PLOTTER_PLACEMENT", {}) or {}
        if not getattr(config, "PLOTTER_SURFACE", None):
            self.plot_at_height(*(float(old.get(key, 0.0)) for key in ("z", "rx", "ry")))
        self._show_paper()
        return box

    def _build_limits(self):
        """Limits (user, 2026-12-18), at the bottom of the page: the pen's heights over the paper and
        limits on the fields."""
        box = QGroupBox(self.tr("Limits")); grid = QGridLayout(box)
        form = SettingsForm(grid, tags=False)
        form.add(self.tr("Pen-up height"), self.travel_lift, "pen_up_height")
        form.add(self.tr("Safe height"), self.start_lift, "safe_height")
        form.add(None, self.speed_limit, "speed_limit")
        self.forms.append(form)
        return box

    def _build_start_from(self):
        """Start from (user, 2026-12-31): the robot move the plot starts from, 0 for the whole plot."""
        box = QGroupBox(self.tr("Start from")); grid = QGridLayout(box)
        self._start_moves, self._drawn_from = None, 0
        self.start_move = QSpinBox()
        self.start_move.setRange(0, 0)
        self.start_move.setAccessibleName("Start from move")
        self.start_move.setKeyboardTracking(False)
        self.start_move.setEnabled(False)
        self.start_info = QLabel(self.tr("Generate a toolpath first.")); self.start_info.setWordWrap(True)
        form = SettingsForm(grid, tags=False)
        form.add(self.tr("Start from move"), self.start_move, "start_move")
        grid.addWidget(self.start_info, form.row, 0, 1, 3)
        form.row += 1
        self.start_move.valueChanged.connect(self.show_start_move)
        self.forms.append(form)
        return box

    def _speed_limit_changed(self):
        """New top of the speed fields: values above it come down to it."""
        self._set_units()
        for holder in getattr(self, "spin_sliders", ()):
            if holder.spin in (self.draw_speed, self.travel_speed, self.plot_acceleration):
                holder.refresh()
        if self.solution is not None:
            self.show_moves()

    @staticmethod
    def _take_name(row):
        """An AxisRow's name label, taken out of the row for a form's label column."""
        label = row.name_label
        row.layout().removeWidget(label)
        label.setMinimumWidth(0); label.setMaximumWidth(16777215)
        row.layout().setContentsMargins(0, 1, 0, 1)
        return label

    def paper_placement(self):
        """Where the paper sheet lies: its centre and rotation on the surface (scale 1)."""
        drawing = self.frame()
        return Placement(x=self.paper_spins["x"].value(), y=self.paper_spins["y"].value(), z=drawing.z,
                         rx=drawing.rx, ry=drawing.ry, rz=self.paper_spins["rz"].value())

    def paper_outline(self):
        """The paper sheet's closed rectangle (5, 3) in mm, or None with no paper size."""
        size = dict(PAPER_SIZES).get(self.paper_size.currentData())
        return None if size is None else outline(size, self.paper_placement())

    @staticmethod
    def _inside(point, size, placement):
        """`point` (mm) on the plane of `placement` lies within the rectangle `size` (mm, scaled)."""
        local = placement.rotation().T @ (np.asarray(point, float) - [placement.x, placement.y, placement.z])
        half = np.asarray(size, float) * placement.scale / 2.0
        return bool(abs(local[0]) <= half[0] and abs(local[1]) <= half[1])

    def _paper_moved(self):
        """The paper sheet moved: a tilted workspace turns about its centre, so it moves too."""
        frame = self.frame()
        if self.drawing is not None and (abs(frame.rx) > 1e-9 or abs(frame.ry) > 1e-9):
            self._workspace_changed()
        self._plot_frame = frame

    def on_paper(self, ev):
        """Whether the mouse is on the paper sheet as shown in the view."""
        size = dict(PAPER_SIZES).get(self.paper_size.currentData())
        if size is None or not self.view.style("paper")["visible"]:
            return False
        paper = self.paper_placement()
        hit = self._plane_hit(ev, paper)
        return hit is not None and self._inside(hit, size, paper)

    def remove_paper(self):
        """Del with the paper selected: no paper; Ctrl+Z in the 3D view brings it back."""
        size = self.paper_size.currentData()

        def bring_back():
            if self.paper_size.currentData() != "None":
                return False
            self.paper_size.setCurrentIndex(self.paper_size.findData(size))
            self.window.message(f"Paper sheet {size} is back")
            return True
        self.paper_size.setCurrentIndex(self.paper_size.findData("None"))
        self.window.deleted(bring_back)
        self.window.message(f"Paper sheet {size} deleted; Ctrl+Z in the 3D view brings it back")

    def mark_paper(self, on):
        """Show in this tab that the paper is selected in the 3D view."""
        self.paper_label.setStyleSheet("color: #ffb000; font-weight: 600;" if on else "")

    # ----- The surface plotted on (Surface tab, user 2026-12-30; always one since 2026-12-31) -----
    def _fill_paper_on(self):
        """The surfaces with a plane, and the one chosen also when it has none: never another instead."""
        tab = self.window.surface_tab
        wanted = self.paper_on.currentData() if self.paper_on.count() else self._saved_surface
        entries = [(s.name, s.name) for s in tab.surfaces if s.name == wanted or tab.plane(s)[0] is not None]
        if wanted not in [name for name, _ in entries]:
            entries.append((wanted, self.tr("{0} (missing)").format(wanted)))
        if entries == [(self.paper_on.itemData(i), self.paper_on.itemText(i)) for i in range(self.paper_on.count())]:
            return
        with QSignalBlocker(self.paper_on):
            self.paper_on.clear()
            for name, text in entries:
                self.paper_on.addItem(text, name)
            self.paper_on.setCurrentIndex(self.paper_on.findData(wanted))

    def on_surface(self):
        """The name of the surface the Plotter draws on."""
        return self.paper_on.currentData()

    def plot_on(self, name):
        """Plot on the surface `name` (Surface tab)."""
        self._fill_paper_on()
        index = self.paper_on.findData(name)
        if index < 0:
            raise ValueError(f"no surface {name} to plot on")
        self.paper_on.setCurrentIndex(index)

    def plot_at_height(self, z, rx=0.0, ry=0.0):
        """Plot on the level (or tilted) plane at height `z` (mm) under the paper's centre: the Ground
        or another surface that lies there, else a new surface "Paper"."""
        tab, x, y = self.window.surface_tab, self.paper_spins["x"].value(), self.paper_spins["y"].value()
        for surface in tab.surfaces:
            plane = tab.plane(surface)[0]
            if plane is not None and plane.tilt_deg <= MAX_TILT_DEG:
                frame = plane.frame(x, y)
                if max(abs(frame.z - z), abs(frame.rx - rx), abs(frame.ry - ry)) < 0.005:
                    return self.plot_on(surface.name)
        surface = surface_at(next_name({s.name for s in tab.surfaces}, "Paper ") if tab.surface("Paper") else "Paper",
                             z, rx, ry, x, y)
        tab.add(surface)
        self.window.message(f"Surface {surface.name} added at height {z:g} mm (Surface tab)")
        self.plot_on(surface.name)

    def surface_plane(self):
        """(Plane, None) of the surface drawn on, or (None, why not)."""
        name, tab = self.on_surface(), self.window.surface_tab
        surface = tab.surface(name)
        if surface is None:
            return None, self.tr("surface {0} is missing").format(name)
        plane, why = tab.plane(surface)
        if plane is None:
            return None, self.tr("{0}: {1}").format(name, why)
        if plane.tilt_deg > MAX_TILT_DEG:
            return None, self.tr("{0} is tilted {1:.0f}°; at most {2:.0f}°").format(name, plane.tilt_deg, MAX_TILT_DEG)
        return plane, None

    def surfaces_changed(self):
        """The Surface tab changed: the names in Surface, and the plane if it moved."""
        self._fill_paper_on()
        self._show_paper_on()
        if self.frame() != getattr(self, "_plot_frame", None):
            self._plane_changed()
        self.window.tool_tab.show_reach_layer()  # Its own reach line may be new.

    def _paper_on_changed(self, *_):
        self._show_paper_on()
        self._plane_changed()
        if hasattr(self.window, "plotter"):
            self.window.tool_tab.show_reach_layer()

    def _plane_changed(self):
        self._plot_frame = self.frame()
        if not hasattr(self, "setup_boxes"):
            return  # Still being built.
        self._workspace_changed()
        self._show_paper()
        self.sync_pen_row()

    def _show_paper_on(self):
        """The line under Surface: what stops plotting on it, or its height and tilt; nothing for the Ground."""
        name = self.on_surface()
        plane, why = self.surface_plane()
        text = ""
        if plane is None:
            text = self.tr("⚠ Can't plot on it: {0}.").format(why)
        elif name != GROUND_NAME:
            frame = self.frame()
            text = self.tr("Height {0:.1f} mm at the paper's centre, tilt X {1:.1f}° Y {2:.1f}°, flatness "
                           "{3:.2f} mm.").format(frame.z, frame.rx, frame.ry, plane.flatness_mm)
        self.surface_info.setText(text)
        self.surface_info.setVisible(bool(text))

    def _show_paper(self):
        self.view.set_plotter_layer("paper", self.paper_outline())
        if hasattr(self.window, "_undo_deleted"):
            self.window._check_picked()

    def link_high_path_accuracy(self, box):
        """Make this tab's High path accuracy the same setting as the window's `box` (Settings
        tab): either box switches both; the window keeps its state, saving and when it may change."""
        mirror = self.high_path_accuracy
        mirror.setChecked(box.isChecked())
        mirror.setToolTip(box.toolTip())
        mirror.setEnabled(box.isEnabled())
        mirror.toggled.connect(box.setChecked)
        box.toggled.connect(mirror.setChecked)

    def _pen_z_changed(self, value):
        """Pen Z edited: the target's pen tip goes to that height above the surface, the pen
        perpendicular to it. Nothing moves until Execute."""
        if self._syncing_pen:
            return
        normal = self.frame().normal()
        self.window.shift_target(normal * (value - self.pen_target_z()), (self.window.tool_axis(), tuple(-normal)))
        self.sync_pen_row()

    def off_perpendicular_deg(self):
        """The angle between the pen and the surface's normal (Execute: the robot's; Simulate: the target's)."""
        pointing = self._tool_pose()[:3, self.window.tool_axis()]
        return math.degrees(math.acos(max(-1.0, min(1.0, float(pointing @ -self.frame().normal())))))

    def pen_step(self, step):
        """A Pen Z jog step: the pen tip moves along the surface's normal, the pen perpendicular to it,
        not checked against the ground or the surfaces, so the pen can reach the paper for Calibrate.
        Simulate turns the target perpendicular first; Execute refuses when the robot's tool is not, as
        the turn would swing it near the paper."""
        window = self.window
        plane, why = self.surface_plane()
        if plane is None:
            window.message(f"Pen Z: {why}", logging.WARNING)
            return
        if window._sends_moves():
            if not window._robot_can_take("Pen Z"):
                return
            if self._refuse_tilted("Pen Z"):
                return
        normal = self.frame().normal()
        window.jog_pen_tip(normal * step, f"Pen Z {step:+g} mm", (window.tool_axis(), tuple(-normal)), ignore_ground=True)

    def _refuse_tilted(self, what):
        """True, after saying so, when the pen is not perpendicular to the surface."""
        error = self.off_perpendicular_deg()
        if error <= PERPENDICULAR_DEG:
            return False
        self.window.message(f"{what}: the pen is {error:.1f}° off perpendicular to {self.on_surface()}. On Angles & "
                            f"target choose Surface {self.on_surface()} and Orientation Perpendicular"
                            + (", then Execute" if self.window._sends_moves() else ""), logging.WARNING)
        return True

    def apply_tool_orientation(self):
        """The tool's Orientation (Tool tab, tool.json) is the pen axis, and locks it; Free
        leaves the pen axis as it is, to be chosen here."""
        axis = self.window.tool_tab.tool.down_axis
        self.pen_axis.setEnabled(axis is None)
        if axis is not None:
            self.pen_axis.setCurrentIndex(self.pen_axis.findData(axis))

    def calibrate_pen(self):
        """The pen touches the paper: set the tool offset along the pen axis so that the pen tip
        is on the surface, and the pen axis to the tool axis that points into it. The tool's part marked Moved by Calibrate (Tool tab) moves with the TCP."""
        blocked = self.window.tool_tab.calibrate_blocked()
        if blocked:
            self.window.message("Calibrate: " + blocked, logging.WARNING)
            return
        # As the other move buttons (coloured by mode): Execute reads the robot, Simulate the target.
        if self.window._sends_moves() and not self.window.snapshot:
            self.window.message("Calibrate: no position from the robot yet (Execute)", logging.WARNING)
            return
        plane, why = self.surface_plane()
        if plane is None:
            self.window.message(f"Calibrate: {why}", logging.WARNING)
            return
        source = "robot's" if self.window._sends_moves() else "target"
        pose = self._tool_pose()
        placement = self.frame()
        normal = placement.normal()
        # The pen is on the paper now, so the tool axis pointing into the paper is the pen
        # axis. A wrong pen axis turns the tool during the track and drives it into the paper.
        into_paper = pose[:3, :3].T @ -normal
        axis = int(np.argmax(into_paper))
        if into_paper[axis] < math.cos(math.radians(PEN_AXIS_MATCH_DEG)):
            self.window.message("Calibrate: no tool axis points into the paper; check the pen and the pen axis",
                                logging.WARNING)
            return
        locked = self.window.tool_tab.tool.down_axis
        if locked is not None and axis != locked:
            self.window.message(f"Calibrate: tool {'XYZ'[axis]} points into the paper, but the tool's orientation is "
                                f"Tool {'XYZ'[locked]} down (Tool tab)", logging.WARNING)
            return
        off = math.degrees(math.acos(min(1.0, float(into_paper[axis]))))
        if off > PERPENDICULAR_DEG:
            self.window.message(f"Calibrate: the pen is {off:.1f}° off perpendicular to {self.on_surface()}. On Angles & "
                                f"target choose Surface {self.on_surface()} and Orientation Perpendicular"
                                + (", then Execute" if self.window._sends_moves() else ""), logging.WARNING)
            return
        paper = np.array([placement.x, placement.y, placement.z]) / 1000.0
        above = float(normal @ (pose[:3, 3] - paper))  # Pen tip above the paper (m).
        spin = self.window.tool_offset[axis]
        old = spin.value()
        spin.setValue(old + above / into_paper[axis] * 1000.0)  # Along the pen axis, into the paper.
        text = (f"Pen calibrated from the {source} pen tip: tool {'XYZ'[axis]} {old:.1f} → {spin.value():.1f} mm "
                f"(pen tip was {above * 1000:+.1f} mm from {self.on_surface()})")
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

    def _grab_paper(self, ev):
        """Shift + press on the paper sheet outside the drawing grabs the paper (the drawing
        keeps the rest: on itself, and off both, as before the paper)."""
        size = dict(PAPER_SIZES).get(self.paper_size.currentData())
        if size is None:
            return False
        paper = self.paper_placement()
        hit = self._plane_hit(ev, paper)
        if hit is None or not self._inside(hit, size, paper):
            return False
        if object_at(self.objects, self.to_workspace(hit)) is not None:
            return False
        return True

    def _drag_paper(self, kind, ev):
        if kind == "press":
            paper = self.paper_placement()
            self._drag = {"mode": "move" if ev.button() == Qt.LeftButton else "rotate", "paper": True,
                          "start": paper, "hit": self._plane_hit(ev, paper)}
            return True
        start = self._drag["start"]
        hit = self._plane_hit(ev, start)
        if hit is None:
            return True
        if self._drag["mode"] == "move":
            delta = hit - self._drag["hit"]
            self.paper_spins["x"].setValue(start.x + delta[0]); self.paper_spins["y"].setValue(start.y + delta[1])
        else:
            center = np.array([start.x, start.y, start.z])
            normal = start.normal()
            a, b = self._drag["hit"] - center, hit - center
            angle = math.degrees(math.atan2(float(normal @ np.cross(a, b)), float(a @ b)))
            self.paper_spins["rz"].setValue((start.rz + angle + 180.0) % 360.0 - 180.0)
        return True

    def handle_view_mouse(self, kind, ev):
        """Shift + mouse in the 3D view; returns True when the event was used."""
        if self.sim is not None or self.plot_paused:
            return False
        if kind == "press" and ev.button() in (Qt.LeftButton, Qt.RightButton) and self._grab_paper(ev):
            return self._drag_paper(kind, ev)
        if kind == "move" and self._drag is not None and self._drag.get("paper"):
            return self._drag_paper(kind, ev)
        if kind == "release" and self._drag is not None and self._drag.get("paper"):
            self._drag = None
            return True
        if not self.objects or self.plotting:
            return False
        return self._drag_object(kind, ev)

    # ----- Track -----
    def invalidate_track(self, reason=None):
        """Drop the generated track (settings changed); cancels a running solve and plot."""
        self.stop_simulation()
        if self.plotting:
            self.window.stop()
        if self.worker is not None:
            self.worker.requestInterruption()
        had_track = self.track is not None
        self.interrupted = self.continuing = None  # Another toolpath: nothing to continue.
        self.track = self.solution = None
        self._skipped_strokes = []
        self.view.clear_plotter_layers("track_up", "track_down", "track_bad", "sim_trail", "sim_pen",
                                       "track_moves", "pen_down", "pen_up", "stops", "joins", "waypoints", "actual_trail",
                                       "pen_turns", "skipped")
        self._clear_search_view()
        self._search_results = []
        self.search_label.setText("")
        self.timeline = None
        self._drawn_from = 0
        self.set_start_moves(None)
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
            self.worker.user_cancelled = True
            self.track_status.setText("Cancelling track generation…")
            return
        self.generate_track()

    def generate_track(self, saved_only=False):
        """Build the track and solve it, both off the UI thread (self.worker is busy until the
        toolpath is ready). A toolpath saved in settings for the same track and solver inputs
        is used instead of solving again. With `saved_only` (at startup), nothing is solved
        when there is no matching saved toolpath."""
        if saved_only and (self.worker is not None or self.track is not None or self.plotting):
            return  # Never replaces a toolpath or a solve already started.
        if self.drawing is None:
            if not saved_only:
                self.window.message("Load a drawing first")
            return
        if saved_only and not isinstance(getattr(config, "PLOTTER_TOOLPATH", None), dict):
            return  # Nothing saved: skip build_track (about 0.85 s at startup).
        plane, why = self.surface_plane()
        if why:
            if not saved_only:
                self.window.message(f"Generate: can't plot on the surface: {why}", logging.WARNING)
            return
        self.invalidate_track()
        placement = self.frame()
        self._failed = False
        tracks = self._tracks = self._track_builder(placement)
        builder = self.worker = TrackBuilder(tracks, self._saved_plan(), self)
        builder.finished.connect(lambda: self._track_built(builder, placement, saved_only))
        if not saved_only:
            self.track_status.setText("Building the toolpath…")
        builder.start()
        self._update_buttons()

    def _track_built(self, builder, placement, saved_only):
        """Generate, once the tracks are built: restore the saved toolpath or start the solve."""
        if builder is self.worker:
            self.worker = None
        builder.deleteLater()
        if builder.dropped or builder.built is None:
            if builder.error is not None:
                self._generation_failed(builder.error)
            elif getattr(builder, "user_cancelled", False):
                self.track_status.setText("Toolpath generation cancelled.")
            self._update_buttons()
            if self.window.closing:
                self.window.close()
            return
        tracks = self._tracks
        self.track, self._turn_track = builder.built
        if self.track is None:  # No line to draw.
            self._update_buttons()
            return
        self._rebuilt = (builder.plan, builder.rebuilt)
        guard = self.window.self_collision_guard.isChecked()
        # Keys of the whole drawing's tracks: a toolpath with parts left out is saved under them too.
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
            self._update_buttons()
            return
        for name, normal, offset in self.window.checked_planes() if guard else ():
            lowest = float((self.track.points @ np.array(normal)).min()) - 1000.0 * offset
            if lowest >= -1000.0 * GROUND_TOLERANCE_M:
                continue
            # Every pen angle would fail the check of this surface: say so instead of trying them all.
            self.track = None
            text = (f"Toolpath not generated: the pen would go {-lowest:.1f} mm behind {name}. Plot on another surface, "
                    "or untick it on the Settings tab, Self-collision")
            self.track_status.setText(text)
            self.window.message(text, logging.WARNING)
            self._update_buttons()
            return
        self.view.set_plotter_layer("track_up", _runs(self.track.points, self.track.down, False))
        checker = self.window.collision_checker() if guard else None
        if guard and checker is None:
            self.track_status.setText("Self-collision guard unavailable; switch it off to generate.")
            self._update_buttons()
            return
        self.worker = TrackWorker(self.view.model, self.track, self.view.tool_offset,
                                  self.pen_axis.currentData(), -placement.normal(), self,
                                  collision_checker=checker, show_search=self.show_search.isChecked(),
                                  turn_track=self._turn_track,
                                  rebuild=tracks, skip=self.skip_unreachable.isChecked(),
                                  turn_up=self.turning()[0], turn_drawing=self.turning()[1],
                                  along=self.rotate_along.isChecked(),
                                  change_config=self.change_config.isChecked())
        worker = self.worker
        self.worker.planning.connect(lambda: setattr(self, "_work", "Finding the parts within reach:"))
        self.worker.planning.connect(lambda: self.track_status.show_progress("Finding the parts within reach…"))
        self.worker.watched.connect(lambda info: self._show_search_step(worker, info))
        self._work = "Solving"
        self.worker.checking.connect(lambda: setattr(self, "_work", "Checking self-collision on"))
        self.worker.trying.connect(lambda angle: self.track_status.show_progress(
            f"Choosing the pen angle: trying {angle:.0f}° about the pen's axis…"))
        # Progress can still arrive after the toolpath was dropped (settings changed while solving).
        self.worker.progress.connect(lambda percent: self.track is not None and self.track_status.show_progress(
            f"{self._work} {len(self.track.points)} waypoints… {percent}%"))
        self.worker.solved.connect(self._track_solved)
        self.worker.failed.connect(self._generation_failed)
        self.worker.finished.connect(self._worker_finished)
        self.track_status.setText("Choosing the pen angle…")
        LOG.info("Generating plotter track: %d waypoints, %d lines", len(self.track.points), self.track.stroke_count)
        self.worker.start()
        self._update_buttons()

    def _track_builder(self, placement):
        """tracks() -> (track, lines-only track or None) of the placed drawing; (None, None)
        without lines. tracks(plan) -> the track of a plan's parts of it (Skip unreachable lines,
        reach.py), twice. Safe to call from the solve worker: it uses only values read here."""
        strokes = place(self.drawing.strokes, self.frame_center(placement), placement)
        paths = self._placed_paths(placement)
        # Workspace: the objects one after another in list order (Skip unreachable lines plans its own order).
        groups = getattr(self.drawing, "path_groups" if paths else "stroke_groups", None)
        stroke_groups = getattr(self.drawing, "stroke_groups", None)
        normal, start_lift, travel_lift = placement.normal(), self.start_lift.value(), self.travel_lift.value()
        tolerance, corner, mode = self.tolerance.value(), self.sharp_corner.value(), self.curve_mode()
        split = self.split_curve.value()  # Where free curves end (build_track); `corner`: Rotate pen along line.
        arc_moves, line_moves = self.arc_moves.isChecked(), self.line_moves.isChecked()
        along, pen_axis = self.rotate_along.isChecked(), self.pen_axis.currentData()

        source = paths if paths else [[("line", stroke)] for stroke in strokes]  # What a plan cuts.

        def tracks(plan=None):
            if plan is not None:
                cut = [cut_path(source[piece["line"]], piece["from"], piece["to"]) for piece in plan["pieces"]]
                lines = [joined(path) for path in cut]
                if along:
                    track = along_line_track(build_track(lines, normal, start_lift, travel_lift, tolerance=tolerance,
                                                         corner_deg=corner), pen_axis, -normal, corner)
                else:
                    track = build_track(lines, normal, start_lift, travel_lift, tolerance=tolerance, arcs=mode == "arc",
                                        splines=mode == "spline", arc_moves=arc_moves, line_moves=line_moves,
                                        corner_deg=split, paths3d=cut if paths else None, pieces=plan["pieces"],
                                        end_lift_mm=plan["end_lift"])
                return track, track
            if not strokes or (paths is not None and not paths):
                return None, None
            track = build_track(strokes, normal, start_lift, travel_lift, tolerance=tolerance, arcs=mode == "arc",
                                splines=mode == "spline", arc_moves=arc_moves, line_moves=line_moves,
                                corner_deg=split, paths3d=paths, groups=groups)
            turn_track = None
            if along:  # Rotate pen along line: lines only (Move L), the pen angle of every waypoint, turns at corners.
                turn_track = along_line_track(track if mode == "line" else build_track(
                    strokes, normal, start_lift, travel_lift, tolerance=tolerance, corner_deg=corner,
                    groups=stroke_groups),
                    pen_axis, -normal, corner)
            return track, turn_track
        tracks.source, tracks.normal, tracks.lifts = source, normal, (start_lift, travel_lift)
        return tracks

    def _generation_failed(self, text):
        """An error stopped Generate (not the user): say so, also after the worker has ended."""
        self._failed = True
        self.track_status.setStyleSheet("color: #e45b4a;")
        self.track_status.setText(f"Toolpath generation failed: {text}")
        self.track_status.setStyleSheet("")

    def _worker_finished(self):
        worker, self.worker = self.worker, None
        if worker is not None:
            self._clear_search_view()
            worker.deleteLater()
        if self.solution is None and self.track is not None:
            self.track = None
            self.view.clear_plotter_layers("track_up")
            if not self._failed:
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
            self._skipped_strokes = ([] if solution.plan is None or not solution.reachable else
                                     left_out(self._tracks.source, solution.plan))
        if solution.lines_only and getattr(self, "_turn_key", None) is not None:
            # Rotate pen along line: the solution belongs to the lines-only track.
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
        if solution.reachable and solution.along_line:
            summary += (f" The pen follows the line at {solution.pen_angle_deg:.0f}° to it and turns "
                        f"{solution.pen_angle_change_deg or 0:.0f}° in all; lines (Move L) only.")
        elif solution.reachable and solution.plan is not None and solution.pen_angle_change_deg > 0.5:
            turning = sum(map(turns, solution.plan["pieces"]))
            summary += (f" The pen angle changes by {solution.pen_angle_change_deg:.0f}° along the drawing, starting at "
                        f"{solution.pen_angle_deg:.0f}°" + (f"; {turning} line{'s' if turning != 1 else ''} drawn while "
                        "the pen turns (Move L only)." if turning else ", only with the pen up."))
        elif solution.reachable and solution.pen_angle_deg is not None:
            travel = solution.wrist_travel_deg  # None for a toolpath restored from an older save.
            summary += (f" Pen angle {solution.pen_angle_deg:.0f}° about its axis"
                        + (f" (least wrist travel: {travel:.0f}°)." if travel is not None else "."))
        if getattr(solution, "nothing_left", False):
            summary += " No line of the drawing can be plotted."
        elif self._skipped_strokes:
            drawn, total, parts = solution.plan["drawn_mm"], solution.plan["total_mm"], len(self._skipped_strokes)
            summary = (f"{100 * drawn / total:.1f} % of the drawing within reach; {(total - drawn) / 1000:.2f} m in "
                       f"{parts} part{'s' if parts != 1 else ''} left out (red in the 3D view: Skipped lines). " + summary)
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
        if self._turn_track is not None:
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
                             ("solve", "Full solves, least wrist travel first")):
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

    def pen_estimate(self, moves):
        """Estimated pen track (plotter/pen_estimate.py, v2): the drawing moves on the paper with
        their corners and bends as the controller is likely to draw them now (user, 2026-12-18)."""
        track = self.track
        stopped = set(self.timeline.stops) if self.timeline is not None else set()
        pieces = []
        for previous, move in zip(moves, moves[1:]):
            a, b = previous.point_index, move.point_index
            # As the drawn moves (show_moves): with Blend pen down and up, the first drawing move
            # starts at the landing point, which is not marked down.
            if move.drawing and track.down[b] and b > a:
                points = smooth_points(move.path, track.points[a:b + 1])[0]
                pieces.append((move.path, points, False if b in stopped else move.blend))
        draw, _, accel = self.speed_percents()
        return estimate_pen_track(pieces, self.speeds_mm_s()[0], run_acceleration_mm_s2(accel, draw))

    def show_moves(self):
        """Colour the drawing moves by command in the 3D view, mark pen down, pen up and full
        stops, and estimate the plot time with the same timeline the simulation plays."""
        track, solution = self.track, self.solution
        if track is None or solution is None or not solution.reachable:
            self.view.clear_plotter_layers("track_moves", "pen_down", "pen_up", "stops", "joins", "waypoints",
                                           "acceleration", "pen_turns", "pen_estimate")
            self.timeline = None
            self.set_start_moves(None)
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
                                 -self.frame().normal()) if (
                                     solution.lines_only or solution.plan is not None) else []
        self.view.set_plotter_layer("pen_turns", track.points[turns] if len(turns) else None)
        tool_turns = move_turns(lambda q: self.view.model.kinematics.forward(q, None), moves)
        self.timeline = plot_timeline(track, moves, *self.speed_percents(), turns=tool_turns)
        on_paper = [i for i in self.timeline.stops if track.down[i] or (i + 1 < len(track.down) and track.down[i + 1])]
        self.view.set_plotter_layer("stops", track.points[on_paper] if on_paper else None)
        # Moves that flow into the next one on the paper (blended joins, split free curves).
        stopped = set(self.timeline.stops)
        joins = [m.point_index for m, n in zip(moves[1:], moves[2:])
                 if m.point_index not in stopped and m.drawing and n.drawing and track.down[m.point_index]]
        self.view.set_plotter_layer("joins", track.points[joins] if joins else None)
        self.view.set_plotter_layer("pen_estimate", self.pen_estimate(moves) or None)
        self.acceleration = path_acceleration(track, self.timeline, self.display, self.display_index)
        draw, travel, accel = self.speed_percents()
        full = run_acceleration_mm_s2(accel, max(draw, travel))
        self.view.set_plotter_gradient(self.display, self.acceleration, full)
        defining = (f" (+{self.timeline.define_s:.1f} s defining free curves before the start)"
                    if self.timeline.define_s >= 0.05 else "")
        self.estimate_label.setText(
            f"Estimated plot time {self.timeline.total_s:.1f} s{defining} at these Plot settings; "
            f"{len(self.timeline.stops)} full stops, {len(on_paper)} of them with the pen on the paper.")
        self.set_start_moves(moves)

    def start_simulation(self):
        if self.solution is None or not self.solution.reachable:
            self.window.message("Generate a reachable toolpath first")
            return
        if self.window.sequence is not None:
            self.window.message("Simulation unavailable while a point run is active")
            return
        self.show_moves()
        begin = self._start_time_s()
        self._drawn_from = self._start_waypoint()
        self.sim = {"t": begin, "begin": begin, "last": time.monotonic(), "timeline": self.timeline}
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
        if self.track.joint is not None and self.track.joint[index]:
            # A joint move (Lift pen to change arm configuration): the pen swings with the arm.
            offset = np.asarray(self.view.tool_offset, float)
            pen = self.view.model.kinematics.forward(np.radians(joints)[None], offset)[0, :3, 3] * 1000.0
        self.view.set_plotter_layer("sim_pen", pen[None, :])
        self.view.set_plotter_layer("sim_trail", self._drawn_until(at, pen))
        self.track_status.show_progress(f"Simulating… {elapsed:.1f} of {timeline.total_s:.1f} s")
        self.progress.set_progress(self.tr("Simulation"), elapsed / max(timeline.total_s, 1e-9),
                                   (timeline.total_s - elapsed) / max(self.sim_rate, 1e-9))
        if sim["t"] >= timeline.total_s:
            # The target stays at the plot's end, as the arm does, then returns to the start (2026-12-14).
            self.stop_simulation(f"Simulation complete in {timeline.total_s - sim['begin']:.1f} s (estimated plot time).",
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
        draw, travel, _ = self.speed_percents()
        # As on the robot (run_plan): joint legs at the external speed max(Draw, Travel), linear
        # legs at Travel (review 2026-12-14).
        self.window._start_preview([(m.joints, m.path) for m in legs], end, speed=travel,
                                   joint_speed=max(draw, travel), what="the return to start")

    def simulate_new_settings(self):
        """A paused simulation goes on: with the speeds and corners as they are now, from the same place."""
        sim, timeline = self.sim, self.timeline
        if sim is None or timeline is None or timeline is sim["timeline"]:
            return
        place = sim["timeline"].position(sim["t"])
        sim.update(timeline=timeline, t=float(np.interp(place, timeline.index, timeline.times)), begin=self._start_time_s())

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
        for box in (self.page_boxes["workspace"], self.page_boxes["start_from"]):
            box.setEnabled(not plotting and not self.plot_paused)
        self._usable_state()  # The boxes above lock everything while plotting.
        self.generate_button.setEnabled(self.drawing is not None and not plotting and not self.plot_paused)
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
        # The workspace (PLOTTER_WORKSPACE) replaced the one drawing (PLOTTER_FILE, PLOTTER_DRAWING) on
        # 2026-12-29; those are emptied, and still read from older settings.
        return {"PLOTTER_FILE": "", "PLOTTER_DRAWING": None,
                "PLOTTER_WORKSPACE": self.workspace_setting(),
                "PLOTTER_PLACEMENT": {k: round(v, 3) for k, v in self.placement().as_dict().items()},
                "PLOTTER_PAPER": {"size": self.paper_size.currentData(),
                                  **{k: round(spin.value(), 3) for k, spin in self.paper_spins.items()}},
                "PLOTTER_PEN_AXIS": self.pen_axis.currentData(),
                "PLOTTER_SURFACE": self.on_surface(),
                "PLOTTER_START_LIFT_MM": self.start_lift.value(),
                "PLOTTER_TRAVEL_LIFT_MM": self.travel_lift.value(),
                "PLOTTER_DRAW_SPEED_MM_S": round(self.speeds_mm_s()[0], 3),
                "PLOTTER_TRAVEL_SPEED_MM_S": round(self.speeds_mm_s()[1], 3),
                "PLOTTER_ACCELERATION_MM_S2": round(self.speeds_mm_s()[2], 3),
                "PLOTTER_SAME_ACCELERATION": self.acceleration_at_draw_speed(),
                "PLOTTER_SPEED_UNITS": self.speed_units.currentData(),
                "PLOTTER_LIMIT_SPEED": self.speed_limit.isChecked(),
                "PLOTTER_SAME_SPEED": self.travel_at_draw_speed(),
                "PLOTTER_CONTINUOUS": self.continuous.isChecked(),
                "PLOTTER_RETURN_TO_START": self.return_to_start.isChecked(),
                "PLOTTER_SHOW_SEARCH": self.show_search.isChecked(),
                "PLOTTER_SIMPLIFY_MM": self.tolerance.value(),
                "PLOTTER_FREE_CURVES": self.free_curves.isChecked(),
                "PLOTTER_ARC_MOVES": self.arc_moves.isChecked(),
                "PLOTTER_LINE_MOVES": self.line_moves.isChecked(),
                "PLOTTER_STOP_AT_CORNERS": self.corner_stops.isChecked(),
                "PLOTTER_BLEND_PEN_CHANGES": self.pen_change_blend.isChecked(),
                "PLOTTER_CORNER_ROUNDING": self.corner_rounding.isChecked(),
                "PLOTTER_CORNER_PASS_N": self.corner_pass_n_value(),
                "PLOTTER_CORNER_PASS_ALL": bool(self.corner_pass_scope.currentData()),
                "PLOTTER_SHARP_CORNER_DEG": self.sharp_corner.value(),
                "PLOTTER_SPLIT_CURVE_DEG": self.split_curve.value(),
                "PLOTTER_TURN_PEN_UP": self.turn_up.isChecked(),
                "PLOTTER_TURN_PEN_DRAWING": self.turn_drawing.isChecked(),
                "PLOTTER_ROTATE_ALONG_LINE": self.rotate_along.isChecked(),
                "PLOTTER_SKIP_UNREACHABLE": self.skip_unreachable.isChecked(),
                "PLOTTER_CHANGE_CONFIG": self.change_config.isChecked(),
                "PLOTTER_TOOLPATH": self._toolpath_setting()}
