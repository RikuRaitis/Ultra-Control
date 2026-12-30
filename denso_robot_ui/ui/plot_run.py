"""Plotter tab, robot side: plot and go to start on the robot, the run plan and its
estimate, the command list, progress while plotting and the recording of the actual run."""
from __future__ import annotations

import dataclasses
import logging
import time

import numpy as np
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QDialog, QLabel, QMessageBox, QTableWidget, QTableWidgetItem, QVBoxLayout

from .. import config
from ..logging_setup import LOG_DIR
from ..plotter.recording import recording_folder, save_recording
from ..plotter.solve import check_track_collisions
from ..plotter.start_path import NoSafeStart, start_moves
from ..plotter.timing import accel_mm_s2, accel_percent, speed_mm_s, speed_percent
from ..plotter.track import MIN_MOVE_DEG, RobotMove
from ..robot.command_list import controller_commands
from ..robot.denso_client import pass_text

LOG = logging.getLogger("denso_robot_ui.ui.plotter_tab")  # The plotter's log lines keep one name.
PLOT_KINDS = ("Plot", "Move to plot start")
ACCEL_SAME = -1.0  # Plot acceleration's value for Same as draw speed (below Auto, 0).
SPEED_LIMIT_PERCENT = 20.0  # Limits: the speed fields' top with Limit speed and acceleration on (user, 2026-12-18).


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




class PlotRunMixin:
    """Mixed into PlotterTab (plotter_tab.py), which provides the widgets and the toolpath."""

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
        start = self.robot_moves(self.solution, previous)[0]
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
        draw, travel, _ = self.speed_percents()
        window._start_preview([(m.joints, m.path) for m in legs], previous, speed=travel,
                              joint_speed=max(draw, travel), what="the move to the plot start")  # As run_plan.

    def _set_units(self):
        """Show the speed fields in the chosen units, converting their values."""
        units = self.speed_units.currentData()
        draw, travel, accel = self._field_speeds_mm_s()
        same = self.travel_at_draw_speed() if self._travel_same is None else self._travel_same  # Saved, at start.
        accel_same = self.acceleration_at_draw_speed() if self._accel_same is None else self._accel_same
        self._travel_same = self._accel_same = None
        self._units = units
        percent = units == "%"
        top = self.speed_top_percent()
        spins = (self.draw_speed, self.travel_speed, self.plot_acceleration)
        for spin in spins:
            spin.blockSignals(True)
        for spin, value in ((self.draw_speed, draw), (self.travel_speed, travel)):
            if percent:
                spin.setDecimals(1); spin.setRange(1, top); spin.setSingleStep(5); spin.setSuffix(" %")
                spin.setValue(speed_percent(value))
            else:
                spin.setDecimals(0); spin.setRange(speed_mm_s(1), speed_mm_s(top))
                spin.setSingleStep(10); spin.setSuffix(" mm/s"); spin.setValue(value)
        # Travel speed one below its lowest speed: Same as draw speed.
        self.travel_speed.setMinimum(self._travel_floor() - 1)
        if same:
            self.travel_speed.setValue(self.travel_speed.minimum())
        spin = self.plot_acceleration
        if percent:
            spin.setDecimals(0); spin.setRange(ACCEL_SAME, top); spin.setSingleStep(5); spin.setSuffix(" %")
            spin.setValue(accel_percent(accel) if accel else 0)
        else:
            spin.setDecimals(0); spin.setRange(ACCEL_SAME, accel_mm_s2(top)); spin.setSingleStep(250)
            spin.setSuffix(" mm/s²"); spin.setValue(accel)
        if accel_same:
            spin.setValue(ACCEL_SAME)
        for spin in spins:
            spin.blockSignals(False)

    def speed_top_percent(self):
        """The speed fields' top, % of the robot's maximum: SPEED_LIMIT_PERCENT with the limit on."""
        limit = getattr(self, "speed_limit", None)
        return SPEED_LIMIT_PERCENT if limit is not None and limit.isChecked() else 100.0

    def _travel_floor(self):
        """The lowest travel speed in the fields' units; below it is Same as draw speed."""
        return 1.0 if self._units == "%" else float(speed_mm_s(1))

    def travel_at_draw_speed(self):
        """True with Travel speed at Same as draw speed (below its lowest speed)."""
        return self.travel_speed.value() < self._travel_floor()

    def acceleration_at_draw_speed(self):
        """True with Plot acceleration at Same as draw speed: the draw speed's %."""
        return self.plot_acceleration.value() < 0

    def _field_speeds_mm_s(self):
        """(draw, travel, acceleration) as the fields hold them, in mm/s and mm/s² (0 = Auto);
        Same as draw speed resolved."""
        draw, travel, accel = (self.draw_speed.value(), self.travel_speed.value(),
                               self.plot_acceleration.value())
        same, accel_same = self.travel_at_draw_speed(), self.acceleration_at_draw_speed()
        if self._units == "%":
            draw, travel = speed_mm_s(draw), speed_mm_s(travel)
            accel = accel_mm_s2(accel) if accel > 0 else 0
        if accel_same:
            accel = accel_mm_s2(speed_percent(draw))
        return draw, draw if same else travel, accel

    def speeds_mm_s(self):
        """(draw mm/s, travel mm/s, acceleration mm/s², 0 = Auto) as plotted: travel at the draw
        speed with Same as draw speed."""
        return self._field_speeds_mm_s()

    def speed_percents(self):
        """(draw %, travel %, acceleration %) for the controller; acceleration 0 is Auto."""
        draw, travel, accel = self.speeds_mm_s()
        return speed_percent(draw), speed_percent(travel), accel_percent(accel) if accel else 0

    def _start_legs(self, from_joints, start, last_label="start position"):
        """Moves from `from_joints` to the start move `start`: straight up, across at a safe
        height, straight down (plotter/start_path.py), so the pen never sweeps below the
        paper as one joint move can. Raises NoSafeStart."""
        placement = self.frame()  # The paper plane.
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
        planned = self.robot_moves(self.solution, from_joints)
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
            "Move S. Free curves use curve numbers 1–20 in turn, from 1 at each plot. Not known in advance: "
            "moves to where the arm already is are skipped, and a free curve still defined on its number "
            "from the last plot is not defined again.").format(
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

    def _flip_is_clear(self):
        """A flipped wrist (nearest_wrist) gives the same flange poses but turns the J4-J6 links
        the other way: check the flipped toolpath for self-collision as Generate checks the
        plan (once per toolpath and flip). False when it collides or cannot be checked."""
        offsets = getattr(self, "_wrist_offsets", None)
        key = (id(self.solution), offsets)
        if getattr(self, "_flip_checked", None) == key:
            return True
        checker = self.window.collision_checker()
        if checker is None or offsets is None:
            return False
        flip, j4_offset, j6_offset = offsets
        joints = np.array(self.solution.joints, dtype=float)
        joints[:, 3] += j4_offset
        joints[:, 4] = -joints[:, 4] if flip else joints[:, 4]
        joints[:, 5] += j6_offset
        trial = dataclasses.replace(self.solution, joints=joints, ok=self.solution.ok.copy(),
                                    failed=np.zeros_like(self.solution.failed), problems=[])
        track = self._turn_track if self.solution.lines_only and self._turn_track is not None else self.track
        started = time.monotonic()
        check_track_collisions(checker, track, trial)
        clear = not trial.failed.any()
        LOG.info("Flipped wrist checked for self-collision in %.2f s: %s", time.monotonic() - started,
                 "clear" if clear else "; ".join(trial.problems) or "collides")
        if clear:
            self._flip_checked = key
        return clear

    def run_on_robot(self, start_only=False):
        if self.solution is None or not self.solution.reachable:
            self.window.message("Generate a reachable toolpath first")
            return
        try:
            moves, shares, speed = self.run_plan(start_only, self._arm_joints())
            if getattr(self, "_wrist_flipped", False) and self.solution.collision_checked \
                    and not self._flip_is_clear():
                # Keep the planned wrist: the way to the start is longer but the plot is checked.
                self._allow_flip = False
                try:
                    moves, shares, speed = self.run_plan(start_only, self._arm_joints())
                finally:
                    self._allow_flip = True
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
        self._trail_drawn = False

    def draw_actual_trail(self):
        """Draw the pen tip's actual track recorded so far (the window calls this at its display
        rate, not at every feedback sample)."""
        if getattr(self, "_trail_drawn", True) or len(self.actual_trail) < 2:
            return
        self._trail_drawn = True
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
                "result": result, "drawing": self.plot_name(),
                "objects": [{"name": o.name, **o.placement()} for o in self.objects], "started": time.strftime("%Y-%m-%d %H:%M:%S"),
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
                "split_curve_deg": self.split_curve.value(),
                "placement": self.frame().as_dict(),  # The paper plane; each object's own above.
                "pen_angle_deg": getattr(self.solution, "pen_angle_deg", None),
                "moves": [{"label": m.label, "path": m.path, "blend": bool(m.blend), "pass": pass_text(m.blend),
                           "share": None if shares is None else shares[i]} for i, m in enumerate(moves)],
            }
            folder = save_recording(recording_folder(LOG_DIR / "plots", self.plot_name()), samples, started,
                                    tip_of, self.display, down, planned, info)
            LOG.info("Plot feedback saved: %s (%d samples)", folder, len(samples))
        except Exception:
            LOG.exception("Saving the plot feedback failed")

    def _robot_move_sent(self, index):
        """Draw the lines finished so far while the robot runs the track."""
        if self._progress_plan is not None:
            # The progress timer (4 Hz) shows it: a progress repaint over the 3D view per move took
            # about 18 ms on the main thread (2026-12-17).
            self._progress_move = (index, time.monotonic())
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
        self.progress.set_progress(self.tr("Plot"), reached / max(total, 1e-9), total - reached, self._moves_sent())

    def _moves_sent(self):
        """(moves sent to the robot, moves in the run) of the running plot, or None."""
        sequence = self.window.sequence
        if not self.plotting:
            return None
        return (sequence["sent"] + 1 if "sent" in sequence else 0), len(sequence["joints"])

    def _drawn_until(self, at, pen=None):
        """Pen-down polylines of the track as drawn, up to fractional waypoint index `at`."""
        shown = self.display_index <= at + 1e-9
        points, index = self.display[shown], self.display_index[shown]
        if pen is not None:
            points, index = np.vstack([points, pen]), np.append(index, at)
        # A point is drawn when the segment ending at its next waypoint has the pen down.
        down = self.track.down[np.minimum(np.ceil(index - 1e-9).astype(int), len(self.track.down) - 1)]
        return _runs(points, down, True)
