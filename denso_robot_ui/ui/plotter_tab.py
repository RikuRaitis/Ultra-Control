"""Plotter tab: load an SVG/DXF drawing, place it, generate a pen track, simulate it and plot it."""
from __future__ import annotations

import logging
import math
import time
from pathlib import Path

import numpy as np
from PySide6.QtCore import QThread, QTimer, Qt, Signal, QSignalBlocker
from PySide6.QtWidgets import (QCheckBox, QComboBox,QDoubleSpinBox, QFileDialog, QGridLayout, QGroupBox,
                               QHBoxLayout, QLabel, QMessageBox, QPushButton, QVBoxLayout, QWidget)
from scipy.spatial.transform import Rotation

from .. import config
from ..plotter.drawing import DrawingError, parse_drawing
from ..plotter.track import (MAX_BLEND_CORNER_DEG, SIMPLIFY_MM, Placement, build_track, outline, place,
                             robot_moves, solve_track, check_track_collisions)

LOG = logging.getLogger(__name__)
PEN_AXES = (("Tool Z", 2), ("Tool X", 0), ("Tool Y", 1))
PEN_AXIS_MATCH_DEG = 30.0  # Set zero picks the tool axis within this of straight into the paper.
SIM_FRAME_MS = 30
WHEEL_SCALE_STEP = 1.05  # Per wheel notch with Shift.
MAX_STORED_BYTES = 5_000_000  # Larger drawings are not copied into settings.json.
PLOT_KINDS = ("Plot", "Move to plot start")


class TrackWorker(QThread):
    """Solves every track waypoint with inverse kinematics off the UI thread."""
    progress = Signal(int)
    solved = Signal(object)
    failed = Signal(str)

    checking = Signal()  # Solving done; the self-collision check of the track starts.

    def __init__(self, model, track, seed, tool_offset_m, pen_axis, pen_direction, parent=None,
                 collision_checker=None):
        super().__init__(parent)
        self.arguments = (model, track, list(seed), np.array(tool_offset_m), pen_axis,
                          np.array(pen_direction), dict(config.JOINT_LIMITS))
        self.track = track
        self.collision_checker = collision_checker

    def run(self):
        try:
            solution = solve_track(*self.arguments, cancelled=self.isInterruptionRequested,
                                   progress=self.progress.emit)
            if solution is None:
                return
            if solution.reachable and self.collision_checker is not None:
                self.checking.emit()
                if not check_track_collisions(self.collision_checker, self.track, solution,
                                              cancelled=self.isInterruptionRequested,
                                              progress=self.progress.emit):
                    return
            self.solved.emit(solution)
        except Exception as exc:  # Reported to the user; never crash the UI thread.
            LOG.exception("Track generation failed")
            self.failed.emit(str(exc))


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
        self.sim_timer = QTimer(self)
        self.sim_timer.setInterval(SIM_FRAME_MS)
        self.sim_timer.timeout.connect(self._sim_step)
        self._build()
        self.view.view.shift_handler = self.handle_view_mouse
        self._restore_drawing()
        self._update_buttons()

    # ----- UI -----
    def _spin(self, low, high, value, suffix, decimals=1, step=1.0, name=""):
        spin = QDoubleSpinBox()
        spin.setRange(low, high); spin.setDecimals(decimals); spin.setSingleStep(step)
        spin.setSuffix(suffix); spin.setValue(value); spin.setAccessibleName(name)
        return spin

    def _build(self):
        layout = QVBoxLayout(self)
        file_box = QGroupBox("Drawing"); f = QHBoxLayout(file_box)
        self.load_button = QPushButton("Load SVG / DXF…")
        self.file_label = QLabel("No drawing loaded"); self.file_label.setWordWrap(True)
        f.addWidget(self.load_button); f.addWidget(self.file_label, 1)
        layout.addWidget(file_box)

        saved = getattr(config, "PLOTTER_PLACEMENT", {}) or {}
        default = Placement()
        place_box = QGroupBox("Placement (drawing centre, robot coordinates)"); g = QGridLayout(place_box)
        self.place_spins = {}
        for row, keys in enumerate((("x", "y", "z"), ("rx", "ry", "rz"))):
            for column, key in enumerate(keys):
                value = float(saved.get(key, getattr(default, key)))
                if row == 0:
                    spin = self._spin(-900, 900, value, " mm", name=f"Drawing {key.upper()}")
                else:
                    spin = self._spin(-180, 180, value, " °", step=5, name=f"Drawing rotation {key[1].upper()}")
                    spin.setWrapping(True)
                g.addWidget(QLabel(key.upper()), row, column * 2)
                g.addWidget(spin, row, column * 2 + 1)
                self.place_spins[key] = spin
        self.scale = self._spin(1, 2000, float(saved.get("scale", 1.0)) * 100, " %", step=5,
                                name="Drawing scale")
        g.addWidget(QLabel("Scale"), 2, 0); g.addWidget(self.scale, 2, 1)
        self.size_label = QLabel("—")
        g.addWidget(self.size_label, 2, 2, 1, 4)
        self.zero_button = QPushButton("Set Z zero from pen tip")
        self.zero_button.setToolTip("Lower the pen onto the paper (jog or move to a target), then press: "
                                    "the drawing plane Z is set to the current tool-head Z "
                                    "(live robot when connected, otherwise the target), and the pen "
                                    "axis to the tool axis that points into the paper.")
        g.addWidget(self.zero_button, 3, 0, 1, 3)
        hint = QLabel("In the 3D view: Shift + drag moves the drawing, Shift + right-drag rotates it, "
                      "Shift + wheel scales it.")
        hint.setWordWrap(True); hint.setStyleSheet("color:#777")
        g.addWidget(hint, 4, 0, 1, 6)
        layout.addWidget(place_box)

        pen_box = QGroupBox("Pen"); p = QGridLayout(pen_box)
        self.pen_axis = QComboBox()
        for label, value in PEN_AXES:
            self.pen_axis.addItem(label, value)
        self.pen_axis.setCurrentIndex(max(0, self.pen_axis.findData(int(getattr(config, "PLOTTER_PEN_AXIS", 2)))))
        self.pen_axis.setToolTip("Tool axis that points into the paper. The pen tip is the tool head "
                                 "set on the Tool settings tab.")
        self.start_lift = self._spin(0, 200, float(getattr(config, "PLOTTER_START_LIFT_MM", 30.0)), " mm",
                                     name="Start and stop lift")
        self.start_lift.setToolTip("Height above the paper where the track starts and ends.")
        self.travel_lift = self._spin(0, 100, float(getattr(config, "PLOTTER_TRAVEL_LIFT_MM", 5.0)), " mm",
                                      name="Lift between lines")
        self.travel_lift.setToolTip("Pen lift while moving from the end of one line to the start of the next.")
        p.addWidget(QLabel("Pen axis"), 0, 0); p.addWidget(self.pen_axis, 0, 1)
        p.addWidget(QLabel("Lift at start / stop"), 1, 0); p.addWidget(self.start_lift, 1, 1)
        p.addWidget(QLabel("Lift between lines"), 2, 0); p.addWidget(self.travel_lift, 2, 1)
        layout.addWidget(pen_box)

        track_box = QGroupBox("Track"); t = QGridLayout(track_box)
        self.generate_button = QPushButton("Generate track")
        self.generate_button.setToolTip("Order the lines, add pen lifts and solve every waypoint with "
                                        "inverse kinematics from the current pose. Nothing moves.")
        self.simulate_button = QPushButton("Simulate")
        self.simulate_button.setToolTip("Play the track on the target preview in the 3D view. Nothing moves.")
        self.sim_speed = self._spin(1, 1000, float(getattr(config, "PLOTTER_SIM_SPEED_MM_S", 100.0)), " mm/s",
                                    decimals=0, step=10, name="Simulation speed")
        self.tolerance = self._spin(0, 2, float(getattr(config, "PLOTTER_SIMPLIFY_MM", SIMPLIFY_MM)), " mm",
                                    decimals=2, step=0.05, name="Line tolerance")
        self.tolerance.setToolTip("Lines may deviate this much from the drawing. Larger values give fewer, "
                                  "longer robot moves and a faster, steadier pen; 0 keeps every point.")
        t.addWidget(self.generate_button, 0, 0); t.addWidget(self.simulate_button, 0, 1)
        t.addWidget(QLabel("Line tolerance"), 1, 0); t.addWidget(self.tolerance, 1, 1)
        t.addWidget(QLabel("Simulation speed"), 2, 0); t.addWidget(self.sim_speed, 2, 1)
        self.arcs = QCheckBox("Draw curves as arcs (Move C)")
        self.arcs.setChecked(bool(getattr(config, "PLOTTER_ARCS", True)))
        self.arcs.setToolTip(
            "Fit circular arcs to curves (within the line tolerance) and draw them as true arcs "
            "instead of short straight pieces: smoother curves at an even pen speed. Arcs are most "
            "accurate at about 10% speed; faster, the pen cuts inside tight curves.")
        t.addWidget(self.arcs, 3, 0, 1, 2)
        self.track_status = QLabel("Load a drawing to start.")
        self.track_status.setWordWrap(True)
        t.addWidget(self.track_status, 4, 0, 1, 2)
        layout.addWidget(track_box)

        robot_box = QGroupBox("Robot"); r = QGridLayout(robot_box)
        self.start_button = QPushButton("Move to start position")
        self.start_button.setToolTip("Joint move to the track start, the start lift above the first line.")
        self.plot_button = QPushButton("Plot on robot")
        self.plot_button.setToolTip("Run the track on the robot: a joint move to the start position, "
                                    "then linear moves for pen down, the lines, pen up and travel, and "
                                    "arc moves (Move C) for curves when arcs are on.")
        r.addWidget(self.start_button, 0, 0); r.addWidget(self.plot_button, 0, 1)
        self.continuous = QCheckBox("Continuous motion along lines (experimental)")
        self.continuous.setChecked(bool(getattr(config, "PLOTTER_CONTINUOUS", False)))
        self.continuous.setToolTip(
            "Blend the moves along each line instead of stopping at every segment (DENSO pass motion). "
            "Gentle bends are rounded slightly; pen down, pen up, sharp corners and travel still stop "
            "exactly.")
        r.addWidget(self.continuous, 1, 0, 1, 2)
        self.blend_corner = self._spin(0, 90, float(getattr(config, "PLOTTER_BLEND_CORNER_DEG",
                                                            MAX_BLEND_CORNER_DEG)), " °",
                                       decimals=0, step=5, name="Sharp corner angle")
        self.blend_corner.setToolTip("Continuous motion blends through bends up to this angle; at sharper "
                                     "corners the robot stops. Larger values keep the pen moving but round "
                                     "more corners.")
        r.addWidget(QLabel("Stop at corners sharper than"), 2, 0); r.addWidget(self.blend_corner, 2, 1)
        note = QLabel("Moves use the Motion speed and self-collision guard. Without continuous motion, each "
                      "move waits until the robot has stopped on its target. Stop ends the run.")
        note.setWordWrap(True); note.setStyleSheet("color:#777")
        r.addWidget(note, 3, 0, 1, 2)
        self.continuous.toggled.connect(lambda *_: self._update_buttons())
        layout.addWidget(robot_box)
        self.setup_boxes = (file_box, place_box, pen_box)
        layout.addStretch()

        self.load_button.clicked.connect(lambda: self.load_file())
        self.zero_button.clicked.connect(self.set_zero_from_pen)
        for spin in (*self.place_spins.values(), self.scale):
            spin.valueChanged.connect(self._placement_changed)
        for widget in (self.start_lift, self.travel_lift, self.tolerance):
            widget.valueChanged.connect(lambda *_: self.invalidate_track())
        self.pen_axis.currentIndexChanged.connect(lambda *_: self.invalidate_track())
        self.arcs.toggled.connect(lambda *_: self.invalidate_track())
        self.generate_button.clicked.connect(self.generate_or_cancel)
        self.simulate_button.clicked.connect(self.simulate_or_stop)
        self.start_button.clicked.connect(lambda: self.run_on_robot(start_only=True))
        self.plot_button.clicked.connect(self.plot_or_stop)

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
        self._placement_changed()

    def load_file(self, path=None, quiet=False):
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
            if len(data) > MAX_STORED_BYTES:
                self.window.message(f"Drawing is larger than {MAX_STORED_BYTES // 1_000_000} MB; "
                                    "only its file path is saved in settings")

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
        width, height = drawing.size
        self.file_label.setText(f"{drawing.name}: {len(drawing.strokes)} lines, {width:.1f} × {height:.1f} mm"
                                + (f"\nSkipped (not supported): {skipped}" if skipped else ""))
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
            self.size_label.setText("—")
            return
        placement = self.placement()
        width, height = self.drawing.size * placement.scale
        self.size_label.setText(f"Size {width:.1f} × {height:.1f} mm")
        self.view.set_plotter_layer("drawing", place(self.drawing.strokes, self.drawing.center, placement))
        self.view.set_plotter_layer("outline", outline(self.drawing.size, placement))

    def _tool_pose(self):
        window = self.window
        joints = window.snapshot.joints if window.snapshot else [s.value() for s in window.joint_spins]
        names = (f"joint{i}" for i in range(1, 7))
        return self.view.model.tcp_pose(dict(zip(names, joints)), self.view.tool_offset)

    def _pen_tip_mm(self):
        return self._tool_pose()[:3, 3] * 1000.0

    def set_zero_from_pen(self):
        source = "live robot" if self.window.snapshot else "target"
        pose = self._tool_pose()
        z = float(pose[2, 3] * 1000.0)
        self.place_spins["z"].setValue(z)
        text = f"Plotter Z zero set to {z:.1f} mm from the {source} tool head"
        # The pen is on the paper now, so the tool axis pointing into the paper is the pen
        # axis. A wrong pen axis turns the tool during the track and drives it into the paper.
        into_paper = pose[:3, :3].T @ -self.placement().normal()
        axis = int(np.argmax(into_paper))
        if into_paper[axis] >= math.cos(math.radians(PEN_AXIS_MATCH_DEG)):
            index = self.pen_axis.findData(axis)
            if index != self.pen_axis.currentIndex():
                self.pen_axis.setCurrentIndex(index)
                text += f"; pen axis set to {self.pen_axis.currentText()}"
        else:
            text += "; no tool axis points into the paper, check the pen axis"
            self.window.message(text, logging.WARNING)
            return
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
        self.view.clear_plotter_layers("track_up", "track_down", "track_bad", "sim_trail", "sim_pen")
        if had_track or reason:
            self.track_status.setText(reason or "Settings changed; generate the track again.")
        elif self.drawing is not None and self.worker is None:
            self.track_status.setText("Generate the track to check reachability.")
        self._update_buttons()

    def generate_or_cancel(self):
        if self.worker is not None:
            self.worker.requestInterruption()
            self.track_status.setText("Cancelling track generation…")
            return
        self.generate_track()

    def generate_track(self):
        if self.drawing is None:
            self.window.message("Load a drawing first")
            return
        self.invalidate_track()
        placement = self.placement()
        strokes = place(self.drawing.strokes, self.drawing.center, placement)
        self.track = build_track(strokes, placement.normal(), self.start_lift.value(), self.travel_lift.value(),
                                 tolerance=self.tolerance.value(), arcs=self.arcs.isChecked())
        self.view.set_plotter_layer("track_up", _runs(self.track.points, self.track.down, False))
        seed = self.window._run_seed()
        guard = self.window.self_collision_guard.isChecked()
        checker = self.window._collision_checker if guard else None
        if guard and checker is None:
            self.track_status.setText("Self-collision guard unavailable; switch it off to plot.")
            return
        self.worker = TrackWorker(self.view.model, self.track, seed, self.view.tool_offset,
                                  self.pen_axis.currentData(), -placement.normal(), self,
                                  collision_checker=checker)
        self._work = "Solving"
        self.worker.checking.connect(lambda: setattr(self, "_work", "Checking self-collision on"))
        self.worker.progress.connect(lambda percent: self.track_status.setText(
            f"{self._work} {len(self.track.points)} waypoints… {percent}%"))
        self.worker.solved.connect(self._track_solved)
        self.worker.failed.connect(lambda text: self.window.message(f"Track generation failed: {text}"))
        self.worker.finished.connect(self._worker_finished)
        self.track_status.setText(f"Solving {len(self.track.points)} waypoints…")
        LOG.info("Generating plotter track: %d waypoints, %d lines", len(self.track.points), self.track.stroke_count)
        self.worker.start()
        self._update_buttons()

    def _worker_finished(self):
        worker, self.worker = self.worker, None
        if worker is not None:
            worker.deleteLater()
        if self.solution is None and self.track is not None:
            self.track = None
            self.view.clear_plotter_layers("track_up")
            self.track_status.setText("Track generation cancelled.")
        self._update_buttons()
        if self.window.closing:
            self.window.close()

    def _track_solved(self, solution):
        if self.track is None:
            return
        self.solution = solution
        track = self.track
        self.view.set_plotter_layer("track_down", _runs(track.points, track.down, True))
        self.view.set_plotter_layer("track_up", _runs(track.points, track.down, False))
        self.view.set_plotter_layer("track_bad", track.points[solution.failed])
        moves = int(track.key.sum()) - 1
        arcs = int((track.via >= 0).sum()) if track.via is not None else 0
        summary = (f"{track.stroke_count} lines, {moves} robot moves ({arcs} arcs), {len(track.points)} waypoints, "
                   f"{track.draw_length_mm / 1000:.2f} m drawing + {track.travel_length_mm / 1000:.2f} m pen-up.")
        if solution.reachable:
            self.track_status.setText(f"Track ready: {summary}")
            self.window.message(f"Plotter track ready: {summary}")
        else:
            bad = int(solution.failed.sum())
            self.track_status.setText(f"Track not reachable: {bad} problem waypoints (red): "
                                      + "; ".join(solution.problems) + f"\n{summary}")
            self.window.message(f"Plotter track rejected: {bad} waypoints not reachable")
        self._update_buttons()

    # ----- Simulation (3D preview only) -----
    def simulate_or_stop(self):
        if self.sim is not None:
            self.stop_simulation("Simulation stopped.")
        else:
            self.start_simulation()

    def start_simulation(self):
        if self.solution is None or not self.solution.reachable:
            self.window.message("Generate a reachable track first")
            return
        if self.window.sequence is not None:
            self.window.message("Simulation unavailable while a point run is active")
            return
        steps = np.linalg.norm(np.diff(self.track.points, axis=0), axis=1)
        self.sim = {"distance": np.concatenate([[0.0], np.cumsum(steps)]), "travelled": 0.0,
                    "last": time.monotonic()}
        self.view.set_plotter_layer("sim_trail", None)
        self.sim_timer.start()
        self._update_buttons()
        self._sim_step()

    def _sim_step(self):
        sim = self.sim
        if sim is None:
            return
        now = time.monotonic()
        sim["travelled"] += self.sim_speed.value() * (now - sim["last"])
        sim["last"] = now
        distance = sim["distance"]
        total = distance[-1]
        travelled = min(sim["travelled"], total)
        index = int(np.searchsorted(distance, travelled, side="right"))
        index = min(max(index, 1), len(distance) - 1)
        span = distance[index] - distance[index - 1]
        fraction = 0.0 if span <= 0 else (travelled - distance[index - 1]) / span
        joints = self.solution.joints[index - 1] + (self.solution.joints[index] - self.solution.joints[index - 1]) * fraction
        pen = self.track.points[index - 1] + (self.track.points[index] - self.track.points[index - 1]) * fraction
        self.view.set_target(joints)
        self.view.set_plotter_layer("sim_pen", pen[None, :])
        drawn_points = np.vstack([self.track.points[:index], pen])
        drawn_down = np.append(self.track.down[:index], self.track.down[index])
        self.view.set_plotter_layer("sim_trail", _runs(drawn_points, drawn_down, True))
        self.track_status.setText(f"Simulating… {travelled / total * 100:.0f}%" if total else "Simulating…")
        if travelled >= total:
            self.stop_simulation("Simulation complete.")

    def stop_simulation(self, text=None):
        if self.sim is None:
            return
        self.sim = None
        self.sim_timer.stop()
        self.view.clear_plotter_layers("sim_pen")
        # Restore the target preview to the target the user set.
        self.view.set_target([spin.value() for spin in self.window.joint_spins])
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

    def run_on_robot(self, start_only=False):
        if self.solution is None or not self.solution.reachable:
            self.window.message("Generate a reachable track first")
            return
        moves = robot_moves(self.track, self.solution, continuous=self.continuous.isChecked(),
                            max_corner_deg=self.blend_corner.value())
        if start_only:
            moves = moves[:1]
            moves[0].blend = False
        self.stop_simulation()
        self.view.clear_plotter_layers("sim_trail", "sim_pen")
        self._run_moves = moves
        kind = PLOT_KINDS[1] if start_only else PLOT_KINDS[0]
        self.track_status.setStyleSheet("")
        self.window.start_moves(kind, [m.label for m in moves], [m.joints for m in moves],
                                [m.path for m in moves], self.track_status, self._robot_move_sent,
                                blends=[m.blend for m in moves], vias=[m.via for m in moves],
                                prechecked=self.solution.collision_checked, trust_motion_complete=True)

    def run_ended(self, kind, text, problem):
        """A run ended. A plot that stopped on a problem (not the user's Stop) is shown
        in red and in a dialog, so it does not look like a freeze."""
        if kind not in PLOT_KINDS:
            return
        self.track_status.setStyleSheet("color: #e45b4a; font-weight: bold" if problem else "")
        if problem:
            box = QMessageBox(QMessageBox.Warning, kind, text, QMessageBox.Ok, self)
            box.setInformativeText("The robot stopped. Check the message, then start again.")
            box.setModal(False)
            box.open()
            self._stop_box = box

    def _robot_move_sent(self, index):
        """Draw the lines finished so far while the robot runs the track."""
        if index == 0 or self.track is None:
            return
        done = self._run_moves[index - 1].point_index
        points, down = self.track.points[:done + 1], self.track.down[:done + 1]
        self.view.set_plotter_layer("sim_trail", _runs(points, down, True))

    def _update_buttons(self):
        busy = self.worker is not None
        self.generate_button.setText("Cancel" if busy else "Generate track")
        simulating = self.sim is not None
        self.simulate_button.setText("Stop simulation" if simulating else "Simulate")
        reachable = self.solution is not None and self.solution.reachable
        plotting = self.plotting
        running = self.window.sequence is not None
        self.simulate_button.setEnabled(not running and (simulating or reachable))
        can_move = reachable and not running and not simulating and getattr(self.window, "_can_run", False)
        self.start_button.setEnabled(can_move)
        self.plot_button.setText("Stop plot" if plotting else "Plot on robot")
        self.plot_button.setEnabled(plotting or can_move)
        for box in self.setup_boxes:
            box.setEnabled(not plotting)
        self.continuous.setEnabled(not plotting)
        self.blend_corner.setEnabled(not plotting and self.continuous.isChecked())
        self.generate_button.setEnabled(self.drawing is not None and not plotting)

    def shutdown(self):
        """Stop background work before the window closes; True if a worker is still running."""
        self.stop_simulation()
        if self.worker is not None:
            self.worker.requestInterruption()
            return True
        return False

    def settings(self):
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
                "PLOTTER_SIM_SPEED_MM_S": self.sim_speed.value(),
                "PLOTTER_CONTINUOUS": self.continuous.isChecked(),
                "PLOTTER_SIMPLIFY_MM": self.tolerance.value(),
                "PLOTTER_ARCS": self.arcs.isChecked(),
                "PLOTTER_BLEND_CORNER_DEG": self.blend_corner.value()}
