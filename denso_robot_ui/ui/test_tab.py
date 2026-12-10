"""Test tab: try DENSO free-curve motion (Move S) on the RC7 against a Move L chain.

The b-CAP syntax for Move S and for registering its points is not verified on the
RC7, so every command is an editable template. Templates use Python format fields
and are then read as a Python literal (number, string or list); text that is not a
literal is sent as a string. Fields: {path}, {index} (1-based), {index0}, {pose}
(the point as "P(x, y, z, rx, ry, rz, fig)"), {x} {y} {z} {rx} {ry} {rz} {fig}.
"""
from __future__ import annotations

import ast
import logging
import math
import time

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (QApplication, QComboBox, QDoubleSpinBox, QGridLayout, QGroupBox, QHBoxLayout,
                               QLabel, QLineEdit, QMessageBox, QPlainTextEdit, QPushButton, QSpinBox,
                               QVBoxLayout, QWidget)

from .. import config
from .flow_layout import FlowLayout

LOG = logging.getLogger(__name__)

DEFAULTS = {
    "direction": "+Y", "length_mm": 40.0, "amplitude_mm": 10.0, "points": 9, "speed_percent": 10.0,
    "path": 1,
    "clear_command": "ClrSplinePoint", "clear_argument": "{path}",
    "point_command": "SetSplinePoint", "point_argument": '[{path}, {index}, "{pose}"]',
    "move_comp": 4, "move_pose": "{path}", "move_option": "NEXT",
    "arc_comp": 3, "arc_pose": '["{via}", "{blend} {end}"]',
    "probe_command": "", "probe_argument": "",
}
DIRECTIONS = {"+X": (1, 0), "-X": (-1, 0), "+Y": (0, 1), "-Y": (0, -1)}
MAX_SPEED_PERCENT = 25.0
LINEAR_COMP = 2  # Move L, as the Plotter uses.


def pose_text(pose, blend=None):
    """DENSO P-type text; the figure is sent when the controller reported one."""
    values = ", ".join(f"{v:.3f}" for v in pose[:6])
    figure = f", {int(pose[6])}" if len(pose) > 6 else ""
    prefix = "" if blend is None else ("@P " if blend else "@0 ")
    return f"{prefix}P({values}{figure})"


def fill(template, **fields):
    """Format a template, then read it as a Python literal; other text stays a string."""
    text = template.format(**fields)
    try:
        return ast.literal_eval(text)
    except (ValueError, SyntaxError):
        return text


def curve_points(start, direction, length, amplitude, count):
    """S-curve in the horizontal plane from `start`: one sine period across `length`.

    The orientation and figure stay those of `start`; the first point is `start`.
    """
    dx, dy = DIRECTIONS[direction]
    points = []
    for i in range(count):
        t = i / (count - 1)
        along, across = length * t, amplitude * math.sin(2 * math.pi * t)
        # Across is the horizontal axis perpendicular to the direction.
        point = list(start)
        point[0] = start[0] + dx * along - dy * across
        point[1] = start[1] + dy * along + dx * across
        points.append(tuple(point))
    return points


def arc_points(start, direction, length):
    """S-curve of two semicircles (radius length/4) from `start`, as Move C targets.

    Returns [(via, end), (via, end)]: the first arc bulges to the left of the
    direction, the second to the right; orientation and figure stay those of `start`.
    """
    dx, dy = DIRECTIONS[direction]
    radius = length / 4

    def at(along, across):
        point = list(start)
        point[0] = start[0] + dx * along - dy * across
        point[1] = start[1] + dy * along + dx * across
        return tuple(point)

    return [(at(radius, radius), at(2 * radius, 0)), (at(3 * radius, -radius), at(4 * radius, 0))]


def path_length(points):
    return sum(math.dist(a[:3], b[:3]) for a, b in zip(points, points[1:]))


class TestTab(QWidget):
    run_requested = Signal(object, float, object)

    def __init__(self, window):
        super().__init__()
        self.window = window
        self.start = None        # Pose (x, y, z, rx, ry, rz[, fig]) the curve starts from.
        self.running = None      # Name of the active run, or None.
        self.motion_started = None
        self.motion_seen = False
        saved = dict(DEFAULTS)
        stored = getattr(config, "MOVE_S_TEST", None)
        if isinstance(stored, dict):
            saved.update({k: v for k, v in stored.items() if k in DEFAULTS})
        self._build(saved)
        worker = getattr(window, "worker", None)  # Absent in settings-only preview windows.
        if worker is not None:
            self.run_requested.connect(worker.prepare_move, Qt.DirectConnection)
            self.run_requested.connect(worker.run_test)
            worker.test_log.connect(self.log)
            worker.test_motion_started.connect(self._motion_started)
            worker.test_finished.connect(self._finished)
            worker.state.connect(self._state)
            worker.stale.connect(lambda reason="": self._end(reason or "feedback lost"))
        self._update_buttons()

    # --- UI ---

    def _build(self, saved):
        layout = QVBoxLayout(self)
        note = QLabel(
            "<b>Experimental.</b> Compares DENSO free-curve motion (Move S) with a chain of linear moves "
            "on a small S-curve. The Move S commands are not verified on the RC7: they are editable "
            "templates, and the controller's reply to each is logged. Before a run: pen lifted, arm in free "
            "air with room for the curve, motors ON, low speed. The self-collision guard does not check "
            "these moves; keep the hardware stop at hand.")
        note.setWordWrap(True)
        layout.addWidget(note)

        curve = QGroupBox("Test curve"); g = QGridLayout(curve); g.setColumnStretch(2, 1)
        self.use_current = QPushButton("Use current position as start")
        self.use_current.clicked.connect(self.use_current_position)
        self.start_label = QLabel("Start: not set")
        self.start_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.start_label.setWordWrap(True)
        g.addWidget(self.use_current, 0, 0, 1, 2); g.addWidget(self.start_label, 1, 0, 1, 3)
        self.direction = QComboBox(); self.direction.addItems(list(DIRECTIONS))
        self.direction.setCurrentText(str(saved["direction"]))
        self.direction.setToolTip("Robot base axis the curve advances along.")
        self.length = self._spin(5, 60, saved["length_mm"], " mm", "Curve length along the direction.")
        self.amplitude = self._spin(0, 30, saved["amplitude_mm"], " mm", "Sideways swing of the S-curve.")
        self.count = QSpinBox(); self.count.setRange(3, 50); self.count.setValue(int(saved["points"]))
        self.count.setToolTip("Points on the curve, including the start.")
        self.speed = self._spin(1, MAX_SPEED_PERCENT, saved["speed_percent"], " %",
                                "External speed for test runs (max 25%).")
        for row, (label, widget) in enumerate((("Direction", self.direction), ("Length", self.length),
                                               ("Swing", self.amplitude), ("Points", self.count),
                                               ("Speed", self.speed)), 2):
            g.addWidget(QLabel(label), row, 0); g.addWidget(widget, row, 1)
        self.curve_info = QLabel(); self.curve_info.setWordWrap(True)
        g.addWidget(self.curve_info, 7, 0, 1, 3)
        for widget in (self.length, self.amplitude, self.speed):
            widget.valueChanged.connect(self._curve_changed)
        self.count.valueChanged.connect(self._curve_changed)
        self.direction.currentIndexChanged.connect(self._curve_changed)
        layout.addWidget(curve)

        commands = QGroupBox("Move S and arc commands"); c = QGridLayout(commands); c.setColumnStretch(1, 1)
        commands.setToolTip("Editable templates; unverified on the RC7.")
        self.path = QSpinBox(); self.path.setRange(0, 999); self.path.setValue(int(saved["path"]))
        self.path.setToolTip("Free-curve path number, {path} in the templates.")
        self.clear_command = QLineEdit(saved["clear_command"])
        self.clear_argument = QLineEdit(saved["clear_argument"])
        self.point_command = QLineEdit(saved["point_command"])
        self.point_argument = QLineEdit(saved["point_argument"])
        self.move_comp = QSpinBox(); self.move_comp.setRange(1, 99); self.move_comp.setValue(int(saved["move_comp"]))
        self.move_comp.setToolTip("Robot_Move comp value. 1 = Move P and 2 = Move L are used by the app; "
                                  "4 for Move S is a guess from the RC8 numbering.")
        self.move_pose = QLineEdit(saved["move_pose"])
        self.move_option = QLineEdit(saved["move_option"])
        self.clear_command.setToolTip("Robot_Execute command that clears the path. Leave empty to skip.")
        self.point_argument.setToolTip("Fields: {path} {index} {index0} {pose} {x} {y} {z} {rx} {ry} {rz} {fig}. "
                                       "Read as a Python literal: a list becomes a VARIANT array.")
        self.move_pose.setToolTip("Robot_Move pose for Move S, e.g. {path} (a number) or a text such as \"@0 {path}\".")
        self.arc_comp = QSpinBox(); self.arc_comp.setRange(1, 99); self.arc_comp.setValue(int(saved["arc_comp"]))
        self.arc_comp.setToolTip("Robot_Move comp value for Move C (3 is a guess from the RC8 numbering).")
        self.arc_pose = QLineEdit(saved["arc_pose"])
        self.arc_pose.setToolTip(
            "Robot_Move pose for one arc. Fields: {via} and {end} as P(...), {blend} (@P on the first arc, "
            "@0 on the last). Default: a two-element array. Also worth trying: \"{blend} {via}, {end}\" "
            "or [\"{blend} {via}\", \"{end}\"].")
        rows = (("Path number", self.path, None, None),
                ("Clear command", self.clear_command, "Argument", self.clear_argument),
                ("Point command", self.point_command, "Argument", self.point_argument),
                ("Move comp", self.move_comp, "Pose", self.move_pose),
                ("Move option", self.move_option, None, None),
                ("Arc comp", self.arc_comp, "Arc pose", self.arc_pose))
        row = 0
        for label, widget, label2, widget2 in rows:
            c.addWidget(QLabel(label), row, 0); c.addWidget(widget, row, 1); row += 1
            if widget2 is not None:
                c.addWidget(QLabel(label2), row, 0); c.addWidget(widget2, row, 1); row += 1
        layout.addWidget(commands)

        buttons = FlowLayout()
        self.register_button = QPushButton("1. Register points")
        self.register_button.setToolTip("Clear the path, then send the point command once per curve point. No motion.")
        self.move_s_button = QPushButton("2. Run Move S")
        self.move_s_button.setToolTip("Send the Move S command from the start position and time it.")
        self.chain_button = QPushButton("Run Move L chain")
        self.chain_button.setToolTip("Baseline: the same points as linear moves with pass motion (@P), as the "
                                     "Plotter's continuous mode sends them.")
        self.arc_button = QPushButton("Run Move C arcs")
        self.arc_button.setToolTip("Two arc moves forming an S of the same length (radius = length / 4), "
                                   "sent with the arc comp and pose template. The Swing setting is not used.")
        self.return_button = QPushButton("Return to start")
        self.return_button.setToolTip("One linear move back to the start position.")
        self.stop_button = QPushButton("Stop")
        self.register_button.clicked.connect(self.register_points)
        self.move_s_button.clicked.connect(self.run_move_s)
        self.chain_button.clicked.connect(self.run_chain)
        self.arc_button.clicked.connect(self.run_arcs)
        self.return_button.clicked.connect(self.return_to_start)
        self.stop_button.clicked.connect(self.stop)
        for button in (self.register_button, self.move_s_button, self.chain_button, self.arc_button,
                       self.return_button, self.stop_button):
            buttons.addWidget(button)
        layout.addLayout(buttons)

        info = QGroupBox("Controller information"); i = QVBoxLayout(info)
        self.info_button = QPushButton("Read controller info")
        self.info_button.setToolTip(
            "Read-only: controller, robot and RobSlave names, the variable/task/extension/command name lists "
            "the controller reports, and version, type, speed and tool variables. Entries the RC7 does not "
            "support are logged as not available. No motion.")
        self.info_button.clicked.connect(self.read_info)
        info_note = QLabel("Writes the result to the log below; use Copy log to keep it.")
        info_note.setWordWrap(True)
        i.addWidget(self.info_button, 0, Qt.AlignLeft); i.addWidget(info_note)
        layout.addWidget(info)

        probe = QGroupBox("Single Robot_Execute command"); p = QGridLayout(probe)
        self.probe_command = QLineEdit(saved["probe_command"])
        self.probe_command.setPlaceholderText("Command name")
        self.probe_argument = QLineEdit(saved["probe_argument"])
        self.probe_argument.setPlaceholderText("Argument (Python literal, empty = none)")
        self.probe_button = QPushButton("Send")
        self.probe_button.setToolTip("Send one Robot_Execute and log the reply. Only while no motion is active.")
        self.probe_button.clicked.connect(self.send_probe)
        p.addWidget(self.probe_command, 0, 0, 1, 2); p.addWidget(self.probe_argument, 1, 0); p.addWidget(self.probe_button, 1, 1)
        layout.addWidget(probe)

        log_row = QHBoxLayout()
        log_label = QLabel("Log (also in the application log file)"); log_label.setWordWrap(True)
        log_row.addWidget(log_label, 1)
        copy = QPushButton("Copy log"); clear = QPushButton("Clear log")
        log_row.addWidget(copy); log_row.addWidget(clear)
        layout.addLayout(log_row)
        self.log_view = QPlainTextEdit(); self.log_view.setReadOnly(True); self.log_view.setMinimumHeight(160)
        copy.clicked.connect(lambda: QApplication.clipboard().setText(self.log_view.toPlainText()))
        clear.clicked.connect(self.log_view.clear)
        layout.addWidget(self.log_view, 1)
        self._curve_changed()

    @staticmethod
    def _spin(low, high, value, suffix, tip):
        spin = QDoubleSpinBox(); spin.setRange(low, high); spin.setDecimals(1); spin.setSuffix(suffix)
        spin.setValue(float(value)); spin.setToolTip(tip)
        return spin

    def log(self, text):
        line = f"{time.strftime('%H:%M:%S')}  {text}"
        self.log_view.appendPlainText(line)
        LOG.info("Test tab: %s", text)

    # --- Curve ---

    def points(self):
        if self.start is None:
            return []
        return curve_points(self.start, self.direction.currentText(), self.length.value(),
                            self.amplitude.value(), self.count.value())

    def _curve_changed(self, *_):
        points = self.points()
        if points:
            self.curve_info.setText(f"{len(points)} points, path {path_length(points):.1f} mm at "
                                    f"Z {self.start[2]:.1f} mm; orientation kept from the start.")
        else:
            self.curve_info.setText("Set the start first: jog the arm to free air with the pen lifted.")

    def use_current_position(self):
        snapshot = self.window.snapshot
        if snapshot is None or len(snapshot.pose) < 6:
            self.log("No current position from the controller")
            return
        self.start = tuple(snapshot.pose[:7])
        self.start_label.setText("Start: " + pose_text(self.start))
        self.log("Start set to " + pose_text(self.start))
        self._curve_changed()
        self._update_buttons()

    # --- Runs ---

    def _fields(self, index, pose):
        values = dict(zip(("x", "y", "z", "rx", "ry", "rz"), pose[:6]))
        values["fig"] = int(pose[6]) if len(pose) > 6 else -1
        return dict(values, path=self.path.value(), index=index + 1, index0=index, pose=pose_text(pose))

    def register_steps(self):
        steps = []
        fields = self._fields(0, self.start)
        if self.clear_command.text().strip():
            steps.append({"kind": "execute", "label": "clear path", "command": self.clear_command.text().strip(),
                          "argument": fill(self.clear_argument.text(), **fields) if self.clear_argument.text().strip() else None})
        for index, pose in enumerate(self.points()):
            steps.append({"kind": "execute", "label": f"point {index + 1}", "command": self.point_command.text().strip(),
                          "argument": fill(self.point_argument.text(), **self._fields(index, pose))})
        return steps

    def move_s_steps(self):
        fields = self._fields(0, self.start)
        return [{"kind": "move", "label": "Move S", "comp": self.move_comp.value(),
                 "pose": fill(self.move_pose.text(), **fields), "option": self.move_option.text()}]

    def chain_steps(self):
        points = self.points()[1:]
        return [{"kind": "move", "label": f"Move L to point {i + 2}", "comp": LINEAR_COMP,
                 "pose": pose_text(pose, blend=i < len(points) - 1), "option": "NEXT"}
                for i, pose in enumerate(points)]

    def arc_steps(self):
        arcs = arc_points(self.start, self.direction.currentText(), self.length.value())
        return [{"kind": "move", "label": f"Move C arc {i + 1}", "comp": self.arc_comp.value(),
                 "pose": fill(self.arc_pose.text(), via=pose_text(via), end=pose_text(end),
                              blend="@P" if i < len(arcs) - 1 else "@0"),
                 "option": "NEXT"}
                for i, (via, end) in enumerate(arcs)]

    def _confirm(self, title, steps, moves):
        lines = [f"{s['label']}: " + (f"Robot_Execute {s['command']!r}, {s['argument']!r}" if s["kind"] == "execute"
                                      else f"Robot_Move comp={s['comp']}, {s['pose']!r}, {s['option']!r}")
                 for s in steps]
        shown = "\n".join(lines[:8]) + (f"\n… and {len(lines) - 8} more" if len(lines) > 8 else "")
        extra = (f"\n\nSpeed {self.speed.value():g}%. The robot moves; pen lifted and free air?"
                 if moves else "\n\nNo motion.")
        return QMessageBox.question(self, title, shown + extra) == QMessageBox.Yes

    def read_info(self):
        self._run("Controller info", [{"kind": "info", "label": "read controller info"}], moves=False,
                  confirm=False)

    def _run(self, name, steps, moves, start=None, confirm=True):
        if not steps or (confirm and not self._confirm(name, steps, moves)):
            return
        if not all(step.get("command", "x") for step in steps):
            self.log(f"{name}: a command name is empty")
            return
        self.running, self.motion_started, self.motion_seen = name, None, False
        self.log(f"{name}: sending {len(steps)} step(s)")
        if moves:
            self.window.rate_requested.emit(20)  # Finer timing of the end of motion.
        self.window.move_pending = True
        self.window._update_controls()
        self.run_requested.emit(steps, self.speed.value(), None if start is None else tuple(start[:3]))

    def _templated(self, name, build):
        try:
            return build()
        except (KeyError, IndexError, ValueError) as exc:
            self.log(f"{name}: template error: {exc!r}. Fields: {{path}} {{index}} {{index0}} {{pose}} "
                     "{x} {y} {z} {rx} {ry} {rz} {fig}")
            return []

    def register_points(self):
        self._run("Register points", self._templated("Register points", self.register_steps), moves=False)

    def run_move_s(self):
        self._run("Move S", self._templated("Move S", self.move_s_steps), moves=True, start=self.start)

    def run_chain(self):
        self._run("Move L chain", self.chain_steps(), moves=True, start=self.start)

    def run_arcs(self):
        self._run("Move C arcs", self._templated("Move C arcs", self.arc_steps), moves=True, start=self.start)

    def return_to_start(self):
        pose = self.window.snapshot.pose if self.window.snapshot else None
        if pose is None or math.dist(pose[:3], self.start[:3]) > 2 * self.length.value() + 50:
            self.log("Return to start refused: the robot is far from the test curve")
            return
        self._run("Return to start", [{"kind": "move", "label": "Move L to start", "comp": LINEAR_COMP,
                                       "pose": pose_text(self.start, blend=False), "option": "NEXT"}], moves=True)

    def send_probe(self):
        command = self.probe_command.text().strip()
        if not command:
            return
        text = self.probe_argument.text().strip()
        try:
            argument = ast.literal_eval(text) if text else None
        except (ValueError, SyntaxError):
            argument = text
        self._run("Command", [{"kind": "execute", "label": command, "command": command, "argument": argument}],
                  moves=False)

    def stop(self):
        self.log("Stop requested")
        self.window.stop()

    # --- Feedback ---

    def _motion_started(self, when):
        self.motion_started = when

    def _finished(self, accepted, moved):
        name = self.running
        if name is None:
            return
        if not moved:
            self.log(f"{name}: {'done' if accepted else 'ended'}")
            self._end()
        # With motion, the run ends when the controller reports motion complete.

    def _state(self, state):
        if self.running is None or self.motion_started is None or self.window.move_pending:
            return
        motion = state.motion
        if motion is None:
            return
        if motion.moving:
            self.motion_seen = True
            return
        elapsed = time.monotonic() - self.motion_started
        name = self.running
        if name in ("Move S", "Move L chain", "Move C arcs"):
            length = math.pi * self.length.value() / 2 if name == "Move C arcs" else path_length(self.points())
            self.log(f"{name}: motion complete in {elapsed:.2f} s (±0.05 s), "
                     f"{length:.1f} mm path, average {length / elapsed:.1f} mm/s")
        else:
            self.log(f"{name}: motion complete in {elapsed:.2f} s")
        if self.start is not None:
            self.log("End position " + pose_text(state.pose))
        self._end()

    def _end(self, reason=None):
        if self.running is None:
            return
        if reason:
            self.log(f"{self.running}: {reason}")
        self.running = self.motion_started = None
        self.window.rate_requested.emit(self.window.rate.value())
        self._update_buttons()

    def move_buttons(self):
        """Buttons that move the arm (coloured red / green by the window)."""
        return [self.move_s_button, self.chain_button, self.arc_button, self.return_button]

    def _update_buttons(self):
        window = self.window
        connected = window.state == "Connected" and window.have_state and window.snapshot is not None
        motion = window.snapshot.motion if connected else None
        busy = window.move_pending or window.start_pending or window.motor_pending or \
            window.sequence is not None or self.running is not None
        moving = bool(motion and motion.moving)
        idle = connected and not busy and not moving and window.execute_mode.isChecked()  # Simulate: off.
        ready = idle and bool(motion and motion.ready)
        has_start = self.start is not None
        self.use_current.setEnabled(idle)
        self.register_button.setEnabled(idle and has_start)
        self.probe_button.setEnabled(idle)
        self.info_button.setEnabled(idle)
        for button in (self.move_s_button, self.chain_button, self.arc_button, self.return_button):
            button.setEnabled(ready and has_start)
        self.stop_button.setEnabled(connected and (busy or moving))

    def settings(self):
        return {"MOVE_S_TEST": {
            "direction": self.direction.currentText(), "length_mm": self.length.value(),
            "amplitude_mm": self.amplitude.value(), "points": self.count.value(),
            "speed_percent": self.speed.value(), "path": self.path.value(),
            "clear_command": self.clear_command.text(), "clear_argument": self.clear_argument.text(),
            "point_command": self.point_command.text(), "point_argument": self.point_argument.text(),
            "move_comp": self.move_comp.value(), "move_pose": self.move_pose.text(),
            "move_option": self.move_option.text(),
            "arc_comp": self.arc_comp.value(), "arc_pose": self.arc_pose.text(),
            "probe_command": self.probe_command.text(), "probe_argument": self.probe_argument.text(),
        }}
