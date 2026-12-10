"""Ultra-style RC7 control window. Network work remains in RobotWorker."""
from __future__ import annotations
from collections import deque
import logging
import math
import re
import time
from PySide6.QtCore import QT_TRANSLATE_NOOP, QThread, QTimer, QUrl, Signal, Slot, Qt, QSignalBlocker
from PySide6.QtGui import QDesktopServices
import numpy as np
from PySide6.QtWidgets import (QMainWindow, QWidget, QHBoxLayout, QVBoxLayout, QGridLayout,
    QGroupBox, QLabel, QLineEdit, QSpinBox, QDoubleSpinBox, QPushButton, QCheckBox,
    QComboBox, QSplitter, QToolButton, QButtonGroup)
from .. import config
from ..logging_setup import LOG_FILE
from ..robot.robot_worker import MAX_POLL_HZ, RobotWorker
from .axis_row import JOG_STEPS, AxisHeader, AxisRow
from .flow_layout import FlowLayout, labelled
from .scroll_tabs import ScrollTabs
from .robot_view import RobotView
from .view_panel import load_panel, load_styles
from .plotter_tab import PlotterTab
from .test_tab import TestTab
from . import wheel_guard
from .button_styles import mode_button_style, move_button_style
from .execute_state import ExecuteStateMixin
from .points_tab import PointsTab
from .run_engine import RunEngineMixin
from .self_motion_tab import SelfMotionTab

LOG = logging.getLogger(__name__)
STATUS_HISTORY = 10
COLLISION_PREVIEW_MS = 50  # Collision preview after the last target change in this time.
WARNING_WORDS = re.compile(r"reject|fail|error|blocked|uncertain|unavailable|cancel|lost", re.IGNORECASE)
# Interpolation choices (label marked for translation, value).
PATH_TYPES = ((QT_TRANSLATE_NOOP("UltraWindow", "PTP (joint)"), "joint"),
              (QT_TRANSLATE_NOOP("UltraWindow", "Linear"), "linear"))
ORIENTATIONS = (QT_TRANSLATE_NOOP("UltraWindow", "Free"), QT_TRANSLATE_NOOP("UltraWindow", "Tool Z down"),
                QT_TRANSLATE_NOOP("UltraWindow", "Tool X down"), QT_TRANSLATE_NOOP("UltraWindow", "Tool Y down"))


RESTRICTION_TOLERANCE_DEG = 0.5  # The wrist must keep the restricted tool axis this close to down.


def keep_axis_down(model, joints_deg, axis, wrist_limits, down=(0.0, 0.0, -1.0)):
    """J4–J6 (degrees) that point tool `axis` (0/1/2 = X/Y/Z) along `down` with J1–J3 as
    given, turning the tool the least from the current wrist; and the remaining error (°)."""
    from scipy.optimize import least_squares
    from scipy.spatial.transform import Rotation

    names = [f"joint{i}" for i in range(1, 7)]
    joints = np.asarray(joints_deg, dtype=float)
    current = model.tcp_pose(dict(zip(names, joints)))[:3, :3]
    target_down = np.asarray(down, dtype=float) / np.linalg.norm(down)
    pointing = current[:, axis]
    cross = np.cross(pointing, target_down)
    angle = math.atan2(np.linalg.norm(cross), float(pointing @ target_down))
    turn = (Rotation.from_rotvec(cross / np.linalg.norm(cross) * angle).as_matrix()
            if np.linalg.norm(cross) > 1e-12 else (np.eye(3) if angle < 1.0 else -np.eye(3)))
    wanted = turn @ current

    def residual(wrist):
        pose = model.tcp_pose(dict(zip(names, [*joints[:3], *wrist])))[:3, :3]
        return np.degrees(Rotation.from_matrix(wanted.T @ pose).as_rotvec())

    low = np.array([limit[0] for limit in wrist_limits], dtype=float)
    high = np.array([limit[1] for limit in wrist_limits], dtype=float)
    start = np.clip(joints[3:6], low + 1e-6, high - 1e-6)
    result = least_squares(residual, start, bounds=(low, high), xtol=1e-10, ftol=1e-10)
    wrist = result.x
    return wrist, tool_axis_error(model, [*joints[:3], *wrist], axis, down)


def tool_axis_error(model, joints_deg, axis, down=(0.0, 0.0, -1.0)):
    """Angle (°) between tool `axis` (0/1/2 = X/Y/Z) and `down` for these joints."""
    names = [f"joint{i}" for i in range(1, 7)]
    pose = model.tcp_pose(dict(zip(names, [float(v) for v in joints_deg])))[:3, :3]
    target_down = np.asarray(down, dtype=float) / np.linalg.norm(down)
    return math.degrees(math.acos(float(np.clip(pose[:, axis] @ target_down, -1.0, 1.0))))


class ModeButton(QPushButton):
    """Simulate (green) / Execute (red): checked by click (exclusive group)."""
    def __init__(self, label, kind):
        super().__init__(label)
        self.setCheckable(True)
        self.setStyleSheet(mode_button_style(kind))


PRESET_POSE_COUNT = 4
JOG_HELP = ("\nSimulate: only the target moves. Jog: the robot follows straight away. Execute: the robot "
            "moves from its actual pose (unsent target changes are dropped).")


class UltraWindow(RunEngineMixin, ExecuteStateMixin, QMainWindow):
    connect_requested = Signal(str, int, int)
    disconnect_requested = Signal()
    rate_requested = Signal(int)
    robs_slave_requested = Signal(bool)
    motor_requested = Signal(bool)
    # Continuous motion: first move of a chain; also every arc move (last value: via joints or None).
    blend_move_requested = Signal(object, float, str, bool, object, object)  # ..., via, speed share
    # Continuous motion: following moves (target, previous target, speed, path, blend, via).
    queue_move_requested = Signal(object, object, float, str, bool, object, object)
    move_requested = Signal(object, float, str)
    halt_requested = Signal()
    shutdown_requested = Signal()
    collision_guard_requested = Signal(bool)
    acceleration_requested = Signal(object)  # Percent, or None for automatic.
    path_accuracy_requested = Signal(object)  # DENSO high path accuracy on (True) or off.
    prechecked_requested = Signal(object)    # Targets whose path was checked in advance.
    spline_prepare_requested = Signal(object)  # Free curve points to define ahead of their move.

    def __init__(self, client, mock=False):
        super().__init__(); self.client = client; self.mock = mock
        self.state = "Disconnected"; self.snapshot = None; self.have_state = False; self.move_pending = False
        self.start_pending = False; self.motor_pending = False; self.closing = False; self.editing_xyz = False; self.targets_initialized = False
        self._simulated_target = None  # The target while a simulation shows its pose (show_simulated_pose).
        self._collision_checker = None  # Built on first use (collision_checker()).
        self._collision_setup_error = ""
        # Slider ticks coalesce into one collision preview (_schedule_collision_preview).
        self._collision_timer = QTimer(self)
        self._collision_timer.setSingleShot(True)
        self._collision_timer.setInterval(COLLISION_PREVIEW_MS)
        self._collision_timer.timeout.connect(self._collision_preview_due)
        self._collision_check_error = ""
        self._collision_pairs = ()
        self.sequence = None  # Active point run: joints, names, index, repeat, phase.
        self.setWindowTitle("Ultra Control — DENSO RC7M VP-6242E" + (" [MOCK]" if mock else "")); self.resize(1450, 900)
        wheel_guard.install()  # The wheel scrolls tabs; a field changes only after a click.
        self.setStyleSheet(wheel_guard.FOCUS_STYLE)
        self._build(); self._start_worker()
        # Needs the worker for its signals; built after it.
        self.test_tab = TestTab(self)
        self.tabs.addTab(self.test_tab, "Test")
        for index, page in enumerate((self.joint_page, self.plotter, self.tool_page, self.points_page,
                                      self.poses_page, self.self_motion, self.test_tab)):
            self.tabs.tabBar().moveTab(self.tabs.indexOf(page), index)
        self.tabs.setCurrentWidget(self.joint_page)
        self.tabs.currentChanged.connect(self._tab_changed)
        self._show_last_pose()
        self.set_status("Disconnected")

    def _last_pose(self):
        """The robot's joints saved at the last shutdown, or None."""
        saved = getattr(config, "LAST_ROBOT_JOINTS", None)
        try:
            joints = [float(v) for v in saved][:6]
        except (TypeError, ValueError):
            return None
        limits = list(config.JOINT_LIMITS.values())
        if len(joints) != 6 or not all(low <= v <= high for v, (low, high) in zip(joints, limits)):
            return None
        return joints

    def _show_last_pose(self):
        """Before the controller reports, show the robot where it was at the last shutdown
        (preview only; never sent to the robot). Feedback replaces it."""
        joints = self._last_pose()
        if joints is not None:
            self.robot_view.set_current(joints)
            self._copy_joint_targets(joints)

    def _build(self):
        root = QWidget(); layout = QHBoxLayout(root); layout.setContentsMargins(8, 8, 8, 8); self.setCentralWidget(root)
        # Movable divider between the 3D view and the right-hand panel (saved as MAIN_SPLITTER_SIZES).
        self.splitter = QSplitter(Qt.Horizontal); self.splitter.setChildrenCollapsible(False)
        self.splitter.setHandleWidth(6); layout.addWidget(self.splitter)
        self.robot_view = RobotView(); self.splitter.addWidget(self.robot_view)
        side = QWidget(); side_layout = self.side_layout = QVBoxLayout(side); side_layout.setContentsMargins(0, 0, 0, 0)
        self.side = side; self.splitter.addWidget(side)
        self.splitter.setStretchFactor(0, 3); self.splitter.setStretchFactor(1, 2)
        sizes = getattr(config, "MAIN_SPLITTER_SIZES", None)
        if isinstance(sizes, list) and len(sizes) == 2 and all(isinstance(v, int) and v > 0 for v in sizes):
            self.splitter.setSizes(sizes)
        self._connection_box()
        # Each tab scrolls on its own; the tab bar and the boxes above and below stay in view.
        self.tabs = ScrollTabs(); side_layout.addWidget(self.tabs, 1)
        self._tool_box(); self._motion_box(); self._joint_box(); self._points_box(); self._poses_box()
        self.self_motion = SelfMotionTab(self); self.tabs.addTab(self.self_motion, self.tr("Self-motion"))
        self._view_settings()
        side_layout.addWidget(self.motion_box)  # Always visible below the scrolling panel.
        self._status_bar()
        # Built last: it reports through the status bar while restoring the saved drawing.
        self.plotter = PlotterTab(self)
        self.tabs.addTab(self.plotter, "Plotter")
        QTimer.singleShot(0, self._after_show)

    def _after_show(self):
        """Once the window is shown: restore the saved drawing and toolpath, then the view mode, so a
        2D fit uses the view's real size and the restored drawing."""
        if self.closing:
            return  # Closed before the first event loop pass: nothing to restore, no worker to start.
        self.plotter.restore_saved()
        self.robot_view.set_view_mode(getattr(config, "VIEW_MODE", "3d"))

    def _status_bar(self):
        """Latest message on the left; controller state and log access on the right."""
        bar = self.statusBar()
        self.recent_messages = deque(maxlen=STATUS_HISTORY)
        self.status_message = QLabel()
        self.status_message.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.status_message.setMinimumWidth(1)
        bar.addWidget(self.status_message, 1)
        # Shown only when they block a move: why the controller is not ready, and a
        # suspected self-collision of the target.
        for label in (self.readiness, self.collision_status):
            label.setWordWrap(False)
            bar.addPermanentWidget(label)
        self.readiness.setVisible(False)
        self.collision_status.setVisible(self.self_collision_guard.isChecked() and bool(
            self._collision_pairs or self._collision_check_error))
        self.controller_state = QLabel("Controller: Disconnected")
        bar.addPermanentWidget(self.controller_state)
        self.open_log = QToolButton(); self.open_log.setText("Open log folder")
        self.open_log.setToolTip(f"Full application log (10 MB max): {LOG_FILE}")
        self.open_log.clicked.connect(
            lambda: QDesktopServices.openUrl(QUrl.fromLocalFile(str(LOG_FILE.parent))))
        bar.addPermanentWidget(self.open_log)

    def _connection_box(self):
        """Row 1: Simulate / Execute. Row 2: controller address and Connect. Row 3: preset
        pose buttons (_poses_box). Row 4: Jog and the self-collision guard (_motion_box).
        Execute connects, starts RobSlave and turns the motors on; it turns yellow, with the
        reason, when any of them drops or the safety inputs block (2026-12-10)."""
        box = QGroupBox(self.tr("Connection and status")); g = QGridLayout(box)
        # Simulate (start-up default, not saved): nothing is sent to the robot; moves, runs and
        # plots are previews only. Execute: commands go to the robot.
        self.simulate_mode = ModeButton(self.tr("Simulate"), "simulate")
        self.execute_mode = ModeButton(self.tr("Execute"), "execute")
        self.simulate_mode.setToolTip("Nothing is sent to the robot: targets, points and plotter tracks are "
                                      "previewed in the 3D view; Move, Run, Plot and the Test tab are off. "
                                      "Pressing it turns the motors off and stops RobSlave.")
        self.mode_group = QButtonGroup(self); self.mode_group.setExclusive(True)
        mode_row = QHBoxLayout()
        for button in (self.simulate_mode, self.execute_mode):
            self.mode_group.addButton(button); mode_row.addWidget(button)
        self.simulate_mode.setChecked(True)
        g.addLayout(mode_row,0,0,1,5)
        self.ip = QLineEdit(config.CONTROLLER_IP); self.port = QSpinBox(); self.port.setRange(1,65535); self.port.setValue(config.CONTROLLER_PORT)
        self.port.setToolTip("Controller b-CAP port"); self.port.setAccessibleName("Port")
        self.port.setButtonSymbols(QSpinBox.NoButtons); self.ip.setMinimumWidth(90)
        self.connection_button = QPushButton("Connect")
        self.connection_button.setToolTip(self.tr("Connect for feedback only (the actual pose); Execute also "
                                                  "connects."))
        self.rate=QSpinBox(); self.rate.setRange(1,MAX_POLL_HZ); self.rate.setValue(config.POLL_HZ); self.rate.setSuffix(" Hz")
        self.rate.setToolTip(self.tr("Feedback rate: how often the controller state is read"))
        self.rate.setAccessibleName(self.tr("Feedback rate"))
        self.rate.setButtonSymbols(QSpinBox.NoButtons)
        ip_label = QLabel("IP"); ip_label.setToolTip("Controller IP address or host name")
        g.addWidget(ip_label,1,0); g.addWidget(self.ip,1,1); g.addWidget(self.port,1,2)
        g.addWidget(self.rate,1,3); g.addWidget(self.connection_button,1,4)
        # Jog: with Execute, target changes are sent straight away (Angles & target, Plotter).
        self.live_mode = QCheckBox(self.tr("Jog"))
        self.live_mode.setToolTip(self.tr(
            "Jog (with Execute): target changes on the Angles & target tab and the Plotter's paper height are "
            "sent to the robot straight away (when it is ready and still). Only on those two tabs; the target "
            "starts from the actual pose."))
        self._live_sent = None
        self._options_row = QHBoxLayout(); self._options_row.addWidget(self.live_mode)
        g.addLayout(self._options_row,3,0,1,5)  # The self-collision guard joins it (_motion_box).
        self._connection_grid = g  # The preset pose buttons join it (_poses_box).
        self._robot_step = None  # Execute / Simulate: ("on" | "off", step requested, time) while switching.
        self.mode_group.buttonToggled.connect(self._mode_changed)
        self.execute_mode.clicked.connect(self.enable_robot)
        self.simulate_mode.clicked.connect(self.disable_robot)
        self.live_mode.toggled.connect(self._jog_changed)
        self.rate.valueChanged.connect(self.rate_requested.emit)
        # Always visible above the scrolling panel.
        self.side_layout.insertWidget(0, box); self.connection_button.clicked.connect(self.toggle_connection)

    def _tool_box(self):
        box = QWidget(); g = QGridLayout(box)
        hint = QLabel("Tool head position on the J6 flange (flange frame)."); hint.setWordWrap(True)
        g.addWidget(hint, 3, 0, 1, 2)
        g.setRowStretch(4, 1); g.setColumnStretch(2, 1)
        # Shown on the Angles & target tab (_cartesian_controls).
        self.cartesian_reference = QComboBox()
        self.cartesian_reference.addItem(self.tr("TCP"), True)
        self.cartesian_reference.addItem(self.tr("Flange"), False)
        self.cartesian_reference.setCurrentIndex(0 if getattr(config, "CARTESIAN_TARGET_AT_TOOL", True) else 1)
        self.cartesian_reference.setAccessibleName(self.tr("Cartesian point"))
        self.cartesian_reference.setToolTip(
            "TCP: X/Y/Z and inverse kinematics use the tool centre point (the pen tip, Tool tab). "
            "Flange: they use the J6 flange. Both in robot coordinates; moves are always sent as "
            "joint angles.")
        offset = getattr(config, "TOOL_OFFSET_MM", [0.0, 100.0, 50.0])
        self.tool_offset = []
        for i, (axis, value) in enumerate(zip("XYZ", offset)):
            spin = QDoubleSpinBox(); spin.setRange(-500, 500); spin.setDecimals(1); spin.setSuffix(" mm")
            spin.setValue(float(value)); spin.setAccessibleName(f"Tool offset {axis}")
            spin.setToolTip(f"Tool head position along the J6 flange {axis} axis.")
            g.addWidget(QLabel(f"Tool {axis}"), i, 0); g.addWidget(spin, i, 1)
            self.tool_offset.append(spin)
        self.tool_page = box
        self.tabs.addTab(box, self.tr("Tool"))
        self.robot_view.set_tool(self.tool_offset_mm(), self.cartesian_at_tool())
        self.cartesian_reference.currentIndexChanged.connect(self._tool_changed)
        for spin in self.tool_offset:
            spin.valueChanged.connect(self._tool_changed)

    def tool_offset_mm(self):
        return [spin.value() for spin in self.tool_offset]

    def cartesian_at_tool(self):
        """True: Cartesian targets are the tool head; False: the J6 flange."""
        return bool(self.cartesian_reference.currentData())

    def set_cartesian_at_tool(self, at_tool):
        self.cartesian_reference.setCurrentIndex(0 if at_tool else 1)

    def _tool_changed(self, *_):
        # Keep the joint target; only the Cartesian reference point moves.
        self.robot_view.set_tool(self.tool_offset_mm(), self.cartesian_at_tool())
        self._sync_xyz_from_target()
        self._show_actual_rows()
        self._schedule_points_view()
        if hasattr(self, "plotter"):
            self.plotter.invalidate_track()

    def _joint_box(self):
        box=QWidget(); g=QGridLayout(box); self.joint_spins=[]; self.joint_sliders=[]; self.actual_joint=[]
        self.axis_rows = []; self.joint_rows = []
        self.copy_actual = QToolButton(); self.copy_actual.setText("↺")
        self.copy_actual.setToolTip(self.tr("Copy actual → target: set every joint target to the actual angle"))
        self.copy_actual.setAccessibleName("Copy actual to target")
        self.copy_actual.clicked.connect(self.copy_actual_targets)
        g.addWidget(AxisHeader(self.tr("Joints"), button=self.copy_actual),0,0,1,6)
        for i,(low,high) in enumerate(config.JOINT_LIMITS.values()):
            # Wheel: Ctrl 0.1°, Shift 5°; the slider has 0.1° steps.
            row = AxisRow(f"J{i+1}", low, high, decimals=2, suffix=" °", scale=10,
                          small_step=0.1, big_step=5.0, limit_suffix="°", steps=JOG_STEPS)
            self.axis_rows.append(row)
            spin, slider = row.spin, row.slider
            slider.setValue(round(spin.value()*10)); self.joint_sliders.append(slider)
            slider.valueChanged.connect(lambda value,s=spin: s.setValue(value/10)); spin.valueChanged.connect(lambda value,s=slider: self._sync_slider(s,value))
            spin.valueChanged.connect(lambda _value, index=i: self.target_changed(index)); self.joint_spins.append(spin); self.actual_joint.append(row.actual)
            row.reset_requested.connect(lambda r=row: r.actual_value is not None and r.spin.setValue(r.actual_value))
            row.step_requested.connect(lambda step, r=row: self.jog_step(r, step))
            self.joint_rows.append(row)
            g.addWidget(row,i+1,0,1,6)
        self._cartesian_controls(g)
        for row in self.axis_rows:
            for button in row.step_buttons:
                button.setToolTip(button.toolTip() + JOG_HELP)
        g.setRowStretch(15, 1)
        self.joint_page = box
        self.tabs.addTab(box, self.tr("Angles && target"))
        self.robot_view.set_target([spin.value() for spin in self.joint_spins])
        self._sync_xyz_from_target()
        self._schedule_collision_preview()  # After the window is shown: builds the checker on first use.

    def _motion_box(self):
        """Motion settings shared by the Angles & target and Points tabs."""
        self.motion_box=QGroupBox(self.tr("Motion")); g=QGridLayout(self.motion_box); g.setColumnStretch(1, 1)
        self.path_type=QComboBox()
        for label, value in PATH_TYPES: self.path_type.addItem(self.tr(label), value)
        index=self.path_type.findData(getattr(config, "PATH_TYPE", "joint"))
        self.path_type.setCurrentIndex(max(0, index))
        self.path_type.setToolTip(
            "Joint (arc): every joint moves together; the tool follows a curve.\n"
            "Linear: the controller moves its active tool point in a straight line "
            "(J6 flange with controller Tool0, not this app's tool offset). "
            "Can be rejected near singularities or joint limits.")
        g.addWidget(QLabel(self.tr("Interpolation")),0,0); g.addWidget(self.path_type,0,1)
        self.path_type.setMinimumContentsLength(6)
        self.path_type.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.speed=QDoubleSpinBox(); self.speed.setRange(.1,config.MAX_MOTION_SPEED_PERCENT); self.speed.setValue(config.DEFAULT_SPEED_PERCENT); self.speed.setSuffix(" %")
        motion_row = FlowLayout()
        self.execute=QPushButton("Simulate")
        # Simulate / Execute / Stop: the same width whatever the text.
        self.execute.setFixedWidth(max(self.execute.fontMetrics().horizontalAdvance(text)
                                       for text in ("Simulate", "Execute", "Stop")) + 36)
        g.addWidget(self.execute,0,2)
        self._preview_move = None  # Simulate: the target preview playing the move.
        self._preview_timer = QTimer(self); self._preview_timer.setInterval(30)
        self._preview_timer.timeout.connect(self._preview_step)
        self.acceleration=QSpinBox(); self.acceleration.setRange(0,100); self.acceleration.setSuffix(" %")
        self.acceleration.setSpecialValueText("Auto (speed²/100)")
        self.acceleration.setValue(int(getattr(config, "ACCELERATION_PERCENT", 50)))
        self.acceleration.setToolTip(
            "External acceleration and deceleration for every move, sent with the speed.\n"
            "Auto (0): the controller's default, speed² / 100 — only 1% at 10% speed, which makes\n"
            "short moves very slow. Measured: an 8-move plotter curve at 10% speed took 3.05 s on Auto\n"
            "and 0.78 s at 50%. Higher values make starts and stops more abrupt.")
        self.acceleration.setMinimumWidth(80)  # "Auto (speed²/100)" is cut off when narrow.
        self.readiness=QLabel("", self)  # Status bar (_status_bar), shown when the controller is not ready.
        self.self_collision_guard = QCheckBox(self.tr("Self-collision guard"))
        self.self_collision_guard.setChecked(config.SELF_COLLISION_GUARD_ENABLED)
        self.self_collision_guard.setToolTip(
            "Block suspected self-collisions using padded convex link envelopes and a sampled joint path. "
            "Adjacent links, tooling and surroundings are excluded; controller motion may differ. "
            "This is an additional, approximate model check, not a safety guarantee.")
        self.self_collision_guard.toggled.connect(self._collision_guard_changed)
        motion_row.addWidget(labelled(self.tr("Speed"), self.speed))
        motion_row.addWidget(labelled(self.tr("Acceleration"), self.acceleration))
        self.high_path_accuracy = QCheckBox(self.tr("High path accuracy"))
        self.high_path_accuracy.setChecked(bool(getattr(config, "HIGH_PATH_ACCURACY", False)))
        self.high_path_accuracy.setToolTip(
            "DENSO high path accuracy (RobSlave SetHighPathAccuracy): the controller follows the "
            "programmed path more closely at speed.\nSwitched before the next move or run, with the arm "
            "still. Measured at 25%: a 90° blended corner passed 5.3 mm from the corner instead of "
            "5.8 mm.\nThe effect on curves and on plot time is not measured yet; the plot time estimate "
            "does not include it.")
        motion_row.addWidget(self.high_path_accuracy)
        self._options_row.addWidget(self.self_collision_guard); self._options_row.addStretch()  # Every tab.
        g.addLayout(motion_row,1,0,1,3)
        self.collision_status = QLabel(self)  # Status bar, shown when the guard blocks the target.
        self.execute.clicked.connect(self.move_or_stop)

    def _points_box(self):
        """The Points tab (points_tab.py). The widgets tests and the run engine use are also
        attributes of the window."""
        tab = self.points_tab = PointsTab(self)
        self.points_page = tab
        self.points_table = tab.table
        self.points_view_timer = tab.view_timer
        self.add_point, self.update_point = tab.add_button, tab.update_button
        self.preview_point, self.delete_point = tab.preview_button, tab.delete_button
        self.point_up, self.point_down = tab.up_button, tab.down_button
        self.go_point, self.run_points, self.cycle_points = tab.go_button, tab.run_button, tab.cycle_button
        self.sequence_status = tab.status
        self.tabs.addTab(tab, self.tr("Points"))

    def _poses_box(self):
        """Poses tab: four named joint poses, each set from the target or the actual pose.
        Their buttons sit under Simulate / Execute, so they work from every tab."""
        page = QWidget(); v = QVBoxLayout(page)
        note = QLabel(self.tr("Preset poses (joint angles). The pose buttons under Simulate / Execute go to "
                              "them: green in Simulate (moves the target), red in Execute (moves the robot)."))
        note.setWordWrap(True); note.setStyleSheet("color:#777"); v.addWidget(note)
        saved = getattr(config, "PRESET_POSES", None)
        saved = saved if isinstance(saved, list) else []
        self.pose_names, self.pose_spins, self.pose_buttons = [], [], []
        self._pose_actual_buttons = []
        buttons = QHBoxLayout()
        for index in range(PRESET_POSE_COUNT):
            entry = saved[index] if index < len(saved) and isinstance(saved[index], dict) else {}
            joints = entry.get("joints")
            try:
                joints = [float(v) for v in joints][:6] if joints is not None else None
            except (TypeError, ValueError):
                joints = None
            box = QGroupBox(self.tr("Pose {n}").format(n=index + 1)); g = QGridLayout(box)
            name = QLineEdit(str(entry.get("name") or self.tr("Pose {n}").format(n=index + 1)))
            name.setAccessibleName(f"Pose {index + 1} name"); name.setMaxLength(24)
            from_target = QPushButton(self.tr("From target"))
            from_target.setToolTip(self.tr("Set this pose to the target's joint angles."))
            from_actual = QPushButton(self.tr("From actual"))
            from_actual.setToolTip(self.tr("Set this pose to the robot's actual joint angles."))
            self._pose_actual_buttons.append(from_actual)
            g.addWidget(QLabel(self.tr("Name")), 0, 0); g.addWidget(name, 0, 1, 1, 3)
            g.addWidget(from_target, 0, 4); g.addWidget(from_actual, 0, 5)
            spins = []
            for j, (low, high) in enumerate(config.JOINT_LIMITS.values()):
                spin = QDoubleSpinBox(); spin.setRange(low, high); spin.setDecimals(2); spin.setSuffix(" °")
                spin.setButtonSymbols(QDoubleSpinBox.NoButtons); spin.setAccessibleName(f"Pose {index + 1} J{j + 1}")
                spin.setValue(joints[j] if joints else 0.0)
                g.addWidget(QLabel(f"J{j + 1}"), 1 + j // 3, (j % 3) * 2)
                g.addWidget(spin, 1 + j // 3, (j % 3) * 2 + 1)
                spins.append(spin)
            v.addWidget(box)
            button = QPushButton()  # Coloured by _paint_move_buttons.
            button.setMinimumWidth(40)
            button.setProperty("defined", joints is not None)
            buttons.addWidget(button, 1)
            self.pose_names.append(name); self.pose_spins.append(spins); self.pose_buttons.append(button)
            name.textChanged.connect(lambda *_, i=index: self._refresh_pose_button(i))
            for spin in spins:
                spin.valueChanged.connect(lambda *_, i=index: self._pose_edited(i))
            from_target.clicked.connect(lambda _=False, i=index: self.set_pose(i, [s.value() for s in self.joint_spins]))
            from_actual.clicked.connect(lambda _=False, i=index: self.snapshot is not None and
                                        self.set_pose(i, self.snapshot.joints[:6]))
            button.clicked.connect(lambda _=False, i=index: self.go_to_pose(i))
            self._refresh_pose_button(index)
        v.addStretch()
        self._connection_grid.addLayout(buttons, 2, 0, 1, 5)  # Under Simulate / Execute and the IP.
        self.poses_page = page
        self.tabs.addTab(page, self.tr("Poses"))

    def _pose_edited(self, index):
        self.pose_buttons[index].setProperty("defined", True)
        self._refresh_pose_button(index)

    def _refresh_pose_button(self, index):
        button, name = self.pose_buttons[index], self.pose_names[index].text().strip()
        button.setText(name or self.tr("Pose {n}").format(n=index + 1))
        if button.property("defined"):
            angles = ", ".join(f"{s.value():.1f}" for s in self.pose_spins[index])
            button.setToolTip(self.tr("Go to {name}: J1–J6 {angles} °. Simulate sets the target; Jog and Execute "
                                      "move the robot (Interpolation and Speed in the Motion box).").format(name=button.text(),
                                                                                              angles=angles))
        else:
            button.setToolTip(self.tr("Not set yet: set it on the Poses tab."))
        if hasattr(self, "test_tab"):  # Built: refresh the enabled state.
            self._update_controls()

    def set_pose(self, index, joints):
        for spin, value in zip(self.pose_spins[index], joints):
            with QSignalBlocker(spin):
                spin.setValue(float(value))
        self._pose_edited(index)
        self.message(f"Pose {self.pose_buttons[index].text()} set to "
                     f"{[round(float(v), 2) for v in joints[:6]]}")

    def preset_poses(self):
        """[{"name", "joints" or None}] for settings.json."""
        return [{"name": name.text().strip(),
                 "joints": [round(s.value(), 3) for s in spins] if button.property("defined") else None}
                for name, spins, button in zip(self.pose_names, self.pose_spins, self.pose_buttons)]

    def go_to_pose(self, index):
        if not self.pose_buttons[index].property("defined"):
            return
        self.move_to_joints([s.value() for s in self.pose_spins[index]], f"Pose {self.pose_buttons[index].text()}")

    # ----- Points: the tab does the work (points_tab.py) -----
    def points(self):
        return self.points_tab.points()

    def _append_point(self, name, xyz, row=None):
        return self.points_tab.append_point(name, xyz, row)

    def _selected_point_row(self):
        return self.points_tab.selected_row()

    def add_point_from_target(self):
        self.points_tab.add_from_target()

    def delete_selected_point(self):
        self.points_tab.delete_selected()

    def move_selected_point(self, step):
        self.points_tab.move_selected(step)

    def preview_selected_point(self):
        self.points_tab.preview_selected()

    def _solve_points(self, points, seed):
        return self.points_tab.solve_points(points, seed)

    def _run_seed(self):
        return self.points_tab.run_seed()

    def _schedule_points_view(self, *_):
        if hasattr(self, "points_tab"):
            self.points_tab.schedule_view()

    def refresh_points_view(self):
        self.points_tab.refresh_view()

    def show_simulated_pose(self, joints):
        """A simulation's pose (Simulate moves, Points, Self-motion, plotter Simulate) in the
        Angles & target joint and X/Y/Z values while it plays. Display only: nothing is sent,
        Jog does not follow, and end_simulated_pose() puts the target back."""
        if self._simulated_target is None:
            self._simulated_target = [s.value() for s in self.joint_spins]
        self.robot_view.set_target(list(joints))  # Unrounded: the 3D view follows the exact pose.
        for spin, slider, value in zip(self.joint_spins, self.joint_sliders, joints):
            with QSignalBlocker(spin):
                spin.setValue(float(value))
            self._sync_slider(slider, spin.value())
        self._sync_xyz_from_target()

    def end_simulated_pose(self):
        """A simulation ended: Angles & target and the target robot show the target again."""
        saved, self._simulated_target = self._simulated_target, None
        if saved is not None:
            for spin, slider, value in zip(self.joint_spins, self.joint_sliders, saved):
                with QSignalBlocker(spin):
                    spin.setValue(value)
                self._sync_slider(slider, spin.value())
        self.robot_view.set_target([s.value() for s in self.joint_spins])
        if saved is not None:
            self._sync_xyz_from_target()

    def _show_joint_target(self, joints):
        """Show joint targets without changing the selected restriction."""
        for spin, slider, value in zip(self.joint_spins, self.joint_sliders, joints):
            with QSignalBlocker(spin):
                spin.setValue(value)
            self._sync_slider(slider, spin.value())
        self.robot_view.set_target([s.value() for s in self.joint_spins])
        self._sync_xyz_from_target()
        self._schedule_collision_preview()
        self._update_controls()
        self._live_sync()

    def _collision_guard_changed(self, enabled):
        LOG.info("Self-collision guard %s", "on" if enabled else "off")
        self._refresh_collision_preview()
        if hasattr(self, "plotter"):
            self.plotter.collision_guard_changed(enabled)
        self.collision_guard_requested.emit(enabled)
        self._update_controls()

    def collision_checker(self):
        """The self-collision checker, built on first use (setup takes about 0.4 s); None, with
        the reason in _collision_setup_error, when its geometry is unavailable."""
        if self._collision_checker is None and not self._collision_setup_error:
            from ..robot.collision import SelfCollisionChecker
            try:
                self._collision_checker = SelfCollisionChecker(self.robot_view.model)
            except Exception as exc:
                self._collision_setup_error = str(exc)
            else:
                self.worker.collision_checker = self._collision_checker
        return self._collision_checker

    def _schedule_collision_preview(self):
        """Target changes (slider drags) refresh the collision preview at most every 50 ms."""
        if not self._collision_timer.isActive():
            self._collision_timer.start()

    def _flush_collision_preview(self):
        """Bring the preview up to date before anything that depends on it (sending a move)."""
        if self._collision_timer.isActive():
            self._refresh_collision_preview()
            self._update_controls()

    def _collision_preview_due(self):
        if self.closing:
            return
        self._refresh_collision_preview()
        self._update_controls()

    def _refresh_collision_preview(self):
        self._collision_timer.stop()
        self._collision_pairs = ()
        self._collision_check_error = ""
        if self.self_collision_guard.isChecked():
            try:
                checker = self.collision_checker()
                if checker is None:
                    raise ValueError(self._collision_setup_error or "Collision geometry unavailable")
                self._collision_pairs = checker.collisions([spin.value() for spin in self.joint_spins])
            except Exception as exc:
                self._collision_check_error = str(exc)
            if self._collision_check_error:
                text = f"Move blocked: collision check unavailable ({self._collision_check_error})"
            elif self._collision_pairs:
                pairs = ", ".join(f"{a} / {b}" for a, b in self._collision_pairs)
                text = f"Move blocked: possible self-collision ({pairs})"
            else:
                text = "Target envelopes clear; path checked before Move. Tool / surroundings excluded."
        else:
            text = "Self-collision guard off."
        blocked = bool(self._collision_pairs or self._collision_check_error)
        self.collision_status.setText(text)
        self.collision_status.setStyleSheet("color: #e45b4a" if blocked else "")
        self.collision_status.setToolTip(text)
        self.collision_status.setVisible(blocked)
        self.robot_view.set_target_collisions({link for pair in self._collision_pairs for link in pair})

    def _cartesian_controls(self, g):
        self.xyz=[]; self.xyz_sliders=[]; self.xyz_rows=[]
        g.addWidget(AxisHeader(self.tr("Cartesian")),7,0,1,6)
        g.addWidget(AxisHeader(self.tr("Point"), self.cartesian_reference),8,0,1,6)
        for i,(axis,lo,hi) in enumerate((("X",-650,650),("Y",-650,650),("Z",-650,900))):
            # Wheel: Ctrl 1 mm, Shift 10 mm.
            row = AxisRow(axis, lo, hi, decimals=1, suffix=" mm", scale=1, small_step=1.0, big_step=10.0,
                          steps=JOG_STEPS)
            self.axis_rows.append(row)
            spin, slider = row.spin, row.slider
            self.xyz_sliders.append(slider)
            slider.valueChanged.connect(lambda value,s=spin: s.setValue(float(value)))
            spin.valueChanged.connect(lambda value,s=slider: self._sync_cartesian_slider(s,value))
            spin.valueChanged.connect(self.cartesian_changed); self.xyz.append(spin)
            row.reset_requested.connect(lambda r=row: r.actual_value is not None and r.spin.setValue(r.actual_value))
            row.step_requested.connect(lambda step, r=row: self.jog_step(r, step))
            self.xyz_rows.append(row)
            g.addWidget(row,i+9,0,1,6)
        self.axis_down=QComboBox(); self.axis_down.addItems([self.tr(text) for text in ORIENTATIONS]); self.axis_down.currentIndexChanged.connect(self.cartesian_changed)
        with QSignalBlocker(self.axis_down):
            self.axis_down.setCurrentIndex(config.TOOL_DOWN_AXIS)
        self.axis_down.setToolTip(
            "Keeps the chosen tool axis pointing straight down: X/Y/Z edits solve all joints, and "
            "J1–J3 edits turn the wrist (J4–J6) to keep it. Editing J4–J6 turns the restriction off.")
        g.addWidget(AxisHeader(self.tr("Orientation"), self.axis_down),12,0,1,6)

    def selected_down_axis(self):
        return (None, 2, 0, 1)[self.axis_down.currentIndex()]

    def _view_settings(self):
        """The View panel over the 3D view: item styles and panel state from settings.json
        (the older separate SHOW_* / LEGEND_HIDDEN / opacity keys on first start)."""
        view = self.robot_view
        view.panel.load(load_styles(getattr(config, "VIEW_ITEMS", None), legacy=config),
                        load_panel(getattr(config, "VIEW_PANEL", None), legacy=config))
        view.apply_all_styles()

    def _acceleration_changed(self, value):
        # Applied when the next move or run sets the external speed.
        self.acceleration_requested.emit(float(value) if value else None)

    def _path_accuracy_changed(self, enabled):
        LOG.info("High path accuracy %s (switched before the next move)", "on" if enabled else "off")
        self.path_accuracy_requested.emit(bool(enabled))

    def _start_worker(self):
        self.thread=QThread(self); self.worker=RobotWorker(
            self.client, self._collision_checker, self.self_collision_guard.isChecked()); self.worker.moveToThread(self.thread)
        self.collision_guard_requested.connect(self.worker.set_collision_guard)
        self.acceleration_requested.connect(self.worker.set_acceleration)
        self.prechecked_requested.connect(self.worker.set_prechecked)
        self.spline_prepare_requested.connect(self.worker.prepare_spline)
        self.acceleration.valueChanged.connect(self._acceleration_changed)
        self._acceleration_changed(self.acceleration.value())
        self.path_accuracy_requested.connect(self.worker.set_high_path_accuracy)
        self.high_path_accuracy.toggled.connect(self._path_accuracy_changed)
        self._path_accuracy_changed(self.high_path_accuracy.isChecked())
        self.move_requested.connect(self.worker.prepare_move, Qt.DirectConnection)
        self.blend_move_requested.connect(self.worker.prepare_move, Qt.DirectConnection)
        self.queue_move_requested.connect(self.worker.prepare_move, Qt.DirectConnection)
        self.blend_move_requested.connect(self.worker.move)
        self.queue_move_requested.connect(self.worker.queue_move)
        self.halt_requested.connect(self.worker.cancel_pending_move, Qt.DirectConnection)
        self.shutdown_requested.connect(self.worker.cancel_pending_move, Qt.DirectConnection)
        worker = self.worker
        self.connect_requested.connect(worker.connect_robot)
        self.disconnect_requested.connect(worker.disconnect_robot)
        self.rate_requested.connect(worker.set_poll_hz)
        self.robs_slave_requested.connect(worker.set_robs_slave)
        self.motor_requested.connect(worker.set_motors)
        self.move_requested.connect(worker.move)
        self.halt_requested.connect(worker.halt)
        self.shutdown_requested.connect(worker.shutdown)
        worker.status.connect(self.set_status)
        worker.state.connect(self.show_state)
        worker.stale.connect(self.clear_state)
        worker.message.connect(self.message)
        worker.request_finished.connect(self.move_done)
        worker.move_result.connect(self.move_result)
        worker.robs_slave_finished.connect(self.slave_done)
        worker.motor_finished.connect(self.motor_done)
        # No finished -> worker.deleteLater: it destroys the Python-wrapped worker on the worker
        # thread, which can deadlock against the GUI thread (Qt's signal lock vs the GIL). The
        # window keeps the worker; it is freed on the GUI thread with the window.
        self.thread.start()

    def _show_actual_rows(self):
        """The live robot's joints and Cartesian point in the rows (actual box, slider mark)."""
        joints = self.snapshot.joints if self.have_state and self.snapshot else None
        for index, row in enumerate(self.joint_rows):
            row.set_actual(None if joints is None else joints[index])
        point = None if joints is None else self.robot_view.current_tcp_mm()
        for index, row in enumerate(self.xyz_rows):
            row.set_actual(None if point is None else point[index])
        if hasattr(self, "plotter"):
            tip = None if joints is None else self.robot_view.current_pose(
                self.robot_view.tool_offset)[2, 3] * 1000.0
            self.plotter.z_row.set_actual(tip)

    def _sync_slider(self, slider, value):
        with QSignalBlocker(slider): slider.setValue(round(value*10))
    def _sync_cartesian_slider(self, slider, value):
        with QSignalBlocker(slider): slider.setValue(round(value))
    def _sync_xyz_from_target(self):
        self.editing_xyz = True
        try:
            for spin, value in zip(self.xyz, self.robot_view.target_tcp_mm()):
                spin.setValue(float(value))
        finally:
            self.editing_xyz = False

    def target_changed(self, joint=None):
        """A joint target changed (`joint`: 0-based index of the edited joint, None when the
        targets were copied from the robot or a pose).
        With a restriction, J1–J3 edits turn the wrist to keep it; other edits turn it off.
        Copied targets keep the restriction when their pose already satisfies it."""
        axis = self.selected_down_axis()
        if axis is not None and joint is None:
            error = tool_axis_error(self.robot_view.model, [s.value() for s in self.joint_spins], axis)
            if error > RESTRICTION_TOLERANCE_DEG:
                self.message(f"{self.axis_down.currentText()} does not hold for the copied pose "
                             f"({error:.1f}° off); orientation set to Free")
                axis = None
        elif axis is not None and joint < 3:
            wrist, error = keep_axis_down(self.robot_view.model, [s.value() for s in self.joint_spins], axis,
                                          [config.JOINT_LIMITS[f"J{i}"] for i in (4, 5, 6)])
            if error <= RESTRICTION_TOLERANCE_DEG:
                for spin, slider, value in zip(self.joint_spins[3:], self.joint_sliders[3:], wrist):
                    with QSignalBlocker(spin):
                        spin.setValue(value)
                    self._sync_slider(slider, spin.value())
            else:
                self.message(f"{self.axis_down.currentText()} cannot be kept within the wrist limits "
                             f"({error:.1f}° off); orientation set to Free")
                axis = None
        else:
            axis = None
        if axis is None:
            with QSignalBlocker(self.axis_down):
                self.axis_down.setCurrentIndex(0)
        self.robot_view.set_target([s.value() for s in self.joint_spins])
        self._sync_xyz_from_target()
        self._schedule_collision_preview()
        self._update_controls()
        self._live_sync()

    def _copy_joint_targets(self, joints):
        for spin, slider, value in zip(self.joint_spins, self.joint_sliders, joints):
            with QSignalBlocker(spin):
                spin.setValue(value)
            self._sync_slider(slider, spin.value())
        self.target_changed()

    def cartesian_changed(self):
        if self.editing_xyz:return
        joints, solution=self.robot_view.solve_target_xyz_mm([x.value() for x in self.xyz], self.selected_down_axis())
        for spin,slider,value in zip(self.joint_spins,self.joint_sliders,joints):
            with QSignalBlocker(spin):spin.setValue(value)
            self._sync_slider(slider, spin.value())
        # Frequent while dragging sliders: shown in the status bar, kept out of the log file.
        if not solution.converged:
            self.message(f"Closest IK target: {solution.position_error*1000:.1f} mm residual", logging.DEBUG)
        self._schedule_collision_preview()
        self._update_controls()
        self._live_sync()
    def toggle_connection(self):
        if self.state == "Connected":
            self.disconnect_robot()
        elif self.state in ("Disconnected", "Error"):
            self.connect_robot()
    def connect_robot(self): self.clear_state();self.set_status("Connecting");self.connect_requested.emit(self.ip.text().strip(),self.port.value(),self.rate.value())
    def disconnect_robot(self): self.set_status("Disconnecting");self.disconnect_requested.emit()
    def request_slave(self, enabled):
        self.start_pending=True;self._update_controls();self.robs_slave_requested.emit(enabled)
    def request_motor(self,on):
        self.motor_pending=True;self._update_controls();self.motor_requested.emit(on)
    def move_or_stop(self):
        self._flush_collision_preview()
        plotter = getattr(self, "plotter", None)
        if self.tabs.currentWidget() is self.self_motion:
            self.self_motion.start_or_stop()
            self._update_controls()
            return
        if plotter is not None and self.tabs.currentWidget() is plotter:
            moving = bool(self.snapshot and self.snapshot.motion and self.snapshot.motion.moving)
            if not plotter.plotting and (self.sequence is not None or self.move_pending or moving):
                # A point run, move or jog started elsewhere shows Stop here too: stop it
                # (it used to start a plot instead; code review 2026-12-10).
                self.stop()
            elif self._preview_move is not None:
                self._stop_preview()  # Go to start playing in Simulate.
            elif plotter.sim is not None or self.simulate_mode.isChecked():
                plotter.simulate_or_stop()
            else:
                plotter.plot_or_stop()
            self._update_controls()
            return
        if self._preview_move is not None:
            self._stop_preview()
        elif self.sequence is not None or self.move_pending or (
                self.snapshot and self.snapshot.motion and self.snapshot.motion.moving):
            self.stop()
        elif self.simulate_mode.isChecked():
            self._start_preview()
        else:
            self.execute_target()

    def jog_step(self, row, step):
        """A jog step button (+10, +1, −1, −10 mm or °) on a joint or X/Y/Z row.
        Simulate: only the target moves. Jog: the target moves and is sent straight away.
        Execute: the robot moves by the step from where it is (the targets are first set to
        the actual pose, so other unsent target changes are dropped)."""
        if self._sends_moves():
            if not self._robot_can_take("Jog step"):
                return
            self._copy_joint_targets(self.snapshot.joints)
        base = row.spin.value()
        row.spin.setValue(base + step)  # Clamped to the row's limits.
        if abs(row.spin.value() - base) < 1e-9:
            self.message(f"{row.name_label.text()} is at its limit")
            return
        if self._sends_moves():
            self._send_target("Jog step")

    def move_to_joints(self, joints, what):
        """Go to a joint pose (preset pose buttons). Simulate: the target travels there.
        Jog: the target is set and sent straight away. Execute: the robot moves there."""
        if self._sends_moves() and not self._robot_can_take(what):
            return
        previous = [s.value() for s in self.joint_spins]
        if self._preview_move is not None:
            self._stop_preview()
        self._copy_joint_targets(joints)
        if self.simulate_mode.isChecked():
            # Travel from the previous target, as the arm would (Interpolation and Speed).
            self._start_preview(start=previous, what=what)
            return
        if self._sends_moves():
            self._send_target(what)
        else:
            self.message(f"{what}: target set")

    def _sends_moves(self):
        """Execute without Jog: buttons send their own move (with Jog, target changes are sent)."""
        return self.execute_mode.isChecked() and not self.live_mode.isChecked()

    def _robot_can_take(self, what):
        """Execute mode: True when a move can be sent now; otherwise says why."""
        moving = bool(self.snapshot and self.snapshot.motion and self.snapshot.motion.moving)
        plotting = hasattr(self, "plotter") and self.plotter.plotting
        if self.sequence is not None or self.move_pending or moving or plotting:
            self.message(f"{what} ignored: the robot is moving; wait or Stop")
            return False
        if not getattr(self, "_can_run", False) or self.snapshot is None:
            self.message(f"{what} ignored: the robot is not ready ({self.readiness.text() or 'no feedback'})")
            return False
        return True

    def _send_target(self, what):
        self._flush_collision_preview()
        if self.self_collision_guard.isChecked() and (self._collision_pairs or self._collision_check_error):
            self.message(f"{what} not sent: {self.collision_status.text()}")
            return
        self._request_move(tuple(s.value() for s in self.joint_spins), what)

    def _request_move(self, joints, what):
        """Send a joint move to the robot with the Motion box's Interpolation and Speed."""
        LOG.info("%s: target %s, %s, speed %g%%", what, [round(j, 2) for j in joints],
                 self.path_type.currentData(), self.speed.value())
        self.move_pending = True
        self._update_controls()
        self.move_requested.emit(joints, self.speed.value(), self.path_type.currentData())

    def execute_target(self):
        if self.execute.isEnabled():
            self._request_move(tuple(s.value() for s in self.joint_spins), "Move requested")
    def stop(self):
        self.stop_sequence("stopped by user")
        LOG.info("Stop requested by user")
        self.halt_requested.emit()
    def copy_actual_targets(self):
        if self.snapshot:
            self._copy_joint_targets(self.snapshot.joints)
    @Slot(str)
    def set_status(self,status):
        self.state=status;self.controller_state.setText(f"Controller: {status}")
        self.message(f"Controller {status.lower()}", logging.WARNING if status == "Error" else logging.INFO)
        if status != "Connected":
            self.stop_sequence(f"stopped: controller {status.lower()}")
        self._advance_robot_step()
        self._update_controls()
    @Slot(object)
    def show_state(self,state):
        self.snapshot=state;self.have_state=True; self.robot_view.set_current(state.joints)
        if hasattr(self, "plotter"):
            self.plotter.record_actual(state.joints)
        self._show_actual_rows()
        if not self.targets_initialized:
            self._copy_joint_targets(state.joints)
            self.targets_initialized=True
            self._schedule_points_view()  # Solve points from the live pose, as a run does.
        m=state.motion
        self.readiness.setText(m.reason if m else "No motion readiness data")
        self._advance_robot_step();self._update_controls()
        self._live_sync()
        self.readiness.setToolTip(self.readiness.text())
        self.readiness.setVisible(not (m and (m.can_execute or m.moving)))
        self._run_feedback(state, m)
    @Slot(str)
    def clear_state(self, reason="controller feedback lost"):
        self.stop_sequence(f"stopped: {reason}")
        self.have_state=False;self.snapshot=None;self.targets_initialized=False;self.readiness.setText("No current readiness data");self.readiness.setVisible(False);self._show_actual_rows();self._update_controls()
    @Slot(str)
    def message(self, text, level=None):
        """Show the latest message in the status bar and write it to the log file."""
        if level is None:
            level = logging.WARNING if WARNING_WORDS.search(text) else logging.INFO
        LOG.log(level, text)
        stamped = f"{time.strftime('%H:%M:%S')}  {text}"
        self.recent_messages.append(stamped)
        self.status_message.setText(stamped)
        self.status_message.setStyleSheet("color: #e45b4a" if level >= logging.WARNING else "")
        self.status_message.setToolTip("Recent messages:\n" + "\n".join(self.recent_messages))
    def show_progress(self, text):
        """A progress text in the status bar, not logged (it changes many times a second)."""
        self.status_message.setText(f"{time.strftime('%H:%M:%S')}  {text}")
        self.status_message.setStyleSheet("")

    @Slot()
    def move_done(self):
        self.move_pending=False;self._update_controls()
        self._continue_chain()
        self._live_sync()
    @Slot()
    def slave_done(self):self.start_pending=False;self._update_controls()
    @Slot()
    def motor_done(self):self.motor_pending=False;self._update_controls()
    def _live_tab(self):
        page = self.tabs.currentWidget()
        return page is not None and page in (getattr(self, "joint_page", None), getattr(self, "plotter", None))

    def _tab_changed(self, *_):
        if self.self_motion.running and self.tabs.currentWidget() is not self.self_motion:
            self.self_motion.stop("stopped: tab changed")
        if self.live_mode.isChecked() and not self._live_tab():
            self.live_mode.setChecked(False)  # Jog only on Angles & target and Plotter.
        self._update_controls()

    def _mode_changed(self, button, checked):
        if not checked:
            return
        if button is self.simulate_mode and self.live_mode.isChecked():
            self.live_mode.setChecked(False)  # Jog needs Execute.
        self.message("Execute mode: commands are sent to the robot" if button is self.execute_mode else
                     "Simulate mode: nothing is sent to the robot")
        self._update_controls()

    def _jog_changed(self, checked):
        if checked:
            # Start from where the robot is, so turning Jog on does not move it.
            if self.snapshot is not None:
                self._live_sent = tuple(round(float(v), 2) for v in self.snapshot.joints[:6])
                self._copy_joint_targets(self.snapshot.joints)
            self._live_sent = tuple(round(v, 2) for v in (s.value() for s in self.joint_spins))
            self.message("Jog: target changes are sent to the robot straight away")
        self._update_controls()

    def _live_sync(self):
        """Live mode: send the target when it changed and the robot is ready and still."""
        if not self.live_mode.isChecked():
            return
        feedback = self.snapshot.motion if self.state == "Connected" and self.have_state and self.snapshot else None
        if (feedback is None or not feedback.can_execute or self.move_pending or self.start_pending
                or self.motor_pending or self.sequence is not None):
            return  # Sent from show_state / move_done when the robot is ready again.
        joints = tuple(round(s.value(), 2) for s in self.joint_spins)
        if joints == self._live_sent:
            return
        self._flush_collision_preview()
        if self.self_collision_guard.isChecked() and (self._collision_pairs or self._collision_check_error):
            return  # The status bar shows why; the target can be changed again.
        self._live_sent = joints
        self._request_move(joints, "Live move")

    def live_tool_z(self, z_mm):
        """Live mode (plotter paper Z): move the tool head to height `z_mm`, keeping its X/Y
        and the tool orientation of the current target."""
        from ..plotter.track import POSE_ITERATIONS
        from .robot_model import tool_pose
        model, offset = self.robot_view.model, self.robot_view.tool_offset
        names = [f"joint{i}" for i in range(1, 7)]
        joints = [s.value() for s in self.joint_spins]
        flange = model.tcp_pose(dict(zip(names, joints)))
        tool = tool_pose(flange, offset)[:3, 3].copy()
        tool[2] = z_mm / 1000.0
        rotation = flange[:3, :3]
        values, position_error, rotation_error = model.solve_flange_pose(
            joints, tool - rotation @ offset, rotation, POSE_ITERATIONS)
        if position_error > 0.0005 or rotation_error > 0.5:
            self.message(f"Jog: paper height {z_mm:.1f} mm is not reachable from this pose")
            return
        self._show_joint_target(values)

    def _update_controls(self):
        if getattr(self, "_updating_controls", False):
            return  # The plotter tab refreshes the Motion button through here.
        self._updating_controls = True
        try:
            self._update_controls_now()
        finally:
            self._updating_controls = False

    def _update_controls_now(self):
        ready=bool(self.snapshot and self.snapshot.motion and self.snapshot.motion.can_execute); connected=self.state=="Connected"
        busy=self.move_pending or self.start_pending or self.motor_pending
        idle = self.state in ("Disconnected", "Error")
        self.connection_button.setText("Disconnect" if connected else {"Connecting": "Connecting...", "Disconnecting": "Disconnecting..."}.get(self.state, "Connect"))
        self.connection_button.setEnabled(idle or connected)
        self.ip.setEnabled(idle);self.port.setEnabled(idle)
        feedback = self.snapshot.motion if connected and self.have_state and self.snapshot else None
        moving = bool(feedback and feedback.moving)
        running = self.sequence is not None
        running_any = running or self.self_motion.running  # Self-motion in Simulate has no sequence.
        self.self_collision_guard.setEnabled(not busy and not moving and not running_any)
        # Applies to every move and plot; switched only with the arm still.
        self.high_path_accuracy.setEnabled(not busy and not moving and not running_any)
        # Path type, speed and acceleration apply to Angles & target and Points only.
        motion_tab = self.tabs.currentWidget() in (self.joint_page, getattr(self, "points_page", None))
        self.path_type.setEnabled(motion_tab and not busy and not moving and not running_any)
        on_self_motion = self.tabs.currentWidget() is self.self_motion
        self.speed.setEnabled(motion_tab or on_self_motion)  # Self-motion uses them, always Linear.
        self.acceleration.setEnabled(motion_tab or on_self_motion)
        live = self.live_mode.isChecked() and self.execute_mode.isChecked()
        executing = self.execute_mode.isChecked() and not live  # Jog sends target changes itself.
        self._show_execute_state(moving)
        self.copy_actual.setEnabled(self.have_state and not busy)
        stopping = connected and (self.move_pending or moving or running_any)
        collision_blocked = self.self_collision_guard.isChecked() and bool(
            self._collision_pairs or self._collision_check_error)
        # Point runs check each move's path in the worker, so the current target
        # preview's collision state does not block them.
        self._can_run = executing and connected and self.have_state and ready and not busy
        enabled = self._can_run and not collision_blocked
        # Switching mode while anything runs or moves is not allowed (Stop first).
        plotting = hasattr(self, "plotter") and self.plotter.plotting
        for button in (self.simulate_mode, self.live_mode, self.execute_mode):
            button.setEnabled(not (busy or moving or running_any or plotting))
        if not (self.execute_mode.isChecked() and connected and self.have_state and self._live_tab()):
            self.live_mode.setEnabled(False)
        if self.live_mode.isChecked() and not (self.execute_mode.isChecked() and connected and self.have_state):
            self.live_mode.setChecked(False)  # Lost the robot, or Simulate: Jog off.
        previewing = self._preview_move is not None
        simulating = self.simulate_mode.isChecked()
        plotter = getattr(self, "plotter", None)
        if plotter is not None and self.tabs.currentWidget() is plotter:
            # On the Plotter tab the button plays (Simulate) or plots (Execute) the toolpath.
            previewing = plotter.sim is not None or self._preview_move is not None
            stopping = stopping or previewing
            enabled = plotter.can_plot()
            motion_tab = plotter.can_simulate() if simulating else enabled
        if on_self_motion:
            # The Motion box button starts or stops the self-motion (self_motion_tab.py).
            previewing = self.self_motion.running
            stopping = stopping or previewing
            enabled = self.self_motion.can_start()
            motion_tab = enabled
        self.execute.setText(self.tr("Stop") if stopping or previewing else
                             self.tr("Simulate") if simulating else self.tr("Execute"))
        self.execute.setEnabled(stopping or previewing or (motion_tab and (simulating or enabled)))
        self.execute.setToolTip("Stop the current motion" if stopping else
                               "Stop the preview" if previewing else
                               "Play the move to the target on the target preview, from the robot's pose, "
                               "at the speed limit. Nothing is sent to the robot." if simulating else
                               self.collision_status.text() if collision_blocked else
                               "Move the robot to the target (turns motors ON if needed)" if enabled else
                               "Jog mode: target changes move the robot straight away" if live else
                               "Requires fresh feedback and ready controller state")
        self.points_tab.update_buttons(self._can_run, running, moving, connected, self.sequence)
        plotting_now = hasattr(self, "plotter") and self.plotter.plotting
        for button in getattr(self, "pose_buttons", ()):
            button.setEnabled(bool(button.property("defined")) and not (running_any or plotting_now or busy or
                                                                       (executing and moving)))
        for button in self._pose_actual_buttons:
            button.setEnabled(self.have_state)
        if hasattr(self, "plotter"):
            self.plotter.refresh_buttons()  # Not _update_buttons: that calls back into this method.
        self.self_motion.refresh_buttons()
        if hasattr(self, "test_tab"):
            self.test_tab._update_buttons()
        if hasattr(self, "pose_buttons"):
            self._paint_move_buttons()

    def move_buttons(self):
        """Every button that moves the arm (simulated or real), with its style arguments."""
        buttons = [(self.execute, {}), *((b, {}) for b in self.pose_buttons),
                   *((b, {"radius": 4}) for b in (self.go_point, self.run_points, self.cycle_points))]
        buttons += [(b, {"radius": 3, "padding": "0px"}) for row in self.axis_rows for b in row.step_buttons]
        if hasattr(self, "plotter"):
            buttons.append((self.plotter.start_button, {"radius": 4}))
        buttons += [(b, {"radius": 4}) for b in self.self_motion.move_buttons()]
        if hasattr(self, "test_tab"):
            buttons += [(b, {"radius": 4}) for b in self.test_tab.move_buttons()]
        return buttons

    def _paint_move_buttons(self):
        """Green: the press only simulates; red: the real arm moves. Stop stays plain."""
        kind = "execute" if self.execute_mode.isChecked() else "simulate"
        for button, options in self.move_buttons():
            stop = button.text() == self.tr("Stop")
            key = "" if stop else f"{kind} {sorted(options.items())}"
            if button.property("move_style") != key:
                button.setProperty("move_style", key)
                button.setStyleSheet("" if stop else move_button_style(kind, **options))

    def closeEvent(self,event):
        self.plotter.stop_simulation()
        if self.thread.isRunning() or self.plotter.worker is not None:
            if not self.closing:
                self.closing=True
                self.centralWidget().setEnabled(False)
                self.plotter.shutdown()  # Its worker closes the window again when it finishes.
                if self.thread.isRunning():
                    self.thread.finished.connect(self.close)
                    self.shutdown_requested.emit()
            event.ignore();return
        event.accept()

    def save_settings(self):
        config.save_settings(
            CONTROLLER_IP=self.ip.text().strip(),
            CONTROLLER_PORT=self.port.value(),
            POLL_HZ=self.rate.value(),
            DEFAULT_SPEED_PERCENT=self.speed.value(),
            ACCELERATION_PERCENT=self.acceleration.value(),
            HIGH_PATH_ACCURACY=self.high_path_accuracy.isChecked(),
            VIEW_ITEMS=self.robot_view.panel.style_settings(),
            VIEW_PANEL=self.robot_view.panel.panel_settings(),
            VIEW_MODE=self.robot_view.view_mode,
            SELF_COLLISION_GUARD_ENABLED=self.self_collision_guard.isChecked(),
            TOOL_DOWN_AXIS=self.axis_down.currentIndex(),
            CARTESIAN_TARGET_AT_TOOL=self.cartesian_at_tool(),
            TOOL_OFFSET_MM=self.tool_offset_mm(),
            PATH_TYPE=self.path_type.currentData(),
            MAIN_SPLITTER_SIZES=[int(v) for v in self.splitter.sizes()],
            # Last known robot pose, shown at the next start until feedback arrives (preview only).
            LAST_ROBOT_JOINTS=([round(float(v), 3) for v in self.snapshot.joints[:6]] if self.snapshot
                               else self._last_pose()),
            POINTS=[{"name": name, "x": x, "y": y, "z": z} for name, (x, y, z) in self.points()],
            PRESET_POSES=self.preset_poses(),
            **self.plotter.settings(),
            **self.self_motion.settings(),
            **self.test_tab.settings(),
        )
