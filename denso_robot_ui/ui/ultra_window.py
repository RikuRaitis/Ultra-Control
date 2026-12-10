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
    QComboBox, QSlider, QSplitter, QToolButton, QTableWidget,
    QTableWidgetItem, QHeaderView, QAbstractItemView, QButtonGroup)
from .. import config
from ..logging_setup import LOG_FILE
from ..robot.robot_worker import MAX_POLL_HZ, RobotWorker
from ..robot.collision import SelfCollisionChecker
from .axis_row import JOG_STEPS, AxisHeader, AxisRow
from .flow_layout import FlowLayout, labelled
from .scroll_tabs import ScrollTabs
from .robot_view import RobotView
from .view_panel import load_panel, load_styles
from .point_paths import tool_path_mm
from .plotter_tab import PlotterTab
from .test_tab import TestTab
from . import motion_preview, wheel_guard
from ..plotter.timing import speed_mm_s

LOG = logging.getLogger(__name__)
STATUS_HISTORY = 10
SEQUENCE_REACHED_DEG = 0.1  # Every joint within this of the point before moving on.
# MotionComp can report completion while the servos are still settling; the next
# move is only sent once two consecutive samples agree within SEQUENCE_STILL_DEG.
SEQUENCE_STILL_DEG = 0.01
SEQUENCE_SETTLE_S = 2.0
# Settling needs two samples after MotionComp; polling fast during runs keeps the
# robot from standing still between moves. The Polling setting applies again after.
RUN_POLL_HZ = 20
CONTINUOUS_LOOKAHEAD = 2  # Continuous motion: one move waiting at the RC7, the next being sent.
WARNING_WORDS = re.compile(r"reject|fail|error|blocked|uncertain|unavailable|cancel|lost", re.IGNORECASE)
# Interpolation choices (label marked for translation, value).
PATH_TYPES = ((QT_TRANSLATE_NOOP("UltraWindow", "PTP (joint)"), "joint"),
              (QT_TRANSLATE_NOOP("UltraWindow", "Linear"), "linear"))
ORIENTATIONS = (QT_TRANSLATE_NOOP("UltraWindow", "Free"), QT_TRANSLATE_NOOP("UltraWindow", "Tool Z down"),
                QT_TRANSLATE_NOOP("UltraWindow", "Tool X down"), QT_TRANSLATE_NOOP("UltraWindow", "Tool Y down"))


# Simulate preview of Move: joint speed at 100% (an estimate for the animation, not the
# controller's documented joint speed).
PREVIEW_JOINT_SPEED_DEG_S = 180.0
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
    pose = model.tcp_pose(dict(zip(names, [*joints[:3], *result.x])))[:3, :3]
    error = math.degrees(math.acos(float(np.clip(pose[:, axis] @ target_down, -1.0, 1.0))))
    return result.x, error


# Buttons that move the arm: green when the move is only simulated, red when the real arm
# moves (Execute). The same colours as the Simulate / Execute mode buttons (2026-12-10).
MOVE_COLORS = {"simulate": ("#247c42", "#2e9452", "#1c6334"), "execute": ("#b3261e", "#c9372c", "#8c1d17")}


def move_button_style(kind, radius=10, padding="6px 10px"):
    """Style of a button that moves the arm: "simulate" (green) or "execute" (red)."""
    background, hover, pressed = MOVE_COLORS[kind]
    return (f"QPushButton, QToolButton {{ padding: {padding}; border-radius: {radius}px; "
            f"border: 1px solid {pressed}; background: {background}; color: white; }} "
            f"QPushButton:hover, QToolButton:hover {{ background: {hover}; }} "
            f"QPushButton:pressed, QToolButton:pressed {{ background: {pressed}; }} "
            "QPushButton:disabled, QToolButton:disabled { background: #555; border-color: #555; color: #999; }")


def mode_button_style(kind):
    """Simulate (green) / Execute (red) mode button: plain until checked."""
    background = MOVE_COLORS[kind][0]
    return ("QPushButton { padding: 6px 10px; border-radius: 10px; border: 1px solid #777; } "
            f"QPushButton:checked {{ background: {background}; color: white; }} "
            "QPushButton:disabled { color: #888; }")


EXECUTE_STYLE = mode_button_style("execute")
# Execute is on but the robot cannot take commands (or is being switched on).
EXECUTE_WARNING_STYLE = " QPushButton:checked { background: #e0a000; color: black; }"


class ModeButton(QPushButton):
    """Simulate (green) / Execute (red): checked by click (exclusive group)."""
    def __init__(self, label, kind):
        super().__init__(label)
        self.setCheckable(True)
        self.setStyleSheet(mode_button_style(kind))


PRESET_POSE_COUNT = 4
JOG_HELP = ("\nSimulate: only the target moves. Jog: the robot follows straight away. Execute: the robot "
            "moves from its actual pose (unsent target changes are dropped).")


class UltraWindow(QMainWindow):
    connect_requested = Signal(str, int, int); disconnect_requested = Signal(); rate_requested = Signal(int)
    robs_slave_requested = Signal(bool); motor_requested = Signal(bool)
    # Continuous motion: first move of a chain; also every arc move (last value: via joints or None).
    blend_move_requested = Signal(object, float, str, bool, object, object)  # ..., via, speed share
    # Continuous motion: following moves (target, previous target, speed, path, blend, via).
    queue_move_requested = Signal(object, object, float, str, bool, object, object)
    move_requested = Signal(object, float, str); halt_requested = Signal(); shutdown_requested = Signal()
    collision_guard_requested = Signal(bool)
    acceleration_requested = Signal(object)  # Percent, or None for automatic.
    path_accuracy_requested = Signal(object)  # DENSO high path accuracy on (True) or off.
    prechecked_requested = Signal(object)    # Targets whose path was checked in advance.
    spline_prepare_requested = Signal(object)  # Free curve points to define ahead of their move.

    def __init__(self, client, mock=False):
        super().__init__(); self.client = client; self.mock = mock
        self.state = "Disconnected"; self.snapshot = None; self.have_state = False; self.move_pending = False
        self.start_pending = False; self.motor_pending = False; self.closing = False; self.editing_xyz = False; self.targets_initialized = False
        self._collision_checker = None
        self._collision_setup_error = ""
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
                                      self.poses_page, self.test_tab)):
            self.tabs.tabBar().moveTab(self.tabs.indexOf(page), index)
        self.tabs.setCurrentWidget(self.joint_page)
        self.tabs.currentChanged.connect(self._tab_changed)
        self._show_last_pose()
        self._fit_side_width()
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

    def _fit_side_width(self):
        """The right panel's narrowest width follows from its parts: each tab page's scroll
        area asks for the page's minimum width (ScrollTabs), so no tab scrolls sideways."""
        self.side.setMinimumWidth(0)

    def _build(self):
        root = QWidget(); layout = QHBoxLayout(root); layout.setContentsMargins(8, 8, 8, 8); self.setCentralWidget(root)
        # Movable divider between the 3D view and the right-hand panel (saved as MAIN_SPLITTER_SIZES).
        self.splitter = QSplitter(Qt.Horizontal); self.splitter.setChildrenCollapsible(False)
        self.splitter.setHandleWidth(6); layout.addWidget(self.splitter)
        self.robot_view = RobotView(); self.splitter.addWidget(self.robot_view)
        try:
            self._collision_checker = SelfCollisionChecker(self.robot_view.model)
        except Exception as exc:
            self._collision_setup_error = str(exc)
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
        self._view_settings()
        side_layout.addWidget(self.motion_box)  # Always visible below the scrolling panel.
        self._status_bar()
        # Built last: it reports through the status bar while restoring the saved drawing.
        self.plotter = PlotterTab(self)
        self.tabs.addTab(self.plotter, "Plotter")
        # After the window is laid out, so a 2D fit uses the view's real size and the restored drawing.
        QTimer.singleShot(0, lambda: self.robot_view.set_view_mode(getattr(config, "VIEW_MODE", "3d")))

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

    def _cartesian_reference(self):
        return self.tr("TCP") if self.cartesian_at_tool() else self.tr("flange")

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
        self._refresh_collision_preview()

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
        # Coalesce edits (typing, add/delete, tool or restriction changes) into one redraw.
        self.points_view_timer = QTimer(self); self.points_view_timer.setSingleShot(True)
        self.points_view_timer.setInterval(80)
        self.points_view_timer.timeout.connect(self.refresh_points_view)
        page=QWidget(); v=QVBoxLayout(page)
        note=QLabel("Tool-head positions in robot coordinates (mm). Orientation follows the "
                    "Restrictions setting on the Angles & target tab.")
        note.setWordWrap(True); note.setStyleSheet("color:#777"); v.addWidget(note)
        self.points_table=QTableWidget(0, 4)
        self.points_table.setHorizontalHeaderLabels(["Name", "X (mm)", "Y (mm)", "Z (mm)"])
        self.points_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.points_table.horizontalHeader().setMinimumSectionSize(40)
        self.points_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.Interactive)
        self.points_table.setColumnWidth(0, 70)
        self.points_table.verticalHeader().setVisible(False)
        self.points_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.points_table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.points_table.setMinimumHeight(170)
        v.addWidget(self.points_table)
        edit=QGridLayout(); v.addLayout(edit)
        self.add_point=QPushButton("Add from target"); self.add_point.setToolTip(
            "Add the current target's tool-head position as a new point.")
        self.update_point=QPushButton("Set selected from target")
        self.preview_point=QPushButton("Show selected as target"); self.preview_point.setToolTip(
            "Solve the selected point with inverse kinematics and show it as the target (no motion).")
        self.delete_point=QPushButton("Delete")
        self.point_up=QPushButton("Move up"); self.point_down=QPushButton("Move down")
        for i, button in enumerate((self.add_point, self.update_point, self.preview_point,
                                    self.delete_point, self.point_up, self.point_down)):
            edit.addWidget(button, i // 2, i % 2)
        run=QGroupBox("Move to points"); r=QGridLayout(run); v.addWidget(run)
        self.go_point=QPushButton("Go to selected")
        self.run_points=QPushButton(self.tr("Run once"))
        self.cycle_points=QPushButton(self.tr("Repeat"))
        self.cycle_points.setToolTip("Repeat all points in order until Stop.")
        run_buttons = FlowLayout()
        for button in (self.go_point, self.run_points, self.cycle_points):
            run_buttons.addWidget(button)
        r.addLayout(run_buttons,0,0,1,3)
        self.sequence_status=QLabel("Path type and speed are set under Execute. Stop ends a run.")
        self.sequence_status.setWordWrap(True)
        r.addWidget(self.sequence_status,1,0,1,3)
        v.addStretch()
        self.points_page = page
        self.tabs.addTab(page, self.tr("Points"))
        for point in getattr(config, "POINTS", []) or []:
            try:
                self._append_point(str(point["name"]), [float(point[k]) for k in ("x", "y", "z")])
            except (KeyError, TypeError, ValueError):
                LOG.warning("Ignoring invalid saved point: %r", point)
        self.add_point.clicked.connect(self.add_point_from_target)
        self.update_point.clicked.connect(self.update_point_from_target)
        self.preview_point.clicked.connect(self.preview_selected_point)
        self.delete_point.clicked.connect(self.delete_selected_point)
        self.point_up.clicked.connect(lambda: self.move_selected_point(-1))
        self.point_down.clicked.connect(lambda: self.move_selected_point(1))
        self.go_point.clicked.connect(lambda: self.start_sequence(selected_only=True))
        self.run_points.clicked.connect(lambda: self.start_sequence())
        self.cycle_points.clicked.connect(self.cycle_or_stop)
        self.points_table.itemSelectionChanged.connect(self._update_controls)
        self.points_table.itemChanged.connect(self._schedule_points_view)  # Renamed point.
        self.points_table.model().rowsRemoved.connect(self._schedule_points_view)
        self.path_type.currentIndexChanged.connect(self._schedule_points_view)
        self.axis_down.currentIndexChanged.connect(self._schedule_points_view)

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
            self._pose_actual_buttons = getattr(self, "_pose_actual_buttons", []) + [from_actual]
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

    # ----- Points -----
    def _append_point(self, name, xyz, row=None):
        table = self.points_table
        row = table.rowCount() if row is None else row
        table.insertRow(row)
        table.setItem(row, 0, QTableWidgetItem(name))
        for column, value in enumerate(xyz, 1):
            spin = QDoubleSpinBox(); spin.setRange(-650, 900); spin.setDecimals(1)
            spin.setFrame(False); spin.setValue(value)
            spin.setButtonSymbols(QDoubleSpinBox.NoButtons)  # Numbers stay readable in narrow columns.
            spin.setAccessibleName(f"Point {name} {'XYZ'[column - 1]}")
            spin.valueChanged.connect(self._schedule_points_view)
            table.setCellWidget(row, column, spin)
        self._schedule_points_view()
        return row

    def points(self):
        """[(name, [x, y, z] mm)] in table order."""
        table = self.points_table
        result = []
        for row in range(table.rowCount()):
            item = table.item(row, 0)
            result.append(((item.text().strip() if item else "") or f"#{row + 1}",
                           [table.cellWidget(row, c).value() for c in (1, 2, 3)]))
        return result

    def _next_point_name(self):
        used = {name for name, _ in self.points()}
        for index in range(1, 10_000):
            name, n = "", index
            while n:
                n, rest = divmod(n - 1, 26)
                name = chr(65 + rest) + name
            if name not in used:
                return name
        return f"P{len(used) + 1}"

    def _target_tool_xyz_mm(self):
        pose = self.robot_view.model.tcp_pose(self.robot_view.target, self.robot_view.tool_offset)
        return [round(float(v), 1) for v in pose[:3, 3] * 1000.0]

    def _selected_point_row(self):
        rows = self.points_table.selectionModel().selectedRows()
        return rows[0].row() if rows else None

    def add_point_from_target(self):
        name = self._next_point_name()
        row = self._append_point(name, self._target_tool_xyz_mm())
        self.points_table.selectRow(row)
        self.message(f"Point {name} added at {self._target_tool_xyz_mm()} mm")

    def update_point_from_target(self):
        row = self._selected_point_row()
        if row is None:
            return
        for column, value in enumerate(self._target_tool_xyz_mm(), 1):
            self.points_table.cellWidget(row, column).setValue(value)
        self.message(f"Point {self.points()[row][0]} set to {self._target_tool_xyz_mm()} mm")

    def delete_selected_point(self):
        row = self._selected_point_row()
        if row is not None:
            name = self.points()[row][0]
            self.points_table.removeRow(row)
            self.message(f"Point {name} deleted")

    def move_selected_point(self, step):
        row = self._selected_point_row()
        if row is None or not 0 <= row + step < self.points_table.rowCount():
            return
        name, xyz = self.points()[row]
        self.points_table.removeRow(row)
        self.points_table.selectRow(self._append_point(name, xyz, row + step))

    def _solve_point(self, name, xyz, start):
        """(joint values, joint dict) for one tool-head point; ValueError if unreachable."""
        solution = self.robot_view.model.solve_tcp_ik(
            np.asarray(xyz, dtype=float) / 1000.0, start,
            down_axis=self.selected_down_axis(), tool_offset=self.robot_view.tool_offset)
        if not solution.converged:
            raise ValueError(f"point {name} is not reachable with '{self.axis_down.currentText()}' "
                             f"({solution.position_error * 1000:.1f} mm, "
                             f"{solution.orientation_error_deg:.1f}° off)")
        values = [solution.joint_deg[f"joint{i}"] for i in range(1, 7)]
        for i, value in enumerate(values, 1):
            low, high = config.JOINT_LIMITS[f"J{i}"]
            if not low <= value <= high:
                raise ValueError(f"point {name} needs J{i} = {value:.1f}° outside [{low:g}, {high:g}]")
        return values, solution.joint_deg

    def _solve_points(self, points, seed):
        """Joint targets for tool-head points; raises ValueError naming an unreachable point."""
        joints, start = [], {f"joint{i}": float(v) for i, v in enumerate(seed[:6], 1)}
        for name, xyz in points:
            values, start = self._solve_point(name, xyz, start)
            joints.append(values)
        return joints

    def _run_seed(self):
        """Start pose for solving points: live feedback, else the target."""
        return self.snapshot.joints if self.snapshot else [s.value() for s in self.joint_spins]

    def _schedule_points_view(self, *_):
        if hasattr(self, "points_view_timer"):
            self.points_view_timer.start()

    def refresh_points_view(self):
        """Draw the points and the model's estimate of the path between consecutive ones.

        Points are solved the same way as a run (same seed chain and restriction); an
        unreachable point is drawn red and the segments to and from it are left out.
        """
        points = self.points()
        start = {f"joint{i}": float(v) for i, v in enumerate(self._run_seed()[:6], 1)}
        solved = []
        for name, xyz in points:
            try:
                values, start = self._solve_point(name, xyz, start)
            except ValueError:
                values = None
            solved.append(values)
        path = self.path_type.currentData()
        segments = []
        for a, b in zip(solved, solved[1:]):
            if a is not None and b is not None:
                try:
                    segments.append(tool_path_mm(self.robot_view.model, a, b, self.robot_view.tool_offset, path))
                except ValueError as exc:
                    LOG.warning("Point path not drawn: %s", exc)
        self.robot_view.set_points([xyz for _, xyz in points], [name for name, _ in points],
                                   [values is not None for values in solved], segments)

    def preview_selected_point(self):
        row = self._selected_point_row()
        if row is None:
            return
        point = self.points()[row]
        try:
            joints = self._solve_points([point], [s.value() for s in self.joint_spins])[0]
        except ValueError as exc:
            self.message(f"Preview rejected: {exc}")
            return
        self._show_joint_target(joints)
        self.message(f"Target set to point {point[0]} (preview only)")

    def _show_joint_target(self, joints):
        """Show joint targets without changing the selected restriction."""
        for spin, slider, value in zip(self.joint_spins, self.joint_sliders, joints):
            with QSignalBlocker(spin):
                spin.setValue(value)
            self._sync_slider(slider, spin.value())
        self.robot_view.set_target([s.value() for s in self.joint_spins])
        self._sync_xyz_from_target()
        self._refresh_collision_preview()
        self._update_controls()
        self._live_sync()

    def start_sequence(self, selected_only=False, repeat=False):
        if self.sequence is not None or not self._can_run:
            return
        points = self.points()
        if selected_only:
            row = self._selected_point_row()
            if row is None:
                self.message("Select a point first")
                return
            points = [points[row]]
        if not points:
            self.message("Add points first")
            return
        try:
            joints = self._solve_points(points, self._run_seed())
        except ValueError as exc:
            self.message(f"Run rejected: {exc}; no move sent")
            return
        self._schedule_points_view()  # Redraw from the same start pose as this run.
        self.plotter.stop_simulation()
        kind = "Cycle" if repeat else "Run" if len(points) > 1 else "Go to"
        self.sequence = {"names": [name for name, _ in points], "joints": joints, "index": 0,
                         "repeat": repeat, "cycle": 1, "phase": "idle", "kind": kind, "moved": False}
        self.message(f"{kind}: {', '.join(self.sequence['names'])} "
                     f"({self.path_type.currentText()}, {self.speed.value():g}%)")
        self._send_sequence_move()

    def start_moves(self, kind, names, joints, paths, status_label, on_move=None, blends=None,
                    prechecked=False, trust_motion_complete=False, vias=None, speed=None,
                    acceleration=None, shares=None, aheads=None):
        """Run joint targets in order, each with its own path type (used by the plotter).
        Path "arc" moves need vias[i]: the joint position the arc passes through. Path
        "spline" moves (Move S) need vias[i]: the joint points of the free curve, from
        the previous target to this one; the next curve is defined while a move runs.

        speed (%) and acceleration (%, 0 = automatic) replace the Speed limit and
        Acceleration settings for this run only. shares[i] (%, linear and arc moves)
        slows move i to speed x share / 100 (None = full speed).

        Uses the same engine as point runs: every move waits until the robot has
        settled on its target, and Stop, a rejected move or lost feedback ends the run.
        on_move(index) is called when the robot starts each move.

        prechecked: the path through moves 1.. was self-collision checked in advance
        (the first move, from the live pose, is still checked by the worker).
        trust_motion_complete: advance as soon as the controller reports the move
        complete (MotionComp), without waiting for the reported pose to settle; the
        pose feedback lags the controller by about 70 ms.

        blends[i] (continuous motion) lets move i pass into move i + 1: the next move
        is sent while move i runs, and at most one move waits behind the running one.
        A chain of blended moves ends with a normal move that settles on its target.
        aheads[i]: move i stops on its target, but move i + 1 is sent while it runs, so
        the arm starts it without waiting for the app.
        """
        if self.sequence is not None or not self._can_run:
            self.message(f"{kind} rejected: controller not ready or another run is active")
            return False
        if not joints:
            return False
        self.plotter.stop_simulation()
        self.sequence = {"names": list(names), "joints": [list(j) for j in joints], "paths": list(paths),
                         "index": 0, "repeat": False, "cycle": 1, "phase": "idle", "kind": kind,
                         "moved": False, "noun": "", "status": status_label, "on_move": on_move,
                         "blends": list(blends) if blends and any(blends) else None,
                         "aheads": list(aheads) if aheads and any(aheads) else None,
                         "trust_comp": trust_motion_complete, "prechecked": prechecked,
                         "vias": list(vias) if vias else [None] * len(joints),
                         "speed": float(speed) if speed is not None else self.speed.value(),
                         "shares": list(shares) if shares and any(v is not None for v in shares) else None,
                         "restore_acceleration": acceleration is not None}
        if acceleration is not None:
            self.acceleration_requested.emit(float(acceleration) if acceleration else None)
        if prechecked:
            self.prechecked_requested.emit([tuple(j) for j in joints[1:]])
        continuous = ", continuous" if self.sequence["blends"] else ""
        self.message(f"{kind}: {len(joints)} moves ({self.sequence['speed']:g}%{continuous})")
        self._send_sequence_move()
        return True

    @staticmethod
    def _step_name(seq):
        return f"{seq.get('noun', 'point ')}{seq['names'][seq['index']]}"

    def _send_sequence_move(self):
        seq = self.sequence
        joints = seq["joints"][seq["index"]]
        if seq.get("on_move"):
            seq["on_move"](seq["index"])
        self._show_joint_target(joints)
        # Already at this point (duplicate point, Go to the current point, one-point
        # cycle): the controller would reject a zero-length move, so count it as reached.
        # A closed free curve ends where it starts but is not a zero-length move.
        closed_curve = (seq.get("paths") or [None] * (seq["index"] + 1))[seq["index"]] == "spline"
        if not closed_curve and self.snapshot and                 max(abs(a - b) for a, b in zip(self.snapshot.joints[:6], joints)) < 0.01:
            self._advance_sequence()
            return
        if not self._can_run:
            self.stop_sequence(f"stopped before {self._step_name(seq)}: controller not ready "
                               f"({self.readiness.text()})")
            return
        if not seq.get("fast_poll") and self.rate.value() < RUN_POLL_HZ:
            seq["fast_poll"] = True
            self.rate_requested.emit(RUN_POLL_HZ)
        seq["phase"] = "sent"
        seq["moved"] = True
        seq["last_joints"] = None
        seq["sent"] = seq["index"]
        self._update_sequence_status()
        self.move_pending = True; self._update_controls()
        path = seq["paths"][seq["index"]] if "paths" in seq else self.path_type.currentData()
        blend = self._blends_after(seq, seq["index"])
        share = self._share(seq, seq["index"])
        speed = seq.get("speed", self.speed.value())
        if blend or path in ("arc", "spline") or share is not None:
            self.blend_move_requested.emit(tuple(joints), speed, path, blend,
                                           self._via(seq, seq["index"]), share)
        else:
            self.move_requested.emit(tuple(joints), speed, path)
        self._prepare_next_spline(seq, seq["index"])

    def _prepare_next_spline(self, seq, sent):
        """After move `sent` went out, define the next free curve while the arm runs, so
        it is ready when its move is sent. One curve ahead at most: the controller keeps
        three curves, and one may still be running while the next waits behind it."""
        paths = seq.get("paths") or ()
        following = next((i for i in range(sent + 1, len(paths)) if paths[i] == "spline"), None)
        if following is not None and following > seq.get("prepared", -1):
            seq["prepared"] = following
            self.spline_prepare_requested.emit(self._via(seq, following))

    @staticmethod
    def _via(seq, index):
        via = seq.get("vias", [None] * (index + 1))[index]
        if via is None:
            return None
        if (seq.get("paths") or [None] * (index + 1))[index] == "spline":
            return [tuple(point) for point in via]
        return tuple(via)

    @staticmethod
    def _share(seq, index):
        shares = seq.get("shares")
        return shares[index] if shares else None

    @staticmethod
    def _blends_after(seq, index):
        blends = seq.get("blends")
        return bool(blends and blends[index] and index + 1 < len(seq["joints"]))

    @classmethod
    def _queues_after(cls, seq, index):
        """Move index + 1 is sent while move `index` runs (blended or sent ahead)."""
        aheads = seq.get("aheads")
        return cls._blends_after(seq, index) or bool(aheads and aheads[index] and index + 1 < len(seq["joints"]))

    def _continue_chain(self):
        """Continuous motion: send the next move while the current one runs."""
        seq = self.sequence
        if seq is None or seq["phase"] not in ("moving", "settling") or self.move_pending:
            return
        sent = seq["sent"]
        # The RC7 holds one move behind the running one. The next is handed to the worker
        # already, which resends it while the controller is busy, so it goes out the
        # moment there is room, without waiting for a poll.
        if sent - seq["index"] >= CONTINUOUS_LOOKAHEAD or not self._queues_after(seq, sent):
            return
        following = sent + 1
        seq["sent"] = following
        seq["queue"] = "sending"
        self.move_pending = True; self._update_controls()
        self.queue_move_requested.emit(tuple(seq["joints"][following]), tuple(seq["joints"][sent]),
                                       seq.get("speed", self.speed.value()), seq["paths"][following],
                                       self._blends_after(seq, following), self._via(seq, following),
                                       self._share(seq, following))
        self._prepare_next_spline(seq, following)

    def _track_chain(self, joints):
        """Follow the robot through queued moves: it has started the next move once it
        is no farther from that move's target than the previous target is."""
        seq = self.sequence
        while seq["index"] < seq["sent"]:
            here, following = (np.asarray(seq["joints"][i][:6], float) for i in (seq["index"], seq["index"] + 1))
            if np.linalg.norm(np.asarray(joints[:6], float) - following) > np.linalg.norm(following - here) + 0.05:
                break
            seq["index"] += 1
            if seq.get("on_move"):
                seq["on_move"](seq["index"])
            self._show_joint_target(seq["joints"][seq["index"]])
            self._update_sequence_status()

    @Slot(bool)
    def move_result(self, accepted):
        seq = self.sequence
        if seq is None:
            return
        if seq.get("queue") == "sending":
            seq["queue"] = None
            if not accepted:
                # The running move still ends on its own target.
                self.stop_sequence(f"continuous move to {seq['names'][seq['sent']]} was rejected")
            return
        if seq["phase"] != "sent":
            return
        if accepted:
            seq["phase"] = "moving"
        else:
            self.stop_sequence(f"move to {self._step_name(seq)} was rejected")

    def _sequence_feedback(self, joints):
        """Advance once the robot has settled on the point after MotionComp."""
        seq = self.sequence
        if seq.get("trust_comp"):
            self._advance_sequence()  # MotionComp is the controller's completion signal.
            return
        target = seq["joints"][seq["index"]]
        error = max(abs(a - b) for a, b in zip(joints[:6], target))
        last, seq["last_joints"] = seq.get("last_joints"), tuple(joints[:6])
        still = last is not None and max(abs(a - b) for a, b in zip(joints[:6], last)) < SEQUENCE_STILL_DEG
        if error <= SEQUENCE_REACHED_DEG and still:
            self._advance_sequence()
            return
        if seq["phase"] == "moving":
            seq["phase"] = "settling"
            seq["settle_deadline"] = time.monotonic() + SEQUENCE_SETTLE_S
        elif time.monotonic() >= seq["settle_deadline"]:
            state = "still moving" if not still else f"off by {error:.2f}°"
            self.stop_sequence(f"{self._step_name(seq)} was not reached ({state})")

    def _advance_sequence(self):
        seq = self.sequence
        seq["index"] += 1
        if seq["index"] >= len(seq["joints"]):
            if not seq["repeat"]:
                self.stop_sequence("complete", warning=False)
                return
            if not seq["moved"]:
                # Every point equals the current pose: cycling would never move.
                self.stop_sequence("stopped: all points are at the current position")
                return
            seq["index"] = 0
            seq["cycle"] += 1
            seq["moved"] = False
        self._send_sequence_move()

    def stop_sequence(self, reason, warning=True):
        seq, self.sequence = self.sequence, None
        if seq is not None:
            if seq.get("fast_poll"):
                self.rate_requested.emit(self.rate.value())
            if seq.get("prechecked"):
                self.prechecked_requested.emit(None)
            if seq.get("restore_acceleration"):
                self._acceleration_changed(self.acceleration.value())
            text = f"{seq['kind']} {reason}"
            seq.get("status", self.sequence_status).setText(text)
            self.message(text, logging.WARNING if warning else logging.INFO)
            if hasattr(self, "plotter"):
                self.plotter.run_ended(seq["kind"], text, warning and reason != "stopped by user")
        self._update_controls()

    def _update_sequence_status(self):
        seq = self.sequence
        cycle = f", cycle {seq['cycle']}" if seq["repeat"] else ""
        seq.get("status", self.sequence_status).setText(
            f"{seq['kind']}: moving to {seq['names'][seq['index']]} "
            f"({seq['index'] + 1}/{len(seq['names'])}{cycle})")

    def _collision_guard_changed(self, enabled):
        LOG.info("Self-collision guard %s", "on" if enabled else "off")
        self._refresh_collision_preview()
        if hasattr(self, "plotter"):
            self.plotter.collision_guard_changed(enabled)
        self.collision_guard_requested.emit(enabled)
        self._update_controls()

    def _refresh_collision_preview(self):
        self._collision_pairs = ()
        self._collision_check_error = ""
        if self.self_collision_guard.isChecked():
            try:
                if self._collision_checker is None:
                    raise ValueError(self._collision_setup_error or "Collision geometry unavailable")
                self._collision_pairs = self._collision_checker.collisions(
                    [spin.value() for spin in self.joint_spins])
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
        self.connect_requested.connect(self.worker.connect_robot); self.disconnect_requested.connect(self.worker.disconnect_robot); self.rate_requested.connect(self.worker.set_poll_hz); self.robs_slave_requested.connect(self.worker.set_robs_slave); self.motor_requested.connect(self.worker.set_motors); self.move_requested.connect(self.worker.move); self.halt_requested.connect(self.worker.halt); self.shutdown_requested.connect(self.worker.shutdown)
        self.worker.status.connect(self.set_status);self.worker.state.connect(self.show_state);self.worker.stale.connect(self.clear_state);self.worker.message.connect(self.message);self.worker.request_finished.connect(self.move_done);self.worker.move_result.connect(self.move_result);self.worker.robs_slave_finished.connect(self.slave_done);self.worker.motor_finished.connect(self.motor_done);self.thread.finished.connect(self.worker.deleteLater);self.thread.start()

    def _show_actual_rows(self):
        """The live robot's joints and Cartesian point in the rows (actual box, slider mark)."""
        joints = self.snapshot.joints if self.have_state and self.snapshot else None
        for index, row in enumerate(self.joint_rows):
            row.set_actual(None if joints is None else joints[index])
        point = None if joints is None else self.robot_view.current_tcp_mm()
        for index, row in enumerate(self.xyz_rows):
            row.set_actual(None if point is None else point[index])
        if hasattr(self, "plotter"):
            tip = None if joints is None else self.robot_view.model.tcp_pose(
                self.robot_view.current, self.robot_view.tool_offset)[2, 3] * 1000.0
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
        """A joint target changed (`joint`: 0-based index of the edited joint, None for all).
        With a restriction, J1–J3 edits turn the wrist to keep it; other edits turn it off."""
        axis = self.selected_down_axis()
        if axis is not None and joint is not None and joint < 3:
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
        self._refresh_collision_preview()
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
        if not solution.converged:self.message(f"Closest IK target: {solution.position_error*1000:.1f} mm residual", logging.DEBUG)
        self._refresh_collision_preview()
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
        plotter = getattr(self, "plotter", None)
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

    def _start_preview(self, legs=None, start=None, speed=None, what="the move"):
        """Simulate: the target robot plays moves along the real arm's path (joint moves in
        joint space, linear moves straight; ui/motion_preview.py). Nothing is sent.
        Default: from the robot's pose (live, or the last known one) to the target, with the
        Interpolation and Speed of the Motion box. `legs`: [(joints, "joint" | "linear")]."""
        names = [f"joint{i}" for i in range(1, 7)]
        if start is None:
            start = [self.robot_view.current[n] for n in names]
        if legs is None:
            legs = [([s.value() for s in self.joint_spins], self.path_type.currentData())]
        speed = self.speed.value() if speed is None else speed
        try:
            planned = motion_preview.plan(self.robot_view.model, start, legs,
                                          PREVIEW_JOINT_SPEED_DEG_S * speed / 100.0, speed_mm_s(speed))
        except Exception as exc:  # A preview only: never stop the UI for it.
            LOG.warning("Preview of %s failed: %s", what, exc)
            return
        self._preview_move = {"planned": planned, "t0": time.monotonic(),
                              "duration": motion_preview.total_s(planned)}
        self._preview_timer.start()
        self.message(f"Simulating {what}: about {self._preview_move['duration']:.1f} s")
        self._update_controls()

    def _preview_step(self):
        move = self._preview_move
        if move is None:
            return
        elapsed = (time.monotonic() - move["t0"]) * getattr(self, "preview_rate", 1.0)
        self.robot_view.set_target(motion_preview.pose_at(move["planned"], elapsed))
        if elapsed >= move["duration"]:
            self._stop_preview()

    def _stop_preview(self):
        self._preview_timer.stop()
        self._preview_move = None
        self.robot_view.set_target([s.value() for s in self.joint_spins])
        self._update_controls()

    def cycle_or_stop(self):
        if self.sequence is not None and self.sequence["repeat"]:
            self.stop()
        else:
            self.start_sequence(repeat=True)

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
        if self.self_collision_guard.isChecked() and (self._collision_pairs or self._collision_check_error):
            self.message(f"{what} not sent: {self.collision_status.text()}")
            return
        joints = tuple(s.value() for s in self.joint_spins)
        LOG.info("%s: target %s, %s, speed %g%%", what, [round(j, 2) for j in joints],
                 self.path_type.currentData(), self.speed.value())
        self.move_pending = True; self._update_controls()
        self.move_requested.emit(joints, self.speed.value(), self.path_type.currentData())

    def execute_target(self):
        if self.execute.isEnabled():
            joints=tuple(s.value() for s in self.joint_spins)
            LOG.info("Move requested: target %s, %s, speed %g%%", [round(j, 2) for j in joints],
                     self.path_type.currentData(), self.speed.value())
            self.move_pending=True;self._update_controls();self.move_requested.emit(joints,self.speed.value(),self.path_type.currentData())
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
        seq=self.sequence
        if seq is not None and seq["phase"] in ("moving", "settling") and m:
            if seq["index"] < seq.get("sent", seq["index"]):
                self._track_chain(state.joints)
            if not m.moving and not self.move_pending:
                if seq["index"] < seq.get("sent", seq["index"]):
                    # Stopped with moves sent: every sent move has finished.
                    while seq["index"] < seq["sent"]:
                        seq["index"] += 1
                        if seq.get("on_move"):
                            seq["on_move"](seq["index"])
                self._sequence_feedback(state.joints)
            else:
                self._continue_chain()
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

    # ----- Execute: connect, RobSlave, motors -----
    ROBOT_STEP_S = 10.0  # Each step (connect, RobSlave, motors) must be confirmed within this.

    def enable_robot(self):
        """Execute pressed (also when yellow): connect if needed, start RobSlave, turn the
        motors on, each confirmed by controller feedback (_advance_robot_step)."""
        self._robot_step = ("on", None, time.monotonic())
        LOG.info("Execute: enabling the robot")
        if self.state in ("Disconnected", "Error"):
            self.connect_robot()
        self._advance_robot_step()

    def disable_robot(self):
        """Simulate pressed: motors off, then RobSlave stop (the controller's order). The
        connection stays, for the actual pose."""
        if self.state != "Connected" or not self.have_state:
            self._robot_step = None
            self._update_controls()
            return
        self._robot_step = ("off", None, time.monotonic())
        LOG.info("Simulate: turning the motors off and stopping RobSlave")
        self._advance_robot_step()

    def _robot_problems(self):
        """Why the robot cannot take commands in Execute, short texts ([] when ready)."""
        if self.state != "Connected":
            return [self.tr("connecting…") if self.state == "Connecting" else self.tr("not connected")]
        m = self.snapshot.motion if self.have_state and self.snapshot else None
        if m is None:
            return [self.tr("no feedback")]
        problems = []
        if m.robs_slave_running is None or m.motors_on is None:
            problems.append(self.tr("state unknown"))
        if m.safety_ok is False:
            problems.append(self.tr("Safety blocked"))
        if m.robs_slave_running is False:
            problems.append(self.tr("RobSlave stopped"))
        if m.motors_on is False:
            problems.append(self.tr("Motors off"))
        return problems

    def _advance_robot_step(self):
        """Next step of an Execute / Simulate switch, from the latest feedback."""
        step = self._robot_step
        if step is None:
            return
        direction, requested, started = step
        if self.start_pending or self.motor_pending:
            return  # Wait for the request to finish.
        m = self.snapshot.motion if self.state == "Connected" and self.have_state and self.snapshot else None
        if time.monotonic() - started > self.ROBOT_STEP_S * 3:
            self._robot_step = None
            self.message(f"{'Execute' if direction == 'on' else 'Simulate'}: the robot did not confirm "
                         f"({requested or 'connection'}); check the controller and the pendant", logging.WARNING)
            self._update_controls()
            return
        if m is None:  # Not connected (yet), or no feedback.
            if direction == "off":
                self._robot_step = None
            elif self.state in ("Disconnected", "Error") and requested == "connect":
                self._robot_step = None
                self.message("Execute: could not connect to the controller", logging.WARNING)
            else:
                self._robot_step = ("on", "connect", started)
            self._update_controls()
            return
        if direction == "on":
            if m.safety_ok is False:
                self._robot_step = None
                self.message("Execute: safety inputs block the robot (Auto Enable or protective stop); clear "
                             "them on the robot, then press Execute again", logging.WARNING)
            elif m.robs_slave_running is None or m.motors_on is None:
                self._robot_step = None  # Unknown, not off: starting again would not help.
                self.message("Execute: RobSlave and motor state cannot be read (" + m.reason + ")",
                             logging.WARNING)
            elif not m.robs_slave_running:
                self._request_step("RobSlave", lambda: self.request_slave(True))
            elif not m.motors_on:
                self._request_step("motors", lambda: self.request_motor(True))
            else:
                self._robot_step = None
                self.message("Execute: robot ready (RobSlave running, motors on)")
        else:
            if m.moving:
                return
            if m.motors_on:
                self._request_step("motors off", lambda: self.request_motor(False))
            elif m.robs_slave_running:
                self._request_step("RobSlave stop", lambda: self.request_slave(False))
            else:
                self._robot_step = None
                self.message("Simulate: motors off and RobSlave stopped")
        self._update_controls()

    def _request_step(self, name, request):
        """Send a step once; again only if feedback has not confirmed it after ROBOT_STEP_S."""
        direction, requested, started = self._robot_step
        since = getattr(self, "_step_sent_at", 0.0)
        if requested == name and time.monotonic() - since < self.ROBOT_STEP_S:
            return
        self._robot_step = (direction, name, started)
        self._step_sent_at = time.monotonic()
        request()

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
        if self.self_collision_guard.isChecked() and (self._collision_pairs or self._collision_check_error):
            return  # The status bar shows why; the target can be changed again.
        self._live_sent = joints
        LOG.info("Live move: target %s, %s, speed %g%%", list(joints), self.path_type.currentData(),
                 self.speed.value())
        self.move_pending = True; self._update_controls()
        self.move_requested.emit(joints, self.speed.value(), self.path_type.currentData())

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
        motors = feedback.motors_on if feedback else None
        slave = feedback.robs_slave_running if feedback else None
        safety = feedback.safety_ok if feedback else None
        moving = bool(feedback and feedback.moving)
        running = self.sequence is not None
        self.self_collision_guard.setEnabled(not busy and not moving and not running)
        # Applies to every move and plot; switched only with the arm still.
        self.high_path_accuracy.setEnabled(not busy and not moving and not running)
        # Path type, speed and acceleration apply to Angles & target and Points only.
        motion_tab = self.tabs.currentWidget() in (self.joint_page, getattr(self, "points_page", None))
        self.path_type.setEnabled(motion_tab and not busy and not moving and not running)
        self.speed.setEnabled(motion_tab)
        self.acceleration.setEnabled(motion_tab)
        live = self.live_mode.isChecked() and self.execute_mode.isChecked()
        executing = self.execute_mode.isChecked() and not live  # Jog sends target changes itself.
        self._show_execute_state(moving)
        self.copy_actual.setEnabled(self.have_state and not busy)
        stopping = connected and (self.move_pending or moving or running)
        collision_blocked = self.self_collision_guard.isChecked() and bool(
            self._collision_pairs or self._collision_check_error)
        # Point runs check each move's path in the worker, so the current target
        # preview's collision state does not block them.
        self._can_run = executing and connected and self.have_state and ready and not busy
        enabled = self._can_run and not collision_blocked
        # Switching mode while anything runs or moves is not allowed (Stop first).
        plotting = hasattr(self, "plotter") and self.plotter.plotting
        for button in (self.simulate_mode, self.live_mode, self.execute_mode):
            button.setEnabled(not (busy or moving or running or plotting))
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
        has_points = self.points_table.rowCount() > 0
        selected = self._selected_point_row() is not None
        can_start = self._can_run and not running and not moving and has_points
        self.go_point.setEnabled(can_start and selected)
        self.run_points.setEnabled(can_start)
        cycling = connected and running and self.sequence["repeat"]
        self.cycle_points.setText(self.tr("Stop") if cycling else self.tr("Repeat"))
        self.cycle_points.setToolTip("Stop the cycle" if cycling else "Repeat all points in order until Stop.")
        self.cycle_points.setEnabled(cycling or can_start)
        for button in (self.update_point, self.preview_point, self.delete_point,
                       self.point_up, self.point_down):
            button.setEnabled(selected and not running)
        self.add_point.setEnabled(not running)
        plotting_now = hasattr(self, "plotter") and self.plotter.plotting
        for button in getattr(self, "pose_buttons", ()):
            button.setEnabled(bool(button.property("defined")) and not (running or plotting_now or busy or
                                                                       (executing and moving)))
        for button in getattr(self, "_pose_actual_buttons", ()):
            button.setEnabled(self.have_state)
        if hasattr(self, "plotter"):
            self.plotter._update_buttons()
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

    def _show_execute_state(self, moving):
        """Execute: green when the robot can take commands; yellow with the reason when it
        cannot (or while switching on). Pressing a yellow Execute tries again."""
        button = self.execute_mode
        problems = self._robot_problems() if button.isChecked() else []
        step = self._robot_step
        if step is not None and step[0] == "on":
            text = self.tr("Execute · {step}…").format(step={
                None: self.tr("starting"), "connect": self.tr("connecting"), "RobSlave": self.tr("starting RobSlave"),
                "motors": self.tr("motors on")}.get(step[1], step[1]))
        elif problems:
            text = self.tr("Execute · {problems}").format(problems=", ".join(problems))
        else:
            text = self.tr("Execute")
        yellow = button.isChecked() and (bool(problems) or step is not None)
        if (text, yellow) != getattr(self, "_execute_look", None):
            self._execute_look = (text, yellow)
            button.setText(text)
            button.setStyleSheet(EXECUTE_STYLE + (EXECUTE_WARNING_STYLE if yellow else ""))
        tip = ("Commands are sent to the robot: Move, Run, Plot and the Test tab. Pressing Execute connects, "
               "starts RobSlave and turns the motors on.")
        if problems:
            tip += "\nNow: " +", ".join(problems) + ". Press to try again (connect, RobSlave, motors)." + (
                " Safety blocked: clear Auto Enable or the protective stop on the robot first."
                if self.tr("Safety blocked") in problems else "")
        if step is not None and step[0] == "off":
            tip += "\nSimulate: turning the motors off and stopping RobSlave…"
        button.setToolTip(tip)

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
            **self.test_tab.settings(),
        )
