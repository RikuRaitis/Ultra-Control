"""Ultra-style RC7 control window. Network work remains in RobotWorker."""
from __future__ import annotations
from collections import deque
import logging
import math
import re
import time
from PySide6.QtCore import QT_TRANSLATE_NOOP, QThread, QTimer, QUrl, Signal, Slot, Qt, QSignalBlocker
from PySide6.QtGui import QActionGroup, QDesktopServices
import numpy as np
from PySide6.QtWidgets import (QMainWindow, QWidget, QHBoxLayout, QVBoxLayout, QGridLayout,
    QGroupBox, QLabel, QLineEdit, QSpinBox, QDoubleSpinBox, QPushButton, QCheckBox,
    QComboBox, QMenu, QSizePolicy, QSplitter, QToolButton, QButtonGroup)
from .. import config
from ..logging_setup import LOG_FILE
from ..plotter.surface import GROUND_NAME
from ..robot.collision import GROUND, SURFACE
from ..robot.robot_worker import MAX_POLL_HZ, RobotWorker
from .axis_row import JOG_STEPS, AxisHeader, AxisRow
from .form_grid import align_columns, pairs
from .scroll_tabs import ScrollTabs
from .robot_view import RobotView
from .view_panel import load_panel, load_styles
from .plotter_tab import PlotterTab
from .test_tab import TestTab
from . import wheel_guard
from .button_styles import MOVE_COLORS, paint_button, paint_mode_button
from .execute_state import ExecuteStateMixin
from .points_tab import PointsTab
from .poses_box import PosesBox
from .pause import PauseMixin
from .run_engine import RunEngineMixin
from .self_motion_tab import SelfMotionTab
from .selection import SelectionMixin
from .surface_tab import SurfaceTab
from .text_tab import TextTab

LOG = logging.getLogger(__name__)
STATUS_HISTORY = 10
COLLISION_PREVIEW_MS = 50  # Collision preview after the last target change in this time.
# While a run goes, feedback is followed at every sample, but the display (3D robot, joint rows,
# buttons) follows at most this often: drawn at every sample (about 50 Hz), the shown window's main
# thread was busy all the time and the next moves went out late (robot, 2026-12-17 B11: T24 from the
# app 44.9 s against 22.3 s from the script; median 0.27 s between sends against 0.15 s).
RUN_DISPLAY_MS = 100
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


def plane_pair(pair):
    """Whether a collision pair is with a checked surface or the ground."""
    return any(name == GROUND or name.startswith(SURFACE) for name in pair)


class ModeButton(QPushButton):
    """Simulate (green) / Execute (red): checked by click (exclusive group)."""
    def __init__(self, label, kind):
        super().__init__(label)
        self.setCheckable(True)
        self.kind, self.warning = kind, False
        self.toggled.connect(lambda _checked: self.paint())
        self.paint()

    def paint(self):
        paint_mode_button(self, self.kind, self.warning)


JOG_HELP = ("\nSimulate: only the target moves. Execute: the robot moves straight away, from its actual pose "
            "(unsent target changes are dropped).")


class UltraWindow(SelectionMixin, PauseMixin, RunEngineMixin, ExecuteStateMixin, QMainWindow):
    connect_requested = Signal(str, int, int)
    disconnect_requested = Signal()
    rate_requested = Signal(int)
    robs_slave_requested = Signal(bool)
    motor_requested = Signal(bool)
    # Continuous motion: first move of a chain; also every arc move (last value: via joints or None).
    # The blend value is False, True (@P) or a numeric pass n (@n), so it travels as object.
    blend_move_requested = Signal(object, float, str, object, object, object)  # ..., via, speed share
    # Continuous motion: following moves (target, previous target, speed, path, blend, via).
    queue_move_requested = Signal(object, object, float, str, object, object, object)
    move_requested = Signal(object, float, str)
    ground_free_move_requested = Signal(object, float, str)  # A Pen Z jog step on the Plotter tab.
    halt_requested = Signal()
    shutdown_requested = Signal()
    collision_guard_requested = Signal(bool)
    acceleration_requested = Signal(object)  # Percent, or None for automatic.
    path_accuracy_requested = Signal(object)  # DENSO high path accuracy on (True) or off.
    prechecked_requested = Signal(object)    # Targets whose path was checked in advance.
    spline_prepare_requested = Signal(object)  # Free curve points to define ahead of their move.
    run_begin_requested = Signal()  # A plot starts: before its free curves (worker.begin_run).

    def __init__(self, client, mock=False):
        super().__init__(); self.client = client; self.mock = mock
        self.states_seen = 0; self.state = "Disconnected"; self.snapshot = None; self.have_state = False; self.move_pending = False
        self.start_pending = False; self.motor_pending = False; self.closing = False; self.editing_xyz = False; self.targets_initialized = False
        self._simulated_target = None  # The target while a simulation shows its pose (show_simulated_pose).
        self._collision_checker = None  # Built on first use (collision_checker()).
        self._collision_setup_error = ""
        # Slider ticks coalesce into one collision preview (_schedule_collision_preview).
        self._collision_timer = QTimer(self)
        self._collision_timer.setSingleShot(True)
        self._collision_timer.setInterval(COLLISION_PREVIEW_MS)
        self._collision_timer.timeout.connect(self._collision_preview_due)
        self._display_timer = QTimer(self)  # The latest feedback on screen while a run goes (RUN_DISPLAY_MS).
        self._display_timer.setSingleShot(True)
        self._display_timer.timeout.connect(self._show_state_display)
        self._display_shown_at = 0.0
        self._collision_check_error = ""
        self._collision_pairs = ()
        self.surface_checks = {}  # Settings tab: "keep clear of this surface", by its name.
        self._shown_planes = self._shown_down = None
        self.sequence = None  # Active point run: joints, names, index, repeat, phase.
        self.setWindowTitle("Ultra Control — DENSO RC7M VP-6242E" + (" [MOCK]" if mock else "")); self.resize(1450, 900)
        wheel_guard.install()  # The wheel scrolls tabs; a field changes only after a click.
        self.setStyleSheet(wheel_guard.FOCUS_STYLE)
        self._build(); self._start_worker()
        # Needs the worker for its signals; built after it.
        self.test_tab = TestTab(self)
        self.tabs.addTab(self.test_tab, "Test")
        for index, page in enumerate((self.joint_page, self.plotter, self.text_tab, self.tool_page,
                                      self.points_page, self.surface_tab, self.self_motion, self.settings_page,
                                      self.test_tab)):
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
        # Each tab scrolls on its own; the tab titles (wrapping onto more rows) and the boxes above and below stay in view.
        self.tabs = ScrollTabs(); self.tabs.titles.align_with(self.simulate_mode, self.execute_mode); side_layout.addWidget(self.tabs.titles); side_layout.addWidget(self.tabs, 1)
        self._tool_box(); self._motion_box(); self._joint_box(); self._points_box(); self._poses_box()
        self.self_motion = SelfMotionTab(self); self.tabs.addTab(self.self_motion, self.tr("Self-motion"))
        self._settings_tab()
        self._view_settings()
        side_layout.addWidget(self.motion_box)  # Always visible below the scrolling panel.
        self._status_bar()
        # Surfaces (user, 2026-12-30), before the Plotter: it can plot on one.
        self.surface_tab = SurfaceTab(self)
        self.tabs.addTab(self.surface_tab, self.tr("Surface"))
        self._fill_cartesian_surfaces()
        self._show_surface_checks()
        # Built last: it reports through the status bar while restoring the saved drawing.
        self.plotter = PlotterTab(self)
        self.plotter.link_high_path_accuracy(self.high_path_accuracy)  # Also in its Advanced settings.
        self.tabs.addTab(self.plotter, "Plotter", footer=self.plotter.footer)
        self.text_tab = TextTab(self)  # Text to plot (user, 2026-12-18): sent to the Plotter.
        self.tabs.addTab(self.text_tab, self.tr("Text plotting"))
        for button in self.plotter.pen_row.step_buttons:
            button.setToolTip(button.toolTip() + JOG_HELP)
        self.plotter.sync_pen_row()
        self.surface_tab.changed.connect(self._surfaces_changed)
        self._connect_selection()
        self._surfaces_changed()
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
        """Row 1: Simulate / Execute and Connect. Row 2: preset pose buttons (_poses_box). The
        controller address and feedback rate are on the Settings tab (since 2026-12-14).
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
        self.rate=QSpinBox(); self.rate.setRange(1,MAX_POLL_HZ); self.rate.setValue(config.POLL_HZ); self.rate.setSuffix(" Hz")
        self.rate.setToolTip(self.tr("Feedback rate: how often the controller state is read"))
        self.rate.setAccessibleName(self.tr("Feedback rate"))
        self.rate.setButtonSymbols(QSpinBox.NoButtons)
        self.ip.setToolTip("Controller IP address or host name"); self.ip.setAccessibleName("IP")
        # Connect, IP, port and rate: Settings tab, Connection box (_settings_tab, 2026-12-14). Execute also connects.
        self.connection_button = QPushButton("Connect")
        self.connection_button.setToolTip(self.tr("Connect for feedback only (the actual pose); Execute also "
                                                  "connects."))
        self.connection_button.clicked.connect(self.toggle_connection)
        # Motors and RobSlave by hand (Settings tab, back on 2026-12-14; Execute and Simulate also
        # switch them). The worker and client check the controller's state before each request.
        # Each shows the state (Motors ON in red, RobSlave running in green) and a click switches it
        # (2026-12-14).
        self.motor_button = QPushButton(self.tr("Motors OFF"))
        self.motor_button.clicked.connect(lambda: self.request_motor(not self._motors_on()))
        self.slave_button = QPushButton(self.tr("RobSlave stopped"))
        self.slave_button.clicked.connect(lambda: self.request_slave(not self._robs_slave_running()))
        self._connection_grid = g  # The preset pose buttons join it (_poses_box).
        self._robot_step = None  # Execute / Simulate: ("on" | "off", step requested, time) while switching.
        self.mode_group.buttonToggled.connect(self._mode_changed)
        self.execute_mode.clicked.connect(self.enable_robot)
        self.simulate_mode.clicked.connect(self.disable_robot)
        self.rate.valueChanged.connect(self.rate_requested.emit)
        # Always visible above the scrolling panel.
        self.side_layout.insertWidget(0, box)

    def _tool_box(self):
        from .tool_tab import ToolTab
        self.tool_tab = self.tool_page = ToolTab(self)
        self.tool_offset = self.tool_tab.tcp  # TCP spins (mm, flange frame).
        self.tool_box = self.tool_tab.box     # Tool box spins, by TOOL_BOX_MM key.
        self.tabs.addTab(self.tool_tab, self.tr("Tool"))
        self.robot_view.panel.tool_part_colors = self.tool_tab.part_colors
        self.robot_view.panel.set_tool_part_color = self.tool_tab.set_part_color
        self.robot_view.set_tool(self.tool_offset_mm(), self.cartesian_at_tool())
        for spin in self.tool_offset:
            spin.valueChanged.connect(self._tool_changed)

    def _settings_tab(self):
        """App settings that belong to no other tab, in boxes: connection, motion, the
        self-collision guard, the 3D view and the preset poses (_poses_box; the Poses tab until
        2026-12-14). Labels and fields line up across the boxes (form_grid.py)."""
        page = QWidget(); v = QVBoxLayout(page)
        grids = []

        def box(title):
            group = QGroupBox(title); grid = QGridLayout(group)
            v.addWidget(group); grids.append(grid)
            return grid

        g = box(self.tr("Connection"))
        ip_label = QLabel(self.tr("IP")); ip_label.setToolTip("Controller IP address or host name")
        pairs(g, ((ip_label, self.ip), (self.tr("Port"), self.port), (self.tr("Feedback rate"), self.rate),
                  (None, self.connection_button), (None, self.motor_button), (None, self.slave_button)))
        g = box(self.tr("Motion"))
        pairs(g, ((self.tr("Interpolation"), self.path_type), (self.tr("Speed"), self.speed),
                  (self.tr("Acceleration"), self.acceleration), (None, self.high_path_accuracy)))
        self.full_detail_robot = QCheckBox(self.tr("Full-detail robot model in the 3D view"))
        self.full_detail_robot.setToolTip(self.tr(
            "Draw the robot with its full meshes (about 55,000 triangles) instead of the simplified ones "
            "(about 19,000). Sharper edges; the 3D view may turn more slowly. The self-collision guard "
            "always uses the full meshes."))
        self.full_detail_robot.setChecked(bool(getattr(config, "VIEW_FULL_DETAIL_ROBOT", False)))
        if self.full_detail_robot.isChecked():
            self.robot_view.set_full_detail(True)
        self.full_detail_robot.toggled.connect(self.robot_view.set_full_detail)
        self.tool_wrist_check = QCheckBox(self.tr("Check the tool against the wrist (link 5)"))
        self.tool_wrist_check.setToolTip(self.tr(
            "The self-collision guard also checks the tool against link 5, the wrist housing behind the "
            "flange. Off by default: the wrist model's envelope reaches the flange face, so a tool mounted "
            "on the face always seems to touch it. The tool is always checked against the base and "
            "links 1–4. A tool that lies wholly in front of the flange face can never reach the wrist."))
        self.tool_wrist_check.setChecked(bool(getattr(config, "COLLISION_TOOL_WRIST_CHECK", False)))
        self.tool_wrist_check.toggled.connect(self._tool_wrist_check_changed)
        g = box(self.tr("Self-collision"))
        g.addWidget(self.self_collision_guard, 0, 0, 1, 4); g.addWidget(self.tool_wrist_check, 1, 0, 1, 4)
        note = QLabel(self.tr("Keep the tool and links 2–6 clear of:"))
        note.setToolTip(self.tr(
            "The self-collision guard keeps the tool and links 2–6 in front of each ticked surface (Surface tab), "
            "whose plane has no edge; 1 mm behind it is allowed, for a pen on the paper. Untick a surface to "
            "work behind or below it."))
        g.addWidget(note, 2, 0, 1, 4)
        self.surface_check_rows = QVBoxLayout(); self.surface_check_rows.setContentsMargins(16, 0, 0, 0)
        g.addLayout(self.surface_check_rows, 3, 0, 1, 4)  # One per surface (_show_surface_checks).
        g = box(self.tr("3D view"))
        g.addWidget(self.full_detail_robot, 0, 0, 1, 4)
        v.addWidget(self.poses_box); grids += self._pose_grids
        v.addStretch(1)
        align_columns(grids)
        self.settings_page = page
        self.tabs.addTab(page, self.tr("Settings"))

    def _tool_wrist_check_changed(self, checked):
        if self._collision_checker is not None:
            self._collision_checker.set_tool_wrist_check(checked)
        self._schedule_collision_preview()
        if hasattr(self, "plotter"):
            self.plotter.invalidate_track()

    # ----- Surfaces the guard keeps clear of (Settings tab; user, 2026-12-31: was "Check the ground") -----
    def _show_surface_checks(self):
        """One checkbox per surface; greyed while its points give no plane."""
        rows = [(s.name, s.check, self.surface_tab.plane(s)[0] is not None) for s in self.surface_tab.surfaces]
        if rows == [(name, box.isChecked(), box.isEnabled()) for name, box in self.surface_checks.items()]:
            return
        for box in self.surface_checks.values():
            self.surface_check_rows.removeWidget(box)
            box.hide()
            box.deleteLater()
        self.surface_checks = {}
        for name, checked, usable in rows:
            box = QCheckBox(self.tr("{0} (Z 0 mm)").format(name) if name == GROUND_NAME else name)
            box.setChecked(checked)
            box.setEnabled(usable)
            box.setToolTip(self.tr("Keep the arm and the tool in front of {0}.").format(name) if usable else
                           self.tr("{0} has no plane yet (Surface tab).").format(name))
            box.toggled.connect(lambda on, name=name: self.check_surface(name, on))
            self.surface_check_rows.addWidget(box)
            self.surface_checks[name] = box

    def check_surface(self, name, on):
        """Whether the self-collision guard keeps clear of the surface `name`."""
        self.surface_tab.surface(name).check = bool(on)
        with QSignalBlocker(self.surface_checks[name]):
            self.surface_checks[name].setChecked(bool(on))
        self._planes_changed()

    def checked_planes(self):
        """The guard's planes: [(name, unit normal, normal · point in m)] of the ticked surfaces."""
        from ..robot.collision import GROUND_PLANE
        planes = []
        for surface in self.surface_tab.surfaces:
            plane = self.surface_tab.plane(surface)[0] if surface.check else None
            if plane is not None:
                planes.append(GROUND_PLANE if surface.fixed else
                              (SURFACE + surface.name, tuple(round(float(v), 9) for v in plane.normal),
                               round(float(plane.normal @ plane.centre) / 1000.0, 9)))
        return planes

    def _planes_changed(self):
        planes = self.checked_planes()
        if planes == self._shown_planes:
            return
        first, self._shown_planes = self._shown_planes is None, planes
        if self._collision_checker is not None:
            self._collision_checker.planes = planes
        self._schedule_collision_preview()
        if hasattr(self, "plotter") and not first:
            self.plotter.invalidate_track()

    def tool_box_mm(self):
        """The tool box (TOOL_BOX_MM keys, mm) when it stands for the tool; None when the tool
        has 3D parts or the box has no volume."""
        return self.tool_tab.box_mm()

    def tool_points_mm(self):
        """Every collision point of the tool (mm, flange frame: its parts or its box), or None."""
        return self.tool_tab.points_mm()

    def tool_key(self):
        """Fingerprint of the tool's collision geometry, wrist and ground check (toolpath cache)."""
        return (self.tool_tab.key() + ("+wrist" if self.tool_wrist_check.isChecked() else "")
                + "".join("+ground" if name == GROUND else f"+{name}{normal}{offset}"
                          for name, normal, offset in self.checked_planes()))

    def tool_offset_mm(self):
        return [spin.value() for spin in self.tool_offset]

    def cartesian_at_tool(self):
        """True: Cartesian targets are the tool's TCP (a tool is loaded); False: the J6 flange (No
        tool). 2026-12-16: follows the Tool tab (was the Point setting on Angles & target)."""
        tab = getattr(self, "tool_tab", None)
        return tab is not None and tab.tool.folder is not None

    def _tool_changed(self, *_):
        # Keep the joint target; only the Cartesian reference point moves.
        self.robot_view.set_tool(self.tool_offset_mm(), self.cartesian_at_tool())
        self._sync_xyz_from_target()
        self._show_actual_rows()
        self._schedule_points_view()
        if hasattr(self, "plotter"):
            self.plotter.apply_tool_orientation()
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
                          small_step=0.1, big_step=5.0, steps=JOG_STEPS)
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
        """The move button (Simulate / Execute / Stop) under the tabs, and the motion settings
        shared by every tab (shown on the Settings tab, _settings_tab, since 2026-12-14)."""
        self.motion_box = QWidget(); g = QHBoxLayout(self.motion_box); g.setContentsMargins(0, 0, 0, 0)
        g.addStretch(1)
        self.path_type=QComboBox()
        for label, value in PATH_TYPES: self.path_type.addItem(self.tr(label), value)
        index=self.path_type.findData(getattr(config, "PATH_TYPE", "joint"))
        self.path_type.setCurrentIndex(max(0, index))
        self.path_type.setToolTip(
            "Joint (arc): every joint moves together; the tool follows a curve.\n"
            "Linear: the controller moves its active tool point in a straight line "
            "(J6 flange with controller Tool0, not this app's tool offset). "
            "Can be rejected near singularities or joint limits.")
        self.path_type.setMinimumContentsLength(6)
        self.path_type.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.speed=QDoubleSpinBox(); self.speed.setRange(.1,config.MAX_MOTION_SPEED_PERCENT); self.speed.setValue(config.DEFAULT_SPEED_PERCENT); self.speed.setSuffix(" %")
        self.execute=QPushButton("Simulate")
        # Simulate / Execute / Stop: the same width whatever the text.
        self.execute.setFixedWidth(max(self.execute.fontMetrics().horizontalAdvance(text)
                                       for text in ("Simulate", "Execute", "Continue", "Stop")) + 36)
        g.setSpacing(1)
        g.addWidget(self.execute)
        # The arrow beside it (user, 2026-12-31). While something runs: Pause, at once (pause.py). Paused, or
        # after a plot stopped on an error: what the button does, Stop or Continue.
        self.stop_choice = QToolButton(); self.stop_choice.setArrowType(Qt.DownArrow)
        self.stop_choice.setPopupMode(QToolButton.InstantPopup)
        self.stop_choice.setAccessibleName("Pause, Stop or Continue")
        self.stop_choice.setSizePolicy(QSizePolicy.Fixed, QSizePolicy.Preferred)
        menu = QMenu(self.stop_choice); group = QActionGroup(menu)
        self.pause_action = menu.addAction(self.tr("Pause")); self.pause_action.triggered.connect(lambda *_: self.pause_run())
        self.stop_action, self.continue_action = (group.addAction(menu.addAction(text)) for text in
                                                  (self.tr("Stop"), self.tr("Continue")))
        for action in (self.stop_action, self.continue_action):
            action.setCheckable(True)
        self.stop_action.setChecked(True)
        for action in (self.stop_action, self.continue_action):
            action.toggled.connect(lambda *_: self._update_controls())
        self.stop_choice.setMenu(menu); self.stop_choice.hide()
        g.addWidget(self.stop_choice)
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
        self.high_path_accuracy = QCheckBox(self.tr("High path accuracy"))
        self.high_path_accuracy.setChecked(bool(getattr(config, "HIGH_PATH_ACCURACY", False)))
        self.high_path_accuracy.setToolTip(
            "DENSO high path accuracy (RobSlave SetHighPathAccuracy): the controller follows the "
            "programmed path more closely at speed.\nSwitched before the next move or run, with the arm "
            "still. Measured at 25%: a 90° blended corner passed 5.3 mm from the corner instead of "
            "5.8 mm.\nThe effect on curves and on plot time is not measured yet; the plot time estimate "
            "does not include it.")
        self.collision_status = QLabel(self)  # Status bar, shown when the guard blocks the target.
        self.execute.clicked.connect(self.move_or_stop)

    def _points_box(self):
        """The Points tab (points_tab.py). The widgets tests and the run engine use are also
        attributes of the window."""
        tab = self.points_tab = PointsTab(self)
        self.points_page = tab
        self.points_table = tab.table
        self.add_point, self.update_point = tab.add_button, tab.update_button
        self.go_point, self.run_points, self.cycle_points = tab.go_button, tab.run_button, tab.cycle_button
        self.sequence_status = tab.status
        self.tabs.addTab(tab, self.tr("Points"))

    def _poses_box(self):
        """Poses box (Settings tab, poses_box.py); its go-to buttons sit under Simulate / Execute."""
        box = self.poses_box = PosesBox(self)
        self._pose_grids, self._pose_actual_buttons = box.grids, box.actual_buttons
        self.pose_names, self.pose_spins, self.pose_buttons = box.names, box.spins, box.buttons
        self.set_pose, self.preset_poses, self.go_to_pose = box.set_pose, box.preset_poses, box.go_to
        self._connection_grid.addLayout(box.button_row, 1, 0, 1, 5)  # Under Simulate / Execute.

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
        Jog does not follow, and end_simulated_pose() puts the target back (or keeps this pose)."""
        if self._simulated_target is None:
            self._simulated_target = [s.value() for s in self.joint_spins]
        self.robot_view.set_target(list(joints))  # Unrounded: the 3D view follows the exact pose.
        for spin, slider, value in zip(self.joint_spins, self.joint_sliders, joints):
            with QSignalBlocker(spin):
                spin.setValue(float(value))
            self._sync_slider(slider, spin.value())
        self._sync_xyz_from_target()

    def end_simulated_pose(self, keep=False):
        """A simulation ended: Angles & target and the target robot show the target again.
        `keep` (Stop pressed, 2026-12-14): the target stays where the simulation stopped, as
        the real arm does."""
        saved, self._simulated_target = self._simulated_target, None
        if keep and saved is not None:
            self._show_joint_target([s.value() for s in self.joint_spins])  # The simulated pose.
            return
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
                self._collision_checker.tool_wrist_check = self.tool_wrist_check.isChecked()
                self._collision_checker.planes = self.checked_planes()
                self._collision_checker.set_tool_shapes(self.tool_tab.shapes_mm)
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
                from ..robot.collision import pairs_text
                pairs = pairs_text(self._collision_pairs)
                ground = [pair for pair in self._collision_pairs if plane_pair(pair)]
                kind = "collision" if len(ground) == len(self._collision_pairs) else "self-collision"
                text = f"Move blocked: possible {kind} ({pairs})"
                if ground:
                    text += ". Surfaces to keep clear of: Settings tab, Self-collision"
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
        # Surface and Orientation first (user, 2026-12-31; Orientation "Tool Z down" and "Down is" before).
        self.cartesian_surface = QComboBox(); self.cartesian_surface.setAccessibleName("Surface")
        self.cartesian_surface.setToolTip(self.tr(
            "The surface (Surface tab) that Orientation Perpendicular is about. X, Y and Z stay the robot's "
            "coordinates."))
        self.orientation = QComboBox(); self.orientation.setAccessibleName("Orientation")
        self.orientation.addItem(self.tr("Free"), False)
        self.orientation.addItem(self.tr("Perpendicular"), True)
        # Settings before 2026-12-31: a tool axis (0: free), down or into the selected surface.
        saved = getattr(config, "CARTESIAN_PERPENDICULAR", None)
        self.orientation.setCurrentIndex(int(bool(getattr(config, "TOOL_DOWN_AXIS", 0)) if saved is None else bool(saved)))
        self._wanted_surface = getattr(config, "CARTESIAN_SURFACE", None) or (
            getattr(config, "SURFACE_SELECTED", None) if getattr(config, "ORIENTATION_REFERENCE", "") == "surface" else None)
        self.orientation.setToolTip(self.tr(
            "Perpendicular: the tool's axis (Tool tab, Orientation) points straight into the surface. X/Y/Z edits "
            "solve all joints, and J1–J3 edits turn the wrist (J4–J6) to keep it. Editing J4–J6 sets it to Free."))
        self.orientation.currentIndexChanged.connect(self.cartesian_changed)
        self.cartesian_surface.currentIndexChanged.connect(self._cartesian_surface_changed)
        g.addWidget(AxisHeader(self.tr("Surface"), self.cartesian_surface),8,0,1,6)
        g.addWidget(AxisHeader(self.tr("Orientation"), self.orientation),9,0,1,6)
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
            g.addWidget(row,i+10,0,1,6)

    @Slot(bool)
    def move_result(self, accepted):
        """RunEngineMixin.move_result as a slot of this QObject class. A slot of a plain mixin has
        no receiver for Qt, so the worker's signal ran it on the worker thread, which ended a plot
        from there (robot, 2026-12-30: "Timers cannot be stopped from another thread" after a
        refused move)."""
        super().move_result(accepted)

    def _fill_cartesian_surfaces(self):
        """The Surface list on Angles & target: every surface with a plane."""
        combo = self.cartesian_surface
        wanted = combo.currentData() if combo.count() else self.surface_tab.renamed.get(
            self._wanted_surface, self._wanted_surface)
        names = [s.name for s in self.surface_tab.surfaces if self.surface_tab.plane(s)[0] is not None]
        if names == [combo.itemData(i) for i in range(combo.count())]:
            return
        with QSignalBlocker(combo):
            combo.clear()
            for name in names:
                combo.addItem(name, name)
            combo.setCurrentIndex(max(0, combo.findData(wanted)))
        if wanted and wanted not in names and self.orientation.currentData():
            self._set_free(self.tr("{0} is gone").format(wanted))

    def _cartesian_surface_changed(self, *_):
        if self.orientation.currentData():
            self.cartesian_changed()

    def _set_free(self, why):
        with QSignalBlocker(self.orientation):
            self.orientation.setCurrentIndex(0)
        self._schedule_points_view()
        self.message(f"{why}; Orientation set to Free")

    def orientation_text(self):
        """"Free" or "Perpendicular to Ground"."""
        if not self.orientation.currentData():
            return self.orientation.currentText()
        return self.tr("Perpendicular to {0}").format(self.cartesian_surface.currentText() or GROUND_NAME)

    def down_vector(self):
        """Where the tool's axis points when perpendicular: into the chosen surface."""
        tab = getattr(self, "surface_tab", None)
        surface = tab.surface(self.cartesian_surface.currentData()) if tab is not None else None
        plane = tab.plane(surface)[0] if surface is not None else None
        return (0.0, 0.0, -1.0) if plane is None else tuple(float(v) for v in -plane.normal)

    def tool_axis(self):
        """The tool's axis that points at the surface (0, 1, 2): its Orientation on the Tool tab, else the pen axis."""
        axis = self.tool_tab.tool.down_axis
        if axis is None:
            plotter = getattr(self, "plotter", None)
            axis = plotter.pen_axis.currentData() if plotter is not None else int(getattr(config, "PLOTTER_PEN_AXIS", 2))
        return axis

    def _surfaces_changed(self):
        self._check_picked()
        self.robot_view.set_surfaces(self.surface_tab.view_data())
        self._show_surface_checks()
        self._fill_cartesian_surfaces()
        down = self.down_vector()
        if self._shown_down not in (None, down) and self.selected_down_axis() is not None:
            self.cartesian_changed()
        self._shown_down = down
        self._planes_changed()
        self.plotter.surfaces_changed()
        self.show_instances()

    def points_changed(self):
        """The Points tab's table was drawn again."""
        if hasattr(self, "_undo_deleted"):  # Built.
            self._check_picked()

    def show_pen_tip_target(self, xyz_mm, down, what, seeds=()):
        """The target with its pen tip at `xyz_mm`, the pen axis (Plotter tab) along `down` (None:
        straight down); no motion. Solved from the target, then from each of `seeds` (joints, such
        as where the point was stored), until one converges."""
        view = self.robot_view
        starts = [view.target] + [{f"joint{i}": float(v) for i, v in enumerate(seed, 1)} for seed in seeds if seed]
        for start in starts:
            solution = view.model.solve_tcp_ik(np.asarray(xyz_mm, float) / 1000.0, start,
                                               down_axis=self.plotter.pen_axis.currentData(),
                                               tool_offset=view.tool_offset, down_vector=down)
            if solution.converged:
                break
        if not solution.converged:
            self.message(f"{what} is not reachable with the pen perpendicular to the surface "
                         f"({solution.position_error * 1000:.1f} mm, {solution.orientation_error_deg:.1f}° off)",
                         logging.WARNING)
            return
        self._show_joint_target([solution.joint_deg[f"joint{i}"] for i in range(1, 7)])
        self.message(f"Target pen tip on {what} (preview only)")

    def shift_target(self, step_mm, down=None):
        """Move the target's X / Y / Z by the vector `step_mm` in one step. `down` (tool axis,
        vector): turn that axis along the vector too; None: as Orientation says."""
        self.editing_xyz = True
        try:
            for spin, step in zip(self.xyz, step_mm):
                spin.setValue(spin.value() + float(step))
        finally:
            self.editing_xyz = False
        if down is None:
            self.cartesian_changed()
        else:
            self._solve_cartesian(*down)
            if self.selected_down_axis() is not None:
                self.target_changed()  # Free when this turned the tool off its surface.

    def jog_pen_tip(self, step_mm, what, down=None, ignore_ground=False):
        """shift_target as a jog step button: Simulate moves only the target, Execute moves the
        robot from where it is."""
        if self._sends_moves():
            if not self._robot_can_take(what):
                return
            self._copy_joint_targets(self.snapshot.joints)
        self.shift_target(step_mm, down)
        if self._sends_moves():
            ik = getattr(self, "_last_xyz_ik", None)
            if ik is not None and not ik.converged:
                self._copy_joint_targets(self.snapshot.joints)
                self.message(f"{what} not sent: no exact pose there ({ik.position_error * 1000:.1f} mm, "
                             f"{ik.orientation_error_deg:.1f}° off)", logging.WARNING)
                return
            self._send_target(what, ignore_ground=ignore_ground)

    def selected_down_axis(self):
        """The tool axis held perpendicular to the surface, or None (Free)."""
        return self.tool_axis() if self.orientation.currentData() else None

    def _view_settings(self):
        """The View panel over the 3D view: item styles and panel state from settings.json
        (the older separate SHOW_* / LEGEND_HIDDEN / opacity keys on first start)."""
        view = self.robot_view
        view.panel.load(load_styles(getattr(config, "VIEW_ITEMS", None), legacy=config),
                        load_panel(getattr(config, "VIEW_PANEL", None), legacy=config))
        view.apply_all_styles()
        view.set_xray(getattr(config, "VIEW_XRAY", True) is not False)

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
        self.run_begin_requested.connect(self.worker.prepare_move, Qt.DirectConnection)  # Stop no longer applies.
        self.run_begin_requested.connect(self.worker.begin_run)  # Queued: before the curve requests.
        self.spline_prepare_requested.connect(self.worker.prepare_spline)
        self.acceleration.valueChanged.connect(self._acceleration_changed)
        self._acceleration_changed(self.acceleration.value())
        self.path_accuracy_requested.connect(self.worker.set_high_path_accuracy)
        self.high_path_accuracy.toggled.connect(self._path_accuracy_changed)
        self._path_accuracy_changed(self.high_path_accuracy.isChecked())
        self.move_requested.connect(self.worker.prepare_move, Qt.DirectConnection)
        self.ground_free_move_requested.connect(self.worker.prepare_move, Qt.DirectConnection)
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
        self.ground_free_move_requested.connect(worker.move_ignoring_ground)
        self.halt_requested.connect(worker.halt)
        self.shutdown_requested.connect(worker.shutdown)
        worker.status.connect(self.set_status)
        worker.state.connect(self.show_state)
        worker.stale.connect(self.clear_state)
        worker.message.connect(self.message)
        worker.request_finished.connect(self.move_done)
        worker.move_result.connect(self.move_result)  # A slot of this class: runs on the GUI thread.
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
            tip = None if joints is None else self.plotter.above_surface(
                self.robot_view.current_pose(self.robot_view.tool_offset)[:3, 3] * 1000.0)
            self.plotter.pen_row.set_actual(tip)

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
        if hasattr(self, "plotter"):
            self.plotter.sync_pen_row()

    def target_changed(self, joint=None):
        """A joint target changed (`joint`: 0-based index of the edited joint, None when the
        targets were copied from the robot or a pose).
        With a restriction, J1–J3 edits turn the wrist to keep it; other edits turn it off.
        Copied targets keep the restriction when their pose already satisfies it."""
        axis = self.selected_down_axis()
        if axis is not None and joint is None:
            error = tool_axis_error(self.robot_view.model, [s.value() for s in self.joint_spins], axis,
                                    self.down_vector())
            if error > RESTRICTION_TOLERANCE_DEG:
                self._set_free(f"{self.orientation_text()} does not hold for the copied pose ({error:.1f}° off)")
                axis = None
        elif axis is not None and joint < 3:
            wrist, error = keep_axis_down(self.robot_view.model, [s.value() for s in self.joint_spins], axis,
                                          [config.JOINT_LIMITS[f"J{i}"] for i in (4, 5, 6)], self.down_vector())
            if error <= RESTRICTION_TOLERANCE_DEG:
                for spin, slider, value in zip(self.joint_spins[3:], self.joint_sliders[3:], wrist):
                    with QSignalBlocker(spin):
                        spin.setValue(value)
                    self._sync_slider(slider, spin.value())
            else:
                self._set_free(f"{self.orientation_text()} cannot be kept within the wrist limits ({error:.1f}° off)")
                axis = None
        else:
            axis = None
        if axis is None:
            with QSignalBlocker(self.orientation):
                self.orientation.setCurrentIndex(0)
        self.robot_view.set_target([s.value() for s in self.joint_spins])
        self._sync_xyz_from_target()
        self._schedule_collision_preview()
        self._update_controls()

    def _copy_joint_targets(self, joints):
        for spin, slider, value in zip(self.joint_spins, self.joint_sliders, joints):
            with QSignalBlocker(spin):
                spin.setValue(value)
            self._sync_slider(slider, spin.value())
        self.target_changed()

    def cartesian_changed(self):
        if self.editing_xyz:return
        self._solve_cartesian(self.selected_down_axis(), self.down_vector())

    def _solve_cartesian(self, axis, down):
        """The joint targets for X / Y / Z, the tool `axis` (None: free) along `down`."""
        joints, solution=self.robot_view.solve_target_xyz_mm([x.value() for x in self.xyz], axis, down)
        self._last_xyz_ik = solution  # jog_step refuses an X/Y/Z step in Execute it could not solve.
        for spin,slider,value in zip(self.joint_spins,self.joint_sliders,joints):
            with QSignalBlocker(spin):spin.setValue(value)
            self._sync_slider(slider, spin.value())
        # Frequent while dragging sliders: shown in the status bar, kept out of the log file.
        if not solution.converged:
            self.message(f"Closest IK target: {solution.position_error*1000:.1f} mm residual", logging.DEBUG)
        if hasattr(self, "plotter"):
            self.plotter.sync_pen_row()
        self._schedule_collision_preview()
        self._update_controls()
    def toggle_connection(self):
        if self.state == "Connected":
            self.disconnect_robot()
        elif self.state in ("Disconnected", "Error"):
            self.connect_robot()
    def connect_robot(self): self.clear_state();self.set_status("Connecting");self.connect_requested.emit(self.ip.text().strip(),self.port.value(),self.rate.value())
    def disconnect_robot(self): self.set_status("Disconnecting");self.disconnect_requested.emit()
    @staticmethod
    def _show_switch(button, on, pending, color, texts, tips):
        """A Settings switch button: its text and colour show the state (on: `color`; off or not
        known: plain); "…" while a request is under way. A click switches it."""
        state = 2 if on is None else 0 if on else 1
        button.setText(texts[state] + ("…" if pending else ""))
        button.setToolTip(tips[state])
        paint_button(button, color if on else None, keep_when_disabled=True)

    def _motors_on(self):
        m = self.snapshot.motion if self.have_state and self.snapshot else None
        return None if m is None else m.motors_on

    def _robs_slave_running(self):
        m = self.snapshot.motion if self.have_state and self.snapshot else None
        return None if m is None else m.robs_slave_running

    def request_slave(self, enabled):
        self.start_pending=True;self._update_controls();self.robs_slave_requested.emit(enabled)
    def request_motor(self,on):
        self.motor_pending=True;self._update_controls();self.motor_requested.emit(on)
    def _can_continue(self):
        """The Plotter tab offers Stop / Continue: its plot was paused or stopped on an error, and nothing runs."""
        plotter = getattr(self, "plotter", None)
        return (plotter is not None and plotter.interrupted is not None and self.execute_mode.isChecked()
                and self.tabs.currentWidget() is plotter and self.sequence is None and not self.move_pending)

    def move_or_stop(self):
        self._flush_collision_preview()
        plotter = getattr(self, "plotter", None)
        if self._paused_here():
            if self.continue_action.isChecked():
                self.continue_paused()
            else:
                self.end_pause()
            return
        if self.tabs.currentWidget() is self.self_motion:
            self.self_motion.start_or_stop()
            self._update_controls()
            return
        if self._can_continue():
            if self.continue_action.isChecked() and not plotter.continuing:
                plotter.continue_plot()
            else:
                plotter.forget_interrupted()
            self._update_controls()
            return
        if plotter is not None and self.tabs.currentWidget() is plotter:
            moving = bool(self.snapshot and self.snapshot.motion and self.snapshot.motion.moving)
            if not plotter.plotting and (self.sequence is not None or self.move_pending or moving):
                # A point run, move or jog started elsewhere shows Stop here too: stop it
                # (it used to start a plot instead; code review 2026-12-10).
                self.stop()
            elif self._preview_move is not None:
                self._stop_preview(keep=True)  # Go to start playing in Simulate.
            elif plotter.sim is not None or self.simulate_mode.isChecked():
                plotter.simulate_or_stop()
            else:
                plotter.plot_or_stop()
            self._update_controls()
            return
        if self._preview_move is not None:
            self._stop_preview(keep=True)  # Stop: the target stays where it stopped.
        elif self.sequence is not None or self.move_pending or (
                self.snapshot and self.snapshot.motion and self.snapshot.motion.moving):
            self.stop()
        elif self.simulate_mode.isChecked():
            self._start_preview()
        else:
            self.execute_target()

    def jog_step(self, row, step, ignore_ground=False):
        """A jog step button (+10, +1, −1, −10 mm or °) on a joint or X/Y/Z row.
        Simulate: only the target moves.
        Execute: the robot moves by the step straight away, from where it is (the targets are first set to
        the actual pose, so other unsent target changes are dropped).
        `ignore_ground`: this step is not checked against the ground (Plotter tab, Pen Z)."""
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
            ik = getattr(self, "_last_xyz_ik", None)
            if row.spin in self.xyz and ik is not None and not ik.converged:
                # Near the edge of reach or a singularity the closest pose found can be mm off,
                # or tilted against the Orientation lock: never send it (review 2026-12-14).
                self._copy_joint_targets(self.snapshot.joints)
                self.message(f"{row.name_label.text()} jog step not sent: no exact pose there "
                             f"({ik.position_error * 1000:.1f} mm, {ik.orientation_error_deg:.1f}° off)",
                             logging.WARNING)
                return
            self._send_target("Jog step", ignore_ground=ignore_ground)

    def move_to_joints(self, joints, what):
        """Go to a joint pose (preset pose buttons). Simulate: the target travels there.
        Execute: the robot moves there.
        Always a joint move, whatever the Interpolation: a pose may have another arm
        configuration (e.g. the wrist flipped), which no linear move can reach."""
        if self._sends_moves() and not self._robot_can_take(what):
            return
        # A playing simulation stops first, where it is (it would otherwise keep writing the
        # target, and its end would put back the target from before it; review 2026-12-14).
        if getattr(self, "plotter", None) is not None and self.plotter.sim is not None:
            self.plotter.stop_simulation(keep=True)
        if self._preview_move is not None:
            self._stop_preview(keep=True)
        previous = [s.value() for s in self.joint_spins]
        self._copy_joint_targets(joints)
        if self.simulate_mode.isChecked():
            # Travel from the previous target, as the arm would (joint move, Speed).
            self._start_preview(legs=[([s.value() for s in self.joint_spins], "joint")], start=previous, what=what)
            return
        self._send_target(what, path="joint")

    def simulating(self):
        """A simulation is playing on the target robot (a Simulate move, Go to start, a pose
        move or the plotter's Simulate): the target fields show its pose, not the user's target."""
        plotter = getattr(self, "plotter", None)
        return (self._simulated_target is not None or self._preview_move is not None
                or (plotter is not None and plotter.sim is not None))

    def _sends_moves(self):
        """Execute: the jog step and pose buttons send their own move; target edits are not sent."""
        return self.execute_mode.isChecked()

    def _robot_can_take(self, what):
        """Execute mode: True when a move can be sent now; otherwise says why."""
        moving = bool(self.snapshot and self.snapshot.motion and self.snapshot.motion.moving)
        plotting = hasattr(self, "plotter") and self.plotter.plotting
        if self.sequence is not None or self.move_pending or moving or plotting:
            self.message(f"{what} ignored: the robot is moving; wait or Stop")
            return False
        if self.simulating():
            # The targets show the simulation's pose: never send it (review 2026-12-14).
            self.message(f"{what} ignored: a simulation is playing; Stop it first")
            return False
        if not getattr(self, "_can_run", False) or self.snapshot is None:
            self.message(f"{what} ignored: the robot is not ready ({self.readiness.text() or 'no feedback'})")
            return False
        return True

    def _send_target(self, what, path=None, ignore_ground=False):
        self._flush_collision_preview()
        pairs = self._collision_pairs
        if ignore_ground:
            pairs = [pair for pair in pairs if not plane_pair(pair)]
        if self.self_collision_guard.isChecked() and (pairs or self._collision_check_error):
            self.message(f"{what} not sent: {self.collision_status.text()}")
            return
        self._request_move(tuple(s.value() for s in self.joint_spins), what, path, ignore_ground)

    def _request_move(self, joints, what, path=None, ignore_ground=False, speed=None):
        """Send a move to the robot with the Motion box's Speed and Interpolation (or `speed`, `path`)."""
        path = path or self.path_type.currentData()
        speed = self.speed.value() if speed is None else speed
        now = self.snapshot.joints if self.have_state and self.snapshot else None
        if path == "linear" and now is not None and len(now) > 4 and float(now[4]) * float(joints[4]) < 0:
            # The RC7 refuses a straight move that changes the wrist figure (J5's sign): error 607F
            # (robot, 2026-12-17: joint jogs went out as Linear and stopped the controller).
            self.message(f"{what} not sent: a Linear move can't take J5 across 0° ({float(now[4]):.1f}° → "
                         f"{float(joints[4]):.1f}°; the controller stops with error 607F). Set Interpolation "
                         "to Joint on the Settings tab.")
            return
        LOG.info("%s: target %s, %s, speed %g%%", what, [round(j, 2) for j in joints], path, speed)
        self._last_move = (tuple(joints), speed, path, ignore_ground)  # For Pause.
        self.move_pending = True
        self._update_controls()
        request = self.ground_free_move_requested if ignore_ground else self.move_requested
        request.emit(joints, speed, path)

    def execute_target(self):
        if self.simulating():  # The targets show the simulation's pose (review 2026-12-14).
            self.message("Move ignored: a simulation is playing; Stop it first")
            return
        if self.execute.isEnabled():
            self._request_move(tuple(s.value() for s in self.joint_spins), "Move requested")
    def stop(self, reason="stopped by user"):
        self.stop_sequence(reason, warning=reason != "paused")
        LOG.info("Pause requested by user" if reason == "paused" else "Stop requested by user")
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
        self.snapshot=state;self.have_state=True;self.states_seen+=1
        self._last_actual = [float(v) for v in state.joints[:6]]  # Kept after a disconnect (saved on exit).
        if hasattr(self, "plotter"):
            self.plotter.record_actual(state.joints)
        if not self.targets_initialized:
            self._copy_joint_targets(state.joints)
            self.targets_initialized=True
            self._schedule_points_view()  # Solve points from the live pose, as a run does.
        self._advance_robot_step()
        wait_ms = RUN_DISPLAY_MS - 1000.0 * (time.monotonic() - self._display_shown_at)
        if self.sequence is None or wait_ms <= 0:
            self._show_state_display()
        elif not self._display_timer.isActive():
            self._display_timer.start(max(1, int(wait_ms)))
        self._run_feedback(state, state.motion)

    def _show_state_display(self):
        """The latest feedback on screen: 3D robot, joint rows, readiness and buttons."""
        self._display_timer.stop()
        self._display_shown_at = time.monotonic()
        state = self.snapshot
        if state is None:
            return
        self.robot_view.set_current(state.joints)
        if hasattr(self, "plotter"):
            self.plotter.draw_actual_trail()
        self._show_actual_rows()
        m=state.motion
        self.readiness.setText(m.reason if m else "No motion readiness data")
        self._update_controls()
        self.readiness.setToolTip(self.readiness.text())
        self.readiness.setVisible(not (m and (m.can_execute or m.moving)))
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
    @Slot()
    def slave_done(self):self.start_pending=False;self._update_controls()
    @Slot()
    def motor_done(self):self.motor_pending=False;self._update_controls()
    def _tab_changed(self, *_):
        if self.self_motion.running and self.tabs.currentWidget() is not self.self_motion:
            self.self_motion.stop("stopped: tab changed")
        self._update_controls()

    def _mode_changed(self, button, checked):
        if not checked:
            return
        self.message("Execute mode: commands are sent to the robot" if button is self.execute_mode else
                     "Simulate mode: nothing is sent to the robot")
        self._update_controls()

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
        if hasattr(self, "plotter"):  # Built after the Motion box.
            self.plotter.high_path_accuracy.setEnabled(self.high_path_accuracy.isEnabled())
        # Interpolation applies to Angles & target and Points only, but lives on the Settings tab:
        # editable whenever the arm is idle (2026-12-17: tied to those tabs, it could never be changed).
        self.path_type.setEnabled(not busy and not moving and not running_any)
        motion_tab = self.tabs.currentWidget() in (self.joint_page, getattr(self, "points_page", None))
        on_self_motion = self.tabs.currentWidget() is self.self_motion
        # Speed and acceleration: always editable (2026-12-14); used by jogging targets, Points, poses and
        # Self-motion; the Plotter has its own.
        executing = self.execute_mode.isChecked()
        self._show_execute_state(moving)
        self.copy_actual.setEnabled(self.have_state and not busy)
        motors, slave = self._motors_on(), self._robs_slave_running()
        switching = self._robot_step is not None  # Execute / Simulate is switching them already.
        self._show_switch(self.motor_button, motors, self.motor_pending, MOVE_COLORS["execute"],
                          (self.tr("Motors ON"), self.tr("Motors OFF"), self.tr("Motors —")),
                          (self.tr("The motors are on. Click to turn them off (the arm must be still)."),
                           self.tr("The motors are off. Click to turn them on (needs RobSlave running and the "
                                   "arm still)."),
                           self.tr("Motors: state not known yet (connect first).")))
        self._show_switch(self.slave_button, slave, self.start_pending, MOVE_COLORS["simulate"],
                          (self.tr("RobSlave running"), self.tr("RobSlave stopped"), self.tr("RobSlave —")),
                          (self.tr("RobSlave is running on the controller. Click to stop it (the motors must be "
                                   "off and the arm still)."),
                           self.tr("RobSlave is stopped. Click to start it on the controller."),
                           self.tr("RobSlave: state not known yet (connect first).")))
        free = connected and self.have_state and not busy and not switching
        self.motor_button.setEnabled(free and motors is not None and slave is True and (motors or not moving))
        self.slave_button.setEnabled(free and slave is not None and not moving and (not slave or motors is False))
        stopping = connected and (self.move_pending or moving or running_any)
        collision_blocked = self.self_collision_guard.isChecked() and bool(
            self._collision_pairs or self._collision_check_error)
        # Point runs check each move's path in the worker, so the current target
        # preview's collision state does not block them.
        self._can_run = executing and connected and self.have_state and ready and not busy
        enabled = self._can_run and not collision_blocked
        # Switching mode while anything runs, moves or a simulation plays is not allowed (Stop
        # first): a simulation writes its pose into the targets, which Execute would send.
        plotting = hasattr(self, "plotter") and self.plotter.plotting
        for button in (self.simulate_mode, self.execute_mode):
            button.setEnabled(not (busy or moving or running_any or plotting or self.simulating()))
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
                               "Requires fresh feedback and ready controller state")
        if not self.move_pending and not moving:
            self._last_move = None  # The single move has ended.
        if plotter is not None:
            self._drop_stale_pause()
        paused, offered = self._paused_here(), self._can_continue()
        if not offered and self.paused is None and (plotter is None or plotter.interrupted is None) \
                and not self.stop_action.isChecked():
            self.stop_action.setChecked(True)  # Stop is the default the next time.
        pausable = not paused and not offered and self._pausable() is not None
        self.pause_action.setVisible(pausable)
        for action in (self.stop_action, self.continue_action):
            action.setVisible(paused or offered)
        self.stop_choice.setVisible(paused or pausable or (offered and not plotter.continuing))
        self.stop_choice.setToolTip(self.tr(
            "Pause: the arm stops where it is and Continue goes on from there.") if pausable else self.tr(
            "Choose what the button does, Stop or Continue, then press it."))
        if paused:
            going_on = self.continue_action.isChecked()
            self.execute.setText(self.tr("Continue") if going_on else self.tr("Stop"))
            self.execute.setEnabled(True)
            self.execute.setToolTip(self.tr("Go on from where it was paused.") if going_on else
                                    self.tr("End it. To go on instead, choose Continue with the arrow."))
        elif offered:
            by_user = bool(plotter.interrupted.get("paused"))
            going_on = self.continue_action.isChecked() and not plotter.continuing
            self.execute.setText(self.tr("Continue") if going_on else self.tr("Stop"))
            self.execute.setEnabled(True)
            self.execute.setToolTip(self.tr(
                "Plot on from where the pen stopped: it lifts, crosses at a safe height and comes down there.")
                if going_on and by_user else self.tr(
                "Clear the error on the pendant first. Then: connect again if needed, start RobSlave, turn the motors "
                "on, and plot on from where the pen stopped. THE ROBOT MOVES as soon as it is ready.") if going_on else
                self.tr("Getting the robot ready to continue; press to stop.") if plotter.continuing else
                self.tr("End this plot. To go on from where it stopped, choose Continue with the arrow."))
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
        """Every button that moves the arm (simulated or real)."""
        buttons = [self.execute, *self.pose_buttons, self.go_point, self.run_points, self.cycle_points]
        buttons += [b for row in self.axis_rows for b in row.step_buttons]
        if hasattr(self, "plotter"):
            buttons.append(self.plotter.start_button)
            buttons += self.plotter.pen_row.step_buttons
            buttons.append(self.plotter.calibrate_button)
        buttons += self.self_motion.move_buttons()
        if hasattr(self, "test_tab"):
            buttons += self.test_tab.move_buttons()
        return buttons

    def _paint_move_buttons(self):
        """Green: the press only simulates; red: the real arm moves. Stop stays plain, except
        on the Motion box button and the Self-motion button, which keep the mode colour."""
        kind = "execute" if self.execute_mode.isChecked() else "simulate"
        coloured_stop = (self.execute, *self.self_motion.move_buttons())
        for button in self.move_buttons():
            stop = button.text() == self.tr("Stop") and button not in coloured_stop
            paint_button(button, None if stop else MOVE_COLORS[kind])

    def closeEvent(self,event):
        self.plotter.stop_simulation()
        self.self_motion.shutdown()  # Its planning process.
        self.surface_tab.shutdown()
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
        self.tool_tab.flush()  # The tool's own settings go to its tool.json.
        config.save_settings(
            remove=("TOOL_OFFSET_MM", "TOOL_BOX_MM",  # Now in the tool's tool.json.
                    "CARTESIAN_TARGET_AT_TOOL",  # Follows the Tool tab (2026-12-16).
                    "TOOL_DOWN_AXIS", "ORIENTATION_REFERENCE"),  # Now CARTESIAN_SURFACE and _PERPENDICULAR.
            TOOL_PATH=self.tool_tab.path_setting(),  # "" for no tool.
            CONTROLLER_IP=self.ip.text().strip(),
            CONTROLLER_PORT=self.port.value(),
            POLL_HZ=self.rate.value(),
            DEFAULT_SPEED_PERCENT=self.speed.value(),
            ACCELERATION_PERCENT=self.acceleration.value(),
            HIGH_PATH_ACCURACY=self.high_path_accuracy.isChecked(),
            VIEW_ITEMS=self.robot_view.panel.style_settings(),
            VIEW_PANEL=self.robot_view.panel.panel_settings(),
            VIEW_MODE=self.robot_view.view_mode,
            VIEW_XRAY=self.robot_view.xray,
            VIEW_FULL_DETAIL_ROBOT=self.full_detail_robot.isChecked(),
            COLLISION_TOOL_WRIST_CHECK=self.tool_wrist_check.isChecked(),
            COLLISION_GROUND_CHECK=self.surface_tab.surface(GROUND_NAME).check,  # For the scripts; also in SURFACES.
            SELF_COLLISION_GUARD_ENABLED=self.self_collision_guard.isChecked(),
            CARTESIAN_SURFACE=self.cartesian_surface.currentData(),
            CARTESIAN_PERPENDICULAR=self.orientation.currentData(),
            PATH_TYPE=self.path_type.currentData(),
            MAIN_SPLITTER_SIZES=[int(v) for v in self.splitter.sizes()],
            # Last known robot pose, shown at the next start until feedback arrives (preview only).
            # The last feedback, also after a disconnect (review 2026-12-14: it fell back to the
            # pose saved at the shutdown before).
            LAST_ROBOT_JOINTS=([round(v, 3) for v in self._last_actual] if getattr(self, "_last_actual", None)
                               else self._last_pose()),
            POINTS=[{"name": name, "x": x, "y": y, "z": z} for name, (x, y, z) in self.points()],
            PRESET_POSES=self.preset_poses(),
            **self.plotter.settings(),
            **self.text_tab.settings(),
            **self.surface_tab.settings(),
            **self.self_motion.settings(),
            **self.test_tab.settings(),
        )
