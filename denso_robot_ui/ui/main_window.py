import logging
import time
from PySide6.QtCore import Qt, QThread, Signal, Slot
from PySide6.QtWidgets import (
    QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QGroupBox,
    QLabel, QLineEdit, QSpinBox, QDoubleSpinBox, QPushButton, QCheckBox,
    QPlainTextEdit, QScrollArea, QSizePolicy, QMessageBox,
)
from .. import config
from ..robot.robot_worker import RobotWorker
from .widgets import JointRow

LOG = logging.getLogger(__name__)


class MainWindow(QMainWindow):
    connect_requested = Signal(str, int, int)
    disconnect_requested = Signal()
    rate_requested = Signal(int)
    motion_requested = Signal(bool)
    robs_slave_start_requested = Signal()
    motor_requested = Signal(bool)
    move_requested = Signal(object, float, int)
    halt_requested = Signal()
    shutdown_requested = Signal()

    def __init__(self, client, mock=False):
        super().__init__()
        self.mock = mock
        self.connection_state = "Disconnected"
        self._closing = self._disconnecting = self._have_state = False
        self._initialized_targets = self._edited_targets = False
        self.permission = client.permission
        self._move_pending = False
        self._robs_slave_start_pending = False
        self._motor_pending = False
        self._last_state = None
        self._last_sample_time = 0.0
        self.setWindowTitle(f"DENSO RC7M — {'MOCK / OFFLINE' if mock else 'VP-6242E / JOINT CONTROL'}")
        self.resize(1050, 850)
        content = QWidget()
        root = QVBoxLayout(content)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(content)
        self.setCentralWidget(scroll)
        bar = QHBoxLayout()
        self.ip = QLineEdit(config.CONTROLLER_IP)
        self.ip.setMaximumWidth(175)
        self.port = QSpinBox()
        self.port.setRange(1, 65535)
        self.port.setValue(config.CONTROLLER_PORT)
        self.rate = QSpinBox()
        self.rate.setRange(1, 20)
        self.rate.setValue(config.POLL_HZ)
        self.rate.setSuffix(" Hz")
        self.connect_button = QPushButton("Connect")
        self.disconnect_button = QPushButton("Disconnect")
        for widget in (QLabel("Controller IP"), self.ip, QLabel("Port"), self.port,
                       self.connect_button, self.disconnect_button, QLabel("Polling"), self.rate):
            bar.addWidget(widget)
        root.addLayout(bar)
        self.status = QLabel()
        root.addWidget(self.status)
        self.freshness = QLabel("No live data")
        root.addWidget(self.freshness)
        mode = QLabel("MOCK MODE — simulated feedback, no network" if mock else
                      f"PHYSICAL JOINT CONTROL — explicit Move only; up to {config.MAX_MOTION_SPEED_PERCENT:g}% speed")
        mode.setStyleSheet("font-weight: bold; color: #854300")
        root.addWidget(mode)
        state_box = QGroupBox("Robot State")
        state_layout = QHBoxLayout(state_box)
        pose_box, self.pose_values, self.pose_extra, self.pose_raw = self.value_panel(
            "Cartesian Pose", [f"[{i}] {label}" for i, label in enumerate(config.POSE_LABELS)])
        joint_box, self.joint_values, self.joint_extra, self.joint_raw = self.value_panel(
            "Joint State — ACTUAL", [f"J{i}" for i in range(1, 7)])
        state_layout.addWidget(pose_box, 1)
        state_layout.addWidget(joint_box, 1)
        root.addWidget(state_box)
        note = QLabel("* Cartesian orientation labels/units remain provisional. Joint angles are in degrees.")
        note.setWordWrap(True)
        root.addWidget(note)
        targets = QGroupBox("Joint Control — TARGET setters only")
        target_layout = QVBoxLayout(targets)
        editor_note = QLabel("VP-6242 joint limits apply. Sliders set targets only; Move Targets commands the selected joint positions.")
        editor_note.setWordWrap(True)
        target_layout.addWidget(editor_note)
        self.sync_button = QPushButton("Copy actual → targets")
        self.sync_button.clicked.connect(self.sync_targets)
        target_layout.addWidget(self.sync_button)
        self.rows = []
        for i in range(1, 7):
            row = JointRow(f"J{i}")
            row.edited.connect(self.targets_edited)
            self.rows.append(row)
            target_layout.addWidget(row)
        root.addWidget(targets)
        motion = QGroupBox("Motion Control")
        motion_layout = QVBoxLayout(motion)
        controls = QHBoxLayout()
        self.start_robs_slave_button = QPushButton("Start RobSlave")
        self.motor_on_button = QPushButton("Motor ON")
        self.motor_off_button = QPushButton("Motor OFF")
        self.motion_enabled = QCheckBox("Motion Enabled — physical movement")
        self.speed = QDoubleSpinBox()
        self.speed.setRange(0.1, config.MAX_MOTION_SPEED_PERCENT)
        self.speed.setValue(config.DEFAULT_SPEED_PERCENT)
        self.speed.setSuffix(" %")
        self.move_button = QPushButton("Move Targets")
        self.halt_button = QPushButton("Stop (MotionSkip)")
        for widget in (self.start_robs_slave_button, self.motor_on_button, self.motor_off_button,
                       self.motion_enabled, QLabel("Speed"), self.speed, self.move_button, self.halt_button):
            controls.addWidget(widget)
        motion_layout.addLayout(controls)
        motion_note = QLabel("Motor buttons use the controller's documented command and verify feedback. They cannot bypass E-stop, safety circuits, or controller mode. Software Stop is not an E-stop.")
        motion_note.setWordWrap(True)
        motion_layout.addWidget(motion_note)
        self.motion_status_label = QLabel("Connect to check motors and RobSlave")
        self.motion_status_label.setWordWrap(True)
        motion_layout.addWidget(self.motion_status_label)
        root.addWidget(motion)
        self.log_area = QPlainTextEdit()
        self.log_area.setReadOnly(True)
        self.log_area.setMaximumBlockCount(200)
        self.log_area.setMaximumHeight(135)
        root.addWidget(QLabel("Status / Log"))
        root.addWidget(self.log_area)

        self.thread = QThread(self)
        self.worker = RobotWorker(client)
        self.worker.moveToThread(self.thread)
        self.connect_requested.connect(self.worker.connect_robot)
        self.disconnect_requested.connect(self.worker.disconnect_robot)
        self.rate_requested.connect(self.worker.set_poll_hz)
        self.motion_requested.connect(self.worker.enable_motion)
        self.robs_slave_start_requested.connect(self.worker.start_robs_slave)
        self.motor_requested.connect(self.worker.set_motors)
        self.move_requested.connect(self.worker.move)
        self.halt_requested.connect(self.worker.halt)
        self.shutdown_requested.connect(self.worker.shutdown)
        self.worker.status.connect(self.set_status)
        self.worker.state.connect(self.show_state)
        self.worker.stale.connect(self.clear_state)
        self.worker.message.connect(self.add_message)
        self.worker.request_finished.connect(self.move_finished)
        self.worker.robs_slave_finished.connect(self.robs_slave_start_finished)
        self.worker.motor_finished.connect(self.motor_finished)
        self.worker.disarmed.connect(self.disarm)
        self.thread.finished.connect(self.worker.deleteLater)
        self.thread.finished.connect(self.thread_finished)
        self.thread.start()
        self.connect_button.clicked.connect(self.connect_robot)
        self.disconnect_button.clicked.connect(self.disconnect_robot)
        self.rate.valueChanged.connect(self.rate_requested.emit)
        self.motion_enabled.toggled.connect(self.toggle_motion)
        self.start_robs_slave_button.clicked.connect(self.start_robs_slave)
        self.motor_on_button.clicked.connect(lambda: self.request_motor(True))
        self.motor_off_button.clicked.connect(lambda: self.request_motor(False))
        self.move_button.clicked.connect(self.move_targets)
        self.halt_button.clicked.connect(self.stop_motion)
        self.set_status("Disconnected")

    @staticmethod
    def value_panel(title, labels):
        box = QGroupBox(title)
        grid = QGridLayout(box)
        values = []
        for i, label in enumerate(labels):
            value = QLabel("—")
            value.setStyleSheet("font-family: Consolas; color: #145b86")
            values.append(value)
            grid.addWidget(QLabel(label), i, 0)
            grid.addWidget(value, i, 1)
        extra, raw = QLabel("Extra values: —"), QLabel("Raw: —")
        for i, widget in enumerate((extra, raw), len(labels)):
            widget.setWordWrap(True)
            widget.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
            widget.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            grid.addWidget(widget, i, 0, 1, 2)
        return box, values, extra, raw

    @Slot()
    def targets_edited(self):
        self._edited_targets = True

    @Slot()
    def connect_robot(self):
        if self._closing or self.connection_state not in ("Disconnected", "Error"):
            return
        if not self.ip.text().strip():
            self.add_message("Enter a controller IP or hostname")
            return
        self._disconnecting = False
        self.clear_state()
        self.set_status("Connecting")
        self.connect_requested.emit(self.ip.text().strip(), self.port.value(), self.rate.value())

    @Slot()
    def disconnect_robot(self):
        self.permission.set_enabled(False)
        self._disconnecting = True
        self.motion_enabled.setChecked(False)
        self.disconnect_button.setEnabled(False)
        self.clear_state()
        self.status.setText("Disconnecting…")
        self.disconnect_requested.emit()

    @Slot(str)
    def set_status(self, status):
        if self._closing:
            return
        if self._disconnecting and status in ("Connecting", "Connected"):
            return
        if status in ("Disconnected", "Error"):
            self._disconnecting = False
        self.connection_state = status
        colors = {"Disconnected": "#555555", "Connecting": "#8a5400", "Connected": "#17662c", "Error": "#a11919"}
        self.status.setText(f"Status: {status}" + (" [MOCK]" if self.mock else ""))
        self.status.setStyleSheet(f"color: white; background: {colors[status]}; padding: 7px; font-weight: bold")
        idle = status in ("Disconnected", "Error")
        self.connect_button.setEnabled(idle)
        self.disconnect_button.setEnabled(not idle)
        self.ip.setEnabled(idle)
        self.port.setEnabled(idle)
        if status != "Connected":
            self.motion_enabled.setChecked(False)
        self.motion_enabled.setEnabled(status == "Connected")
        self.start_robs_slave_button.setEnabled(status == "Connected")
        self.motor_on_button.setEnabled(status == "Connected")
        self.motor_off_button.setEnabled(status == "Connected")
        self.halt_button.setEnabled(status == "Connected")
        self.update_move_button()
        self.add_message(status)

    @Slot(str)
    def add_message(self, text):
        self.log_area.appendPlainText(f"{time.strftime('%H:%M:%S')}  {text}")
        LOG.info("%s", text)

    @Slot(bool)
    def toggle_motion(self, enabled):
        # Revoke immediately in the GUI thread, including commands currently
        # queued or still performing worker-side prerequisite checks.
        self.permission.set_enabled(enabled)
        self.motion_requested.emit(enabled)
        if not enabled and (self._move_pending or (self._last_state and self._last_state.motion and self._last_state.motion.moving)):
            self.halt_requested.emit()
        self.update_move_button()

    def update_move_button(self):
        reasons = []
        if self._closing or self._disconnecting:
            reasons.append("Closing or disconnecting")
        elif self.connection_state != "Connected":
            reasons.append("Connect to the controller")
        elif not self._have_state or not self._last_state or not self._last_state.motion:
            reasons.append("Waiting for current motion readiness information")
        elif not self._last_state.motion.ready:
            reasons.append(self._last_state.motion.reason)
        if self._robs_slave_start_pending:
            reasons.append("Waiting for RobSlave start confirmation")
        if self._motor_pending:
            reasons.append("Waiting for motor confirmation")
        if self._move_pending:
            reasons.append("Waiting for move acknowledgement")
        if not self.motion_enabled.isChecked():
            reasons.append("Check Motion Enabled to allow Move Targets (motor commands turn it off)")
        message = "Move Targets disabled: " + "; ".join(reasons) if reasons else "Ready — click Move Targets to move at the selected speed limit"
        self.move_button.setEnabled(not reasons)
        self.move_button.setToolTip(message)
        self.motion_status_label.setText(message)
        if message != getattr(self, "_last_move_status_message", None):
            self._last_move_status_message = message
            self.add_message(message)
        self.sync_button.setEnabled(self._have_state and not self._move_pending)
        self.start_robs_slave_button.setEnabled(self.connection_state == "Connected" and self._have_state
                                                and not self._move_pending and not self._robs_slave_start_pending
                                                and not self._motor_pending and not self._disconnecting and not self._closing)
        motor_available = self.connection_state == "Connected" and self._have_state and not self._move_pending \
            and not self._robs_slave_start_pending and not self._motor_pending and not self._disconnecting and not self._closing
        self.motor_on_button.setEnabled(motor_available)
        self.motor_off_button.setEnabled(motor_available)

    @Slot()
    def start_robs_slave(self):
        if not self.start_robs_slave_button.isEnabled():
            return
        self._robs_slave_start_pending = True
        self.update_move_button()
        self.robs_slave_start_requested.emit()

    @Slot()
    def robs_slave_start_finished(self):
        self._robs_slave_start_pending = False
        self.update_move_button()

    @Slot(bool)
    def request_motor(self, enabled):
        if not (self.motor_on_button if enabled else self.motor_off_button).isEnabled():
            return
        action = "turn motors ON" if enabled else "turn motors OFF"
        answer = QMessageBox.warning(
            self, f"Confirm {action}",
            f"This sends a controller Motor {'ON' if enabled else 'OFF'} command.\n\n"
            "It cannot bypass the E-stop, safety circuits, or controller mode.\n"
            "Confirm the cell is in the correct state before continuing.",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No,
        )
        if answer != QMessageBox.StandardButton.Yes:
            self.add_message(f"Motor {'ON' if enabled else 'OFF'} cancelled")
            return
        self._motor_pending = True
        self.disarm()
        self.update_move_button()
        self.motor_requested.emit(enabled)

    @Slot()
    def motor_finished(self):
        self._motor_pending = False
        self.update_move_button()

    @Slot()
    def move_targets(self):
        if self.move_button.isEnabled():
            self._move_pending = True
            self.update_move_button()
            self.move_requested.emit(tuple(row.spin.value() for row in self.rows), self.speed.value(), self.permission.token())

    @Slot()
    def move_finished(self):
        self._move_pending = False
        self.update_move_button()

    @Slot()
    def disarm(self):
        # Do not recursively send another Stop when the worker disarms us.
        from PySide6.QtCore import QSignalBlocker
        with QSignalBlocker(self.motion_enabled):
            self.motion_enabled.setChecked(False)
        self.permission.set_enabled(False)
        self.update_move_button()

    @Slot()
    def stop_motion(self):
        self.disarm()
        self.motion_requested.emit(False)
        self.halt_requested.emit()

    @Slot()
    def sync_targets(self):
        if not self._last_state or not self._have_state or time.monotonic() - self._last_sample_time > 1.5:
            self.add_message("Cannot copy targets: feedback is stale")
            return
        if any(not row.spin.minimum() <= value <= row.spin.maximum()
               for row, value in zip(self.rows, self._last_state.joints)):
            self.add_message("Cannot copy targets: actual joint position outside configured limits")
            return
        for row, value in zip(self.rows, self._last_state.joints):
            row.set_target(value)
        self._edited_targets = True

    @Slot(object)
    def show_state(self, state):
        if self._closing or self._disconnecting or self.connection_state != "Connected":
            return
        self._have_state = True
        self._last_state = state
        self._last_sample_time = time.monotonic()
        self.freshness.setText(f"Last sample: {time.strftime('%H:%M:%S')}" + (" — simulated" if self.mock else ""))
        for i, value in enumerate(state.pose[:6]):
            self.pose_values[i].setText(f"{value:.3f} {config.POSE_UNITS[i]}".rstrip())
        self.pose_extra.setText(f"Extra [6:]: {state.pose[6:]!r}")
        self.pose_raw.setText(f"Raw: {state.pose!r}")
        self.joint_extra.setText(f"Extra [6:]: {state.joints[6:]!r}")
        self.joint_raw.setText(f"Raw: {state.joints!r}")
        for i, value in enumerate(state.joints[:6]):
            self.joint_values[i].setText(f"{value:.3f}{config.JOINT_UNIT}")
            self.rows[i].set_actual(value)
        if not self._initialized_targets:
            if not self._edited_targets:
                for row, value in zip(self.rows, state.joints):
                    if row.spin.minimum() <= value <= row.spin.maximum():
                        row.set_target(value)
                    else:
                        self.add_message("Actual joint outside configured limits; target left unchanged")
            self._initialized_targets = True
        self.update_move_button()

    @Slot()
    def clear_state(self):
        self._have_state = False
        self._last_state = None
        self.motion_status_label.setText("No current motion readiness information")
        self.freshness.setText("No current data — disconnected, pending or stale")
        for value in self.pose_values + self.joint_values:
            value.setText("—")
        for row in self.rows:
            row.set_actual(None)
        for value in (self.pose_extra, self.pose_raw, self.joint_extra, self.joint_raw):
            value.setText("—")
        self.update_move_button()

    def closeEvent(self, event):
        if not self.thread.isRunning():
            event.accept()
            return
        event.ignore()
        if not self._closing:
            self.permission.set_enabled(False)
            self._closing = True
            self.centralWidget().setEnabled(False)
            self.status.setText("Closing — releasing connection…")
            self.shutdown_requested.emit()

    @Slot()
    def thread_finished(self):
        if self._closing:
            self.close()
