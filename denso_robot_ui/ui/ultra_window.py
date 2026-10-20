"""Ultra-style RC7 control window. Network work remains in RobotWorker."""
from __future__ import annotations
import logging
import time
from PySide6.QtCore import QThread, Signal, Slot, Qt, QSignalBlocker
from PySide6.QtWidgets import (QMainWindow, QWidget, QHBoxLayout, QVBoxLayout, QGridLayout,
    QGroupBox, QLabel, QLineEdit, QSpinBox, QDoubleSpinBox, QPushButton, QCheckBox,
    QComboBox, QScrollArea, QPlainTextEdit, QSlider)
from .. import config
from ..robot.robot_worker import RobotWorker
from .robot_view import RobotView

LOG = logging.getLogger(__name__)


class Light(QLabel):
    def __init__(self, text):
        super().__init__(text)
        self.set(False)
    def set(self, on, unknown=False):
        color = "#e0a000" if unknown else ("#29a34a" if on else "#8a2525")
        self.setStyleSheet(f"color: white; background:{color}; border-radius:8px; padding:3px 8px")


class FeedbackToggle(QPushButton):
    """A toggle whose checked state changes only with controller feedback."""
    def __init__(self, label):
        super().__init__(label)
        self.setCheckable(True)
        self.setStyleSheet("QPushButton { padding: 6px 10px; border-radius: 10px; "
                           "border: 1px solid #777; } "
                           "QPushButton:checked { background: #247c42; color: white; } "
                           "QPushButton:disabled { color: #888; }")

    def nextCheckState(self):
        pass


class UltraWindow(QMainWindow):
    connect_requested = Signal(str, int, int); disconnect_requested = Signal(); rate_requested = Signal(int)
    robs_slave_requested = Signal(bool); motor_requested = Signal(bool)
    move_requested = Signal(object, float); halt_requested = Signal(); shutdown_requested = Signal()

    def __init__(self, client, mock=False):
        super().__init__(); self.client = client; self.mock = mock
        self.state = "Disconnected"; self.snapshot = None; self.have_state = False; self.move_pending = False
        self.start_pending = False; self.motor_pending = False; self.closing = False; self.editing_xyz = False; self.targets_initialized = False
        self.setWindowTitle("Ultra Control — DENSO RC7M VP-6242E" + (" [MOCK]" if mock else "")); self.resize(1450, 900)
        self._build(); self._start_worker(); self.set_status("Disconnected")

    def _build(self):
        root = QWidget(); layout = QHBoxLayout(root); layout.setContentsMargins(8, 8, 8, 8); self.setCentralWidget(root)
        self.robot_view = RobotView(); layout.addWidget(self.robot_view, 3)
        scroll = QScrollArea(); scroll.setWidgetResizable(True); panel = QWidget(); self.right = QVBoxLayout(panel); scroll.setWidget(panel); scroll.setMinimumWidth(440); layout.addWidget(scroll, 2)
        self._connection_box(); self._joint_box(); self._view_settings()
        self.log = QPlainTextEdit(); self.log.setReadOnly(True); self.log.setMaximumBlockCount(150); self.log.setMaximumHeight(125); self.right.addWidget(QLabel("Application log")); self.right.addWidget(self.log); self.right.addStretch()
        self.statusBar().showMessage("Disconnected")

    def _connection_box(self):
        box = QGroupBox("Connection and controller state"); g = QGridLayout(box)
        self.ip = QLineEdit(config.CONTROLLER_IP); self.port = QSpinBox(); self.port.setRange(1,65535); self.port.setValue(config.CONTROLLER_PORT)
        self.connection_button = QPushButton("Connect")
        g.addWidget(QLabel("IP / host"),0,0); g.addWidget(self.ip,0,1); g.addWidget(QLabel("Port"),0,2); g.addWidget(self.port,0,3)
        g.addWidget(self.connection_button,0,4)
        self.motor_toggle = FeedbackToggle("Motors: Unknown")
        self.slave_toggle = FeedbackToggle("RobSlave: Unknown")
        self.safety_light = Light("Safety: Unknown")
        row = QHBoxLayout()
        row.addWidget(self.motor_toggle); row.addWidget(self.slave_toggle); row.addWidget(self.safety_light)
        g.addLayout(row,1,0,1,5)
        self.motor_toggle.clicked.connect(lambda: self.request_motor(not self.motor_toggle.isChecked()))
        self.slave_toggle.clicked.connect(lambda: self.request_slave(not self.slave_toggle.isChecked()))
        self.rate=QSpinBox(); self.rate.setRange(1,20); self.rate.setValue(config.POLL_HZ); self.rate.setSuffix(" Hz")
        g.addWidget(QLabel("Polling"),2,0); g.addWidget(self.rate,2,1)
        self.rate.valueChanged.connect(self.rate_requested.emit)
        self.right.addWidget(box); self.connection_button.clicked.connect(self.toggle_connection)

    def _joint_box(self):
        box=QGroupBox("Angles && target"); g=QGridLayout(box); self.joint_spins=[]; self.actual_joint=[]
        for column, title in enumerate(("", "Min", "Slider", "Max", "Target", "Actual")):
            g.addWidget(QLabel(title),0,column)
        for i,(low,high) in enumerate(config.JOINT_LIMITS.values()):
            spin=QDoubleSpinBox(); spin.setRange(low,high); spin.setDecimals(2); spin.setSuffix(" °")
            slider=QSlider(Qt.Horizontal); slider.setRange(round(low*10),round(high*10)); slider.setSingleStep(1); slider.setPageStep(50)
            actual=QLineEdit("—"); actual.setReadOnly(True)
            slider.valueChanged.connect(lambda value,s=spin: s.setValue(value/10)); spin.valueChanged.connect(lambda value,s=slider: self._sync_slider(s,value))
            spin.valueChanged.connect(self.target_changed); self.joint_spins.append(spin); self.actual_joint.append(actual)
            minimum=QLabel(f"{low:g}°"); minimum.setStyleSheet("color:#777")
            maximum=QLabel(f"{high:g}°"); maximum.setStyleSheet("color:#777")
            g.addWidget(QLabel(f"J{i+1}"),i+1,0); g.addWidget(minimum,i+1,1); g.addWidget(slider,i+1,2); g.addWidget(maximum,i+1,3); g.addWidget(spin,i+1,4); g.addWidget(actual,i+1,5)
        self._cartesian_controls(g)
        self.speed=QDoubleSpinBox(); self.speed.setRange(.1,config.MAX_MOTION_SPEED_PERCENT); self.speed.setValue(config.DEFAULT_SPEED_PERCENT); self.speed.setSuffix(" %")
        g.addWidget(QLabel("Speed limit"),12,0,1,2); g.addWidget(self.speed,12,2)
        self.execute=QPushButton("Move")
        self.copy_actual=QPushButton("Copy actual \u2192 target")
        g.addWidget(self.copy_actual,12,3,1,2); g.addWidget(self.execute,12,5)
        self.readiness=QLabel("Connect to read readiness"); self.readiness.setWordWrap(True)
        g.addWidget(self.readiness,13,0,1,6)
        self.execute.clicked.connect(self.move_or_stop); self.copy_actual.clicked.connect(self.copy_actual_targets)
        self.right.addWidget(box)

    def _cartesian_controls(self, g):
        self.xyz=[]
        g.addWidget(QLabel("Cartesian target (preview / inverse kinematics)"),7,0,1,6)
        for i,(axis,lo,hi) in enumerate((("X",-650,650),("Y",-650,650),("Z",0,900))):
            spin=QDoubleSpinBox(); spin.setRange(lo,hi); spin.setDecimals(1); spin.setSuffix(" mm")
            slider=QSlider(Qt.Horizontal); slider.setRange(round(lo),round(hi)); slider.setSingleStep(1); slider.setPageStep(10)
            slider.valueChanged.connect(lambda value,s=spin: s.setValue(float(value)))
            spin.valueChanged.connect(lambda value,s=slider: self._sync_cartesian_slider(s,value))
            spin.valueChanged.connect(self.cartesian_changed); self.xyz.append(spin)
            minimum=QLabel(f"{lo:g}"); minimum.setStyleSheet("color:#777")
            maximum=QLabel(f"{hi:g}"); maximum.setStyleSheet("color:#777")
            g.addWidget(QLabel(axis),i+8,0); g.addWidget(minimum,i+8,1); g.addWidget(slider,i+8,2); g.addWidget(maximum,i+8,3); g.addWidget(spin,i+8,4)
        self.axis_down=QComboBox(); self.axis_down.addItems(["No axis constraint", "Tool Z down", "Tool X down", "Tool Y down"]); self.axis_down.currentIndexChanged.connect(self.cartesian_changed)
        with QSignalBlocker(self.axis_down):
            self.axis_down.setCurrentIndex(config.TOOL_DOWN_AXIS)
        g.addWidget(QLabel("Restrictions"),11,0,1,2); g.addWidget(self.axis_down,11,2,1,4)

    def _view_settings(self):
        self.show_joint_centers = QCheckBox("Show joint centers")
        self.show_tcp_axes = QCheckBox("Show TCP axes")
        self.show_joint_centers.setChecked(config.SHOW_JOINT_CENTERS)
        self.show_tcp_axes.setChecked(config.SHOW_TCP_AXES)
        self.robot_view.set_joint_centers_visible(config.SHOW_JOINT_CENTERS)
        self.robot_view.set_tcp_axes_visible(config.SHOW_TCP_AXES)
        self.show_joint_centers.setToolTip("Joint centers for the live robot and the dimmer target preview.")
        self.show_tcp_axes.setToolTip("Model TCP axes: X red, Y green, Z blue. Target preview axes are dimmer.")
        self.show_joint_centers.toggled.connect(self.robot_view.set_joint_centers_visible)
        self.show_tcp_axes.toggled.connect(self.robot_view.set_tcp_axes_visible)
        self.robot_view.overlay_layout.insertWidget(0, self.show_joint_centers)
        self.robot_view.overlay_layout.insertWidget(1, self.show_tcp_axes)

    def _start_worker(self):
        self.thread=QThread(self); self.worker=RobotWorker(self.client); self.worker.moveToThread(self.thread)
        self.connect_requested.connect(self.worker.connect_robot); self.disconnect_requested.connect(self.worker.disconnect_robot); self.rate_requested.connect(self.worker.set_poll_hz); self.robs_slave_requested.connect(self.worker.set_robs_slave); self.motor_requested.connect(self.worker.set_motors); self.move_requested.connect(self.worker.move); self.halt_requested.connect(self.worker.halt); self.shutdown_requested.connect(self.worker.shutdown)
        self.worker.status.connect(self.set_status);self.worker.state.connect(self.show_state);self.worker.stale.connect(self.clear_state);self.worker.message.connect(self.message);self.worker.request_finished.connect(self.move_done);self.worker.robs_slave_finished.connect(self.slave_done);self.worker.motor_finished.connect(self.motor_done);self.thread.finished.connect(self.worker.deleteLater);self.thread.start()

    def _sync_slider(self, slider, value):
        with QSignalBlocker(slider): slider.setValue(round(value*10))
    def _sync_cartesian_slider(self, slider, value):
        with QSignalBlocker(slider): slider.setValue(round(value))
    def target_changed(self): self.robot_view.set_target([s.value() for s in self.joint_spins]); self._update_controls()
    def cartesian_changed(self):
        if self.editing_xyz:return
        down_axis = self.axis_down.currentIndex() - 1
        joints, solution=self.robot_view.solve_target_xyz_mm([x.value() for x in self.xyz], None if down_axis < 0 else down_axis)
        for spin,value in zip(self.joint_spins,joints):
            with QSignalBlocker(spin):spin.setValue(value)
        if not solution.converged:self.message(f"Closest IK target: {solution.position_error*1000:.1f} mm residual")
        self._update_controls()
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
        if self.move_pending or (self.snapshot and self.snapshot.motion and self.snapshot.motion.moving):
            self.stop()
        else:
            self.execute_target()

    def execute_target(self):
        if self.execute.isEnabled(): self.move_pending=True;self._update_controls();self.move_requested.emit(tuple(s.value() for s in self.joint_spins),self.speed.value())
    def stop(self): self.halt_requested.emit()
    def copy_actual_targets(self):
        if self.snapshot:
            for spin,value in zip(self.joint_spins,self.snapshot.joints):spin.setValue(value)
    @Slot(str)
    def set_status(self,status):
        self.state=status;self.statusBar().showMessage(f"Controller: {status}");self.message(status);self._update_controls()
    @Slot(object)
    def show_state(self,state):
        self.snapshot=state;self.have_state=True; self.robot_view.set_current(state.joints)
        for field,value in zip(self.actual_joint,state.joints):field.setText(f"{value:.2f} °")
        if not self.targets_initialized:
            for spin,value in zip(self.joint_spins,state.joints):
                spin.setValue(value)
            self.targets_initialized=True
        m=state.motion
        self.readiness.setText(m.reason if m else "No motion readiness data");self._update_controls()
    @Slot()
    def clear_state(self): self.have_state=False;self.snapshot=None;self.targets_initialized=False;self.readiness.setText("No current readiness data");self._update_controls()
    @Slot(str)
    def message(self,text): self.log.appendPlainText(f"{time.strftime('%H:%M:%S')}  {text}");LOG.info(text)
    @Slot()
    def move_done(self):self.move_pending=False;self._update_controls()
    @Slot()
    def slave_done(self):self.start_pending=False;self._update_controls()
    @Slot()
    def motor_done(self):self.motor_pending=False;self._update_controls()
    def _update_controls(self):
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
        for toggle, value, label, on, off, pending in (
                (self.motor_toggle, motors, "Motors", "ON", "OFF", self.motor_pending),
                (self.slave_toggle, slave, "RobSlave", "STARTED", "STOPPED", self.start_pending)):
            with QSignalBlocker(toggle): toggle.setChecked(value is True)
            text = "Unknown" if value is None else (on if value else off)
            toggle.setText(f"{label}: {text}" + (" (pending...)" if pending else ""))
        self.motor_toggle.setEnabled(connected and self.have_state and not busy and
                                     motors is not None and slave is True and (motors or not moving))
        self.slave_toggle.setEnabled(connected and self.have_state and not busy and
                                     slave is not None and not moving and
                                     (not slave or motors is False))
        self.motor_toggle.setToolTip("Turn motors ON or OFF; requires RobSlave running.")
        self.slave_toggle.setToolTip("Start or stop RobSlave. Stop requires motors OFF and no active motion.")
        self.safety_light.setText("Safety: " + ("Unknown" if safety is None else "OK" if safety else "Blocked"))
        self.safety_light.set(safety is True, unknown=safety is None)
        self.safety_light.setToolTip("Read-only feedback: Auto Enable and Protective Stop inputs.")
        self.copy_actual.setEnabled(self.have_state and not busy)
        stopping = connected and (self.move_pending or moving)
        enabled = connected and self.have_state and ready and not busy
        self.execute.setText("Stop" if stopping else "Move")
        self.execute.setEnabled(stopping or enabled)
        self.execute.setToolTip("Stop the current motion" if stopping else
                               "Move to target (turns motors ON if needed)" if enabled else
                               "Requires fresh feedback and ready controller state")
    def closeEvent(self,event):
        if self.thread.isRunning():
            if not self.closing:
                self.closing=True
                self.centralWidget().setEnabled(False)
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
            SHOW_JOINT_CENTERS=self.show_joint_centers.isChecked(),
            SHOW_TCP_AXES=self.show_tcp_axes.isChecked(),
            TOOL_DOWN_AXIS=self.axis_down.currentIndex(),
        )
