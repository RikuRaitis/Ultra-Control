"""Ultra-style RC7 control window. Network work remains in RobotWorker."""
from __future__ import annotations
import logging
import time
from PySide6.QtCore import QThread, Signal, Slot, Qt, QSignalBlocker
from PySide6.QtWidgets import (QMainWindow, QWidget, QHBoxLayout, QVBoxLayout, QGridLayout,
    QGroupBox, QLabel, QLineEdit, QSpinBox, QDoubleSpinBox, QPushButton, QCheckBox,
    QComboBox, QScrollArea, QPlainTextEdit, QMessageBox, QSlider)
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


class UltraWindow(QMainWindow):
    connect_requested = Signal(str, int, int); disconnect_requested = Signal(); rate_requested = Signal(int)
    motion_requested = Signal(bool); robs_slave_start_requested = Signal(); motor_requested = Signal(bool)
    move_requested = Signal(object, float, int); halt_requested = Signal(); shutdown_requested = Signal()

    def __init__(self, client, mock=False):
        super().__init__(); self.client = client; self.permission = client.permission; self.mock = mock
        self.state = "Disconnected"; self.snapshot = None; self.have_state = False; self.move_pending = False
        self.start_pending = False; self.motor_pending = False; self.closing = False; self.editing_xyz = False; self.targets_initialized = False
        self.setWindowTitle("Ultra Control — DENSO RC7M VP-6242E" + (" [MOCK]" if mock else "")); self.resize(1450, 900)
        self._build(); self._start_worker(); self.set_status("Disconnected")

    def _build(self):
        root = QWidget(); layout = QHBoxLayout(root); layout.setContentsMargins(8, 8, 8, 8); self.setCentralWidget(root)
        self.robot_view = RobotView(); layout.addWidget(self.robot_view, 3)
        scroll = QScrollArea(); scroll.setWidgetResizable(True); panel = QWidget(); self.right = QVBoxLayout(panel); scroll.setWidget(panel); scroll.setMinimumWidth(440); layout.addWidget(scroll, 2)
        self._connection_box(); self._joint_box(); self._cartesian_box(); self._settings_box(); self._action_box()
        self.log = QPlainTextEdit(); self.log.setReadOnly(True); self.log.setMaximumBlockCount(150); self.log.setMaximumHeight(125); self.right.addWidget(QLabel("Application log")); self.right.addWidget(self.log); self.right.addStretch()
        self.statusBar().showMessage("Disconnected")

    def _connection_box(self):
        box = QGroupBox("Connection and controller state"); g = QGridLayout(box)
        self.ip = QLineEdit(config.CONTROLLER_IP); self.port = QSpinBox(); self.port.setRange(1,65535); self.port.setValue(config.CONTROLLER_PORT)
        self.connect = QPushButton("Connect"); self.disconnect = QPushButton("Disconnect")
        g.addWidget(QLabel("IP / host"),0,0); g.addWidget(self.ip,0,1); g.addWidget(QLabel("Port"),0,2); g.addWidget(self.port,0,3)
        g.addWidget(self.connect,1,0,1,2); g.addWidget(self.disconnect,1,2,1,2)
        self.motor_light=Light("Motor"); self.safety_light=Light("Safety"); self.slave_light=Light("RobSlave")
        g.addWidget(self.motor_light,2,0); g.addWidget(self.safety_light,2,1); g.addWidget(self.slave_light,2,2,1,2)
        self.right.addWidget(box); self.connect.clicked.connect(self.connect_robot); self.disconnect.clicked.connect(self.disconnect_robot)

    def _joint_box(self):
        box=QGroupBox("Target joint angles / actual robot angles"); g=QGridLayout(box); self.joint_spins=[]; self.actual_joint=[]
        for i,(low,high) in enumerate(config.JOINT_LIMITS.values()):
            spin=QDoubleSpinBox(); spin.setRange(low,high); spin.setDecimals(2); spin.setSuffix(" °")
            slider=QSlider(Qt.Horizontal); slider.setRange(round(low*10),round(high*10)); slider.setSingleStep(1); slider.setPageStep(50)
            actual=QLineEdit("—"); actual.setReadOnly(True)
            slider.valueChanged.connect(lambda value,s=spin: s.setValue(value/10)); spin.valueChanged.connect(lambda value,s=slider: self._sync_slider(s,value))
            spin.valueChanged.connect(self.target_changed); self.joint_spins.append(spin); self.actual_joint.append(actual)
            minimum=QLabel(f"{low:g}°"); minimum.setStyleSheet("color:#777")
            maximum=QLabel(f"{high:g}°"); maximum.setStyleSheet("color:#777")
            g.addWidget(QLabel(f"J{i+1}"),i,0); g.addWidget(minimum,i,1); g.addWidget(slider,i,2); g.addWidget(maximum,i,3); g.addWidget(spin,i,4); g.addWidget(actual,i,5)
        g.addWidget(QLabel("Min"),6,1); g.addWidget(QLabel("Slider"),6,2); g.addWidget(QLabel("Max"),6,3); g.addWidget(QLabel("Target"),6,4); g.addWidget(QLabel("Actual"),6,5); self.right.addWidget(box)

    def _cartesian_box(self):
        box=QGroupBox("Cartesian target (preview / inverse kinematics)"); g=QGridLayout(box); self.xyz=[]
        for i,(axis,lo,hi) in enumerate((("X",-650,650),("Y",-650,650),("Z",0,900))):
            spin=QDoubleSpinBox(); spin.setRange(lo,hi); spin.setDecimals(1); spin.setSuffix(" mm")
            slider=QSlider(Qt.Horizontal); slider.setRange(round(lo),round(hi)); slider.setSingleStep(1); slider.setPageStep(10)
            slider.valueChanged.connect(lambda value,s=spin: s.setValue(float(value)))
            spin.valueChanged.connect(lambda value,s=slider: self._sync_cartesian_slider(s,value))
            spin.valueChanged.connect(self.cartesian_changed); self.xyz.append(spin)
            minimum=QLabel(f"{lo:g}"); minimum.setStyleSheet("color:#777")
            maximum=QLabel(f"{hi:g}"); maximum.setStyleSheet("color:#777")
            g.addWidget(QLabel(axis),i,0); g.addWidget(minimum,i,1); g.addWidget(slider,i,2); g.addWidget(maximum,i,3); g.addWidget(spin,i,4)
        self.axis_down=QComboBox(); self.axis_down.addItems(["No axis constraint", "Tool Z down", "Tool X down", "Tool Y down"]); self.axis_down.currentIndexChanged.connect(self.cartesian_changed)
        self.actual_pose=QLineEdit("Actual XYZ: —"); self.actual_pose.setReadOnly(True)
        self.actual_orientation=QLineEdit("Actual Rx/Ry/Rz: —"); self.actual_orientation.setReadOnly(True)
        g.addWidget(QLabel("Down axis"),3,0); g.addWidget(self.axis_down,3,1,1,4); g.addWidget(self.actual_pose,4,0,1,5); g.addWidget(self.actual_orientation,5,0,1,5)
        self.right.addWidget(box)

    def _settings_box(self):
        box=QGroupBox("Settings"); g=QGridLayout(box); self.rate=QSpinBox(); self.rate.setRange(1,20); self.rate.setValue(config.POLL_HZ); self.rate.setSuffix(" Hz")
        self.speed=QDoubleSpinBox(); self.speed.setRange(.1,100); self.speed.setValue(config.DEFAULT_SPEED_PERCENT); self.speed.setSuffix(" %")
        g.addWidget(QLabel("Polling"),0,0);g.addWidget(self.rate,0,1);g.addWidget(QLabel("Speed limit"),0,2);g.addWidget(self.speed,0,3);self.right.addWidget(box); self.rate.valueChanged.connect(self.rate_requested.emit)

    def _action_box(self):
        box=QGroupBox("Action / state"); v=QVBoxLayout(box); h=QHBoxLayout(); self.start=QPushButton("Start RobSlave"); self.motor_on=QPushButton("Motor ON"); self.motor_off=QPushButton("Motor OFF"); h.addWidget(self.start);h.addWidget(self.motor_on);h.addWidget(self.motor_off);v.addLayout(h)
        self.motion=QCheckBox("Motion Enabled — physical movement"); v.addWidget(self.motion); h=QHBoxLayout(); self.execute=QPushButton("Execute target"); self.halt=QPushButton("Stop / Halt"); self.copy_actual=QPushButton("Copy actual → target"); h.addWidget(self.execute);h.addWidget(self.halt);h.addWidget(self.copy_actual);v.addLayout(h); self.readiness=QLabel("Connect to read readiness");self.readiness.setWordWrap(True);v.addWidget(self.readiness);self.right.addWidget(box)
        self.start.clicked.connect(self.start_slave); self.motor_on.clicked.connect(lambda:self.request_motor(True)); self.motor_off.clicked.connect(lambda:self.request_motor(False)); self.motion.toggled.connect(self.toggle_motion); self.execute.clicked.connect(self.execute_target); self.halt.clicked.connect(self.stop); self.copy_actual.clicked.connect(self.copy_actual_targets)

    def _start_worker(self):
        self.thread=QThread(self); self.worker=RobotWorker(self.client); self.worker.moveToThread(self.thread)
        self.connect_requested.connect(self.worker.connect_robot); self.disconnect_requested.connect(self.worker.disconnect_robot); self.rate_requested.connect(self.worker.set_poll_hz); self.motion_requested.connect(self.worker.enable_motion); self.robs_slave_start_requested.connect(self.worker.start_robs_slave); self.motor_requested.connect(self.worker.set_motors); self.move_requested.connect(self.worker.move); self.halt_requested.connect(self.worker.halt); self.shutdown_requested.connect(self.worker.shutdown)
        self.worker.status.connect(self.set_status);self.worker.state.connect(self.show_state);self.worker.stale.connect(self.clear_state);self.worker.message.connect(self.message);self.worker.request_finished.connect(self.move_done);self.worker.robs_slave_finished.connect(self.slave_done);self.worker.motor_finished.connect(self.motor_done);self.worker.disarmed.connect(self.disarm);self.thread.finished.connect(self.worker.deleteLater);self.thread.start()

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
    def connect_robot(self): self.clear_state();self.set_status("Connecting");self.connect_requested.emit(self.ip.text().strip(),self.port.value(),self.rate.value())
    def disconnect_robot(self): self.permission.set_enabled(False);self.motion.setChecked(False);self.disconnect_requested.emit()
    def start_slave(self): self.start_pending=True;self._update_controls();self.robs_slave_start_requested.emit()
    def request_motor(self,on):
        if on and QMessageBox.warning(self,"Confirm Motor ON","Confirm the work area is clear before requesting Motor ON.",QMessageBox.Yes|QMessageBox.No,QMessageBox.No)!=QMessageBox.Yes:return
        self.motor_pending=True;self.disarm();self._update_controls();self.motor_requested.emit(on)
    def toggle_motion(self,on): self.permission.set_enabled(on);self.motion_requested.emit(on);self._update_controls()
    def execute_target(self):
        if self.execute.isEnabled(): self.move_pending=True;self._update_controls();self.move_requested.emit(tuple(s.value() for s in self.joint_spins),self.speed.value(),self.permission.token())
    def stop(self): self.disarm();self.motion_requested.emit(False);self.halt_requested.emit()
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
        p=state.pose;self.actual_pose.setText(f"Actual XYZ: {p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f}");self.actual_orientation.setText(f"Actual Rx/Ry/Rz: {p[3]:.1f}, {p[4]:.1f}, {p[5]:.1f}")
        if not self.targets_initialized:
            for spin,value in zip(self.joint_spins,state.joints):
                spin.setValue(value)
            self.targets_initialized=True
        m=state.motion;self.motor_light.set(bool(m and "Motors ON" in m.reason));self.slave_light.set(bool(m and "RobSlave" in m.reason));self.safety_light.set(bool(m and "Protective Stop input is not ON" not in m.reason and "Auto Enable" not in m.reason))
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
    @Slot()
    def disarm(self):
        with QSignalBlocker(self.motion):self.motion.setChecked(False)
        self.permission.set_enabled(False);self._update_controls()
    def _update_controls(self):
        ready=bool(self.snapshot and self.snapshot.motion and self.snapshot.motion.ready); connected=self.state=="Connected"
        busy=self.move_pending or self.start_pending or self.motor_pending
        self.connect.setEnabled(self.state in ("Disconnected","Error"));self.disconnect.setEnabled(connected);self.ip.setEnabled(not connected);self.port.setEnabled(not connected)
        self.start.setEnabled(connected and self.have_state and not busy);self.motor_on.setEnabled(connected and self.have_state and not busy);self.motor_off.setEnabled(connected and self.have_state and not busy);self.halt.setEnabled(connected);self.copy_actual.setEnabled(self.have_state and not busy)
        enabled=connected and self.have_state and ready and self.motion.isChecked() and not busy;self.execute.setEnabled(enabled)
        self.execute.setToolTip("Ready" if enabled else "Requires fresh feedback, ready controller state, and Motion Enabled")
    def closeEvent(self,event):
        if self.thread.isRunning() and not self.closing:
            self.closing=True;self.permission.set_enabled(False);self.shutdown_requested.emit();event.ignore();return
        event.accept()
