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
from ..robot.collision import SelfCollisionChecker
from .robot_view import RobotView
from .reachability import ReachabilityWorker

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
    collision_guard_requested = Signal(bool)

    def __init__(self, client, mock=False):
        super().__init__(); self.client = client; self.mock = mock
        self.state = "Disconnected"; self.snapshot = None; self.have_state = False; self.move_pending = False
        self.start_pending = False; self.motor_pending = False; self.closing = False; self.editing_xyz = False; self.targets_initialized = False
        self.reach_thread = None
        self.reach_valid = False
        self._collision_checker = None
        self._collision_setup_error = ""
        self._collision_check_error = ""
        self._collision_pairs = ()
        self.setWindowTitle("Ultra Control — DENSO RC7M VP-6242E" + (" [MOCK]" if mock else "")); self.resize(1450, 900)
        self._build(); self._start_worker(); self.set_status("Disconnected")

    def _build(self):
        root = QWidget(); layout = QHBoxLayout(root); layout.setContentsMargins(8, 8, 8, 8); self.setCentralWidget(root)
        self.robot_view = RobotView(); layout.addWidget(self.robot_view, 3)
        try:
            self._collision_checker = SelfCollisionChecker(self.robot_view.model)
        except Exception as exc:
            self._collision_setup_error = str(exc)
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
        box=QGroupBox("Angles && target"); g=QGridLayout(box); self.joint_spins=[]; self.joint_sliders=[]; self.actual_joint=[]
        for column, title in enumerate(("", "Min", "Slider", "Max", "Target", "Actual")):
            g.addWidget(QLabel(title),0,column)
        for i,(low,high) in enumerate(config.JOINT_LIMITS.values()):
            spin=QDoubleSpinBox(); spin.setRange(low,high); spin.setDecimals(2); spin.setSuffix(" °")
            slider=QSlider(Qt.Horizontal); slider.setRange(round(low*10),round(high*10)); slider.setSingleStep(1); slider.setPageStep(50)
            slider.setValue(round(spin.value()*10)); self.joint_sliders.append(slider)
            actual=QLineEdit("—"); actual.setReadOnly(True)
            slider.valueChanged.connect(lambda value,s=spin: s.setValue(value/10)); spin.valueChanged.connect(lambda value,s=slider: self._sync_slider(s,value))
            spin.valueChanged.connect(self.target_changed); self.joint_spins.append(spin); self.actual_joint.append(actual)
            minimum=QLabel(f"{low:g}°"); minimum.setStyleSheet("color:#777")
            maximum=QLabel(f"{high:g}°"); maximum.setStyleSheet("color:#777")
            g.addWidget(QLabel(f"J{i+1}"),i+1,0); g.addWidget(minimum,i+1,1); g.addWidget(slider,i+1,2); g.addWidget(maximum,i+1,3); g.addWidget(spin,i+1,4); g.addWidget(actual,i+1,5)
        self._cartesian_controls(g)
        self.speed=QDoubleSpinBox(); self.speed.setRange(.1,config.MAX_MOTION_SPEED_PERCENT); self.speed.setValue(config.DEFAULT_SPEED_PERCENT); self.speed.setSuffix(" %")
        g.addWidget(QLabel("Speed limit"),14,0,1,2); g.addWidget(self.speed,14,2)
        self.execute=QPushButton("Move")
        self.copy_actual=QPushButton("Copy actual \u2192 target")
        g.addWidget(self.copy_actual,14,3,1,2); g.addWidget(self.execute,14,5)
        self.readiness=QLabel("Connect to read readiness"); self.readiness.setWordWrap(True)
        g.addWidget(self.readiness,15,0,1,6)
        self.self_collision_guard = QCheckBox("Self-collision guard (approximate)")
        self.self_collision_guard.setChecked(config.SELF_COLLISION_GUARD_ENABLED)
        self.self_collision_guard.setToolTip(
            "Block suspected self-collisions using padded convex link envelopes and a sampled joint path. "
            "Adjacent links, tooling and surroundings are excluded; controller motion may differ. "
            "This is an additional model check, not a safety guarantee.")
        self.self_collision_guard.toggled.connect(self._collision_guard_changed)
        g.addWidget(self.self_collision_guard,16,0,1,6)
        self.collision_status = QLabel()
        self.collision_status.setWordWrap(True)
        g.addWidget(self.collision_status,17,0,1,6)
        self.execute.clicked.connect(self.move_or_stop); self.copy_actual.clicked.connect(self.copy_actual_targets)
        self.right.addWidget(box)
        self.robot_view.set_target([spin.value() for spin in self.joint_spins])
        self._sync_xyz_from_target()
        self._refresh_collision_preview()

    def _collision_guard_changed(self, enabled):
        self.invalidate_reachable_area()
        self._refresh_collision_preview()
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
        self.collision_status.setText(text)
        self.collision_status.setStyleSheet(
            "color: #e45b4a" if self._collision_pairs or self._collision_check_error else "")
        self.robot_view.set_target_collisions({link for pair in self._collision_pairs for link in pair})

    def _cartesian_controls(self, g):
        self.xyz=[]; self.xyz_sliders=[]
        g.addWidget(QLabel("Cartesian target (preview / inverse kinematics)"),7,0,1,6)
        for i,(axis,lo,hi) in enumerate((("X",-650,650),("Y",-650,650),("Z",-650,900))):
            spin=QDoubleSpinBox(); spin.setRange(lo,hi); spin.setDecimals(1); spin.setSuffix(" mm")
            slider=QSlider(Qt.Horizontal); slider.setRange(round(lo),round(hi)); slider.setSingleStep(1); slider.setPageStep(10)
            self.xyz_sliders.append(slider)
            slider.valueChanged.connect(lambda value,s=spin: s.setValue(float(value)))
            spin.valueChanged.connect(lambda value,s=slider: self._sync_cartesian_slider(s,value))
            spin.valueChanged.connect(self.cartesian_changed); self.xyz.append(spin)
            minimum=QLabel(f"{lo:g}"); minimum.setStyleSheet("color:#777")
            maximum=QLabel(f"{hi:g}"); maximum.setStyleSheet("color:#777")
            g.addWidget(QLabel(axis),i+8,0); g.addWidget(minimum,i+8,1); g.addWidget(slider,i+8,2); g.addWidget(maximum,i+8,3); g.addWidget(spin,i+8,4)
        self.axis_down=QComboBox(); self.axis_down.addItems(["None", "Tool Z down", "Tool X down", "Tool Y down"]); self.axis_down.currentIndexChanged.connect(self.cartesian_changed)
        with QSignalBlocker(self.axis_down):
            self.axis_down.setCurrentIndex(config.TOOL_DOWN_AXIS)
        g.addWidget(QLabel("Restrictions"),11,0,1,2); g.addWidget(self.axis_down,11,2,1,4)
        self.draw_reach = QPushButton("Draw reachable area")
        self.draw_reach.setToolTip(
            "Scan X/Y at the entered Z with the selected restriction. When the self-collision guard "
            "is enabled, include only poses that pass it. Paths are checked separately at Move.")
        self.clear_reach = QPushButton("Clear area")
        self.clear_reach.setEnabled(False)
        g.addWidget(self.draw_reach,12,0,1,4); g.addWidget(self.clear_reach,12,4,1,2)
        self.reach_status = QLabel("Reach preview: fixed Z, variable X/Y")
        self.reach_status.setWordWrap(True)
        g.addWidget(self.reach_status,13,0,1,6)
        self.draw_reach.clicked.connect(self.draw_reachable_area)
        self.clear_reach.clicked.connect(self.invalidate_reachable_area)
        self.xyz[2].valueChanged.connect(self.invalidate_reachable_area)
        self.axis_down.currentIndexChanged.connect(self.invalidate_reachable_area)

    def selected_down_axis(self):
        return (None, 2, 0, 1)[self.axis_down.currentIndex()]

    def invalidate_reachable_area(self, *_):
        self.reach_valid = False
        if self.reach_thread is not None:
            self.reach_thread.requestInterruption()
        self.robot_view.clear_reach_surface()
        self.clear_reach.setEnabled(False)
        self.reach_status.setText("Reach preview cleared. Draw again for the current Z / restriction / collision guard.")

    def draw_reachable_area(self):
        if self.reach_thread is not None:
            self.invalidate_reachable_area()
            self.reach_status.setText("Cancelling reach calculation...")
            return
        self.robot_view.clear_reach_surface()
        self.clear_reach.setEnabled(False)
        check_collision = self.self_collision_guard.isChecked()
        if check_collision and self._collision_checker is None:
            self.reach_valid = False
            self.reach_status.setText(
                "Reach calculation blocked: self-collision guard unavailable. " + self._collision_setup_error)
            return
        self.reach_valid = True
        collision_mode = "self-collision guard ON" if check_collision else "self-collision guard OFF"
        self.reach_description = f"Z = {self.xyz[2].value():.1f} mm / {self.axis_down.currentText()} / {collision_mode}"
        self.reach_thread = ReachabilityWorker(
            self.robot_view.model, dict(config.JOINT_LIMITS), self.xyz[2].value(),
            self.robot_view.target, self.selected_down_axis(),
            tuple((spin.minimum(), spin.maximum()) for spin in self.xyz[:2]), self,
            check_self_collision=check_collision,
            collision_checker=self._collision_checker if check_collision else None)
        self.reach_thread.progress.connect(self.reach_progress)
        self.reach_thread.result.connect(self.show_reachable_area)
        self.reach_thread.failed.connect(self.reach_failed)
        self.reach_thread.finished.connect(self.reach_finished)
        self.draw_reach.setText("Cancel calculation")
        self.reach_progress(0)
        self.reach_thread.start()

    @Slot(int)
    def reach_progress(self, percent):
        if self.reach_valid:
            self.reach_status.setText(f"Calculating {percent}%: {self.reach_description}")

    @Slot(object)
    def show_reachable_area(self, surface):
        if not self.reach_valid or self.closing:
            return
        self.robot_view.set_reach_surface(surface)
        count = int(surface.reachable.sum())
        self.clear_reach.setEnabled(bool(count))
        result = "Approximate reachable surface" if len(surface.faces) else (
            "Isolated reachable samples only" if count else "No reachable samples found")
        collision_note = ("pose self-collision checked; paths checked separately at Move; tool / surroundings excluded"
                          if surface.self_collision_checked else "collisions not checked")
        self.reach_status.setText(
            f"{result}: {self.reach_description}. "
            f"{surface.spacing_mm:g} mm grid; joint limits applied; {collision_note}.")

    @Slot(str)
    def reach_failed(self, message):
        if self.reach_valid and not self.closing:
            self.reach_status.setText(f"Reach calculation failed: {message}")

    @Slot()
    def reach_finished(self):
        thread = self.reach_thread
        self.reach_thread = None
        thread.deleteLater()
        self.draw_reach.setText("Draw reachable area")
        if self.reach_status.text() == "Cancelling reach calculation...":
            self.reach_status.setText("Reach calculation cancelled.")
        if self.closing:
            self.close()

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
        opacity_controls = QWidget()
        opacity_layout = QGridLayout(opacity_controls)
        opacity_layout.setContentsMargins(0, 0, 0, 0)
        self.live_opacity = QSlider(Qt.Horizontal)
        self.target_opacity = QSlider(Qt.Horizontal)
        for row, (name, slider, initial, setter) in enumerate((
                ("Live robot opacity", self.live_opacity, config.LIVE_ROBOT_OPACITY,
                 self.robot_view.set_live_opacity),
                ("Target preview opacity", self.target_opacity, config.TARGET_ROBOT_OPACITY,
                 self.robot_view.set_target_opacity))):
            slider.setRange(0, 100)
            slider.setValue(round(initial * 100))
            slider.setAccessibleName(name)
            slider.setToolTip("0% = invisible; 100% = opaque.")
            value_label = QLabel()
            value_label.setMinimumWidth(38)
            value_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)

            def update_opacity(value, apply=setter, label=value_label):
                label.setText(f"{value}%")
                apply(value / 100.0)

            slider.valueChanged.connect(update_opacity)
            update_opacity(slider.value())
            opacity_layout.addWidget(QLabel(name), row * 2, 0)
            opacity_layout.addWidget(value_label, row * 2, 1)
            opacity_layout.addWidget(slider, row * 2 + 1, 0, 1, 2)
        self.robot_view.overlay_layout.insertWidget(2, opacity_controls)

    def _start_worker(self):
        self.thread=QThread(self); self.worker=RobotWorker(
            self.client, self._collision_checker, self.self_collision_guard.isChecked()); self.worker.moveToThread(self.thread)
        self.collision_guard_requested.connect(self.worker.set_collision_guard)
        self.move_requested.connect(self.worker.prepare_move, Qt.DirectConnection)
        self.halt_requested.connect(self.worker.cancel_pending_move, Qt.DirectConnection)
        self.shutdown_requested.connect(self.worker.cancel_pending_move, Qt.DirectConnection)
        self.connect_requested.connect(self.worker.connect_robot); self.disconnect_requested.connect(self.worker.disconnect_robot); self.rate_requested.connect(self.worker.set_poll_hz); self.robs_slave_requested.connect(self.worker.set_robs_slave); self.motor_requested.connect(self.worker.set_motors); self.move_requested.connect(self.worker.move); self.halt_requested.connect(self.worker.halt); self.shutdown_requested.connect(self.worker.shutdown)
        self.worker.status.connect(self.set_status);self.worker.state.connect(self.show_state);self.worker.stale.connect(self.clear_state);self.worker.message.connect(self.message);self.worker.request_finished.connect(self.move_done);self.worker.robs_slave_finished.connect(self.slave_done);self.worker.motor_finished.connect(self.motor_done);self.thread.finished.connect(self.worker.deleteLater);self.thread.start()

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

    def target_changed(self):
        self.robot_view.set_target([s.value() for s in self.joint_spins])
        restriction_changed = self.axis_down.currentIndex() != 0
        with QSignalBlocker(self.axis_down):
            self.axis_down.setCurrentIndex(0)
        self._sync_xyz_from_target()
        if restriction_changed:
            self.invalidate_reachable_area()
        self._refresh_collision_preview()
        self._update_controls()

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
        if not solution.converged:self.message(f"Closest IK target: {solution.position_error*1000:.1f} mm residual")
        self._refresh_collision_preview()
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
            self._copy_joint_targets(self.snapshot.joints)
    @Slot(str)
    def set_status(self,status):
        self.state=status;self.statusBar().showMessage(f"Controller: {status}");self.message(status);self._update_controls()
    @Slot(object)
    def show_state(self,state):
        self.snapshot=state;self.have_state=True; self.robot_view.set_current(state.joints)
        for field,value in zip(self.actual_joint,state.joints):field.setText(f"{value:.2f} °")
        if not self.targets_initialized:
            self._copy_joint_targets(state.joints)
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
        self.self_collision_guard.setEnabled(not busy and not moving)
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
        collision_blocked = self.self_collision_guard.isChecked() and bool(
            self._collision_pairs or self._collision_check_error)
        enabled = connected and self.have_state and ready and not busy and not collision_blocked
        self.execute.setText("Stop" if stopping else "Move")
        self.execute.setEnabled(stopping or enabled)
        self.execute.setToolTip("Stop the current motion" if stopping else
                               self.collision_status.text() if collision_blocked else
                               "Move to target (turns motors ON if needed)" if enabled else
                               "Requires fresh feedback and ready controller state")
    def closeEvent(self,event):
        if self.thread.isRunning() or self.reach_thread is not None:
            if not self.closing:
                self.closing=True
                self.centralWidget().setEnabled(False)
                if self.reach_thread is not None:
                    self.reach_valid = False
                    self.reach_thread.requestInterruption()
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
            SHOW_JOINT_CENTERS=self.show_joint_centers.isChecked(),
            SHOW_TCP_AXES=self.show_tcp_axes.isChecked(),
            LIVE_ROBOT_OPACITY=self.live_opacity.value() / 100.0,
            TARGET_ROBOT_OPACITY=self.target_opacity.value() / 100.0,
            SELF_COLLISION_GUARD_ENABLED=self.self_collision_guard.isChecked(),
            TOOL_DOWN_AXIS=self.axis_down.currentIndex(),
        )
