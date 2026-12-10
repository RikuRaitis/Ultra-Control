"""The Execute state machine of the main window: connect, start RobSlave and turn the motors on
(or the reverse for Simulate), each step confirmed by controller feedback. Mixed into UltraWindow;
its state (_robot_step, start_pending, motor_pending) stays on the window."""
from __future__ import annotations
import logging
import time
from .button_styles import EXECUTE_STYLE, EXECUTE_WARNING_STYLE

LOG = logging.getLogger(__name__)


class ExecuteStateMixin:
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
