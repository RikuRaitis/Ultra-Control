"""Offline joint simulation. Never imports or connects to b-CAP."""
import time
import logging
from .motion import MotionPermission, MotionRejected, MotionStatus, validate_move

LOG = logging.getLogger(__name__)


class MockRobotClient:
    def __init__(self):
        self._connected = False
        self._start = time.monotonic()
        self.permission = MotionPermission()
        self._joints = [-80.0, -31.0, 83.0, 14.0, 66.0, 140.0]
        self._target = None
        self._speed = 1.0
        self._motors_on = False
        self._robs_slave_running = False

    def connect(self, ip, port):
        self._connected = True
        LOG.info("MOCK Robot0 acquired (no network connection)")

    def disconnect(self):
        self.permission.set_enabled(False)
        self._target = None
        self._motors_on = False
        self._robs_slave_running = False
        self._connected = False
        LOG.info("MOCK disconnected")

    def is_connected(self):
        return self._connected

    def get_joint_positions(self):
        if not self._connected:
            raise ConnectionError("Mock disconnected")
        now = time.monotonic()
        step = (now - self._start) * self._speed
        self._start = now
        if self._target is not None:
            for i, target in enumerate(self._target):
                delta = target - self._joints[i]
                self._joints[i] += max(-step, min(step, delta))
            if all(abs(a - b) < 1e-6 for a, b in zip(self._joints, self._target)):
                self._target = None
        return tuple(self._joints)

    def get_pose(self):
        j = self.get_joint_positions()
        return (200 + j[0], j[1], 400 + j[2], j[3], j[4], j[5], 5.0)

    def motion_status(self):
        if not self._robs_slave_running:
            return MotionStatus(False, "MOCK: RobSlave not running")
        if not self._motors_on:
            return MotionStatus(False, "MOCK: motors OFF")
        return MotionStatus(self._target is None, "MOCK: moving" if self._target else "MOCK: ready", self._target is not None)

    def start_robs_slave(self):
        if not self._connected:
            raise ConnectionError("Mock disconnected")
        self._robs_slave_running = True
        return "MOCK: RobSlave started; motors remain OFF"

    def set_motors(self, enabled):
        if not self._connected:
            raise ConnectionError("Mock disconnected")
        if not self._robs_slave_running:
            raise MotionRejected("MOCK: start RobSlave first")
        self._motors_on = bool(enabled)
        if not enabled:
            self._target = None
        return f"MOCK: motors {'ON' if enabled else 'OFF'} confirmed"

    def move_joints(self, targets, speed, token=None):
        self.permission.require(token)
        if self._target is not None:
            raise MotionRejected("Mock move already in progress")
        self._target = validate_move(targets, self.get_joint_positions(), speed)
        self._speed = speed
        LOG.info("MOCK move: targets=%s speed=%s%%", targets, speed)
        return "MOCK move accepted (simulation only)"

    def halt(self):
        self.permission.set_enabled(False)
        self.get_joint_positions()
        self._target = None
        LOG.info("MOCK motion stopped")
        return "MOCK motion stopped"
