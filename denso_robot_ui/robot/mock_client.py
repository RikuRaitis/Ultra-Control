"""Offline joint simulation. Never imports or connects to b-CAP."""
import time
import logging
from .motion import MotionRejected, MotionStatus, validate_move

LOG = logging.getLogger(__name__)


class MockRobotClient:
    def __init__(self):
        self._connected = False
        self._start = time.monotonic()
        self._joints = [-80.0, -31.0, 83.0, 14.0, 66.0, 140.0]
        self._target = None
        self._queue = []  # Continuous moves waiting behind the current one.
        self.passes = []  # Pass (blend) flag of every move sent.
        self.shares = []  # Speed share (%) of every move sent; None = full external speed.
        self.prepared = []  # Point counts of free curves defined ahead (prepare_spline).
        self._speed = 1.0
        self._motors_on = False
        self._robs_slave_running = False
        self.acceleration = None  # Recorded only; the simulation ignores it.

    def connect(self, ip, port):
        self._connected = True
        LOG.info("MOCK Robot0 acquired (no network connection)")

    def disconnect(self):
        self._target = None
        self._queue = []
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
                self._target = self._queue.pop(0) if self._queue else None
        return tuple(self._joints)

    def get_pose(self):
        j = self.get_joint_positions()
        return (200 + j[0], j[1], 400 + j[2], j[3], j[4], j[5], 5.0)

    def motion_status(self):
        def status(ready, reason, moving=False):
            return MotionStatus(ready, reason, moving, self._motors_on,
                                self._robs_slave_running, True if self._connected else None,
                                self._connected and self._robs_slave_running
                                and not self._motors_on and self._target is None)
        if not self._robs_slave_running:
            return status(False, "MOCK: RobSlave not running")
        if not self._motors_on:
            return status(False, "MOCK: motors OFF")
        return status(self._target is None, "MOCK: moving" if self._target else "MOCK: ready", self._target is not None)

    def poll_motion_status(self):
        return self.motion_status()

    def request_stop(self):
        """Real client: ends its long loops early. The simulation has none."""

    def stop_robs_slave(self):
        if not self._connected:
            raise ConnectionError("Mock disconnected")
        if self._target is not None or self._motors_on:
            raise MotionRejected("Stop motion and turn motors OFF before stopping RobSlave")
        self._robs_slave_running = False
        return "MOCK: RobSlave stopped"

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

    def queue_move(self, targets, start, speed, path="joint", blend=False, cancelled=None, via=None,
                   share=None):
        self._check_path(path, via, share)
        if not self._connected or not self._motors_on or not self._robs_slave_running:
            raise MotionRejected("Robot is not ready for motion")
        if speed != self._speed:
            raise MotionRejected("External speed changed during the run")
        targets = validate_move(targets, start, speed, allow_same=path == "spline")
        self.get_joint_positions()
        if self._target is None:
            self._target = targets
        else:
            self._queue.append(targets)
        self.last_path = path
        self.passes.append(blend)
        self.shares.append(share)
        LOG.info("MOCK queued %s move: targets=%s", path, targets)
        return f"MOCK {path} move queued"

    @staticmethod
    def _check_path(path, via, share=None):
        if path not in ("joint", "linear", "arc", "spline"):
            raise MotionRejected(f"Unknown path type {path!r}")
        if path in ("arc", "spline") and via is None:
            raise MotionRejected(f"{path.capitalize()} move without its points")
        if path == "spline" and not 2 <= len(via) <= 200:
            raise MotionRejected("A free curve needs 2–200 points")
        if share is not None and (path == "joint" or not 1.0 <= share <= 100.0):
            raise MotionRejected(f"Invalid move speed share {share!r}")

    def clear_stop(self):
        pass

    def begin_run(self):
        self.runs_begun = getattr(self, "runs_begun", 0) + 1

    def internal_speed(self):
        return 100.0

    def prepare_spline(self, points, cancelled=None, budget_s=None, in_turn=False):
        if not self._connected:
            raise MotionRejected("Robot is not connected")
        self._check_path("spline", list(points))
        self.prepared.append(len(points))
        return 1

    def move_joints(self, targets, speed, path="joint", blend=False, via=None, share=None):
        self._check_path(path, via, share)
        if not self._connected or not self.motion_status().ready:
            raise MotionRejected("Robot is not ready for motion")
        if self._target is not None:
            raise MotionRejected("Mock move already in progress")
        self._target = validate_move(targets, self.get_joint_positions(), speed, allow_same=path == "spline")
        self._speed = speed
        self.last_path = path
        self.passes.append(blend)
        self.shares.append(share)
        # The simulation always steps joints; it does not draw a straight line.
        LOG.info("MOCK %s move: targets=%s speed=%s%%", path, targets, speed)
        return f"MOCK {path} move accepted (simulation only)"

    # --- Test tab: records the commands; motion is a short J6 nudge per move ---

    def test_execute(self, command, argument):
        if not self._connected:
            raise ConnectionError("Mock disconnected")
        if self._target is not None:
            raise MotionRejected("Wait until motion has finished")
        self.test_commands = getattr(self, "test_commands", []) + [("execute", command, argument)]
        LOG.info("MOCK test Robot_Execute %r %r", command, argument)
        return None

    def read_controller_info(self):
        if not self._connected:
            raise ConnectionError("Mock disconnected")
        return [("Controller name", "MOCK RC7M"), ("Controller @VERSION", "not available (mock)"),
                ("Robot @EXTSPEED", self._speed)]

    def test_prepare(self, speed):
        if not self._connected or not self.motion_status().ready:
            raise MotionRejected("Robot is not ready for motion")
        self._speed = speed
        return speed

    def test_move(self, comp, pose, option, queued=False, cancelled=None):
        if not self._connected or not self._motors_on or not self._robs_slave_running:
            raise MotionRejected("Robot is not ready for motion")
        if not queued and self._target is not None:
            raise MotionRejected("A move is already active")
        self.test_commands = getattr(self, "test_commands", []) + [("move", comp, pose, option)]
        joints = list(self.get_joint_positions())
        last = self._queue[-1] if self._queue else self._target or joints
        nudge = list(last); nudge[5] += 0.5 if len(self.test_commands) % 2 else -0.5
        if self._target is None:
            self._target = nudge
        else:
            self._queue.append(nudge)
        LOG.info("MOCK test Robot_Move comp=%r pose=%r option=%r", comp, pose, option)

    def halt(self):
        self.get_joint_positions()
        self._target = None
        self._queue = []
        LOG.info("MOCK motion stopped")
        return "MOCK motion stopped"
