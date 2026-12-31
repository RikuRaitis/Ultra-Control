import logging
import time
from collections import deque
from threading import Event, Lock
from PySide6.QtCore import QObject, QThread, QTimer, Signal, Slot

from .models import RobotState
from .motion import MotionRejected, MotionUncertain, validate_move

LOG = logging.getLogger(__name__)
# Highest feedback rate (2026-12-10: raised from 20 Hz; recordings showed about 14 Hz at 20, to be
# measured on the robot).
MAX_POLL_HZ = 50
# Free curves are defined in parts of about this long, so queued moves go out in between
# (a 93-point curve held the next moves back for 1.4 s, app.log 2026-12-11).
SPLINE_PART_S = 0.03
# The arm stands still when two joint readings SETTLE_READ_S apart agree within SETTLED_DEG.
SETTLE_READ_S, SETTLED_DEG, SETTLE_WAIT_S = 0.05, 0.003, 1.0


class RobotWorker(QObject):
    status = Signal(str)
    state = Signal(object)
    message = Signal(str)
    stale = Signal(str)  # Feedback ended; the reason, for a stopped run.
    request_finished = Signal()
    move_result = Signal(bool)  # True when the controller accepted the move.
    robs_slave_finished = Signal()
    motor_finished = Signal()
    test_log = Signal(str)                # Test tab: one line per step.
    test_motion_started = Signal(float)   # Test tab: monotonic time of the first move.
    test_finished = Signal(bool, bool)    # Test tab: all steps sent, any move sent.

    def __init__(self, client, collision_checker=None, collision_guard_enabled=False):
        super().__init__()
        self.client = client
        self.timer = None
        self.collision_checker = collision_checker
        self.collision_guard_enabled = collision_guard_enabled
        self._ignore_ground = False  # During move_ignoring_ground only.
        self._move_cancelled = Event()
        # Targets of a run whose whole path was already self-collision checked (plotter
        # track checked at Generate); their per-move check is skipped.
        self._prechecked = frozenset()
        # Feedback recording (the Plotter saves every plot's feedback for analysis):
        # (monotonic time, joints, pose) per state read while recording.
        self._recording = None
        self._recording_lock = Lock()
        self._last_poll = 0.0
        self._curves = deque()  # Free curves (joint points) waiting to be defined, in order.
        # Curves defined or dropped since the start; the window compares it with the curves it
        # asked for (RunEngineMixin._definitions_pending). Grows only.
        self.curves_handled = 0
        self._curves_lock = Lock()  # _curves and curves_handled (Stop drops them from the GUI thread).
        # Long client loops (free-curve definition, queued sends) call this between steps,
        # so feedback keeps flowing while they run on this thread.
        if hasattr(client, "between_steps"):
            client.between_steps = self._poll_between_steps

    def start_recording(self):
        """Keep every state read from now on (called from the GUI thread)."""
        with self._recording_lock:
            self._recording = []

    def stop_recording(self):
        """Stop recording and return the samples: [(time, joints, pose), ...]."""
        with self._recording_lock:
            samples, self._recording = self._recording or [], None
        return samples

    @staticmethod
    def _key(targets):
        return tuple(round(float(v), 6) for v in targets[:6])

    @Slot(object)
    def set_prechecked(self, targets):
        """Targets whose path was checked in advance; None or empty clears the list."""
        self._prechecked = frozenset(self._key(t) for t in targets) if targets else frozenset()

    def _is_prechecked(self, targets):
        return self._key(targets) in self._prechecked

    @Slot()
    def prepare_move(self):
        """A new request (direct call on the GUI thread, when it is made): an earlier Stop no
        longer applies."""
        self._move_cancelled.clear()
        clear_stop = getattr(self.client, "clear_stop", None)
        if clear_stop is not None:
            clear_stop()

    @Slot()
    def begin_run(self):
        """A plot starts (queued, before its free curves): curve numbers rotate from 1."""
        begin_run = getattr(self.client, "begin_run", None)
        if begin_run is not None and self.client.is_connected():
            begin_run()

    @Slot()
    def cancel_pending_move(self):
        # Called directly from the GUI thread; Event is thread-safe and interrupts
        # geometric preflight even while the worker's Qt event queue is occupied.
        self._move_cancelled.set()
        self._drop_curves()
        # Also ends the client's own loops at their next step; the MotionSkip follows in halt().
        request_stop = getattr(self.client, "request_stop", None)
        if request_stop is not None:
            request_stop()

    def _check_move_cancelled(self):
        if self._move_cancelled.is_set():
            raise MotionRejected("Move cancelled before execution")

    @Slot(bool)
    def set_collision_guard(self, enabled):
        self.collision_guard_enabled = enabled

    def _validate_collision_path(self, current, targets, path="joint", recheck_pose=True):
        """Self-collision check of the path from `current`. With `recheck_pose` the live pose
        must still be `current` afterwards; continuous moves start from the previous target
        while the arm is moving, so they skip that."""
        if not self.collision_guard_enabled or self._is_prechecked(targets):
            return
        if self.collision_checker is None:
            raise MotionRejected("Self-collision guard unavailable; no move sent")
        if path in ("arc", "spline"):
            raise MotionRejected("The self-collision guard checks arc and free-curve moves only as part "
                                 "of a track checked in advance; no move sent")
        try:
            options = {"cancelled": self._move_cancelled.is_set}
            if path != "joint":
                options["path"] = path
            if self._ignore_ground:
                options["ground"] = False
            self.collision_checker.validate_path(current, targets, **options)
            if recheck_pose:
                self._check_move_cancelled()
                fresh = self.client.get_joint_positions()
                if len(fresh) < 6 or not all(abs(a - b) <= 0.01 for a, b in zip(current[:6], fresh[:6])):
                    raise MotionRejected("Robot moved during self-collision check; no move sent")
        except MotionRejected:
            raise
        except Exception as exc:
            raise MotionRejected(f"Self-collision check failed; no move sent: {exc}") from exc

    def _settled_joints(self, current):
        """The live joints once the arm stands still. MotionComp comes while it still settles
        (robot, 2026-12-31: up to 0.04° in the next 0.1 s), and the self-collision check of the
        next move then refused it as "Robot moved". After SETTLE_WAIT_S the last reading is
        returned; an arm that really moves is still refused by the check."""
        deadline = time.monotonic() + SETTLE_WAIT_S
        while time.monotonic() < deadline:
            self._check_move_cancelled()
            time.sleep(SETTLE_READ_S)
            fresh = self.client.get_joint_positions()
            still = len(fresh) >= 6 and all(abs(a - b) <= SETTLED_DEG for a, b in zip(current[:6], fresh[:6]))
            current = fresh
            if still:
                break
        return current

    @Slot(str, int, int)
    def connect_robot(self, ip, port, hz):
        self.status.emit("Connecting")
        try:
            self.client.connect(ip, port)
            if self.timer is None:
                self.timer = QTimer(self)
                self.timer.timeout.connect(self.poll)
            self.timer.setInterval(round(1000 / max(1, min(hz, MAX_POLL_HZ))))
            # Require a successful initial snapshot before reporting Connected.
            self.read_state()
            self.message.emit("Connection verified; starting RobSlave")
            try:
                self.message.emit(self.client.start_robs_slave())
            except (ValueError, MotionRejected) as exc:
                # Keep a usable connection when the controller rejects start.
                self.message.emit(f"Automatic RobSlave start rejected: {exc}")
            snapshot = self.read_state()
            self.status.emit("Connected")
            self.message.emit("Robot0 acquired; live pose and joint reads available")
            self.state.emit(snapshot)
            self.timer.start()
        except Exception as exc:
            self.fail("Connection failed", exc)

    def read_state(self, polling=False):
        """One snapshot. `polling`: the feedback poll, which reads the slow-changing
        prerequisites at a lower rate (clients without that option read everything)."""
        before = self._last_poll = time.monotonic()
        pose, joints = self.client.get_pose(), self.client.get_joint_positions()
        read_at = (before + time.monotonic()) / 2  # Between the two reads.
        status = getattr(self.client, "poll_motion_status", None) if polling else None
        result = RobotState(pose, joints, (status or self.client.motion_status)())
        LOG.debug("Robot state: %s", result)
        with self._recording_lock:
            if self._recording is not None:
                self._recording.append((read_at, tuple(joints), tuple(pose)))
        return result

    @Slot()
    def poll(self):
        try:
            self.state.emit(self.read_state(polling=True))
        except Exception as exc:
            # A timeout may leave an unmatched packet in the TCP stream.
            # Close conservatively instead of retrying on that session.
            self.fail("Read failed", exc)

    def _poll_between_steps(self):
        """Emit a snapshot from inside a long client loop when one is due. A failure ends the
        loop and reaches the calling slot's error handling like any other read failure."""
        interval = (self.timer.interval() / 1000) if self.timer is not None else 1 / MAX_POLL_HZ
        if time.monotonic() - self._last_poll >= interval:
            self.state.emit(self.read_state(polling=True))

    @staticmethod
    def controller_hresult(exc):
        """The error code of the controller's reply behind `exc`, also when a client error
        (MotionUncertain) wraps it (6673 on the pendant, 2026-12-29: MotionComp refused with
        0x80004005 while an arc was queued); None when the controller sent none."""
        seen = set()
        while exc is not None and id(exc) not in seen:
            seen.add(id(exc))
            hr = getattr(exc, "hresult", None)
            if hr is not None:
                return hr
            exc = exc.__cause__ or exc.__context__
        return None

    @classmethod
    def stop_reason(cls, exc):
        """Why feedback ended, for the stopped run's message. A reply with an error code
        means the controller is in an error state (for example 607D on the pendant,
        2026-12-10, where MotionComp was refused with 0x80004005), not a lost connection."""
        hr = cls.controller_hresult(exc)
        if hr is not None:
            return f"controller error (HRESULT 0x{hr & 0xffffffff:08X}); check the pendant"
        if isinstance(exc, MotionUncertain) and "RobSlave not running" in str(exc):
            return "RobSlave stopped, probably on a controller error; check the pendant"
        if isinstance(exc, MotionUncertain) and "RobSlave stopped" in str(exc):
            return str(exc)
        return "controller feedback lost"

    def fail(self, context, exc):
        LOG.exception(context)
        hr = self.controller_hresult(exc)
        detail = f" (HRESULT 0x{hr & 0xffffffff:08X})" if hr is not None else ""
        self.stale.emit(self.stop_reason(exc))
        self.message.emit(f"{context}: {type(exc).__name__}: {exc}{detail}")
        self.cleanup()
        self.status.emit("Error")

    def cleanup(self):
        if self.timer is not None:
            self.timer.stop()
        try:
            self.client.disconnect()
            return True
        except Exception as exc:
            LOG.exception("Disconnect failed")
            self.message.emit(f"Disconnect: {exc}")
            return False

    @Slot()
    def disconnect_robot(self):
        ok = self.cleanup()
        self.stale.emit("disconnected")
        self.status.emit("Disconnected" if ok else "Error")

    @Slot(int)
    def set_poll_hz(self, hz):
        if self.timer is not None:
            self.timer.setInterval(round(1000 / max(1, min(hz, MAX_POLL_HZ))))

    @Slot()
    def start_robs_slave(self):
        if not self.client.is_connected():
            self.message.emit("RobSlave start rejected: robot disconnected")
            self.robs_slave_finished.emit()
            return
        try:
            self.message.emit(self.client.start_robs_slave())
            self.state.emit(self.read_state())
        except (ValueError, MotionRejected) as exc:
            self.message.emit(f"RobSlave start rejected: {exc}")
        except Exception as exc:
            self.fail("RobSlave start failed", exc)
        finally:
            self.robs_slave_finished.emit()

    @Slot(bool)
    def set_robs_slave(self, enabled):
        if enabled:
            self.start_robs_slave()
            return
        try:
            self.message.emit(self.client.stop_robs_slave())
            self.state.emit(self.read_state())
        except (ValueError, MotionRejected) as exc:
            self.message.emit(f"RobSlave stop rejected: {exc}")
        except Exception as exc:
            self.fail("RobSlave stop failed", exc)
        finally:
            self.robs_slave_finished.emit()

    @Slot(bool)
    def set_motors(self, enabled):
        if not self.client.is_connected():
            self.message.emit("Motor request rejected: robot disconnected")
            self.motor_finished.emit()
            return
        try:
            self.message.emit(self.client.set_motors(enabled))
            self.state.emit(self.read_state())
        except (ValueError, MotionRejected) as exc:
            self.message.emit(f"Motor request rejected: {exc}")
        except MotionUncertain as exc:
            self.fail("Motor state uncertain — check controller before reconnecting", exc)
        except Exception as exc:
            self.fail("Motor request failed", exc)
        finally:
            self.motor_finished.emit()

    @Slot(object, object, float, str, object)
    @Slot(object, object, float, str, object, object)
    @Slot(object, object, float, str, object, object, object)
    def queue_move(self, targets, start, speed, path, blend, via=None, share=None):
        """Continuous motion: send the next move while the previous one runs.

        The robot is moving, so the path is checked from the previous target
        (`start`) and there is no live-pose recheck. Any failure stops the run.
        """
        accepted = False
        try:
            if not self.client.is_connected():
                raise MotionRejected("robot disconnected")
            self._check_move_cancelled()
            validate_move(targets, start, speed, allow_same=path == "spline")
            self._validate_collision_path(start, targets, path, recheck_pose=False)
            self._check_move_cancelled()
            options = {"via": via} if path in ("arc", "spline") else {}
            if share is not None:
                options["share"] = share
            if path == "spline":
                self._curve_sent(via)
            self.client.queue_move(targets, start, speed, path=path, blend=blend,
                                   cancelled=self._move_cancelled.is_set, **options)
            accepted = True
        except (ValueError, MotionRejected) as exc:
            self.message.emit(f"Continuous move rejected: {exc}")
        except MotionUncertain as exc:
            if self.controller_hresult(exc) is not None:  # The controller refused it: an error on the pendant.
                self.fail("Continuous move stopped by a controller error; check the pendant. "
                          "Use physical stop if needed", exc)
            else:
                self.fail("Continuous move failed — the controller may not support it; "
                          "turn Continuous motion off. Use physical stop if needed", exc)
        except Exception as exc:
            self.fail("Continuous move failed", exc)
        finally:
            self.move_result.emit(accepted)
            self.request_finished.emit()

    @Slot(object, float)
    @Slot(object, float, str)
    @Slot(object, float, str, object)
    @Slot(object, float, str, object, object)
    @Slot(object, float, str, object, object, object)
    def move(self, targets, speed, path="joint", blend=False, via=None, share=None):
        if not self.client.is_connected():
            self.message.emit("Move rejected: robot disconnected")
            self.move_result.emit(False)
            self.request_finished.emit()
            return
        accepted = False
        try:
            if path not in ("joint", "linear", "arc", "spline"):
                raise MotionRejected(f"Unknown path type {path!r}")
            if path in ("arc", "spline") and via is None:
                raise MotionRejected(f"{path.capitalize()} move without its points")
            # Validate the requested target before changing motor state.
            current = self.client.get_joint_positions()
            validate_move(targets, current, speed, allow_same=path == "spline")
            status = self.client.motion_status()
            if not status.can_execute:
                raise MotionRejected(status.reason)
            if self.collision_guard_enabled and not self._is_prechecked(targets):
                current = self._settled_joints(current)
            self._validate_collision_path(current, targets, path)
            self._check_move_cancelled()
            if status.motors_on is False:
                self.message.emit("Execute target: turning motors ON")
                self.message.emit(self.client.set_motors(True))
                snapshot = self.read_state()
                self.state.emit(snapshot)
                if snapshot.motion.motors_on is not True or not snapshot.motion.ready:
                    raise MotionRejected("Motor ON or motion readiness not confirmed; no move sent")
                # Re-check if enabling the motors changed the measured starting pose.
                if any(abs(a - b) > 0.01 for a, b in zip(current[:6], snapshot.joints[:6])):
                    self._validate_collision_path(snapshot.joints, targets, path)
            self._check_move_cancelled()
            options = {"path": path} if path != "joint" else {}
            if blend:
                options["blend"] = blend  # True (@P) or a numeric pass n (@n).
            if path in ("arc", "spline"):
                options["via"] = via
            if share is not None:
                options["share"] = share
            if path == "spline":
                self._curve_sent(via)
            self.message.emit(self.client.move_joints(targets, speed, **options))
            accepted = True
            self.state.emit(self.read_state())
        except (ValueError, MotionRejected) as exc:
            self.message.emit(f"Move rejected: {exc}")
        except MotionUncertain as exc:
            self.fail("Motion outcome uncertain — use physical stop if needed", exc)
        except Exception as exc:
            self.fail("Move request failed", exc)
        finally:
            self.move_result.emit(accepted)
            self.request_finished.emit()

    @Slot(object, float, str)
    def move_ignoring_ground(self, targets, speed, path):
        """A Pen Z jog step on the Plotter tab: checked as any move, but not against the ground
        (the pen is lowered onto the paper to calibrate it)."""
        self._ignore_ground = True
        try:
            self.move(targets, speed, path)
        finally:
            self._ignore_ground = False

    def _drop_curves(self):
        # Also called from the GUI thread (Stop): the queue and its count change together
        # under the lock, or a lost update would leave a definition counted as pending for
        # good (review 2026-12-14).
        with self._curves_lock:
            dropped = len(self._curves)
            self._curves.clear()
            self.curves_handled += dropped

    def _curve_sent(self, points):
        """A Move S is about to go out: it defines its own curve if that is still waiting in the
        queue (or half defined), so the waiting request is dropped. Left there, the same curve
        was defined again under the next number, which also shifted every later curve's number
        (about 40 extra definitions after the gear's last curve, robot 2026-12-15 14:30)."""
        with self._curves_lock:
            for index, waiting in enumerate(self._curves):
                if waiting is points or list(waiting) == list(points):
                    del self._curves[index]
                    self.curves_handled += 1
                    return

    @Slot(object)
    def prepare_spline(self, points):
        """Define a coming free curve while the arm runs (Plotter). Curves are defined in
        order, in parts of SPLINE_PART_S, and other requests waiting for the worker (queued
        moves, feedback) run between the parts. A failure here is reported; the move itself
        then defines the curve or is rejected."""
        with self._curves_lock:
            self._curves.append(points)
            first = len(self._curves) == 1
        if first:
            self._define_part()

    def _define_part(self):
        started = time.monotonic()
        while self._curves and time.monotonic() - started < SPLINE_PART_S:
            if not self.client.is_connected():
                self._drop_curves()
                return
            try:
                points = self._curves[0]  # Stop may clear the queue from the GUI thread.
            except IndexError:
                return
            budget = SPLINE_PART_S - (time.monotonic() - started)
            try:
                if self.client.prepare_spline(points, cancelled=self._move_cancelled.is_set,
                                              budget_s=budget, in_turn=True) is None:
                    break  # Part done; the rest after the waiting requests.
            except (ValueError, MotionRejected) as exc:
                self._drop_curves()
                self.message.emit(f"Free curve not prepared: {exc}")
                return
            except MotionUncertain as exc:
                self._drop_curves()
                self.fail("Defining a free curve failed — check the controller and pendant", exc)
                return
            except Exception as exc:
                self._drop_curves()
                self.fail("Defining a free curve failed", exc)
                return
            with self._curves_lock:
                if not self._curves or self._curves[0] is not points:
                    return  # Dropped by a Stop meanwhile (already counted).
                self._curves.popleft()
                self.curves_handled += 1
        if self._curves:
            QTimer.singleShot(0, self._define_part)

    @Slot(object)
    def set_high_path_accuracy(self, enabled):
        """DENSO high path accuracy for the following moves (switched before the next one)."""
        if hasattr(self.client, "high_path_accuracy"):
            self.client.high_path_accuracy = bool(enabled)

    @Slot(object)
    def set_acceleration(self, percent):
        """External acceleration/deceleration (%) for the next run; None = automatic."""
        self.client.acceleration = percent

    @Slot(object, float, object)
    def run_test(self, steps, speed, start):
        """Test tab: send Robot_Execute / Robot_Move steps in order.

        Each step is {"kind": "execute" | "move", "label", ...}. The first move
        prepares the run (readiness, external speed); later moves are queued while
        the previous one may still run. With `start` (x, y, z in mm) the live
        position must be within START_TOLERANCE_MM of it before the first move.
        A controller refusal (HRESULT) is reported and ends the run; a missing
        reply closes the connection.
        """
        accepted = False
        moved = False
        try:
            if not self.client.is_connected():
                raise MotionRejected("robot disconnected")
            for number, step in enumerate(steps, 1):
                self._check_move_cancelled()
                label = f"{number}/{len(steps)} {step['label']}"
                try:
                    if step["kind"] == "info":
                        for name, value in self.client.read_controller_info():
                            self.test_log.emit(f"{name}: {value!r}" if not isinstance(value, str)
                                               else f"{name}: {value}")
                        continue
                    if step["kind"] == "execute":
                        reply = self.client.test_execute(step["command"], step["argument"])
                        self.test_log.emit(f"{label}: OK, reply {reply!r}")
                        continue
                    if not moved:
                        if start is not None:
                            pose = self.client.get_pose()
                            distance = sum((a - b) ** 2 for a, b in zip(pose[:3], start)) ** 0.5
                            if distance > self.START_TOLERANCE_MM:
                                raise MotionRejected(f"Robot is {distance:.1f} mm from the test start; "
                                                     "use Return to start first")
                        actual = self.client.test_prepare(speed)
                        self.test_log.emit(f"External speed {actual:g}% verified")
                    self.client.test_move(step["comp"], step["pose"], step["option"], queued=moved,
                                          cancelled=self._move_cancelled.is_set)
                    if not moved:
                        self.test_motion_started.emit(time.monotonic())
                    moved = True
                    self.test_log.emit(f"{label}: sent")
                except MotionRejected:
                    raise
                except MotionUncertain:
                    raise
                except Exception as exc:
                    hr = getattr(exc, "hresult", None)
                    if hr is None:
                        raise
                    raise MotionRejected(f"{label}: controller replied HRESULT 0x{hr & 0xffffffff:08X} "
                                         f"({exc})") from exc
            accepted = True
        except (ValueError, MotionRejected) as exc:
            self.test_log.emit(f"Stopped: {exc}")
            self.message.emit(f"Test rejected: {exc}")
        except MotionUncertain as exc:
            self.test_log.emit(f"Stopped: {exc}")
            self.fail("Test move outcome uncertain — use physical stop if needed", exc)
        except Exception as exc:
            self.test_log.emit(f"Stopped: {type(exc).__name__}: {exc}")
            self.fail("Test request failed", exc)
        finally:
            self.test_finished.emit(accepted, moved)
            self.request_finished.emit()

    START_TOLERANCE_MM = 1.0

    @Slot()
    def halt(self):
        try:
            self.message.emit(self.client.halt())
            self.state.emit(self.read_state())
        except Exception as exc:
            self.fail("Stop request failed — use physical stop", exc)

    @Slot()
    def shutdown(self):
        self.cleanup()
        QThread.currentThread().quit()
