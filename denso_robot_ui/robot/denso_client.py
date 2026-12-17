"""Documented RC7 reads and explicitly requested, limited joint moves."""
import logging
import time
from ctypes import c_float, c_short

from .. import config
from .models import numeric_values
from .rc7_transport import RC7Client
from .motion import MotionRejected, MotionUncertain, MotionStatus, validate_move

LOG = logging.getLogger(__name__)



MAX_PASS_N = 100  # Numeric pass @n allowed by the app (n mm before the target).
# T10 (2026-12-08): with @n the arm passed about 0.354 × n mm from a 90° corner (linear moves, 10%).
CORNER_PASS_MM_PER_N = 0.354


def pass_n(blend):
    """The numeric pass n of a move's blend value, or None: blend is False (stop, @0),
    True (pass motion, @P) or an int n >= 1 (numeric pass, @n: the blend starts n mm before
    the target; T10, 2026-12-08: the arm passes about 0.354 × n mm from a 90° corner)."""
    if isinstance(blend, bool) or blend is None:
        return None
    n = int(blend)
    if not 1 <= n <= MAX_PASS_N:
        raise ValueError(f"numeric pass @{n} is outside 1–{MAX_PASS_N}")
    return n


def pass_code(blend):
    """RobSlave T0 path value: 0 (@0), −1 (@P) or n (@n)."""
    n = pass_n(blend)
    return n if n is not None else DensoRobotClient.RBS_PATH[bool(blend)]


def pass_text(blend):
    """Robot_Move pass option: "@0", "@P" or "@n"."""
    n = pass_n(blend)
    return f"@{n}" if n is not None else ("@P" if blend else "@0")

class DensoRobotClient:
    def __init__(self):
        self._client = None
        self._cleanup = []
        self._pose = self._joints = None
        self._connected = False
        self._robot = self._controller = self._task = self._task_status = None
        self._variables = {}  # Variable handles of this connection (released on disconnect).
        self._slow = None     # (RobSlave @STATUS, @MODE, @AUTO_ENABLE, @PROTECTIVE_STOP) and when read.
        self._slow_at = 0.0
        # Called between steps of long loops (free-curve definition, queued sends) so the
        # owner can keep feedback flowing; set by the worker. Must not raise unless the run
        # should stop.
        self.between_steps = None
        self._motion_active = False
        # A move written to T0 and not yet taken by RobSlave (_send_arc): feedback polls in that
        # wait must not end the motion on a MotionComp of the move before it (review 2026-12-14).
        self._sending = False
        self._motion_uncertain = False
        self._stop_requested = False
        self._continuous = False  # A move was sent while another was running.
        self._run_speed = None    # External speed verified for the current run.
        self._skips = 0
        self._last_skip = 0.0
        self._splines = {}  # Defined free curves: points key -> curve number.
        self._partial = {}  # Free curves being defined in parts: key -> [curve, points done, seconds].
        self._spline_turn = 0
        # External acceleration/deceleration in % for moves; None = automatic
        # (speed² / 100, what the controller sets when only the speed is sent).
        self.acceleration = None
        # Unknown at start (another client may have set it): Auto resets it once.
        self._explicit_accel = True
        # DENSO high path accuracy (RobSlave SetHighPathAccuracy): True / False = wanted
        # mode, None = leave the controller as it is. The controller keeps the mode after a
        # disconnect but it can't be read back, so it is sent once per connection.
        self.high_path_accuracy = None
        self._path_accuracy_sent = None

    def connect(self, ip, port):
        if self._client is not None:
            raise RuntimeError("Disconnect before connecting again")
        try:
            LOG.info("Connecting via TCP to %s:%s", ip, port)
            c = self._client = RC7Client(ip, port, config.TIMEOUT_SECONDS)
            c.service_start()
            self._cleanup.append((c.service_stop, ()))
            controller = c.controller_connect("", "", "", "")
            self._controller = controller
            self._cleanup.append((c.controller_disconnect, (controller,)))
            robot = c.controller_getrobot(controller, config.ROBOT_NAME, "")
            self._robot = robot
            self._cleanup.append((c.robot_release, (robot,)))
            LOG.info("%s acquired", config.ROBOT_NAME)
            # RC7 b-CAP Guide pp.45-46; NetwoRC Provider Guide p.78.
            self._pose = c.robot_getvariable(robot, "@CURRENT_POSITION", "")
            self._cleanup.append((c.variable_release, (self._pose,)))
            self._joints = c.robot_getvariable(robot, "@CURRENT_ANGLE", "")
            self._cleanup.append((c.variable_release, (self._joints,)))
            self._connected = True
            LOG.info("RC7M connected; pose and joint variables acquired")
            self.internal_speed()  # Logged: a value under 100% slows every move (see there).
        except TimeoutError as exc:
            LOG.exception("Connection timed out waiting for b-CAP Service_Start")
            try:
                self.disconnect()
            except Exception:
                LOG.exception("Cleanup after connection timeout")
            raise ConnectionError(
                "RC7 accepted the TCP connection but did not answer b-CAP Service_Start. "
                "Disconnect and exit RobMaster (and other RC7 clients), wait 10 seconds, then retry."
            ) from exc
        except Exception:
            LOG.exception("Connection failed")
            try:
                self.disconnect()
            except Exception:
                LOG.exception("Cleanup after connection failure")
            raise

    def disconnect(self):
        # Disconnect is not a physical E-stop. Request MotionSkip for our own
        # in-flight move before releasing the session; never start any task.
        stop_error = None
        # After a b-CAP timeout the stream may be out of step and every request waits the
        # full timeout again: releasing handles one by one can take minutes. Just close.
        timed_out = self._client is not None and getattr(self._client, "timed_out", False) is True
        if self._motion_active and self._client is not None:
            if timed_out:
                stop_error = TimeoutError("b-CAP timed out; MotionSkip could not be sent")
                LOG.error("b-CAP timed out; stop request before disconnect not sent; use physical stop")
            else:
                try:
                    self.halt()
                except Exception as exc:
                    stop_error = exc
                    LOG.exception("Unable to confirm stop request before disconnect; use physical stop")
        self._connected = False
        errors = [stop_error] if stop_error is not None else []
        try:
            if timed_out:
                LOG.warning("b-CAP timed out: closing the socket without releasing %d handle(s) one by one",
                            len(self._cleanup))
            for operation, args in ([] if timed_out else reversed(self._cleanup)):
                try:
                    operation(*args)
                except Exception as exc:
                    errors.append(exc)
                    LOG.exception("Release failed: %s", getattr(operation, "__name__", "cleanup operation"))
        finally:
            self._cleanup.clear()
            if self._client is not None:
                self._client.close()
            self._client = self._pose = self._joints = None
            self._robot = self._controller = self._task = self._task_status = None
            self._variables.clear()
            self._slow = None
            self._motion_active = self._motion_uncertain = self._continuous = False
            self._stop_requested = False
            self._skips = 0
            self._run_speed = None
            self._splines.clear()
            self._partial.clear()
            self._explicit_accel = True  # Unknown after reconnect: Auto resets it once.
            self._path_accuracy_sent = None  # Sent again on the next connection.
            LOG.info("Disconnected; socket closed")
        if errors:
            stop_note = " Stop NOT confirmed: use physical stop controls." if stop_error else ""
            raise RuntimeError(f"Socket closed; {len(errors)} cleanup operation(s) failed.{stop_note}") from errors[0]

    def is_connected(self):
        return self._connected

    def _require_connection(self):
        if not self.is_connected():
            raise ConnectionError("Robot is disconnected")

    def get_pose(self):
        self._require_connection()
        return numeric_values(self._client.variable_getvalue(self._pose), 6, "@CURRENT_POSITION")

    def get_joint_positions(self):
        self._require_connection()
        return numeric_values(self._client.variable_getvalue(self._joints), 6, "@CURRENT_ANGLE")

    def _cached_handle(self, key, getter, owner, name):
        """Variable handle, fetched once per connection and released on disconnect."""
        if key not in self._variables:
            handle = getter(owner, name, "")
            self._variables[key] = handle
            self._cleanup.append((self._client.variable_release, (handle,)))
        return self._variables[key]

    def _robot_value(self, name):
        return self._client.variable_getvalue(
            self._cached_handle(name, self._client.robot_getvariable, self._robot, name))

    def _controller_handle(self, name):
        return self._cached_handle(f"controller:{name}", self._client.controller_getvariable,
                                   self._controller, name)

    def _controller_value(self, name):
        """Read a controller system variable used as a motion prerequisite."""
        return self._client.variable_getvalue(self._controller_handle(name))

    def _task_state(self):
        if self._task is None:
            self._task = self._client.controller_gettask(self._controller, "RobSlave", "")
            self._cleanup.append((self._client.task_release, (self._task,)))
        if self._task_status is None:
            self._task_status = self._client.task_getvariable(self._task, "@STATUS", "")
            self._cleanup.append((self._client.variable_release, (self._task_status,)))
        return self._client.variable_getvalue(self._task_status)

    def _wait_for_task(self, wanted, timeout_s):
        """Poll RobSlave's @STATUS every 50 ms until it is in `wanted`; returns (reached, last state)."""
        deadline = time.monotonic() + timeout_s
        while True:
            state = self._task_state()
            if state in wanted:
                return True, state
            if time.monotonic() >= deadline:
                return False, state
            time.sleep(0.05)

    def start_robs_slave(self):
        """Start the installed RobSlave task only; never enable motors or move."""
        self._require_connection()
        if self._motion_active or self._motion_uncertain:
            raise MotionRejected("Cannot start RobSlave while motion is active or uncertain")
        state = self._task_state()
        if state in (3, 4):
            return f"RobSlave is already running (@STATUS={state})"
        if state == 6:
            raise MotionRejected("RobSlave is suspended (@STATUS=6). Resume it from the controller; the app will not resume all tasks.")
        if state not in (1, 2):
            raise MotionRejected(f"RobSlave cannot be started from @STATUS={state}")
        # RC7 b-CAP Guide pp.74–75: mode 2 starts cyclic execution. RobSlave
        # contains its own command loop. This must never be mode 5, which
        # resumes every suspended controller task.
        LOG.info("Starting installed RobSlave task in cyclic mode")
        try:
            self._client.task_start(self._task, 2, "")
        except Exception as exc:
            hr = getattr(exc, "hresult", None)
            if hr is not None and (hr & 0xffffffff) == 0x80070005:
                raise MotionRejected(
                    "RC7 denied Task_Start (0x80070005). Check the pendant error: 2287 means set Ext.Run to "
                    "Ethernet; 2288 means set Client IP to this PC's active Ethernet address. Then retry in External Auto."
                ) from exc
            raise
        reached, state = self._wait_for_task((3, 4), config.ROBSLAVE_START_TIMEOUT_SECONDS)
        if not reached:
            raise MotionRejected(
                f"RobSlave remained READY for {config.ROBSLAVE_START_TIMEOUT_SECONDS:g} seconds after Task_Start "
                f"(@STATUS={state}). Check the controller error log and the installed RobSlave PAC package; do not retry blindly."
            )
        return f"RobSlave started (@STATUS={state}); motors remain unchanged"

    def stop_robs_slave(self):
        """Reset only RobSlave after confirming motors OFF and no active motion."""
        self._require_connection()
        if self._motion_active or self._motion_uncertain:
            raise MotionRejected("Stop motion before stopping RobSlave")
        if self._robot_value("@SERVO_ON") != 0:
            raise MotionRejected("Turn motors OFF before stopping RobSlave")
        state = self._task_state()
        if state in (1, 2):
            return "RobSlave already stopped"
        # DENSO RC7 b-CAP Guide section 6.4.5: mode 4 resets this task.
        # Mode 5 affects all tasks and must never be used here.
        self._client.task_stop(self._task, 4, "")
        if not self._wait_for_task((1, 2), config.ROBSLAVE_STOP_TIMEOUT_SECONDS)[0]:
            raise MotionUncertain("RobSlave stop not confirmed; check controller state")
        return "RobSlave stopped; motors remain OFF"

    def set_motors(self, enabled):
        """Request Motor ON/OFF and verify @SERVO_ON; never bypass RC7 safety."""
        self._require_connection()
        if self._motion_active and enabled:
            raise MotionRejected("Cannot enable motors while a motion is active")
        task_state = self._task_state()
        if task_state not in (3, 4):
            if task_state == 2:
                raise MotionRejected(
                    "RobSlave returned to READY after starting (@STATUS=2). It has stopped, so motors cannot be "
                    "enabled. Check the controller error log and deploy the matching RobSlave package with RobMaster Setup after a backup."
                )
            raise MotionRejected(f"RobSlave is not running (@STATUS={task_state}); start it first")
        desired = 1 if enabled else 0
        current = self._robot_value("@SERVO_ON")
        if current == desired:
            return f"Motors already {'ON' if enabled else 'OFF'}"
        LOG.warning("Sending RC7 Motor %s request", "ON" if enabled else "OFF")
        original_timeout = self._client.gettimeout()
        try:
            # RC7 Guide p.54 documents VT_I2; Motor can take about 3 seconds.
            self._client.settimeout(max(original_timeout, 10.0))
            self._client.robot_execute(self._robot, "Motor", c_short(desired))
            actual = self._robot_value("@SERVO_ON")
        except Exception as exc:
            raise MotionUncertain(
                f"Motor {'ON' if enabled else 'OFF'} response failed; controller state is unknown. Check the controller before reconnecting."
            ) from exc
        finally:
            self._client.settimeout(original_timeout)
        if actual != desired:
            raise MotionRejected(
                f"Motor {'ON' if enabled else 'OFF'} was rejected or not confirmed (@SERVO_ON={actual!r})"
            )
        return f"Motors {'ON' if enabled else 'OFF'} confirmed by controller"

    # The feedback poll reads the slow-changing prerequisites (RobSlave, mode, safety inputs)
    # at most this often; motors and motion completion are read on every poll.
    SLOW_READ_S = 0.25

    def poll_motion_status(self):
        """motion_status for the feedback poll: the slow prerequisites may be up to SLOW_READ_S old."""
        return self.motion_status(self.SLOW_READ_S)

    def _slow_prerequisites(self, max_age):
        now = time.monotonic()
        if self._slow is None or now - self._slow_at >= max_age:
            self._slow = (self._task_state(), self._controller_value("@MODE"),
                          self._controller_value("@AUTO_ENABLE"), self._controller_value("@PROTECTIVE_STOP"))
            self._slow_at = now
        return self._slow

    def motion_status(self, max_age=0.0):
        """Readiness and motion state. Commands use the default (every value read now); the
        feedback poll passes `max_age` for the slow prerequisites (see poll_motion_status)."""
        self._require_connection()
        try:
            servo = self._robot_value("@SERVO_ON")
            task, mode, auto_enable, protective_stop = self._slow_prerequisites(max_age)
        except Exception as exc:
            # Server-reported unavailable task/variable must not break read-only
            # use. Transport failures still propagate and close the session.
            hr = getattr(exc, "hresult", None)
            if hr is None or (hr & 0xffffffff) == 0x80000900:
                raise
            if self._motion_active:
                raise MotionUncertain(f"Motion prerequisites lost (HRESULT 0x{hr & 0xffffffff:08X}); use physical stop") from exc
            return MotionStatus(False, f"Cannot read motion prerequisites: HRESULT 0x{hr & 0xffffffff:08X}. Check RobSlave installation.")
        def status(ready, reason, moving=False):
            return MotionStatus(ready, reason, moving, servo == 1,
                                task in (3, 4), auto_enable == 1 and protective_stop == 1,
                                servo == 0 and task in (3, 4) and mode == 4
                                and auto_enable == 1 and protective_stop == 1
                                and not self._motion_active and not self._motion_uncertain)
        missing = []
        if servo != 1:
            missing.append("Motors OFF (use Motor ON or controller controls)")
        if task not in (3, 4):  # RC7 Guide p.73: RUN / WAIT, not READY/DORMANT.
            missing.append(f"RobSlave not running (@STATUS={task}); use Start RobSlave or controller tools")
        if mode != 4:
            missing.append(f"Controller is not in External Auto (@MODE={mode!r})")
        if auto_enable != 1:
            missing.append(f"Auto Enable safety input is not ON (@AUTO_ENABLE={auto_enable!r})")
        # Installed RC7 input polarity verified by the user on the pendant:
        # 1 = ON/closed (permission present), 0 = OFF/open (stop requested).
        # Require the known permissive value; unexpected values also block.
        if protective_stop != 1:
            missing.append(
                f"Protective Stop input is not ON (@PROTECTIVE_STOP={protective_stop!r}); "
                "motion requires ON/closed feedback (1)"
            )
        if missing:
            if self._motion_active:
                raise MotionUncertain("Motion prerequisites lost: " + "; ".join(missing))
            return status(False, "; ".join(missing))
        if self._motion_active:
            if self._motion_uncertain:
                return status(False, "Command outcome uncertain: stop and reconnect; use physical controls if needed", True)
            # MotionComp race (Project_status.md, Code review, unverified on the robot): the controller might
            # briefly report 1 between a move that ended and a queued one that has not started.
            # That would clear _motion_active early, and the next send would then go without the
            # busy handling. No logged failure has been traced to it (the 346-move frog plot of
            # 2026-12-10 completed), and a busy reply to a send made this way is reported as
            # uncertain, never resent. Probe: poll MotionComp at 1 ms across a queued @0 move
            # (Project_status.md, Robot tests).
            complete = self._client.robot_execute(self._robot, "MotionComp")
            if complete not in (0, 1):
                raise MotionUncertain(f"Unexpected MotionComp response: {complete!r}")
            if complete == 1 and self._sending:
                # The move before ended; the one in T0 is about to start. Still moving.
                return status(False, "Stopping…" if self._stop_requested else "Moving…", True)
            if complete == 1:
                self._motion_active = self._continuous = False
                LOG.info("Controller reports motion complete%s", " after MotionSkip" if self._stop_requested else "")
                return status(True, "Controller reports motion complete")
            if self._stop_requested and self._continuous:
                self._repeat_skip()
            # Motion duration depends on distance and controller-wide speed. A
            # fixed client-side deadline falsely faults valid long, low-speed
            # moves. MotionComp remains the controller-authoritative completion
            # signal; transport failures and prerequisite loss still fault.
            return status(False, "Stopping…" if self._stop_requested else "Moving…", True)
        return status(True, "Motors ON; RobSlave running. Ready for a joint move.")

    PATH_COMP = {"joint": 1, "linear": 2}
    PATHS = ("joint", "linear", "arc", "spline")
    # Arc moves (Move C) bypass Robot_Move, whose RC7 b-CAP translation refuses comp 3.
    # RobSlave 1.300 (robslave.pac in the controller backup, 2026-12-03) polls T0 for a
    # command: X = command, Y = pose type, Z/Oz = path, Ox/Ax = pose variable indexes,
    # Ay = completion (non-zero: do not wait, like NEXT), Az = speed (0: keep). It clears
    # T0's X after taking the command and sets I0 (2 done, -1 error). The b-CAP server
    # writes its own moves the same way, so a command is only written while T0 is free.
    # Verified on the robot 2026-12-03 (P poses; Plotter uses J poses, same layout).
    RBS_MOVE_L, RBS_MOVE_C, RBS_MOVE_S = 1001, 1002, 1003
    # Free curves (Move S, measured 2026-12-03): ClrSplinePoint 10007 [curve], SetSplinePoint
    # 10008 [curve, pose type, variable] appends one point (copied when it runs), Move S 1003
    # [-, path, curve, ..., completion, speed]. At most 200 points per curve (point 201 raises
    # controller error 26714, which stops RobSlave). Points can be defined while another curve
    # runs. Curves 1-20 exist, 200 points each (4000 in all accepted, 9.4 ms per point with
    # RobSlave idle; robot_curve_check 2026-12-11). They rotate, so a curve is never redefined
    # while it may still be moving.
    RBS_CLR_SPLINE, RBS_SET_SPLINE = 10007, 10008
    RBS_SPLINE_POINT = 4  # J4: RobSlave's reserved parameter variable, unused by arcs.
    SPLINE_CURVES = tuple(range(1, 21))
    MAX_SPLINE_POINTS = 200
    # Feedback reads between free-curve points at most this often. A read after every point
    # (finding 23) at 50 Hz feedback slowed definition from about 10 to 23 ms per point
    # (app.log, 2026-12-10/11), and the arm waited 5-7 s per logo plot for its next curve.
    # Stop is still checked after every point.
    SPLINE_FEEDBACK_S = 0.25
    RBS_POSE_J = 2
    RBS_VIA, RBS_END = 2, 3  # J2 / J3: RobSlave's reserved parameter variables.
    RBS_PATH = {True: -1, False: 0}  # Blend: @P (pass motion); otherwise @0. Numeric @n: pass_code.
    SKIP_REPEAT_S = 0.1  # Each poll (20 Hz during runs) may repeat it.
    MAX_SKIPS = 15
    # Observed on the RC7 (2026-12-02, not in the guide): while one move waits behind
    # the running one, RobSlave refuses further Robot_Move and Robot_Execute
    # (MotionSkip included) with this HRESULT until the waiting move starts.
    BUSY_HRESULT = 0x80010004
    BUSY_RETRY_S = 0.01
    QUEUE_WAIT_S = 3.0  # Longest wait for room for a continuous move once the arm has stopped.
    MOVING_CHECK_S = 0.1  # While waiting, how often to ask whether the running move is still going.
    SKIP_WAIT_S = 2.0   # Longest wait for the controller to take a MotionSkip.

    @classmethod
    def _is_busy(cls, exc):
        hr = getattr(exc, "hresult", None)
        return hr is not None and (hr & 0xffffffff) == cls.BUSY_HRESULT

    def _motion_skip(self, wait_s):
        """MotionSkip, retried while the controller is busy with a waiting move."""
        deadline = time.monotonic() + wait_s
        while True:
            try:
                self._client.robot_execute(self._robot, "MotionSkip")
                return
            except Exception as exc:
                if not self._is_busy(exc) or time.monotonic() >= deadline:
                    raise
            time.sleep(self.BUSY_RETRY_S)

    def _repeat_skip(self):
        # MotionSkip aborts the current motion only; a queued continuous move could
        # start next. Keep requesting MotionSkip until MotionComp reports complete.
        now = time.monotonic()
        if now - self._last_skip < self.SKIP_REPEAT_S:
            return
        if self._skips >= self.MAX_SKIPS:
            raise MotionUncertain("Robot still moving after repeated MotionSkip; use physical stop")
        LOG.warning("Robot still moving after MotionSkip; repeating MotionSkip (queued continuous move)")
        # A command waiting in T0 makes RobSlave refuse MotionSkip (busy) until it takes it.
        # Withdraw it first. Robot, 2026-12-15 (10.1 #20): a Stop during a free curve, read
        # from inside a send loop, was refused busy for SKIP_WAIT_S, the read failed and
        # the app disconnected with the motors on.
        try:
            self._withdraw_arc()
        except Exception:
            LOG.exception("Could not check for a command waiting in RobSlave")
        self._skips += 1  # Busy attempts count too: MAX_SKIPS still bounds the stop.
        self._last_skip = time.monotonic()
        try:
            self._motion_skip(self.SKIP_REPEAT_S)
        except Exception as exc:
            if not self._is_busy(exc):
                raise
            LOG.info("MotionSkip refused busy; the next read tries again")

    @staticmethod
    def _pose_text(targets, blend):
        # "@P" is DENSO pass motion: the robot blends into the next move instead of
        # stopping. "@0" ends the move at the target. "@n" blends from n mm before it.
        return pass_text(blend) + " J(" + ",".join(format(v, ".8f") for v in targets) + ")"

    def _still_moving(self, state):
        """While a queued command waits: True if the running move is still going (MotionComp 0),
        checked every MOVING_CHECK_S. A long travel move at low speed can take many seconds;
        the wait limit only counts once the arm has finished."""
        now = time.monotonic()
        if now - state.get("checked", 0.0) < self.MOVING_CHECK_S:
            return state.get("moving", False)
        state["checked"] = now
        # A controller error (for example 0x685B on the pendant, 2026-12-10) halts RobSlave:
        # it never takes the waiting command, and MotionComp kept answering "moving", so the
        # run hung without a message. A stopped RobSlave ends the wait at once.
        try:
            task = self._task_state()
        except Exception:
            task = None  # Unknown: MotionComp and the wait limit decide.
        if task is not None and task not in (3, 4):
            self._motion_uncertain = True
            raise MotionUncertain(f"RobSlave stopped (@STATUS={task}), probably on a controller error; "
                                  "check the pendant")
        try:
            state["moving"] = self._client.robot_execute(self._robot, "MotionComp") == 0
        except Exception:
            state["moving"] = False  # Unknown: the wait limit applies.
        return state["moving"]

    def _send_move(self, comp, path, pose, speed, cancelled=None):
        """Send one Robot_Move. With `cancelled` (continuous motion while a move runs),
        a busy reply means the move was refused, not taken: it is resent every 10 ms
        until the waiting move starts, Stop cancels or QUEUE_WAIT_S passes. If a busy
        move had in fact been taken, a resend only repeats the same target."""
        self._motion_active = True  # Set before sending: timeout is ambiguous.
        LOG.info("Sending RC7 %s move (comp=%d): %s; external speed <= %.3f%%", path, comp, pose, speed)
        deadline = time.monotonic() + self.QUEUE_WAIT_S
        moving = {}
        while True:
            try:
                # RC7 Guide pp.48-49: PTP=1, BSTR joint pose, NEXT returns without
                # waiting for the move to finish. Normal moves never retry on BUSY.
                # Linear uses comp=2 with the same joint pose, so the end pose is the
                # exact joint target and the controller computes the straight line for
                # its active tool. comp=2 is unverified against the RC7 guide.
                self._client.robot_move(self._robot, comp, pose, "NEXT")
                return
            except Exception as exc:
                if cancelled is None or not self._is_busy(exc):
                    self._motion_uncertain = True
                    raise MotionUncertain("Move response failed; outcome unknown. Do not retry; "
                                          "use Stop/physical controls.") from exc
                if cancelled():
                    raise MotionRejected("Move cancelled while the controller was busy; no move sent") from exc
                if self._still_moving(moving):
                    deadline = time.monotonic() + self.QUEUE_WAIT_S  # A long move is still running.
                elif time.monotonic() >= deadline:
                    raise MotionRejected(f"Controller stayed busy for {self.QUEUE_WAIT_S:g} s after the arm "
                                         "stopped; continuous move not sent") from exc
            self._yield_to_feedback()
            time.sleep(self.BUSY_RETRY_S)

    def _rbs_variable(self, name):
        return self._controller_handle(name)

    def _yield_to_feedback(self):
        if self.between_steps is not None:
            self.between_steps()

    def _rbs_result(self):
        """RobSlave's result I0 for the command it took (2 done, -1 refused). It clears T0
        just before it sets I0, so a 1 is read again for up to 40 ms."""
        state = self._client.variable_getvalue(self._rbs_variable("I0"))
        for _ in range(20):
            if state != 1:
                break
            time.sleep(0.002)
            state = self._client.variable_getvalue(self._rbs_variable("I0"))
        return state

    def _rbs_command_pending(self):
        return self._client.variable_getvalue(self._rbs_variable("T0"))[0] > 0

    def _rbs_put(self, name, values):
        self._client.variable_putvalue(self._rbs_variable(name), [c_float(float(v)) for v in values])

    def _withdraw_arc(self):
        """Clear an arc command RobSlave has not taken yet. If RobSlave takes it at the same
        moment, it runs as a normal move and the following MotionSkip stops it."""
        command = self._client.variable_getvalue(self._rbs_variable("T0"))
        if command[0] in (self.RBS_MOVE_L, self.RBS_MOVE_C, self.RBS_MOVE_S,
                          self.RBS_CLR_SPLINE, self.RBS_SET_SPLINE, *self.RBS_HIGH_PATH_ACCURACY.values()):
            self._rbs_put("T0", [0] * 9 + [-1])
            LOG.info("Withdrew a command RobSlave had not taken yet")

    @staticmethod
    def _spline_key(points):
        return tuple(round(float(v), 4) for point in points for v in point[:6])

    def _wait_rbs_free(self, check, timed_out):
        """Wait while RobSlave's T0 still holds a command. `check()` runs on every round and
        raises to end the wait (Stop, cancel). The QUEUE_WAIT_S limit counts only once the
        arm has stopped: a long running move is busy, not stuck. Then `timed_out()` gives
        the exception raised."""
        deadline = time.monotonic() + self.QUEUE_WAIT_S
        moving = {}
        while self._rbs_command_pending():
            check()
            if self._still_moving(moving):
                deadline = time.monotonic() + self.QUEUE_WAIT_S
            elif time.monotonic() >= deadline:
                raise timed_out()
            self._yield_to_feedback()  # Reads only (2026-12-14, 10.1 #2): the wait can last a whole move.
            time.sleep(self.BUSY_RETRY_S)

    def _rbs_run(self, command, cancelled, free=False):
        """One RobSlave command that does not move the arm: wait while RobSlave is busy,
        write it, wait until it is taken and done. A command not taken in QUEUE_WAIT_S
        means RobSlave stopped (for example on a controller error). `free`: T0 is known to be
        empty (this call's last command was just done), so it is not read again first."""
        def check():
            if cancelled() or self._stop_requested:
                raise MotionRejected("Stopped while defining a free curve")
        if not free:
            self._wait_rbs_free(check, lambda: MotionUncertain(
                "RobSlave stayed busy; free curve not defined. Check the controller"))
        self._rbs_put("T0", command)
        deadline = time.monotonic() + self.QUEUE_WAIT_S
        while self._rbs_command_pending():
            if time.monotonic() >= deadline:
                self._withdraw_arc()
                raise MotionUncertain("RobSlave stopped taking commands (controller error?); check the pendant")
            time.sleep(0.001)
        if self._rbs_result() == -1:
            raise MotionRejected(f"RobSlave refused free curve command {int(command[0])}")

    def clear_stop(self):
        """A new request from the user (a move, a plot): a Stop pressed before it no longer
        applies. Called on the GUI thread when the request is made, never later on the worker
        thread, so a Stop pressed while the request is on its way is kept (review 2026-12-14)."""
        self._stop_requested = False

    def begin_run(self):
        """A plot starts (worker thread, before its free curves): curve numbers rotate from 1
        again, so curve k of the run gets number k (mod 20) and curve k + 20 reuses curve k's.
        The run engine relies on that to know when a number is free; a curve left half
        defined by an earlier run is dropped. The internal speed is read and logged."""
        self._spline_turn = 0
        self._partial.clear()
        self.internal_speed()

    def internal_speed(self):
        """The robot's internal speed (%, @SPEED; None if it can't be read), logged, with a
        warning under 100%. A move with a speed share sets RobSlave's SPEED and restores it
        after; an error in between most likely left it at 24.6% (2026-12-17: 60D0, then V0's
        jogs and V1 ran at a quarter of their speed until the controller was switched off).
        Unverified: whether @SPEED read over b-CAP is RobSlave's own SPEED."""
        try:
            speed = float(self._robot_value("@SPEED"))
        except Exception as exc:  # Refused or unreadable: only a check.
            LOG.info("Internal speed (@SPEED) not read: %s", exc)
            return None
        if speed < 99.5:
            LOG.warning("Internal speed (@SPEED) is %g%%: moves run at that share of the set speed. "
                        "Switch the controller off and on to reset it.", speed)
        else:
            LOG.info("Internal speed (@SPEED) %g%%", speed)
        return speed

    def prepare_spline(self, points, cancelled=lambda: False, budget_s=None, in_turn=False):
        """Define a free curve through joint `points` (the first is where it starts) and
        return its curve number. Already defined: returned at once. Safe while another
        curve runs (the Plotter defines the next curves during the current one).

        With `budget_s`, stop after about that long and return None if points are left;
        the next call with the same points carries on (the worker sends queued moves in
        between, so a long definition no longer holds them up). A call without a budget
        finishes it.

        `in_turn` (curves defined ahead by the Plotter, in order): the curve gets the next
        number in the rotation even when the same points are already defined under another
        number, unless they are on exactly that number. Two identical curves in a plot would
        otherwise share a number, and a curve 20 later could redefine it while the first one's
        Move S still waits or runs (review 2026-12-14)."""
        points = [[float(v) for v in point[:6]] for point in points]
        key = self._spline_key(points)
        if key in self._splines and key not in self._partial:
            if not in_turn:
                return self._splines[key]
            curve = self.SPLINE_CURVES[self._spline_turn % len(self.SPLINE_CURVES)]
            if self._splines[key] == curve:
                self._spline_turn += 1  # Already on its number (the same plot again).
                return curve
        self._require_connection()
        if self._motion_uncertain or self._stop_requested:
            self._partial.pop(key, None)
            raise MotionRejected("Stop requested or a move outcome is uncertain; free curve not defined")
        if not 2 <= len(points) <= self.MAX_SPLINE_POINTS:
            raise MotionRejected(f"A free curve needs 2–{self.MAX_SPLINE_POINTS} points, not {len(points)}")
        started = time.monotonic()
        part = self._partial.get(key)
        if part is None:
            curve = self.SPLINE_CURVES[self._spline_turn % len(self.SPLINE_CURVES)]
            self._spline_turn += 1
            self._splines = {k: c for k, c in self._splines.items() if c != curve}
            self._partial = {k: p for k, p in self._partial.items() if p[0] != curve}
            part = self._partial[key] = [curve, 0, 0.0]
        curve = part[0]
        yielded, cleared = -float("inf"), part[1] == 0
        try:
            if cleared:
                self._rbs_run([self.RBS_CLR_SPLINE, curve] + [0] * 7 + [-1], cancelled)
            for count, point in enumerate(points[part[1]:]):
                if budget_s is not None and count and time.monotonic() - started >= budget_s:
                    part[2] += time.monotonic() - started
                    return None  # Carried on by the next call.
                if cancelled() or self._stop_requested:  # Stop ends a long definition between points.
                    raise MotionRejected("Stopped while defining a free curve")
                self._rbs_put(f"J{self.RBS_SPLINE_POINT}", point)
                self._rbs_run([self.RBS_SET_SPLINE, curve, self.RBS_POSE_J, self.RBS_SPLINE_POINT]
                              + [0] * 5 + [-1], cancelled, free=cleared or count > 0)
                part[1] += 1
                if time.monotonic() - yielded >= self.SPLINE_FEEDBACK_S:
                    yielded = time.monotonic()
                    self._yield_to_feedback()  # T0 is free again: a feedback poll is safe here.
        except MotionUncertain:
            self._partial.pop(key, None)
            self._motion_uncertain = True
            raise
        except MotionRejected:
            self._partial.pop(key, None)
            raise
        except Exception as exc:
            self._partial.pop(key, None)
            self._motion_uncertain = True
            raise MotionUncertain("Defining a free curve failed; check the controller") from exc
        del self._partial[key]
        self._splines[key] = curve
        LOG.info("Free curve %d defined: %d points in %.2f s", curve, len(points), part[2] + time.monotonic() - started)
        return curve

    def _check_spline(self, points, start, speed, targets):
        """Joint points of a free curve: the first at `start` (within 0.5°), the last at
        `targets`, every point within the joint limits and apart from the one before."""
        if not isinstance(points, (list, tuple)) or not 2 <= len(points) <= self.MAX_SPLINE_POINTS:
            raise MotionRejected(f"A free curve needs 2–{self.MAX_SPLINE_POINTS} points; no move sent")
        first = [float(v) for v in points[0][:6]]
        if max(abs(a - b) for a, b in zip(first, start[:6])) > 0.5:
            raise MotionRejected("A free curve must start where the arm is; no move sent")
        previous = first
        for number, point in enumerate(points[1:], 2):
            try:
                previous = validate_move(point, previous, speed)
            except MotionRejected as exc:
                raise MotionRejected(f"Free curve point {number} of {len(points)}: {exc} "
                                     "(points too close together); no move sent") from None
        if max(abs(a - float(b)) for a, b in zip(previous, targets[:6])) > 0.01:
            raise MotionRejected("A free curve must end at the move's target; no move sent")
        return points

    @staticmethod
    def _check_share(share):
        """Internal speed (%) for one move, within the external speed; None = unchanged."""
        if share is None:
            return 0  # RobSlave: 0 keeps the current internal speed.
        if not isinstance(share, (int, float)) or not 1.0 <= share <= 100.0:
            raise MotionRejected(f"Invalid move speed share {share!r}; no move sent")
        return float(share)

    def _send_arc(self, via, targets, blend, cancelled=None, share=None, curve=None):
        """Move C to joint `targets` through joint `via` (or, with `via` None, Move L to
        `targets`), written into RobSlave's variables.

        With `curve`, a Move S along that defined free curve (ending at `targets`).

        `share` sets RobSlave's internal SPEED for this move only (RobSlave restores the
        previous one after it): the move runs at external speed x share / 100.

        Like a queued Robot_Move, it waits while RobSlave is busy (T0 still holds a
        command), then until RobSlave has taken this one, so status polls never meet a
        pending command. Without `cancelled` (first move of a run) a busy RobSlave
        rejects the move. Stop or QUEUE_WAIT_S withdraws a command not yet taken."""
        cancelled = cancelled or (lambda: False)
        speed = self._check_share(share)

        def check():
            if not self._motion_active:
                raise MotionRejected("RobSlave is busy with another command; no move sent")
            if cancelled():
                raise MotionRejected("Move cancelled while the controller was busy; no move sent")
        try:
            self._wait_rbs_free(check, lambda: MotionRejected(
                f"Controller stayed busy for {self.QUEUE_WAIT_S:g} s after the arm stopped; "
                "continuous move not sent"))
        except (MotionRejected, MotionUncertain):
            raise
        except Exception as exc:
            raise MotionUncertain("Reading RobSlave's command variable failed; use Stop/physical controls") from exc
        self._motion_active = True  # Set before writing: a failed write is ambiguous.
        path = pass_code(blend)
        end = ",".join(f"{v:.4f}" for v in targets)
        try:
            if curve is not None:
                LOG.info("Sending RC7 free curve move (RobSlave Move S, path %d, curve %d, speed share %g) "
                         "to J(%s)", path, curve, speed, end)
                self._rbs_put("T0", [self.RBS_MOVE_S, 0, path, curve, 0, 0, 0, 1, speed, -1])
            elif via is None:
                LOG.info("Sending RC7 linear move (RobSlave Move L, path %d, speed share %g): J(%s)",
                         path, speed, end)
                self._rbs_put(f"J{self.RBS_END}", targets[:6])
                self._rbs_put("T0", [self.RBS_MOVE_L, self.RBS_POSE_J, path, self.RBS_END, 0, 0,
                                     0, 1, speed, -1])
            else:
                LOG.info("Sending RC7 arc move (RobSlave Move C, path %d, speed share %g): via J(%s) to J(%s)",
                         path, speed, ",".join(f"{v:.4f}" for v in via), end)
                self._rbs_put(f"J{self.RBS_VIA}", via[:6])
                self._rbs_put(f"J{self.RBS_END}", targets[:6])
                self._rbs_put("T0", [self.RBS_MOVE_C, self.RBS_POSE_J, 0, self.RBS_VIA, 0, path,
                                     self.RBS_END, 1, speed, -1])
            # RobSlave takes the command only when its previous pass move has started: it
            # waits behind the running move, which may take longer than QUEUE_WAIT_S (a
            # plot stopped on this, 2026-12-10). The limit counts once the arm has stopped.
            deadline = time.monotonic() + self.QUEUE_WAIT_S
            moving = {}
            withdrawn = None
            self._sending = True
            while self._rbs_command_pending():
                stop = cancelled() or self._stop_requested
                if not stop and self._still_moving(moving):
                    deadline = time.monotonic() + self.QUEUE_WAIT_S
                if stop or time.monotonic() >= deadline:
                    self._withdraw_arc()
                    if not self._rbs_command_pending():
                        raise MotionRejected("Move withdrawn before RobSlave took it; no move sent")
                    # Taken meanwhile (it runs and the run's stop handles it), or T0 holds
                    # a command the app does not know: never wait here without a limit.
                    withdrawn = withdrawn or time.monotonic()
                    if time.monotonic() - withdrawn >= self.SKIP_WAIT_S:
                        self._motion_uncertain = True
                        raise MotionUncertain("RobSlave neither took nor released the move; "
                                              "use Stop/physical controls")
                elif not stop:
                    # Reads only (2026-12-14, 10.1 #2): RobSlave takes the command when the running
                    # move starts its blend, so this wait can last a whole move.
                    self._yield_to_feedback()
                time.sleep(self.BUSY_RETRY_S)
            self._sending = False
            state = self._rbs_result()
        except MotionRejected:
            if not self._continuous:
                self._motion_active = False  # Nothing was taken and nothing else runs.
            raise
        except MotionUncertain:
            raise
        except Exception as exc:
            self._motion_uncertain = True
            raise MotionUncertain("RobSlave move write failed; outcome unknown. Do not retry; "
                                  "use Stop/physical controls.") from exc
        finally:
            self._sending = False
        if state == -1:
            self._motion_uncertain = True
            raise MotionUncertain("RobSlave refused the move (I0 = -1); use Stop/physical controls")

    def queue_move(self, targets, start, speed, path="joint", blend=False, cancelled=lambda: False, via=None,
                   share=None):
        """Send a move while the previous one may still be running (continuous motion).

        `start` is the previous move's target, where this move begins. The external
        speed must equal the speed verified when the run's first move was sent; it
        is never changed during motion. The RC7 holds one move waiting behind the
        running one; while it is full the send is retried (see _send_move). Any
        other controller error is treated as uncertain and the run stops.

        While a move is running, the prerequisites (motors, RobSlave, mode, safety
        inputs) are not re-read here: every poll reads them and a loss during motion
        raises MotionUncertain and stops the robot. That keeps a queued send to one
        controller request, fast enough for ~0.1 s segments.

        path "arc" is a Move C from `start` through joint position `via` (see _send_arc);
        path "spline" a Move S through the joint points in `via` (see prepare_spline).
        `share` (%, linear and arc only) slows this move to external speed x share / 100;
        a linear move with a share goes through RobSlave's Move L.
        """
        via = self._check_path(path, via, start, speed, share, targets)
        self._require_connection()
        if self._motion_uncertain or self._stop_requested:
            raise MotionRejected("Stop requested or a move outcome is uncertain; no move sent")
        targets = validate_move(targets, start, speed, allow_same=path == "spline")
        if self._motion_active and self._run_speed is not None:
            actual_speed = self._run_speed
        else:
            status = self.motion_status()  # Raises MotionUncertain if prerequisites are lost.
            if not status.moving and not status.ready:
                raise MotionRejected(status.reason)
            actual_speed = self._robot_value("@EXTSPEED")
        if not isinstance(actual_speed, (int, float)) or abs(actual_speed - speed) > 1e-3:
            raise MotionRejected(f"External speed changed during the run ({actual_speed!r}); no move sent")
        self._run_speed = actual_speed
        if path == "spline":
            stop = lambda: cancelled() or self._stop_requested  # noqa: E731
            curve = self.prepare_spline(via, cancelled=stop)
            if self._motion_active:
                self._continuous = True
                self._send_arc(None, targets, blend, cancelled=stop, share=share, curve=curve)
            else:
                self._send_arc(None, targets, blend, share=share, curve=curve)
        elif self._motion_active:
            self._continuous = True
            stop = lambda: cancelled() or self._stop_requested  # noqa: E731
            if path == "arc" or share is not None:
                self._send_arc(via, targets, blend, cancelled=stop, share=share)
            else:
                self._send_move(self.PATH_COMP[path], path, self._pose_text(targets, blend), actual_speed,
                                cancelled=stop)
        elif path == "arc" or share is not None:
            self._send_arc(via, targets, blend, share=share)
        else:
            self._send_move(self.PATH_COMP[path], path, self._pose_text(targets, blend), actual_speed)
        return f"{path.capitalize()} move queued"

    def _check_path(self, path, via, start, speed, share=None, targets=None):
        if path not in self.PATHS:
            raise MotionRejected(f"Unknown path type {path!r}")
        if share is not None and path == "joint":
            raise MotionRejected("A move speed share is for linear and arc moves only; no move sent")
        self._check_share(share)
        if path == "spline":
            return self._check_spline(via, start, speed, targets)
        if path != "arc":
            return None
        if via is None:
            raise MotionRejected("Arc move without a via point; no move sent")
        return validate_move(via, start, speed)

    def move_joints(self, targets, speed, path="joint", blend=False, via=None, share=None):
        if path not in self.PATHS:
            raise MotionRejected(f"Unknown path type {path!r}")
        if path in ("arc", "spline") and via is None:
            raise MotionRejected(f"{path.capitalize()} move without its points; no move sent")
        if share is not None and path == "joint":
            raise MotionRejected("A move speed share is for linear and arc moves only; no move sent")
        self._check_share(share)
        self._require_connection()
        if self._motion_active or self._motion_uncertain:
            raise MotionRejected("A move is already active or its outcome is uncertain")
        # Validate fresh actual positions, not the GUI's potentially old sample.
        targets = validate_move(targets, self.get_joint_positions(), speed, allow_same=path == "spline")
        status = self.motion_status()
        if not status.ready:
            raise MotionRejected(status.reason)
        # A Stop from an earlier request was cleared when this one was made (clear_stop, GUI
        # thread); clearing it here could drop a Stop pressed while this request was on its way.
        self._continuous = False
        self._skips = 0
        actual_speed = self._set_run_speed(speed)
        # Recheck after prerequisite reads/speed update.
        current = self.get_joint_positions()
        targets = validate_move(targets, current, speed, allow_same=path == "spline")
        self._run_speed = actual_speed
        if path == "arc":
            self._send_arc(validate_move(via, current, speed), targets, blend, share=share)
        elif path == "spline":
            self._check_spline(via, current, speed, targets)
            curve = self.prepare_spline(via)
            self._send_arc(None, targets, blend, share=share, curve=curve)
        elif share is not None:
            self._send_arc(None, targets, blend, share=share)
        else:
            self._send_move(self.PATH_COMP[path], path, self._pose_text(targets, blend), actual_speed)
        return f"{path.capitalize()} move accepted; waiting for controller MotionComp"

    def _set_run_speed(self, speed):
        """Confirm no motion is running, then set and verify the external speed
        and, when `acceleration` is set, the external acceleration/deceleration."""
        if self._client.robot_execute(self._robot, "MotionComp") != 1:
            raise MotionRejected("Controller already has a motion in progress")
        # RC7 Guide pp.53-54: ExtSpeed takes VT_ARRAY|VT_R4: [speed, accel, decel].
        # Measured on this RC7 (2026-12-02): with the speed alone, the controller
        # sets external acceleration and deceleration to speed² / 100 (10% -> 1%).
        existing = self._robot_value("@EXTSPEED")
        if not isinstance(existing, (int, float)) or not 0.1 <= existing <= 100.0:
            raise MotionRejected(f"Invalid external speed feedback: {existing!r}")
        accel = self.acceleration
        if accel is None:
            # Automatic: the speed alone, which also resets an explicit acceleration.
            # The UI speed is an explicit controller-wide external-speed request.
            # Earlier commissioning code only allowed reductions, which left an
            # old 1% value in force when the user later selected 100%.
            if abs(existing - speed) > 1e-5 or self._explicit_accel:
                self._client.robot_execute(self._robot, "ExtSpeed", [c_float(speed)])
                self._explicit_accel = False
        else:
            if not 1.0 <= accel <= 100.0:
                raise MotionRejected(f"Invalid acceleration setting {accel!r}; no move sent")
            current = (existing, self._robot_value("@EXTACCEL"), self._robot_value("@EXTDECEL"))
            if any(not isinstance(v, (int, float)) or abs(v - want) > 1e-3
                   for v, want in zip(current, (speed, accel, accel))):
                self._client.robot_execute(self._robot, "ExtSpeed",
                                           [c_float(speed), c_float(accel), c_float(accel)])
            self._explicit_accel = True
            actual = (self._robot_value("@EXTACCEL"), self._robot_value("@EXTDECEL"))
            if any(not isinstance(v, (int, float)) or abs(v - accel) > 1e-3 for v in actual):
                raise MotionRejected(f"External acceleration verification failed ({actual!r}); no move sent")
        actual_speed = self._robot_value("@EXTSPEED")
        if not isinstance(actual_speed, (int, float)) or not 0.1 <= actual_speed <= 100.0 \
                or abs(actual_speed - speed) > 1e-3:
            raise MotionRejected("External speed verification failed; no move sent")
        self._apply_path_accuracy()
        return actual_speed

    # RobSlave extension commands (userextension.pac in the WINCAPS backup): 10086
    # SetHighPathAccuracy runs LETENV 6,307,63 (vertical robot), 10087 resets it to 0. Both
    # accepted on this RC7M with no error (probe, 2026-12-08); at 25% a 90° @P corner passed
    # 5.31 mm from the corner instead of 5.79 mm. Effect on curves not measured yet.
    RBS_HIGH_PATH_ACCURACY = {True: 10086, False: 10087}

    def _apply_path_accuracy(self):
        """Switch DENSO high path accuracy to `high_path_accuracy` before a move or run,
        with the arm still (checked by the caller), when it differs from what was sent."""
        wanted = self.high_path_accuracy
        if wanted is None or bool(wanted) == self._path_accuracy_sent:
            return
        state = "on" if wanted else "off"
        try:
            self._rbs_run([self.RBS_HIGH_PATH_ACCURACY[bool(wanted)]] + [0] * 8 + [-1], lambda: False)
        except MotionRejected as exc:
            raise MotionRejected(f"RobSlave refused high path accuracy {state}; no move sent") from exc
        self._path_accuracy_sent = bool(wanted)
        LOG.info("High path accuracy %s (RobSlave SetHighPathAccuracy)", state)

    # --- Test tab: experimental commands (e.g. Move S) with unverified syntax ---

    def test_execute(self, command, argument):
        """Send one Robot_Execute from the Test tab while no motion is active.

        An error reply carrying an HRESULT means the controller refused the
        command; it propagates for the caller to report. A missing reply
        (timeout) propagates too and closes the session.
        """
        self._require_connection()
        if self._motion_active or self._motion_uncertain:
            raise MotionRejected("Wait until motion has finished")
        LOG.warning("TEST Robot_Execute %r, argument %r", command, argument)
        return self._client.robot_execute(self._robot, command, argument)

    # Variable names tried for the controller info. Only the ones the code already
    # uses are known on this RC7; the rest come from DENSO documentation for other
    # controllers and may be refused (the refusal is reported, nothing else happens).
    INFO_CONTROLLER_VARIABLES = (
        "@VERSION", "@TYPE", "@SERIAL_NO", "@MAKER_NAME", "@CURRENT_TIME", "@MODE", "@LOCK",
        "@EMERGENCY_STOP", "@AUTO_ENABLE", "@PROTECTIVE_STOP", "@ERROR_CODE", "@ERROR_DESCRIPTION")
    INFO_ROBOT_VARIABLES = (
        "@TYPE_NAME", "@TYPE", "@SERIAL_NO", "@SERVO_ON", "@EXTSPEED", "@EXTACCEL", "@EXTDECEL",
        "@SPEED", "@ACCEL", "@DECEL",
        "@JSPEED", "@CURRENT_TOOL", "@CURRENT_WORK", "@BUSY_STATUS", "@CURRENT_POSITION", "@CURRENT_ANGLE")
    INFO_MAX_LISTED = 200  # Variables read from the controller's own name lists.

    def read_controller_info(self):
        """Read-only controller survey for the Test tab: names, version and settings.

        Returns (label, value) lines. A call the controller refuses (HRESULT) is
        listed as such; a call without any reply raises, since the session is then
        out of step. Variable handles are released immediately.
        """
        self._require_connection()
        if self._motion_active or self._motion_uncertain:
            raise MotionRejected("Wait until motion has finished")
        c, lines = self._client, []

        def attempt(label, call, *args):
            try:
                value = call(*args)
            except Exception as exc:
                hr = getattr(exc, "hresult", None)
                if hr is None:
                    raise
                lines.append((label, f"not available (HRESULT 0x{hr & 0xffffffff:08X})"))
                return None
            lines.append((label, value))
            return value

        def read(owner_label, getter, handle, name):
            def value():
                variable = getter(handle, name, "")
                try:
                    return c.variable_getvalue(variable)
                finally:
                    c.variable_release(variable)
            attempt(f"{owner_label} {name}", value)

        attempt("Controller name", c.controller_getname, self._controller)
        attempt("Controller attribute", c.controller_getattribute, self._controller)
        attempt("Controller help", c.controller_gethelp, self._controller)
        attempt("Robot name", c.robot_getname, self._robot)
        attempt("Robot help", c.robot_gethelp, self._robot)
        attempt("Robot names", c.controller_getrobotnames, self._controller)
        attempt("Task names", c.controller_gettasknames, self._controller)
        attempt("Extension names", c.controller_getextensionnames, self._controller)
        attempt("Command names", c.controller_getcommandnames, self._controller)
        attempt("File names", c.controller_getfilenames, self._controller)
        self._task_state()  # Acquires the RobSlave task handle.
        attempt("RobSlave file", c.task_getfilename, self._task)
        listed = {}
        for owner, call, handle in (("Controller", c.controller_getvariablenames, self._controller),
                                    ("Robot", c.robot_getvariablenames, self._robot)):
            names = attempt(f"{owner} variable names", call, handle)
            listed[owner] = [n for n in names if isinstance(n, str)] if isinstance(names, (list, tuple)) else []
        for owner, getter, handle, known in (
                ("Controller", c.controller_getvariable, self._controller, self.INFO_CONTROLLER_VARIABLES),
                ("Robot", c.robot_getvariable, self._robot, self.INFO_ROBOT_VARIABLES)):
            names = list(known) + [n for n in listed[owner] if n not in known][:self.INFO_MAX_LISTED]
            for name in names:
                read(owner, getter, handle, name)
        for name in ("@STATUS", "@PRIORITY", "@LINE_NO", "@CYCLE_TIME"):
            read("RobSlave", c.task_getvariable, self._task, name)
        LOG.info("Controller info read: %d entries", len(lines))
        return lines

    def test_prepare(self, speed):
        """Check readiness and set the external speed before a test run's first move."""
        self._require_connection()
        if self._motion_active or self._motion_uncertain:
            raise MotionRejected("A move is already active or its outcome is uncertain")
        status = self.motion_status()
        if not status.ready:
            raise MotionRejected(status.reason)
        self._stop_requested = self._continuous = False
        self._skips = 0
        self._run_speed = self._set_run_speed(speed)
        return self._run_speed

    def test_move(self, comp, pose, option, queued=False, cancelled=lambda: False):
        """Send one Robot_Move from the Test tab, after test_prepare.

        `queued`: a previous test move may still be running; a busy reply is
        retried until the waiting move starts (see _send_move). An HRESULT error
        reply means the controller refused this move: MotionRejected, and the
        run stops. A missing reply leaves the outcome unknown: MotionUncertain.
        """
        self._require_connection()
        if self._run_speed is None or self._stop_requested or self._motion_uncertain:
            raise MotionRejected("Stop requested or test run not prepared; no move sent")
        was_active = self._motion_active
        if not queued and was_active:
            raise MotionRejected("A move is already active")
        if not was_active:
            # The previous move (if any) has finished: readiness is checked again.
            status = self.motion_status()
            if not status.ready:
                raise MotionRejected(status.reason)
        self._motion_active = True  # Set before sending: a timeout is ambiguous.
        if was_active:
            self._continuous = True
        LOG.warning("TEST Robot_Move comp=%r pose=%r option=%r", comp, pose, option)
        deadline = time.monotonic() + self.QUEUE_WAIT_S
        while True:
            try:
                self._client.robot_move(self._robot, comp, pose, option)
                return
            except Exception as exc:
                hr = getattr(exc, "hresult", None)
                if hr is None:
                    self._motion_uncertain = True
                    raise MotionUncertain("Test move response failed; outcome unknown. "
                                          "Use Stop/physical controls.") from exc
                if not (queued and self._is_busy(exc)):
                    self._motion_active = was_active
                    raise MotionRejected(f"Controller refused the move (HRESULT 0x{hr & 0xffffffff:08X})") from exc
                if cancelled() or self._stop_requested or time.monotonic() >= deadline:
                    self._motion_active = was_active
                    raise MotionRejected("Controller stayed busy or Stop was requested; move not sent") from exc
            time.sleep(self.BUSY_RETRY_S)

    def request_stop(self):
        """Ask running loops (free-curve definition, queued sends) to end at their next step.
        Safe from any thread: the GUI calls it at once, while the worker is still inside the
        loop; the MotionSkip itself is sent by halt() when the worker is free again."""
        self._stop_requested = True

    def halt(self):
        self._require_connection()
        # RC7 has no documented function 70 Robot_Halt. Robot_Execute
        # MotionSkip is documented on p.55; it aborts current RobSlave motion.
        LOG.info("Sending RC7 MotionSkip (software stop request)")
        self._stop_requested = True  # Before sending: no more continuous moves.
        try:
            self._withdraw_arc()
        except Exception:
            LOG.exception("Could not check for an arc move waiting in RobSlave")
        # With a continuous move waiting, the RC7 replies busy until it starts; the
        # retry then aborts that move.
        self._motion_skip(self.SKIP_WAIT_S)
        self._skips, self._last_skip = 1, time.monotonic()
        # A successful reply acknowledges a request, not a safety-rated stop.
        return "MotionSkip requested; verify robot stopped. Hardware stop remains authoritative."
