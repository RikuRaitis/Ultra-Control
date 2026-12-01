"""Documented RC7 reads and explicitly requested, limited joint moves."""
import logging
import time
from ctypes import c_float, c_short

from .. import config
from .models import numeric_values
from .rc7_transport import RC7Client
from .motion import MotionRejected, MotionUncertain, MotionStatus, validate_move

LOG = logging.getLogger(__name__)


class DensoRobotClient:
    def __init__(self):
        self._client = None
        self._cleanup = []
        self._pose = self._joints = None
        self._connected = False
        self._robot = self._controller = self._task = self._task_status = None
        self._variables = {}
        self._motion_active = False
        self._motion_started = 0.0
        self._motion_uncertain = False
        self._stop_requested = False

    def connect(self, ip, port):
        if self._client is not None:
            raise RuntimeError("Disconnect before connecting again")
        try:
            LOG.info("Connecting via TCP to %s:%s", ip, port)
            c = self._client = RC7Client(ip, port, config.TIMEOUT_SECONDS)
            c._sock.settimeout(config.TIMEOUT_SECONDS)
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
        if self._motion_active and self._client is not None:
            try:
                self.halt()
            except Exception as exc:
                stop_error = exc
                LOG.exception("Unable to confirm stop request before disconnect; use physical stop")
        self._connected = False
        errors = [stop_error] if stop_error is not None else []
        try:
            for operation, args in reversed(self._cleanup):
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
            self._motion_active = self._motion_uncertain = False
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

    def _robot_value(self, name):
        if name not in self._variables:
            handle = self._client.robot_getvariable(self._robot, name, "")
            self._variables[name] = handle
            self._cleanup.append((self._client.variable_release, (handle,)))
        return self._client.variable_getvalue(self._variables[name])

    def _controller_value(self, name):
        """Read a controller system variable used as a motion prerequisite."""
        key = f"controller:{name}"
        if key not in self._variables:
            handle = self._client.controller_getvariable(self._controller, name, "")
            self._variables[key] = handle
            self._cleanup.append((self._client.variable_release, (handle,)))
        return self._client.variable_getvalue(self._variables[key])

    def _task_state(self):
        if self._task is None:
            self._task = self._client.controller_gettask(self._controller, "RobSlave", "")
            self._cleanup.append((self._client.task_release, (self._task,)))
        if self._task_status is None:
            self._task_status = self._client.task_getvariable(self._task, "@STATUS", "")
            self._cleanup.append((self._client.variable_release, (self._task_status,)))
        return self._client.variable_getvalue(self._task_status)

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
        deadline = time.monotonic() + config.ROBSLAVE_START_TIMEOUT_SECONDS
        while True:
            state = self._task_state()
            if state in (3, 4):
                break
            if time.monotonic() >= deadline:
                raise MotionRejected(
                    f"RobSlave remained READY for {config.ROBSLAVE_START_TIMEOUT_SECONDS:g} seconds after Task_Start "
                    f"(@STATUS={state}). Check the controller error log and the installed RobSlave PAC package; do not retry blindly."
                )
            time.sleep(0.05)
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
        deadline = time.monotonic() + config.ROBSLAVE_STOP_TIMEOUT_SECONDS
        while self._task_state() not in (1, 2):
            if time.monotonic() >= deadline:
                raise MotionUncertain("RobSlave stop not confirmed; check controller state")
            time.sleep(0.05)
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

    def motion_status(self):
        self._require_connection()
        try:
            servo = self._robot_value("@SERVO_ON")
            task = self._task_state()
            mode = self._controller_value("@MODE")
            auto_enable = self._controller_value("@AUTO_ENABLE")
            protective_stop = self._controller_value("@PROTECTIVE_STOP")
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
            complete = self._client.robot_execute(self._robot, "MotionComp")
            if complete not in (0, 1):
                raise MotionUncertain(f"Unexpected MotionComp response: {complete!r}")
            if complete == 1:
                self._motion_active = False
                LOG.info("Controller reports motion complete%s", " after MotionSkip" if self._stop_requested else "")
                return status(True, "Controller reports motion complete")
            # Motion duration depends on distance and controller-wide speed. A
            # fixed client-side deadline falsely faults valid long, low-speed
            # moves. MotionComp remains the controller-authoritative completion
            # signal; transport failures and prerequisite loss still fault.
            return status(False, "Stopping…" if self._stop_requested else "Moving…", True)
        return status(True, "Motors ON; RobSlave running. Ready for a joint move.")

    PATH_COMP = {"joint": 1, "linear": 2}

    def move_joints(self, targets, speed, path="joint"):
        if path not in self.PATH_COMP:
            raise MotionRejected(f"Unknown path type {path!r}")
        comp = self.PATH_COMP[path]
        self._require_connection()
        if self._motion_active or self._motion_uncertain:
            raise MotionRejected("A move is already active or its outcome is uncertain")
        # Validate fresh actual positions, not the GUI's potentially old sample.
        targets = validate_move(targets, self.get_joint_positions(), speed)
        status = self.motion_status()
        if not status.ready:
            raise MotionRejected(status.reason)
        if self._client.robot_execute(self._robot, "MotionComp") != 1:
            raise MotionRejected("Controller already has a motion in progress")
        # RC7 Guide pp.53-54: ExtSpeed takes VT_ARRAY|VT_R4. Only the speed
        # element is supplied; acceleration/deceleration remain untouched.
        existing = self._robot_value("@EXTSPEED")
        if not isinstance(existing, (int, float)) or not 0.1 <= existing <= 100.0:
            raise MotionRejected(f"Invalid external speed feedback: {existing!r}")
        # The UI speed is an explicit controller-wide external-speed request.
        # Earlier commissioning code only allowed reductions, which left an
        # old 1% value in force when the user later selected 100%.
        if abs(existing - speed) > 1e-5:
            self._client.robot_execute(self._robot, "ExtSpeed", [c_float(speed)])
        actual_speed = self._robot_value("@EXTSPEED")
        if not isinstance(actual_speed, (int, float)) or not 0.1 <= actual_speed <= 100.0 \
                or abs(actual_speed - speed) > 1e-3:
            raise MotionRejected("External speed verification failed; no move sent")
        # Recheck after prerequisite reads/speed update.
        targets = validate_move(targets, self.get_joint_positions(), speed)
        pose = "@0 J(" + ",".join(format(v, ".8f") for v in targets) + ")"
        self._motion_active = True  # Set before sending: timeout is ambiguous.
        self._motion_started = time.monotonic()
        self._stop_requested = False
        LOG.info("Sending RC7 %s move (comp=%d): %s; external speed <= %.3f%%",
                 path, comp, pose, actual_speed)
        try:
            # RC7 Guide pp.48-49: PTP=1, BSTR joint pose, NEXT returns without
            # waiting for the move to finish. No automatic retries on BUSY.
            # Linear uses comp=2 with the same joint pose, so the end pose is the
            # exact joint target and the controller computes the straight line for
            # its active tool. comp=2 is unverified against the RC7 guide.
            self._client.robot_move(self._robot, comp, pose, "NEXT")
        except Exception as exc:
            self._motion_uncertain = True
            raise MotionUncertain("Move response failed; outcome unknown. Do not retry; use Stop/physical controls.") from exc
        return f"{path.capitalize()} move accepted; waiting for controller MotionComp"

    def halt(self):
        self._require_connection()
        # RC7 has no documented function 70 Robot_Halt. Robot_Execute
        # MotionSkip is documented on p.55; it aborts current RobSlave motion.
        LOG.info("Sending RC7 MotionSkip (software stop request)")
        self._client.robot_execute(self._robot, "MotionSkip")
        self._stop_requested = True
        # A successful reply acknowledges a request, not a safety-rated stop.
        return "MotionSkip requested; verify robot stopped. Hardware stop remains authoritative."
