import logging
from PySide6.QtCore import QObject, QThread, QTimer, Signal, Slot

from .models import RobotState
from .motion import MotionRejected, MotionUncertain

LOG = logging.getLogger(__name__)


class RobotWorker(QObject):
    status = Signal(str)
    state = Signal(object)
    message = Signal(str)
    stale = Signal()
    request_finished = Signal()
    robs_slave_finished = Signal()
    motor_finished = Signal()
    disarmed = Signal()

    def __init__(self, client):
        super().__init__()
        self.client = client
        self.timer = None
        self.motion_enabled = False

    @Slot(str, int, int)
    def connect_robot(self, ip, port, hz):
        self.status.emit("Connecting")
        self.motion_enabled = False
        try:
            self.client.connect(ip, port)
            if self.timer is None:
                self.timer = QTimer(self)
                self.timer.timeout.connect(self.poll)
            self.timer.setInterval(round(1000 / hz))
            # Require a successful initial snapshot before reporting Connected.
            snapshot = self.read_state()
            self.status.emit("Connected")
            self.message.emit("Robot0 acquired; live pose and joint reads available")
            self.state.emit(snapshot)
            self.timer.start()
        except Exception as exc:
            self.fail("Connection failed", exc)

    def read_state(self):
        result = RobotState(self.client.get_pose(), self.client.get_joint_positions(), self.client.motion_status())
        LOG.debug("Robot state: %s", result)
        return result

    @Slot()
    def poll(self):
        try:
            self.state.emit(self.read_state())
        except Exception as exc:
            # A timeout may leave an unmatched packet in the TCP stream.
            # Close conservatively instead of retrying on that session.
            self.fail("Read failed", exc)

    def fail(self, context, exc):
        LOG.exception(context)
        hr = getattr(exc, "hresult", None)
        detail = f" (HRESULT 0x{hr & 0xffffffff:08X})" if hr is not None else ""
        self.stale.emit()
        self.client.permission.set_enabled(False)
        self.disarmed.emit()
        self.message.emit(f"{context}: {type(exc).__name__}: {exc}{detail}")
        self.cleanup()
        self.status.emit("Error")

    def cleanup(self):
        self.motion_enabled = False
        self.client.permission.set_enabled(False)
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
        self.stale.emit()
        self.status.emit("Disconnected" if ok else "Error")

    @Slot(int)
    def set_poll_hz(self, hz):
        if self.timer is not None:
            self.timer.setInterval(round(1000 / max(1, min(hz, 20))))

    @Slot(bool)
    def enable_motion(self, enabled):
        self.motion_enabled = enabled and self.client.is_connected()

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
    def set_motors(self, enabled):
        if not self.client.is_connected():
            self.message.emit("Motor request rejected: robot disconnected")
            self.motor_finished.emit()
            return
        self.client.permission.set_enabled(False)
        self.motion_enabled = False
        self.disarmed.emit()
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

    @Slot(object, float, int)
    def move(self, targets, speed, token):
        if not self.motion_enabled or not self.client.is_connected():
            self.message.emit("Move rejected: Motion Enabled is off or robot disconnected")
            self.request_finished.emit()
            return
        try:
            self.message.emit(self.client.move_joints(targets, speed, token))
            self.state.emit(self.read_state())
        except (ValueError, MotionRejected) as exc:
            self.message.emit(f"Move rejected: {exc}")
        except MotionUncertain as exc:
            self.fail("Motion outcome uncertain — use physical stop if needed", exc)
        except Exception as exc:
            self.fail("Move request failed", exc)
        finally:
            self.request_finished.emit()

    @Slot()
    def halt(self):
        self.client.permission.set_enabled(False)
        self.motion_enabled = False
        self.disarmed.emit()
        try:
            self.message.emit(self.client.halt())
            self.state.emit(self.read_state())
        except Exception as exc:
            self.fail("Stop request failed — use physical stop", exc)

    @Slot()
    def shutdown(self):
        self.cleanup()
        QThread.currentThread().quit()
