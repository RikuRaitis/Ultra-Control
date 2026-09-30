"""Local motion validation and a thread-safe, revocable UI permission."""
from dataclasses import dataclass
import math
from threading import Lock

from .. import config
from .models import numeric_values


class MotionRejected(ValueError):
    """A local prerequisite failed; no Move packet was sent."""


class MotionUncertain(RuntimeError):
    """A command may have reached the controller; never automatically retry."""


@dataclass(frozen=True)
class MotionStatus:
    ready: bool
    reason: str
    moving: bool = False


class MotionPermission:
    def __init__(self):
        self._lock = Lock()
        self._generation = 0
        self._enabled = False

    def set_enabled(self, enabled):
        with self._lock:
            self._generation += 1
            self._enabled = bool(enabled)
            return self._generation

    def token(self):
        with self._lock:
            return self._generation

    def require(self, token):
        with self._lock:
            if not self._enabled or token != self._generation:
                raise MotionRejected("Motion permission was disabled or replaced; request cancelled")


def validate_move(targets, current, speed):
    targets = numeric_values(targets, 6, "Joint targets")
    current = numeric_values(current, 6, "Actual joints")
    if len(targets) != 6:
        raise MotionRejected("Exactly six targets are required")
    if isinstance(speed, bool) or not isinstance(speed, (float, int)) or not math.isfinite(speed):
        raise MotionRejected("Speed must be finite")
    if not 0.1 <= speed <= config.MAX_MOTION_SPEED_PERCENT:
        raise MotionRejected(f"Speed must be 0.1–{config.MAX_MOTION_SPEED_PERCENT:g}%")
    if not config.JOINT_LIMITS_VERIFIED:
        raise MotionRejected("Robot model/joint limit profile has not been verified")
    for i, (actual, target) in enumerate(zip(current, targets), 1):
        low, high = config.JOINT_LIMITS[f"J{i}"]
        if not low <= target <= high or not low <= actual <= high:
            raise MotionRejected(f"J{i}: actual/target outside configured limits [{low}, {high}]")
    if len(current) > 8 or any(abs(v) > 1e-6 for v in current[6:]):
        raise MotionRejected("Nonzero/unknown additional axes: this version supports only the six-axis arm")
    if max(abs(t - a) for t, a in zip(targets, current)) < 0.01:
        raise MotionRejected("Target is already at the current position")
    return targets
