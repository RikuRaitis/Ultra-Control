"""Local motion validation."""
from dataclasses import dataclass
import math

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
    motors_on: bool | None = None
    robs_slave_running: bool | None = None
    safety_ok: bool | None = None
    ready_except_motors: bool = False

    @property
    def can_execute(self):
        return not self.moving and (self.ready or self.ready_except_motors)


def validate_move(targets, current, speed, allow_same=False):
    """allow_same: the target may equal the current position (a closed free curve)."""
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
    if not allow_same and max(abs(t - a) for t, a in zip(targets, current)) < 0.01:
        raise MotionRejected("Target is already at the current position")
    return targets
