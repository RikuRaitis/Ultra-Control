from dataclasses import dataclass
import math


@dataclass(frozen=True)
class RobotState:
    pose: tuple
    joints: tuple
    motion: object = None


def numeric_values(value, minimum, name):
    if not isinstance(value, (list, tuple)) or len(value) < minimum:
        raise ValueError(f"{name}: expected at least {minimum} values; got {value!r}")
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in value):
        raise ValueError(f"{name}: invalid numeric array {value!r}")
    return tuple(value)  # Preserve extra axes/figure data, without rounding.
