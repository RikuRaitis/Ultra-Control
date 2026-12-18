"""The Self-motion tab: the pen tip (TCP) stays where it is while the joints move at random
until Stop. Each step turns the tool smoothly through several orientations inside a cone around
"down" (or, with Orientation Free, about any axis) that wander on in one direction, drifting a
little (2026-12-16), and a smooth turn through them that starts the way the step before ended
(hermite_turn), solved with the pen tip fixed every CURVE_STEP_DEG of turn, and sent as one free curve
(Move S) through those joint poses, so the arm moves at an even speed without stopping inside a
step (2026-12-15; before, a chain of short Move L legs, each sent on its own, slowed at every
join and stopped at every step). Simulate plays the step on the target robot; Execute sends it
through the window's run engine (run_engine.py). Planning is plan_step(); the widget only
starts, chains and stops."""
from __future__ import annotations
import logging
import math
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from PySide6.QtCore import QCoreApplication, QTimer
from PySide6.QtWidgets import QComboBox, QDoubleSpinBox, QGridLayout, QGroupBox, QLabel, QPushButton, QVBoxLayout, QWidget
from .. import config
from . import motion_preview
from ..plotter.timing import speed_mm_s
from .robot_model import tool_pose

LOG = logging.getLogger(__name__)
translate = QCoreApplication.translate
KIND = "Self-motion"
NAMES = [f"joint{i}" for i in range(1, 7)]
DEFAULT_TILT_LIMIT_DEG = 30.0
LIMIT_MARGIN_DEG = 5.0        # Every joint stays this far inside its limits.
J5_MIN_DEG = 10.0             # |J5| below this is too close to the wrist singularity.
MAX_WAYPOINT_STEP_DEG = 6.0   # Largest joint change between two waypoints (a branch flip or a singularity).
MAX_JOINT_CHANGE_DEG = 90.0   # Largest joint change of one step, from the seed to its target.
LIVELY_JOINT_DEG = 5.0        # A joint that "moves noticeably" ...
LIVELY_JOINTS = 2             # ... at least this many do ...
LIVELY_MAX_DEG = 15.0         # ... and one of them at least this much.
TWIST_RANGE_DEG = 90.0        # How far the tool may turn about its own axis, either way, in one step.
MAX_DRAWS = 40                # Random orientations tried before giving up.
TCP_TOLERANCE_MM = 0.005      # Largest distance of the pen tip from its point along a chain (chord error).
MAX_LEG_DEG = 10.0            # Longest turn of one leg, whatever the tool offset.
TILT_CHECK_DEG = 0.5          # The turn between targets may lean this much past the tilt limit.
POSITION_TOLERANCE_M = 1e-6   # IK result: flange this close to the wanted point (m) ...
ROTATION_TOLERANCE_RAD = 1e-5  # ... and this close to the wanted orientation.
MAX_TURN_DEG = 60.0           # Largest turn of one step (more legs than are useful); a start outside the cone adds its lean.
PREVIEW_TURN_STEP_DEG = 0.4   # Simulate frames: joints are interpolated between them, so they are close.
MIN_STEP_S = 0.5              # Simulate: shortest time of one step.
FREE_TURN_DEG = 45.0          # Orientation Free: largest random turn of one step.
STEP_KEYS = 4                 # Random orientations one step turns through (fewer if no path is found).
KEY_TURN_DEG = (15.0, 30.0)   # Turn from one key orientation to the next (smooth wander).
HEADING_DRIFT = 0.25          # How much the turn's axis may change from key to key (smooth wander).
WANDER_MIN_TILT_DEG = 15.0    # A narrower tilt cone keeps the independent key draws.
STEER_BACK = 0.8              # Smooth wander: how firmly the turn is steered back from the cone's edge.
CURVE_STEP_DEG = 2.5          # Turn between the free curve's points (pen tip solved at each; 3.0 let the tip drift 0.1 mm between them).
MAX_CURVE_POINTS = 200        # The RC7 takes at most 200 points per free curve.
PLAN_POLL_MS = 20             # How often the planning thread's result is looked for.
STEPS_AHEAD = 2               # Execute: steps planned beyond the running one.
PACED_PER_POINT = 16          # Simulate: joint poses per curve point measured to pace the flange evenly.


class SelfMotionError(ValueError):
    """No valid step could be planned."""


def random_orientation(rng, axis, tilt_limit_deg, current):
    """A random orientation whose tool `axis` leans at most `tilt_limit_deg` from straight down
    (uniform over the cone), with a random rotation about that axis: up to TWIST_RANGE_DEG either
    way from the least turn that takes the `current` orientation (3x3) to that axis direction,
    so a step is a turn of moderate size."""
    from scipy.spatial.transform import Rotation
    cos_tilt = rng.uniform(math.cos(math.radians(tilt_limit_deg)), 1.0)
    sin_tilt, azimuth = math.sqrt(max(0.0, 1.0 - cos_tilt ** 2)), rng.uniform(0.0, 2 * math.pi)
    direction = np.array((sin_tilt * math.cos(azimuth), sin_tilt * math.sin(azimuth), -cos_tilt))
    pointing = current[:, axis]
    cross = np.cross(pointing, direction)
    if np.linalg.norm(cross) > 1e-9:
        swing = Rotation.from_rotvec(cross / np.linalg.norm(cross) *
                                     math.atan2(np.linalg.norm(cross), pointing @ direction))
    elif pointing @ direction > 0:
        swing = Rotation.identity()
    else:  # Pointing straight up: half a turn about any axis across it.
        across = np.cross(pointing, [1.0, 0.0, 0.0] if abs(pointing[0]) < 0.9 else [0.0, 1.0, 0.0])
        swing = Rotation.from_rotvec(math.pi * across / np.linalg.norm(across))
    twist = Rotation.from_rotvec(direction * math.radians(rng.uniform(-TWIST_RANGE_DEG, TWIST_RANGE_DEG)))
    return (twist * swing).as_matrix() @ current


def drift_orientation(rng, current, heading, axis, tilt_limit_deg):
    """The next key orientation of a smooth wander (2026-12-16): `current` (3x3) turned by
    KEY_TURN_DEG about an axis that drifts a little from `heading` (unit rotation axis, world
    frame), so the turn keeps its direction instead of turning a corner at every key. With a
    tool `axis` (not Free) a turn that would lean the tool past `tilt_limit_deg` is steered back
    towards down. Returns (orientation, new heading)."""
    from scipy.spatial.transform import Rotation
    start = np.asarray(heading, float)
    for attempt in range(4):
        heading = start + HEADING_DRIFT * rng.normal(size=3)
        if axis is not None and tilt_limit_deg > 0:
            # Steered towards down more the further the tool leans (gently near the middle,
            # firmly near the cone's edge, more on each retry), so the wander curves away from
            # the edge instead of bouncing off it.
            pointing = current[:, axis]
            back = np.cross(pointing, [0.0, 0.0, -1.0])  # Turning about this brings the axis down.
            if np.linalg.norm(back) > 1e-9:
                lean = tool_axis_tilt_deg(current, axis) / tilt_limit_deg
                heading = heading + (attempt + 1) * STEER_BACK * lean ** 2 * back / np.linalg.norm(back)
        heading /= np.linalg.norm(heading)
        turn = Rotation.from_rotvec(heading * math.radians(rng.uniform(*KEY_TURN_DEG)))
        candidate = turn.as_matrix() @ current
        if axis is None or tool_axis_tilt_deg(candidate, axis) <= tilt_limit_deg:
            return candidate, heading
    # Still leaning too far: this key as an independent draw inside the cone.
    return random_orientation(rng, axis, tilt_limit_deg, current), heading


def turn_heading(before, after):
    """The unit rotation axis (world frame) that turns orientation `before` to `after` (3x3)."""
    from scipy.spatial.transform import Rotation
    vector = (Rotation.from_matrix(after) * Rotation.from_matrix(before).inv()).as_rotvec()
    length = np.linalg.norm(vector)
    return None if length < 1e-9 else vector / length


def random_turn(rng, current, max_turn_deg=FREE_TURN_DEG):
    """Orientation Free: `current` (3x3) turned about a random axis by up to `max_turn_deg`."""
    from scipy.spatial.transform import Rotation
    axis = rng.normal(size=3)
    axis /= np.linalg.norm(axis)
    return Rotation.from_rotvec(axis * math.radians(rng.uniform(0.0, max_turn_deg))).as_matrix() @ current


def leg_count(turn_deg, offset_m):
    """Legs a turn of `turn_deg` is cut into so the pen tip stays within TCP_TOLERANCE_MM of its
    point: the flange runs a chord of the circle the tool offset describes around the tip."""
    radius_mm = float(np.linalg.norm(offset_m)) * 1000.0
    step = MAX_LEG_DEG if radius_mm < 1e-9 else min(MAX_LEG_DEG, math.degrees(
        math.sqrt(8.0 * TCP_TOLERANCE_MM / radius_mm)))
    return max(1, math.ceil(turn_deg / step))


def tool_axis_tilt_deg(rotation, axis):
    """Angle (°) between tool `axis` of a flange orientation and straight down."""
    return math.degrees(math.acos(float(np.clip(-rotation[2, axis], -1.0, 1.0))))


def waypoints(model, seed, tcp, offset, target_rotation, max_turn_deg=MAX_TURN_DEG):
    """Joint waypoints from `seed` that turn the tool to `target_rotation` with the pen tip
    fixed at `tcp` (metres, robot coordinates), each solved from the one before so the arm keeps
    its posture. Raises SelfMotionError when the tip cannot stay put."""
    from scipy.spatial.transform import Rotation, Slerp
    seed = np.asarray(seed, float)[:6]
    start = model.tcp_pose(dict(zip(NAMES, seed)))[:3, :3]
    turn_deg = math.degrees((Rotation.from_matrix(start).inv() * Rotation.from_matrix(target_rotation)).magnitude())
    if turn_deg > max_turn_deg:
        raise SelfMotionError("the turn is too large")
    count = leg_count(turn_deg, offset)
    slerp = Slerp([0.0, 1.0], Rotation.from_matrix([start, target_rotation]))
    points, q = [seed], seed
    for t in np.linspace(0.0, 1.0, count + 1)[1:]:
        rotation = slerp([t]).as_matrix()[0]
        solved, position_error, rotation_error = model.solve_flange_pose(
            q, np.asarray(tcp, float) - rotation @ np.asarray(offset, float), rotation, 60,
            POSITION_TOLERANCE_M / 2, ROTATION_TOLERANCE_RAD / 2)
        if position_error > POSITION_TOLERANCE_M or math.radians(rotation_error) > ROTATION_TOLERANCE_RAD:
            raise SelfMotionError("the pen tip cannot stay in place")
        if np.max(np.abs(solved - q)) > MAX_WAYPOINT_STEP_DEG:
            raise SelfMotionError("near a singularity")
        points.append(solved)
        q = solved
    return points


def _right_jacobian_inverse(phi):
    """Inverse right Jacobian of the rotation group at rotation vector `phi`: maps a body-frame
    angular velocity to the rate of change of `phi` (R = R0 * exp(phi))."""
    theta = float(np.linalg.norm(phi))
    cross = np.array([[0.0, -phi[2], phi[1]], [phi[2], 0.0, -phi[0]], [-phi[1], phi[0], 0.0]])
    if theta < 1e-6:
        return np.eye(3) + 0.5 * cross
    return (np.eye(3) + 0.5 * cross
            + (1.0 / theta ** 2 - (1.0 + math.cos(theta)) / (2.0 * theta * math.sin(theta))) * cross @ cross)


def hermite_turn(rotations, incoming=None, per_deg=10):
    """Self-motion's smooth turn (2026-12-16) through `rotations` (scipy Rotation, the start
    first), sampled `per_deg` times per degree: on each leg a cubic in the leg's rotation vector,
    with the angular velocity at each key set from its neighbours (Catmull-Rom, time = turn
    angle, so about one degree per unit everywhere). Only the keys next to a leg shape it, and
    the start leaves along `incoming` (unit body-frame axis: the way the step before ended), so
    consecutive steps join without a corner. Returns the samples (scipy Rotation)."""
    from scipy.spatial.transform import Rotation
    count = len(rotations)
    legs = [(rotations[i].inv() * rotations[i + 1]).as_rotvec() for i in range(count - 1)]
    lengths = [max(float(np.linalg.norm(leg)), 1e-6) for leg in legs]
    speeds = []  # Angular velocity at each key, its own frame (rad per rad of turn).
    for i in range(count):
        if i == 0:
            speeds.append(np.asarray(incoming, float) if incoming is not None else legs[0] / lengths[0])
        elif i == count - 1:
            speeds.append(-(rotations[i].inv() * rotations[i - 1]).as_rotvec() / lengths[-1])  # Arrives straight.
        else:
            before = -(rotations[i].inv() * rotations[i - 1]).as_rotvec() / lengths[i - 1]
            after = (rotations[i].inv() * rotations[i + 1]).as_rotvec() / lengths[i]
            speeds.append((before * lengths[i] + after * lengths[i - 1]) / (lengths[i - 1] + lengths[i]))
    samples = [rotations[0]]
    for i, (leg, length) in enumerate(zip(legs, lengths)):
        start_rate = speeds[i] * length  # Per unit of the leg's own parameter u in [0, 1].
        end_rate = _right_jacobian_inverse(leg) @ speeds[i + 1] * length
        u = np.linspace(0.0, 1.0, max(2, int(math.ceil(math.degrees(length) * per_deg)) + 1))[1:, None]
        h = ((u ** 3 - 2 * u ** 2 + u) * start_rate + (-2 * u ** 3 + 3 * u ** 2) * leg + (u ** 3 - u ** 2) * end_rate)
        samples.append(rotations[i] * Rotation.from_rotvec(h))
    return Rotation.concatenate(samples)


def smooth_waypoints(model, seed, tcp, offset, keys, step_deg=CURVE_STEP_DEG, lead=None):
    """Joint waypoints from `seed` along a smooth turn (hermite_turn, even angular speed)
    through the orientations `keys` (3x3 each), the pen tip fixed at `tcp`, one every
    `step_deg` of turn at most. `lead` (3x3): the orientation just before `seed` on the step
    before, so the turn starts the way that one ended (steps run on without a corner).
    Raises SelfMotionError as waypoints()."""
    from scipy.spatial.transform import Rotation
    seed = np.asarray(seed, float)[:6]
    start = model.tcp_pose(dict(zip(NAMES, seed)))[:3, :3]
    rotations = Rotation.from_matrix([start] + [np.asarray(k, float) for k in keys])
    if max(np.degrees((rotations[:-1].inv() * rotations[1:]).magnitude())) > MAX_TURN_DEG + 1e-6:
        raise SelfMotionError("the turn is too large")
    incoming = None
    if lead is not None:
        back = (rotations[0].inv() * Rotation.from_matrix(np.asarray(lead, float))).as_rotvec()
        if np.linalg.norm(back) > 1e-9:
            incoming = -back / np.linalg.norm(back)  # The way the step before ended (unit, start's frame).
    dense = hermite_turn(rotations, incoming)
    # Points evenly spaced in turn (the curve's speed varies a little).
    along = np.concatenate([[0.0], np.cumsum(np.degrees((dense[:-1].inv() * dense[1:]).magnitude()))])
    count = max(1, math.ceil(along[-1] / step_deg))
    if count + 1 > MAX_CURVE_POINTS:
        raise SelfMotionError("the turn is too long for one free curve")
    # Between the two dense samples (about 0.1° apart) either side of each even step.
    target = np.linspace(0.0, along[-1], count + 1)[1:]
    after = np.clip(np.searchsorted(along, target), 1, len(dense) - 1)
    share = np.clip((target - along[after - 1]) / np.maximum(along[after] - along[after - 1], 1e-12), 0.0, 1.0)
    wanted = dense[after - 1] * Rotation.from_rotvec(
        (dense[after - 1].inv() * dense[after]).as_rotvec() * share[:, None])
    points, q = [seed], seed
    for rotation in wanted.as_matrix():
        solved, position_error, rotation_error = model.solve_flange_pose(
            q, np.asarray(tcp, float) - rotation @ np.asarray(offset, float), rotation, 60,
            POSITION_TOLERANCE_M / 2, ROTATION_TOLERANCE_RAD / 2)
        if position_error > POSITION_TOLERANCE_M or math.radians(rotation_error) > ROTATION_TOLERANCE_RAD:
            raise SelfMotionError("the pen tip cannot stay in place")
        if np.max(np.abs(solved - q)) > MAX_WAYPOINT_STEP_DEG:
            raise SelfMotionError("near a singularity")
        points.append(solved)
        q = solved
    return points, float(along[-1])


def curve_frames(points, per_point=4):
    """Simulate and the self-collision check: the free curve's points with `per_point` joint
    poses between each two (the points are CURVE_STEP_DEG apart, so joint space is close)."""
    points = np.asarray(points, float)
    t = np.linspace(0.0, len(points) - 1, (len(points) - 1) * per_point + 1)
    return np.column_stack([np.interp(t, np.arange(len(points)), points[:, k]) for k in range(6)])


def within_margins(joints, limits):
    """Joint values clear of the joint limits and of the wrist singularity."""
    return (all(low + LIMIT_MARGIN_DEG <= v <= high - LIMIT_MARGIN_DEG for v, (low, high) in zip(joints, limits))
            and abs(joints[4]) >= J5_MIN_DEG)


def is_lively(change):
    return int(np.sum(change >= LIVELY_JOINT_DEG)) >= LIVELY_JOINTS and float(np.max(change)) >= LIVELY_MAX_DEG


def plan_step(model, checker, seed, tcp, offset, axis, tilt_limit_deg, rng, limits,
              joint_speed_deg_s=180.0, linear_speed_mm_s=10.0, keys=STEP_KEYS, lead=None):
    """Plan one step: up to `keys` random orientations inside the tilt cone, each a moderate
    turn from the one before, and the smooth turn through them (smooth_waypoints). `axis`
    None is Orientation Free: random turns about any axis, no tilt cone. Fewer orientations
    are tried when no path through `keys` is found. `lead`: see smooth_waypoints.
    Returns (waypoints, planned): the joint waypoints (the first is `seed`; the free curve's
    points) and the Simulate plan [(frames, seconds)], one move eased in and out once.
    Raises SelfMotionError when MAX_DRAWS random draws all fail (no solution, joint-limit or J5
    margin, a jump between waypoints, too little joint change, self-collision)."""
    seed = np.asarray(seed, float)[:6]
    reasons = {}
    current = model.tcp_pose(dict(zip(NAMES, seed)))[:3, :3]
    free = axis is None
    lean = 0.0 if free else tool_axis_tilt_deg(current, axis)
    max_turn = MAX_TURN_DEG + max(0.0, lean - tilt_limit_deg)  # A start outside the cone may need a long way in.
    counts = [k for k in sorted({max(1, keys), 2, 1}, reverse=True) if k <= max(1, keys)]
    incoming = None if lead is None else turn_heading(np.asarray(lead, float), current)
    # The smooth wander needs room in the cone; from outside it (a pose set by hand) or with a
    # narrow cone the keys are independent draws, as before.
    wander = free or (tilt_limit_deg >= WANDER_MIN_TILT_DEG and lean <= tilt_limit_deg)
    for count in counts:
        for draw in range(MAX_DRAWS // len(counts) + 1):
            chain, previous = [], current
            # A smooth wander that goes on the way the step before turned (three draws in four), or
            # from a random direction; single keys fall back to the old independent draws.
            heading = incoming if incoming is not None and draw % 4 != 3 else rng.normal(size=3)
            heading = heading / np.linalg.norm(heading)
            for _ in range(count):
                if count > 1 and wander:
                    previous, heading = drift_orientation(rng, previous, heading, axis, tilt_limit_deg)
                else:
                    previous = random_turn(rng, previous) if free else random_orientation(
                        rng, axis, tilt_limit_deg, previous)
                chain.append(previous)
            try:
                if count == 1:  # One orientation: the straight turn (also from outside the cone).
                    points = waypoints(model, seed, tcp, offset, chain[0], max_turn)
                    if len(points) > MAX_CURVE_POINTS:
                        raise SelfMotionError("the turn is too long for one free curve")
                    turn = None
                else:
                    points, turn = smooth_waypoints(model, seed, tcp, offset, chain, lead=lead)
            except SelfMotionError as exc:
                reasons[str(exc)] = reasons.get(str(exc), 0) + 1
                continue
            tilts = [0.0] * len(points) if free else [
                tool_axis_tilt_deg(model.tcp_pose(dict(zip(NAMES, q)))[:3, :3], axis) for q in points]
            # The turn may start outside the cone (a pose set by hand); it must not lean further out.
            excursion = np.abs(np.asarray(points) - seed).max(axis=0)
            problem = ("the turn leaves the tilt limit" if max(tilts[1:]) > max(tilt_limit_deg, tilts[0]) + TILT_CHECK_DEG else
                       "a joint limit or the wrist singularity is too close" if not all(
                           within_margins(q, limits) for q in points[1:]) else
                       "the move is too large" if np.max(excursion) > MAX_JOINT_CHANGE_DEG else
                       "too little joint motion" if not is_lively(excursion) else None)
            frames = curve_frames(points)
            if problem is None and any(checker.collisions(frame) for frame in frames):
                problem = "collision"
            if problem is None:
                if turn is None:
                    from scipy.spatial.transform import Rotation
                    ends = [model.tcp_pose(dict(zip(NAMES, q)))[:3, :3] for q in (points[0], points[-1])]
                    turn = math.degrees((Rotation.from_matrix(ends[0]).inv() * Rotation.from_matrix(ends[1])).magnitude())
                return points, [(paced_frames(model, curve_frames(points, PACED_PER_POINT), len(frames)),
                                 step_seconds(model, points, turn, joint_speed_deg_s, linear_speed_mm_s))]
            reasons[problem] = reasons.get(problem, 0) + 1
    raise SelfMotionError(f"no valid target after {MAX_DRAWS} draws ("
                          + ", ".join(f"{text}: {count}" for text, count in sorted(reasons.items())) + ")")


def flange_path(model, joints):
    """Cumulative length (mm) of the flange's path through joint poses `joints` (K x 6)."""
    flange = model.kinematics.forward(np.radians(np.asarray(joints, float)[:, :6]))[:, :3, 3] * 1000.0
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(flange, axis=0), axis=1))])


def paced_frames(model, frames, count=None):
    """Simulate: `frames` resampled evenly along the flange's path, as the robot runs a free curve
    (robot, 2026-12-17: the RC7 moves a Move S's flange at an even speed, the controller's tool
    being the flange; its joints and the tool's turn speed up and slow down with it)."""
    frames = np.asarray(frames, float)
    along = flange_path(model, frames)
    if len(frames) < 2 or along[-1] < 1e-6 or np.any(np.diff(along) < 0):
        return frames
    target = np.linspace(0.0, along[-1], count or len(frames))
    # Equal lengths may repeat where the flange stands still: interpolate by frame number.
    index = np.interp(target, along, np.arange(len(frames)), left=0.0, right=len(frames) - 1.0)
    return np.column_stack([np.interp(index, np.arange(len(frames)), frames[:, k]) for k in range(6)])


def run_speed(speed_percent, offset_m):
    """The external speed (%) a Self-motion run uses, set once before its first step and
    unchanged until Stop (robot, 2026-12-17: a speed share per step changed RobSlave's internal
    SPEED while the step before was still running and the controller stopped with error 60D0,
    level 4). The RC7 runs a free curve at the flange's linear speed (B8, 2026-12-17: about
    80 mm/s at 10%, the joints up to 140 deg/s), so the run is slowed until the flange, swinging
    round the fixed pen tip on its lever (the tool offset), turns the tool no faster than the
    plot timing model's tool turn at `speed_percent` (TURN_DEG_S_PER_PERCENT). Never under 1%."""
    from ..plotter.timing import SPEED_MM_S_PER_PERCENT, TURN_DEG_S_PER_PERCENT
    speed = float(speed_percent)
    lever_mm = float(np.linalg.norm(np.asarray(offset_m, float))) * 1000.0
    fraction = min(1.0, lever_mm * math.radians(TURN_DEG_S_PER_PERCENT) / SPEED_MM_S_PER_PERCENT)
    return round(max(speed * fraction, min(speed, 1.0)), 1)


def step_seconds(model, points, turn_deg, joint_speed_deg_s, linear_speed_mm_s):
    """How long a step takes: the flange's path at the linear speed (the RC7 runs a free curve
    at the flange's speed, B8 2026-12-17), but no faster than the plot timing model turns the
    tool (TURN_DEG_S_PER_PERCENT; the linear speed gives the percent: a step that mostly twists
    the tool about the pen moves the flange little), nor, when `joint_speed_deg_s` is given,
    than the joints. Self-motion passes None: the controller does not slow a free curve for its
    joints, so the run's speed is chosen instead (run_speed). Simulate plays this time."""
    from ..plotter.timing import SPEED_MM_S_PER_PERCENT, TURN_DEG_S_PER_PERCENT
    path_mm = float(flange_path(model, points)[-1])
    percent = max(linear_speed_mm_s / SPEED_MM_S_PER_PERCENT, 1e-6)
    along = float(np.abs(np.diff(np.asarray(points), axis=0)).sum(axis=0).max())
    return max(MIN_STEP_S, path_mm / max(linear_speed_mm_s, 1e-6), turn_deg / (TURN_DEG_S_PER_PERCENT * percent),
               0.0 if joint_speed_deg_s is None else along / max(joint_speed_deg_s, 1e-6))


_PLANNER = {}  # In the planning process: the robot model and checker, built once.


def plan_in_process(job):
    """The planning process (2026-12-16): planning runs beside the window instead of sharing
    Python's lock with it (a thread took about 20 s a step under QTest.qWait, which holds the
    lock; the app's own event loop would leave it less starved, but still slower): plan_step with a model and a self-collision checker of
    its own, built on the first job and kept. Returns plan_step's (waypoints, planned)."""
    from ..robot.collision import SelfCollisionChecker
    from .robot_model import VP6242Model
    if _PLANNER.get("urdf") != job["urdf"]:
        _PLANNER.clear()
        _PLANNER.update(urdf=job["urdf"], model=VP6242Model(job["urdf"]))
    model = _PLANNER["model"]
    if job.get("warm_up"):
        return None
    spec = (job["wrist_check"], job["ground_check"], repr(job["shapes"]))
    if _PLANNER.get("spec") != spec:
        checker = SelfCollisionChecker(model)
        checker.tool_wrist_check, checker.ground_check = job["wrist_check"], job["ground_check"]
        checker.set_tool_shapes(job["shapes"])
        _PLANNER.update(spec=spec, checker=checker)
    return plan_step(model, _PLANNER["checker"], job["seed"], job["tcp"], job["offset"], job["axis"], job["tilt"],
                     np.random.default_rng(job["rng_seed"]), job["limits"], job["joint_speed"], job["linear_speed"],
                     lead=job["lead"])


class SelfMotionTab(QWidget):
    """Reads the tool offset, the joints and the run engine from `window`."""

    def __init__(self, window):
        super().__init__()
        self.window = window
        self.running = False
        self.steps = 0
        self._speed = None  # The run's external speed (run_speed), set at start.
        self.tcp = None       # Fixed pen tip point (m, robot coordinates) of the run.
        self._exact = None    # Simulate: where the last step ended, unrounded (the joint spin boxes round to 0.01°).
        self.rng = np.random.default_rng()
        self.axis = 2
        self._run = 0                 # Planning results of an earlier run are dropped.
        self._future = None           # The step being planned (background thread).
        self._ready = []              # Planned steps not yet handed on: [(points, planned)].
        self._waiting = True          # Simulate: the step before has been played.
        self._planned_end = None      # Where the last planned step ends (exact joints).
        self._lead = None             # The orientation just before that end (smooth_waypoints).
        self._checker_spec = None
        self._pool = None             # The planning process, started when the tab is shown and kept.
        self._warming = None
        self._poll = QTimer(self)
        self._poll.setInterval(PLAN_POLL_MS)
        self._poll.timeout.connect(self._poll_planning)
        v = QVBoxLayout(self)
        note = QLabel(self.tr("The pen tip stays in place while the joints move at random, until Stop. "
                              "Starts from the target in Simulate and from the actual pose in Execute; "
                              "Each step is one smooth free curve (Move S); Speed and Acceleration are the "
                              "Motion box's. "
                              "The self-collision guard is always on."))
        note.setWordWrap(True)
        note.setStyleSheet("color:#777")
        v.addWidget(note)
        box = QGroupBox(self.tr("Self-motion")); g = QGridLayout(box); g.setColumnStretch(1, 1)
        self.orientation = QComboBox()
        for index in (0, 1, 2, 3):  # Same terms and order as the Orientation on Angles & target.
            self.orientation.addItem(window.axis_down.itemText(index), index)
        saved = getattr(config, "SELF_MOTION_ORIENTATION", None)
        jog = window.axis_down.currentIndex()  # Its Free does not carry over: Tool Z down is the default.
        index = self.orientation.findData(saved if saved in (0, 1, 2, 3) else jog if jog else 1)
        self.orientation.setCurrentIndex(max(0, index))
        self.orientation.setAccessibleName(self.tr("Orientation"))
        self.orientation.setToolTip(self.tr("The tool axis that is kept within the tilt limit of straight down. "
                                            "Free: the tool may turn to any orientation."))
        self.orientation.currentIndexChanged.connect(self.refresh_buttons)
        self.tilt = QDoubleSpinBox(); self.tilt.setRange(0, 90); self.tilt.setDecimals(0); self.tilt.setSingleStep(5)
        saved_tilt = getattr(config, "SELF_MOTION_TILT_LIMIT_DEG", DEFAULT_TILT_LIMIT_DEG)
        self.tilt.setValue(float(saved_tilt) if isinstance(saved_tilt, (int, float)) else DEFAULT_TILT_LIMIT_DEG)
        self.tilt.setAccessibleName(self.tr("Tilt limit (°)"))
        self.tilt.setToolTip(self.tr("The largest angle the tool axis may lean from straight down: a cone around "
                                     "down. 0 only turns the tool about its axis."))
        g.addWidget(QLabel(self.tr("Orientation")), 0, 0); g.addWidget(self.orientation, 0, 1)
        g.addWidget(QLabel(self.tr("Tilt limit (°)")), 1, 0); g.addWidget(self.tilt, 1, 1)
        v.addWidget(box)
        self.start_button = QPushButton()
        self.start_button.clicked.connect(self.start_or_stop)
        v.addWidget(self.start_button)
        self.status = QLabel(); self.status.setWordWrap(True)
        v.addWidget(self.status)
        v.addStretch()
        self.refresh_buttons()

    # ----- Start and stop -----
    def can_start(self):
        window = self.window
        simulating = window.simulate_mode.isChecked()
        plotter = getattr(window, "plotter", None)  # Built after the tabs.
        idle = window.sequence is None and window._preview_move is None and (plotter is None or plotter.sim is None)
        return not self.running and idle and (simulating or getattr(window, "_can_run", False))

    def start_or_stop(self):
        self.stop() if self.running else self.start()

    def start(self):
        window = self.window
        if not self.can_start():
            return
        checker = window.collision_checker()
        if checker is None:
            window.message(f"Self-motion not started: self-collision check unavailable "
                           f"({window._collision_setup_error}); no move sent", logging.WARNING)
            return
        offset = window.robot_view.tool_offset
        if window.simulate_mode.isChecked():
            joints = [s.value() for s in window.joint_spins]
        else:
            joints = list(window.snapshot.joints[:6])
        if abs(joints[4]) < J5_MIN_DEG:
            # At the wrist singularity J4 and J6 turn about one axis: the tool cannot turn
            # about the pen tip from here, so every draw would fail.
            window.message(f"Self-motion not started: J5 is {joints[4]:.1f}°, at the wrist singularity; "
                           f"move J5 to at least ±{J5_MIN_DEG:g}° first", logging.WARNING)
            return
        self.tcp =tool_pose(window.robot_view.model.tcp_pose(dict(zip(NAMES, joints))), offset)[:3, 3].copy()
        self.axis = (None, 2, 0, 1)[self.orientation.currentData()]
        self.running, self.steps, self._exact = True, 0, None
        # One speed for the whole run, set before the first step and never changed while it runs.
        self._speed = run_speed(window.speed.value(), offset)
        self._run += 1
        self._planned_end, self._lead, self._ready, self._waiting = list(joints), None, [], True
        self._checker_spec = (window.tool_wrist_check.isChecked(), window.ground_check.isChecked(),
                              [np.asarray(shape, float).tolist() for shape in window.tool_tab.shapes_mm])
        limit = "" if self.axis is None else f", tilt limit {self.tilt.value():g}°"
        window.message(f"Self-motion started ({self.orientation.currentText()}{limit}, "
                       f"{'Simulate' if window.simulate_mode.isChecked() else 'Execute'}): "
                       f"pen tip at X {self.tcp[0] * 1000:.1f}, Y {self.tcp[1] * 1000:.1f}, "
                       f"Z {self.tcp[2] * 1000:.1f} mm, at {self._speed:g}%")
        window._update_controls()
        self._plan_next()
        self._poll.start()

    def stop(self, reason="stopped by user"):
        """End the run: the Motion box button or this tab's button, a mode change or an error."""
        if not self.running:
            return
        window = self.window
        self.running = False
        self._end_planning()
        if window._preview_move is not None:
            window._stop_preview(keep=True)  # The target stays where it stopped, as the real arm does.
        if window.sequence is not None and window.sequence["kind"] == KIND:
            window.stop()  # Execute: halts the arm; the engine reports the end.
        else:
            window.message(f"{KIND} {reason}", logging.INFO if reason == "stopped by user" else logging.WARNING)
        self.status.setText(f"{KIND} {reason}")
        window._update_controls()

    def run_ended(self, kind, reason, warning):
        """The window's run engine ended the run (Execute): Stop, an error or a lost controller.
        (Steps do not end it: the run is open-ended and each planned step is added to it.)"""
        if kind != KIND or not self.running:
            return
        self.running = False
        self._end_planning()
        self.status.setText(reason)
        self.window._update_controls()

    def _end_planning(self):
        """Forget the step being planned (a thread cannot be interrupted: its result is dropped)."""
        self._run += 1
        self._future, self._ready = None, []
        self._poll.stop()

    # ----- Steps -----
    # Each step is planned in a background thread from where the step before it ends (the
    # planned end, exact), while that step runs: in Execute it is added to the open-ended run
    # and sent blended onto the running step, in Simulate it is played as soon as the step
    # before has been played; so the arm does not wait for planning (2026-12-16: 1.3-2.2 s
    # still between steps at 20% when each step was planned after the one before had ended).
    def _plan_next(self):
        window = self.window
        speed = self._speed
        wrist, ground, shapes = self._checker_spec
        job = dict(urdf=str(window.robot_view.model.urdf_path), seed=[float(v) for v in self._planned_end],
                   tcp=np.asarray(self.tcp, float).copy(), offset=np.asarray(window.robot_view.tool_offset, float).copy(),
                   axis=self.axis, tilt=self.tilt.value(), limits=list(config.JOINT_LIMITS.values()),
                   joint_speed=None, linear_speed=speed_mm_s(speed), lead=self._lead,
                   rng_seed=int(self.rng.integers(2 ** 63)), wrist_check=wrist, ground_check=ground, shapes=shapes)
        if self._pool is None:
            self._pool = ProcessPoolExecutor(max_workers=1)
        try:
            self._future = self._pool.submit(plan_in_process, job)
        except Exception:  # The process died (BrokenProcessPool): start a new one.
            self._pool = ProcessPoolExecutor(max_workers=1)
            self._future = self._pool.submit(plan_in_process, job)
        self._future.run_id = self._run

    def showEvent(self, event):
        """Start the planning process when the tab is first shown (it takes a few seconds to
        load), so Start does not wait for it."""
        super().showEvent(event)
        if self._pool is None:
            self._pool = ProcessPoolExecutor(max_workers=1)
            self._warming = self._pool.submit(plan_in_process, {"urdf": str(self.window.robot_view.model.urdf_path),
                                                                "warm_up": True})

    def shutdown(self):
        """The window closes: end the planning process. It is ended outright: a script that exits
        with os._exit leaves the pool's own shutdown undone and the process running (2026-12-18:
        17 left over from the robot scripts)."""
        if self._pool is not None:
            processes = list((getattr(self._pool, "_processes", None) or {}).values())
            self._pool.shutdown(wait=False, cancel_futures=True)
            self._pool = None
            for process in processes:
                if process.is_alive():
                    process.terminate()

    def _poll_planning(self):
        """Timer: take a finished plan, hand it on, and plan the next step when one is needed."""
        window = self.window
        if not self.running or window.closing:
            self._poll.stop()
            return
        future = self._future
        if future is not None and future.done():
            self._future = None
            if getattr(future, "run_id", None) != self._run:
                return
            try:
                points, planned = future.result()
            except (SelfMotionError, ValueError) as exc:
                self.stop(f"stopped: {exc}")
                return
            except Exception as exc:  # A planning bug must not leave the run hanging.
                LOG.exception("Self-motion planning failed")
                self.stop(f"stopped: planning failed ({exc})")
                return
            self._planned_end = list(points[-1])
            model = window.robot_view.model
            self._lead = model.tcp_pose(dict(zip(NAMES, points[-2])))[:3, :3] if len(points) > 2 else None
            self._ready.append((points, planned))
        if self._ready:
            self._hand_on()
        if self.running and self._future is None and not self._ready and self._wants_plan():
            self._plan_next()

    def _wants_plan(self):
        """Plan ahead: Simulate one step beyond the playing one; Execute STEPS_AHEAD (planning
        can take as long as a step runs, and a step must be in the run before the one before it
        is near its end, to be queued blended)."""
        window = self.window
        if window.simulate_mode.isChecked():
            return self._waiting or window._preview_move is not None
        seq = window.sequence
        if seq is None or seq["kind"] != KIND:
            return self.steps == 0
        return len(seq["joints"]) - seq["index"] <= STEPS_AHEAD

    def _hand_on(self):
        window = self.window
        simulating = window.simulate_mode.isChecked()
        if simulating and not self._waiting:
            return  # The step before is still playing.
        points, planned = self._ready.pop(0)
        # Later steps join the open run, whose engine checks the controller before it sends
        # (_can_run is False while a move is being sent, so a step ready then stopped the run).
        if not simulating and (window.snapshot is None or (self.steps == 0 and not window._can_run)):
            self.stop("stopped: controller not ready")
            return
        self.steps += 1
        name = f"step {self.steps}"
        self.status.setText(f"{KIND}: {name}, a free curve through {len(points)} points")
        if simulating:
            self._waiting = False
            # Eased in at the start only: the steps run on at even speed (2026-12-16; each step
            # used to start and stop gently, so the target slowed to rest at every join).
            window._start_preview(planned=planned, what=f"{KIND} {name}", ease="in" if self.steps == 1 else "none",
                                  on_done=lambda end=points[-1]: self._step_done(end))
            return
        via, seconds = [[list(q) for q in points]], [planned[0][1]]
        LOG.info("Self-motion %s: %d points, %.2f s planned at %g%%", name, len(points), seconds[0], self._speed)
        if self.steps == 1:
            window.start_moves(KIND, [name], [list(points[-1])], ["spline"], self.status, vias=via,
                               prechecked=True, first_prechecked=True, blends=[True], durations=seconds,
                               open_end=True, speed=self._speed)
            if window.sequence is None:  # Rejected: the engine said why.
                self.running = False
                self._end_planning()
                self.status.setText(f"{KIND} stopped: the first move was not sent")
                window._update_controls()
        elif not window.extend_moves(KIND, [name], [list(points[-1])], ["spline"], vias=via, blends=[True],
                                     durations=seconds):
            self.stop("stopped: the run had ended")

    def _step_done(self, end):
        """Simulate: a step's preview finished; the target is where it ended."""
        if not self.running:
            return
        self._exact = np.asarray(end, float)
        self.window._show_joint_target(list(end))
        self._waiting = True
        self._poll_planning()

    # ----- Buttons and settings -----
    def refresh_buttons(self):
        stopping = translate("UltraWindow", "Stop")
        self.start_button.setText(stopping if self.running else self.tr("Start"))
        self.start_button.setToolTip(self.tr("Stop the self-motion.") if self.running else self.tr(
            "Start the self-motion (also the Motion box button). Simulate moves the target; Execute moves the robot."))
        self.start_button.setEnabled(self.running or self.can_start())
        self.orientation.setEnabled(not self.running)
        self.tilt.setEnabled(not self.running and self.orientation.currentData() != 0)  # Free has no tilt limit.

    def move_buttons(self):
        """Buttons that move the arm (coloured red / green by the window)."""
        return [self.start_button]

    def settings(self):
        return {"SELF_MOTION_ORIENTATION": self.orientation.currentData(),
                "SELF_MOTION_TILT_LIMIT_DEG": self.tilt.value()}
