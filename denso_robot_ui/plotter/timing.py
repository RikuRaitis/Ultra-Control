"""Timeline of a plot: when the pen passes each track waypoint, as on the robot.

The robot moves (robot_moves) are timed with a trapezoidal speed profile along their
path: they speed up and slow down at the Acceleration setting, cruise at the drawing or
travel speed, stop exactly at the end of an unblended move (and wait a moment for the
controller and the app before the next one, unless the next move was sent ahead), and
slow down at blended joins. A free
curve that is not yet defined when the arm gets there waits for it.

Calibrated on this RC7 / VP-6242: cruise 8 mm/s per % of speed (measured); acceleration,
the blend factor fitted to 12 robot runs (2026-12-14: logo, T15, T20, T22, T23 at 10-30%),
RMS error 5%; the least time per move and the pause after a stop refitted to 21 plot_check
script runs (2026-12-17), RMS error 7%. See Project_status.md 10.1.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math

import numpy as np

SPEED_MM_S_PER_PERCENT = 8.0     # Tool speed per percent of external speed.
# Fitted to 12 robot runs on 2026-12-14 (logo, T15, T20, T22, T23 at 10-30%; Project_status 10.1):
ACCEL_MM_S2_PER_PERCENT = 55.0   # Tool acceleration per percent of the acceleration setting.
# Extra time after a full stop that was not sent ahead: the next move is sent only on MotionComp.
# 0 fitted to the plot_check script runs (2026-12-14 and 2026-12-17); the app's 0.1 s (2026-12-16,
# gear with 84 corner stops) came from its slower sending, which these constants do not model.
STOP_PAUSE_S = 0.0
BLEND_SPEED_FACTOR = 0.7         # Speed kept through a blended join.
# RobSlave SetSplinePoint per point: 7.5–10.6 ms measured 2026-12-11; refit 2026-12-15 from the
# first 20 curves of TestVectorImage (17.6 ms) and T24 (13.1 ms) to their mean.
SPLINE_POINT_DEFINE_S = 0.015
# Least time per move: RobSlave holds one move behind the running one, so a move shorter than a
# send round leaves the arm waiting (and slowing or stopping) for the next. Refitted 2026-12-17 to
# 21 plot_check script runs (logo, T7, T14, T15 wave, T24, T26, TestVectorImage, gear DXF at 150%
# with 180 short moves: 20.3 s at 10%; 5-30%). The app sent about half as fast that day (T24:
# 44.9 s against 22.3 s), so its plots were not used (0.14 / 0.19 s fitted to them 2026-12-16).
# With Corner rounding (@n) a short move takes longer (C2, 12 rounded moves).
MIN_MOVE_S = 0.095
MIN_ROUNDED_MOVE_S = 0.13
# Turning the tool: a Move L (or C) that changes the flange's orientation runs no faster than the
# controller's rotation speed, and the line waits for it (robot T25, 2026-12-15: a 45° pen turn
# took 1.57 s at 10% and 0.91 s at 20%, acceleration 20% both, with or without a 30 mm line).
# Fitted as a trapezoid in degrees: 3.03 °/s per % of speed, 18 °/s² per % of acceleration.
TURN_DEG_S_PER_PERCENT = 3.03
TURN_DEG_S2_PER_PERCENT = 18.0
# Turning about the flange axis alone (J6, VerticalHolder) runs at the same rate: robot V4,
# 2026-12-17, gear with the pen turning at 10%: J6 30 deg/s (median). A slower J6 rule fitted to V1
# was dropped: V1 most likely ran with RobSlave's internal speed left at 24.6% by a 60D0.
# Joint moves (Move P): J1-J6 speeds at 100% (deg/s). J6 measured on the robot (30 deg/s at 10% on
# the way to the start, 2026-12-14); J4 and J5 the same (2026-12-17 recordings: J4 203 deg in 7.1 s,
# J5 183 deg in 6.4 s at 10%, acceleration included; with 180 Simulate's ways to the start ran up to
# 57% long); J1-J3 an estimate that matches short joint moves. Simulate's too.
JOINT_SPEED_DEG_S = np.array([180.0, 180.0, 180.0, 300.0, 300.0, 300.0])
SPLINE_SLOTS = 20                # Free curves 1-20; the first 20 are defined before the first move,
                                 # each later one once the curve 20 before it has ended (run_engine).
JOINED_CURVES_HELD = 10          # See curve_released_after.


def curve_released_after(paths, move):
    """The move after which the number of the free curve `move` may be defined again. A curve
    that runs straight into further curves is kept until they have ended too (at most
    JOINED_CURVES_HELD of them: a long chain, as Self-motion's, must not use up all numbers):
    defining it just as the next one started raised 0x685B and stopped the plot (robot, 2026-12-31,
    five times at four joins; probably also 2026-12-10)."""
    last = move
    while last - move < JOINED_CURVES_HELD and last + 1 < len(paths) and paths[last + 1] == "spline":
        last += 1
    return last


def speed_mm_s(percent):
    """Tool speed (mm/s) at a controller speed (%), from the calibration above."""
    return SPEED_MM_S_PER_PERCENT * float(percent)


def speed_percent(mm_s):
    """Controller speed (%, 0.1–100) for a tool speed (mm/s)."""
    return round(min(max(float(mm_s) / SPEED_MM_S_PER_PERCENT, 0.1), 100.0), 3)


def accel_mm_s2(percent):
    """Tool acceleration (mm/s²) at an acceleration setting (%), from the calibration above."""
    return ACCEL_MM_S2_PER_PERCENT * float(percent)


def accel_percent(mm_s2):
    """Acceleration setting (%, 1–100) for a tool acceleration (mm/s²)."""
    return round(min(max(float(mm_s2) / ACCEL_MM_S2_PER_PERCENT, 1.0), 100.0), 3)


@dataclass
class Timeline:
    times: np.ndarray   # (K,) seconds from the start of the plot, non-decreasing.
    index: np.ndarray   # (K,) fractional track waypoint index at each time.
    stops: list         # Waypoint indexes where the pen comes to a full stop.
    total_s: float
    # Each timed move's speed profile: (first waypoint, last waypoint, Profile).
    profiles: list = field(default_factory=list)
    # Each move's planned duration (s), by move number; None for moves that take no time.
    durations: list = field(default_factory=list)
    # Defining the first SPLINE_SLOTS free curves, before the way to the start (arm still);
    # not in times / total_s, which start with the first motion (review 2026-12-14).
    define_s: float = 0.0

    def position(self, t):
        """Fractional waypoint index at time `t`."""
        return float(np.interp(t, self.times, self.index))


def run_acceleration_mm_s2(accel_percent, speed_percent):
    """Tool acceleration (mm/s²) of a run: the setting, or with 0 (Auto) the controller's
    own speed² / 100 percent."""
    return _accel(accel_percent, speed_percent)


def _accel_setting(accel_percent, speed_percent):
    """The acceleration setting (%) a run uses: 0 (Auto) is the controller's speed² / 100."""
    if not accel_percent:
        accel_percent = max(speed_percent ** 2 / 100.0, 0.5)
    return accel_percent


def _accel(accel_percent, speed_percent):
    return ACCEL_MM_S2_PER_PERCENT * _accel_setting(accel_percent, speed_percent)


def move_turns(forward, moves):
    """Degrees each Move L / Move C turns the flange's orientation, from the move before it
    (0 for joint moves and free curves). `forward(q)` maps (N, 6) joint radians to (N, 4, 4)
    flange poses (ArmKinematics.forward without a tool)."""
    joints = np.radians(np.array([np.asarray(move.joints, float)[:6] for move in moves]))
    rotations = np.asarray(forward(joints))[:, :3, :3]
    relative = np.einsum("nji,njk->nik", rotations[:-1], rotations[1:])
    cosine = np.clip((np.trace(relative, axis1=1, axis2=2) - 1.0) / 2.0, -1.0, 1.0)
    turns = np.concatenate([[0.0], np.degrees(np.arccos(cosine))])
    return [float(turn) if move.path in ("linear", "arc") else 0.0 for move, turn in zip(moves, turns)]


@dataclass
class Profile:
    """One move's trapezoidal speed profile along its `length` (mm): speeds up from `v_in` at
    `accel` over `d_up`, cruises at `v_peak` over `cruise`, slows down to `v_out`."""
    length: float
    v_in: float
    v_peak: float
    v_out: float
    accel: float
    d_up: float
    cruise: float

    def speed(self, s):
        """(speed mm/s, acceleration along the path mm/s²) at distance `s` (array) into the move."""
        s = np.clip(np.asarray(s, dtype=float), 0.0, self.length)
        up = s <= self.d_up
        down = s > self.d_up + self.cruise
        speed = np.full(s.shape, self.v_peak)
        speed[up] = np.sqrt(np.maximum(self.v_in ** 2 + 2 * self.accel * s[up], 0.0))
        speed[down] = np.sqrt(np.maximum(self.v_out ** 2 + 2 * self.accel * (self.length - s[down]), 0.0))
        along = np.zeros(s.shape)
        along[up & (self.v_peak > self.v_in)] = self.accel
        along[down & (self.v_peak > self.v_out)] = -self.accel
        return np.minimum(speed, self.v_peak), along


def _profile(length, v_max, v_in, v_out, accel):
    """Trapezoidal (or triangular) profile over `length` mm: returns a function from
    distance to time, the duration and the Profile."""
    v_max = max(v_max, 1e-6)
    v_in, v_out = min(v_in, v_max), min(v_out, v_max)
    d_up = (v_max ** 2 - v_in ** 2) / (2 * accel)
    d_down = (v_max ** 2 - v_out ** 2) / (2 * accel)
    if d_up + d_down > length:  # Never reaches v_max.
        peak = math.sqrt(max((2 * accel * length + v_in ** 2 + v_out ** 2) / 2, max(v_in, v_out) ** 2))
        v_max = peak
        d_up = max((peak ** 2 - v_in ** 2) / (2 * accel), 0.0)
        d_down = max(length - d_up, 0.0)
    cruise = max(length - d_up - d_down, 0.0)
    t_up = (v_max - v_in) / accel
    t_cruise = cruise / v_max
    t_down = max(v_max - v_out, 0.0) / accel

    def time_at(s):
        s = min(max(s, 0.0), length)
        if s <= d_up:
            return (-v_in + math.sqrt(max(v_in ** 2 + 2 * accel * s, 0.0))) / accel
        if s <= d_up + cruise:
            return t_up + (s - d_up) / v_max
        r = s - d_up - cruise
        return t_up + t_cruise + (v_max - math.sqrt(max(v_max ** 2 - 2 * accel * r, 0.0))) / accel

    return time_at, t_up + t_cruise + t_down, Profile(length, v_in, v_max, v_out, accel, d_up, cruise)


def plot_timeline(track, moves, draw_speed, travel_speed, acceleration, turns=None):
    """Timeline of `moves` (robot_moves) over `track`, at the Plot settings (percent).

    Move 0 (the joint move to the start position) starts at time 0 at its own target,
    so it takes no time. `turns` (move_turns, degrees per move) makes a move that turns
    the tool last at least as long as the controller takes to turn it."""
    speed = max(draw_speed, travel_speed)
    accel = _accel(acceleration, speed)
    turn_accel = TURN_DEG_S2_PER_PERCENT * _accel_setting(acceleration, speed)
    points = np.asarray(track.points, dtype=float)
    steps = np.linalg.norm(np.diff(points, axis=0), axis=1)
    distance = np.concatenate([[0.0], np.cumsum(steps)])
    times, index, stops = [0.0], [float(moves[0].point_index)], []
    profiles = []
    durations = [None] * len(moves)
    clock = 0.0
    v_join = 0.0  # Speed carried into the current move from a blended join.
    # Free curves: the first SPLINE_SLOTS are defined before the first move (the arm stands
    # still), each later one in the background once the curve SPLINE_SLOTS before it has ended
    # (run_engine).
    curves = [k for k, move in enumerate(moves) if move.path == "spline"]
    paths = [move.path for move in moves]
    curve_count = {move: count for count, move in enumerate(curves)}
    ended_at = {}  # Move number -> time the move ended.
    # The first SPLINE_SLOTS are defined before the run's first move (before the way to the
    # start), so the plot's clock starts with them done.
    define_s = SPLINE_POINT_DEFINE_S * sum(len(moves[k].points) for k in curves[:SPLINE_SLOTS])
    clock = defining_until = 0.0
    for number, move in enumerate(moves):
        if number == 0:
            continue
        previous = moves[number - 1]
        a, b = previous.point_index, move.point_index
        if move.path == "spline":
            count = curve_count[number]
            if count >= SPLINE_SLOTS:
                freed = ended_at.get(curve_released_after(paths, curves[count - SPLINE_SLOTS]), clock)
                defining_until = max(defining_until, freed) + SPLINE_POINT_DEFINE_S * len(move.points)
            if defining_until > clock and v_join == 0.0:
                clock = defining_until
                times.append(clock)
                index.append(float(a))
        percent = draw_speed if move.drawing else travel_speed
        v_max = SPEED_MM_S_PER_PERCENT * percent
        blended = bool(move.blend) and number + 1 < len(moves)
        if blended:
            next_speed = SPEED_MM_S_PER_PERCENT * (draw_speed if moves[number + 1].drawing else travel_speed)
            v_out = BLEND_SPEED_FACTOR * min(v_max, next_speed)
        else:
            v_out = 0.0
        lo, hi = (a, b) if b >= a else (b, a)
        length = float(distance[hi] - distance[lo])
        if length <= 0 and move.path == "joint":
            continue
        time_at, duration, profile = _profile(max(length, 1e-6), v_max, v_join, v_out, accel)
        least = MIN_ROUNDED_MOVE_S if move.blend is not True and move.blend else MIN_MOVE_S
        if move.path == "joint":  # Lift pen to change arm configuration: as long as its slowest joint needs.
            change = np.abs(np.subtract(move.joints[:6], previous.joints[:6]))
            least = max(least, float((change / (JOINT_SPEED_DEG_S * percent / 100.0)).max()))
        turn = turns[number] if turns is not None else 0.0
        if turn > 1e-3:  # The tool's turn, as its own trapezoid; blended ends keep turning.
            rate = TURN_DEG_S_PER_PERCENT * percent
            least = max(least, _profile(turn, rate, rate if v_join > 0 else 0.0, rate if blended else 0.0,
                                        turn_accel)[1])
        if duration < least:  # The same profile, slower: every speed / scale, accelerations / scale².
            scale = least / duration
            time_at = (lambda f, k: lambda s: f(s) * k)(time_at, scale)
            duration = least
            profile = Profile(profile.length, profile.v_in / scale, profile.v_peak / scale, profile.v_out / scale,
                              profile.accel / scale ** 2, profile.d_up, profile.cruise)
            v_out = profile.v_out
        profiles.append((lo, hi, profile))
        durations[number] = duration
        for k in range(lo + 1, hi + 1):
            times.append(clock + time_at(float(distance[k] - distance[lo])))
            index.append(float(k))
        clock += duration
        ended_at[number] = clock
        if blended:
            v_join = v_out
        else:
            v_join = 0.0
            stops.append(b)
            if not getattr(move, "ahead", False):  # Sent ahead: the arm starts it at once.
                clock += STOP_PAUSE_S
            times.append(clock)
            index.append(float(b))
    times = np.maximum.accumulate(np.asarray(times))
    return Timeline(times, np.asarray(index), stops, float(times[-1]), profiles, durations, define_s)


CURVATURE_WINDOW_MM = 1.0  # Curvature from the path this far either side of each point.


def path_acceleration(track, timeline, points, index):
    """Acceleration of the pen (mm/s², model) at each of `points` (display_path: the path as
    drawn, `index` its fractional waypoint indexes): along the path from the speed profile
    (speeding up and slowing down) and across it in bends (speed² × curvature), combined.
    Full stops and pauses count as zero. It is the timing model's estimate, not measured."""
    points = np.asarray(points, dtype=float)
    index = np.asarray(index, dtype=float)
    track_points = np.asarray(track.points, dtype=float)
    distance = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(track_points, axis=0), axis=1))])
    at = np.interp(index, np.arange(len(distance)), distance)
    speed, along = np.zeros(len(points)), np.zeros(len(points))
    for lo, hi, profile in timeline.profiles:
        inside = (index >= lo) & (index <= hi)
        if inside.any():
            speed[inside], along[inside] = profile.speed(at[inside] - distance[lo])
    # Curvature: the circle through the points CURVATURE_WINDOW_MM before and after each one.
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))])
    before = np.column_stack([np.interp(np.maximum(s - CURVATURE_WINDOW_MM, 0.0), s, points[:, k]) for k in range(3)])
    after = np.column_stack([np.interp(np.minimum(s + CURVATURE_WINDOW_MM, s[-1]), s, points[:, k]) for k in range(3)])
    a, b, c = before - points, after - points, after - before
    lengths = np.linalg.norm(a, axis=1) * np.linalg.norm(b, axis=1) * np.linalg.norm(c, axis=1)
    curvature = np.where(lengths > 1e-12, 2 * np.linalg.norm(np.cross(a, b), axis=1) / np.maximum(lengths, 1e-12), 0.0)
    return np.hypot(along, speed ** 2 * curvature)
