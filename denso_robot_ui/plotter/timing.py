"""Timeline of a plot: when the pen passes each track waypoint, as on the robot.

The robot moves (robot_moves) are timed with a trapezoidal speed profile along their
path: they speed up and slow down at the Acceleration setting, cruise at the drawing or
travel speed, stop exactly at the end of an unblended move (and wait a moment for the
controller and the app before the next one, unless the next move was sent ahead), and
slow down at blended joins. A free
curve that is not yet defined when the arm gets there waits for it.

Calibrated on this RC7 / VP-6242 (2026-12-03): at 10% speed lines and curves cruise at
about 80 mm/s and a queued free curve dips to about half speed at the join. Acceleration
and the pause after a stop were fitted to the Suunto logo with arcs at 50% acceleration:
measured 40.0 s at 10% and 22.0 s at 100%, model 39.9 s and 22.1 s. One drawing only, so
other drawings and settings are estimates. See PenPlotterPlan.md.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

SPEED_MM_S_PER_PERCENT = 8.0     # Tool speed per percent of external speed.
ACCEL_MM_S2_PER_PERCENT = 50.0   # Tool acceleration per percent of the acceleration setting.
STOP_PAUSE_S = 0.14              # Controller settle, MotionComp poll and next send after a stop.
BLEND_SPEED_FACTOR = 0.5         # Speed kept through a blended join (measured on free curves).
SPLINE_POINT_DEFINE_S = 0.0105   # RobSlave SetSplinePoint per point (measured 7.5–10.6 ms).


@dataclass
class Timeline:
    times: np.ndarray   # (K,) seconds from the start of the plot, non-decreasing.
    index: np.ndarray   # (K,) fractional track waypoint index at each time.
    stops: list         # Waypoint indexes where the pen comes to a full stop.
    total_s: float

    def position(self, t):
        """Fractional waypoint index at time `t`."""
        return float(np.interp(t, self.times, self.index))


def _accel(accel_percent, speed_percent):
    if not accel_percent:
        accel_percent = max(speed_percent ** 2 / 100.0, 0.5)
    return ACCEL_MM_S2_PER_PERCENT * accel_percent


def _profile(length, v_max, v_in, v_out, accel):
    """Trapezoidal (or triangular) profile over `length` mm: returns a function from
    distance to time, and the duration."""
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

    return time_at, t_up + t_cruise + t_down


def plot_timeline(track, moves, draw_speed, travel_speed, acceleration, start_index=None):
    """Timeline of `moves` (robot_moves) over `track`, at the Plot settings (percent).

    Move 0 (the joint move to the start position) starts at time 0 from waypoint
    `start_index` (default: its own target, so it takes no time)."""
    speed = max(draw_speed, travel_speed)
    accel = _accel(acceleration, speed)
    points = np.asarray(track.points, dtype=float)
    steps = np.linalg.norm(np.diff(points, axis=0), axis=1)
    distance = np.concatenate([[0.0], np.cumsum(steps)])
    times, index, stops = [0.0], [float(moves[0].point_index if start_index is None else start_index)], []
    clock = 0.0
    v_join = 0.0  # Speed carried into the current move from a blended join.
    prepared_at = {}  # Move number of a free curve -> time its points are defined.
    defining_until = 0.0
    for number, move in enumerate(moves):
        if number == 0:
            continue
        previous = moves[number - 1]
        a, b = previous.point_index, move.point_index
        # Free curves are defined one ahead: after the previous move was sent.
        if move.path == "spline" and number not in prepared_at:
            start = max(clock, defining_until)
            defining_until = start + SPLINE_POINT_DEFINE_S * len(move.points)
            prepared_at[number] = defining_until
        following = next((k for k in range(number + 1, len(moves)) if moves[k].path == "spline"), None)
        if following is not None and following not in prepared_at:
            start = max(clock, defining_until)
            defining_until = start + SPLINE_POINT_DEFINE_S * len(moves[following].points)
            prepared_at[following] = defining_until
        if move.path == "spline" and prepared_at[number] > clock and v_join == 0.0:
            clock = prepared_at[number]
            times.append(clock)
            index.append(float(a))
        v_max = SPEED_MM_S_PER_PERCENT * (draw_speed if move.drawing else travel_speed)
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
        time_at, duration = _profile(max(length, 1e-6), v_max, v_join, v_out, accel)
        for k in range(lo + 1, hi + 1):
            times.append(clock + time_at(float(distance[k] - distance[lo])))
            index.append(float(k))
        clock += duration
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
    return Timeline(times, np.asarray(index), stops, float(times[-1]))
