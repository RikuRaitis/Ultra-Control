"""Plot timeline: speeds, acceleration, stops and free-curve waits, as the simulation plays them."""
import math
import unittest

import numpy as np

from denso_robot_ui.plotter import timing
from denso_robot_ui.plotter.timing import _profile, plot_timeline
from denso_robot_ui.plotter.track import TrackSolution, build_track, robot_moves


def solved(track):
    joints = np.arange(len(track.points) * 6, dtype=float).reshape(-1, 6) * 0.01
    return TrackSolution(joints, np.ones(len(joints), bool), np.zeros(len(joints), bool), [])


SQUARE = np.array([[0, 0, 0], [40, 0, 0], [40, 40, 0], [0, 40, 0], [0, 0, 0]], float) + [300, 0, 50]


class ProfileTests(unittest.TestCase):
    def test_trapezoid_and_triangle(self):
        time_at, duration = _profile(100.0, 80.0, 0.0, 0.0, 1000.0)
        # 0.08 s up and down (3.2 mm each), the rest at 80 mm/s.
        self.assertAlmostEqual(duration, 2 * 0.08 + (100 - 6.4) / 80, places=6)
        self.assertAlmostEqual(time_at(100.0), duration, places=6)
        self.assertAlmostEqual(time_at(50.0), duration / 2, places=6)
        time_at, duration = _profile(1.0, 800.0, 0.0, 0.0, 1000.0)  # Never reaches 800 mm/s.
        self.assertAlmostEqual(duration, 2 * math.sqrt(1.0 / 1000.0), places=6)
        times = [time_at(s) for s in np.linspace(0, 1, 11)]
        self.assertTrue(all(b >= a for a, b in zip(times, times[1:])))


class TimelineTests(unittest.TestCase):
    def test_square_stops_at_every_corner_and_pen_change(self):
        track = build_track([SQUARE], [0, 0, 1], 30, 5)
        moves = robot_moves(track, solved(track), continuous=True)
        timeline = plot_timeline(track, moves, 10, 10, 50)
        self.assertEqual(len(timeline.stops), len(moves) - 1)  # Every move ends in a full stop.
        self.assertEqual(timeline.index[-1], len(track.points) - 1)
        self.assertTrue((np.diff(timeline.times) >= 0).all())
        drawn = 160.0 / (timing.SPEED_MM_S_PER_PERCENT * 10)
        self.assertGreater(timeline.total_s, drawn + len(timeline.stops) * timing.STOP_PAUSE_S)
        # Faster settings, shorter plot; a slower drawing speed only slows the drawing.
        self.assertLess(plot_timeline(track, moves, 50, 50, 50).total_s, timeline.total_s)
        slow_draw = plot_timeline(track, moves, 5, 10, 50).total_s
        self.assertAlmostEqual(slow_draw - timeline.total_s, drawn, delta=0.3)

    def test_free_curve_is_one_smooth_move(self):
        circle = np.c_[300 + 20 * np.cos(np.linspace(0, 2 * np.pi, 200)),
                       20 * np.sin(np.linspace(0, 2 * np.pi, 200)), np.full(200, 50.0)]
        curves = build_track([circle], [0, 0, 1], 30, 5, splines=True)
        lines = build_track([circle], [0, 0, 1], 30, 5)
        with_curve = plot_timeline(curves, robot_moves(curves, solved(curves), continuous=True), 10, 10, 50)
        with_lines = plot_timeline(lines, robot_moves(lines, solved(lines), continuous=False), 10, 10, 50)
        self.assertLess(len(with_curve.stops), 6)  # Down, the curve, up, travel, end.
        self.assertLess(with_curve.total_s, with_lines.total_s)  # No stop between the pieces.

    def test_pen_changes_flow_without_the_app_pause(self):
        first = np.array([[0, 0, 0], [40, 0, 0]], float) + [300, 0, 50]
        second = np.array([[0, 30, 0], [40, 30, 0]], float) + [300, 0, 50]
        track = build_track([first, second], [0, 0, 1], 30, 5)
        moves = robot_moves(track, solved(track))
        timeline = plot_timeline(track, moves, 100, 100, 100)
        # Lift and travel pass through in the air, so they are not stops.
        lift, travel = (m for m in moves if m.label.startswith("pen up"))
        self.assertNotIn(lift.point_index, timeline.stops)
        self.assertNotIn(travel.point_index, timeline.stops)
        # Stops whose next move was sent ahead cost no app pause.
        for move in moves:
            move.ahead = False
        waiting = plot_timeline(track, moves, 100, 100, 100)
        ahead = sum(1 for m in robot_moves(track, solved(track)) if m.ahead)
        self.assertEqual(ahead, 6)  # Approach, pen down and the end of the line, twice.
        self.assertAlmostEqual(waiting.total_s - timeline.total_s, ahead * timing.STOP_PAUSE_S, places=6)

    def test_position_follows_the_times(self):
        track = build_track([SQUARE], [0, 0, 1], 30, 5)
        timeline = plot_timeline(track, robot_moves(track, solved(track)), 10, 10, 50)
        self.assertEqual(timeline.position(0.0), timeline.index[0])
        self.assertEqual(timeline.position(timeline.total_s + 5), len(track.points) - 1)
        middle = timeline.position(timeline.total_s / 2)
        self.assertTrue(0 < middle < len(track.points) - 1)


if __name__ == "__main__":
    unittest.main()
