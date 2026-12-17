"""Plot timeline: speeds, acceleration, stops and free-curve waits, as the simulation plays them."""
import math
import unittest
from unittest.mock import patch

import numpy as np

from denso_robot_ui.plotter import timing
from denso_robot_ui.plotter.timing import _profile, path_acceleration, plot_timeline
from denso_robot_ui.plotter.track import build_track, robot_moves
from denso_robot_ui.plotter.solve import TrackSolution


def solved(track):
    joints = np.arange(len(track.points) * 6, dtype=float).reshape(-1, 6) * 0.01
    return TrackSolution(joints, np.ones(len(joints), bool), np.zeros(len(joints), bool), [])


SQUARE = np.array([[0, 0, 0], [40, 0, 0], [40, 40, 0], [0, 40, 0], [0, 0, 0]], float) + [300, 0, 50]


class ProfileTests(unittest.TestCase):
    def test_trapezoid_and_triangle(self):
        time_at, duration, _ = _profile(100.0, 80.0, 0.0, 0.0, 1000.0)
        # 0.08 s up and down (3.2 mm each), the rest at 80 mm/s.
        self.assertAlmostEqual(duration, 2 * 0.08 + (100 - 6.4) / 80, places=6)
        self.assertAlmostEqual(time_at(100.0), duration, places=6)
        self.assertAlmostEqual(time_at(50.0), duration / 2, places=6)
        time_at, duration, _ = _profile(1.0, 800.0, 0.0, 0.0, 1000.0)  # Never reaches 800 mm/s.
        self.assertAlmostEqual(duration, 2 * math.sqrt(1.0 / 1000.0), places=6)
        times = [time_at(s) for s in np.linspace(0, 1, 11)]
        self.assertTrue(all(b >= a for a, b in zip(times, times[1:])))


class AccelerationTests(unittest.TestCase):
    def test_straight_line_speeds_up_cruises_and_slows_down(self):
        line = np.array([[0, 0, 0], [100, 0, 0]], float) + [300, 0, 50]
        track = build_track([line], [0, 0, 1], 30, 5)
        moves = robot_moves(track, solved(track))
        timeline = plot_timeline(track, moves, 10, 10, 20)  # 80 mm/s, 20% acceleration.
        accel = timing.accel_mm_s2(20)
        drawn = np.flatnonzero(track.down)
        index = np.linspace(drawn[0] - 1, drawn[-1], 2001)
        points = np.array([np.interp(index, np.arange(len(track.points)), track.points[:, k]) for k in range(3)]).T
        acceleration = path_acceleration(track, timeline, points, index)
        x = points[:, 0] - 300
        self.assertAlmostEqual(acceleration[(x > 0.5) & (x < 3.0)].max(), accel, delta=1.0)  # Speeding up.
        self.assertLess(acceleration[(x > 10) & (x < 90)].max(), 1e-6)  # Cruising.
        self.assertAlmostEqual(acceleration[(x > 97) & (x < 99.5)].max(), accel, delta=1.0)  # Slowing down.

    def test_circle_at_constant_speed_is_speed_squared_over_radius(self):
        from denso_robot_ui.plotter.track import display_path
        angles = np.linspace(0, 2 * np.pi, 400)
        circle = np.c_[300 + 20 * np.cos(angles), 20 * np.sin(angles), np.full(400, 50.0)]
        track = build_track([circle], [0, 0, 1], 30, 5, splines=True)  # One free curve.
        moves = robot_moves(track, solved(track), continuous=True)
        timeline = plot_timeline(track, moves, 10, 10, 100)
        points, index = display_path(track, moves)
        acceleration = path_acceleration(track, timeline, points, index)
        curve = next(p for lo, hi, p in timeline.profiles if track.down[hi] and p.cruise > 50)
        cruising = np.abs(np.linalg.norm(points[:, :2] - [300, 0], axis=1) - 20) < 0.5
        cruising &= acceleration > 0
        median = np.median(acceleration[cruising])
        self.assertAlmostEqual(median, curve.v_peak ** 2 / 20.0, delta=0.05 * curve.v_peak ** 2 / 20.0)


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
        # Stops whose next move was sent ahead cost no app pause (a pause of its own here).
        with patch.object(timing, "STOP_PAUSE_S", 0.14):
            timeline = plot_timeline(track, moves, 100, 100, 100)
            for move in moves:
                move.ahead = False
            waiting = plot_timeline(track, moves, 100, 100, 100)
        ahead = sum(1 for m in robot_moves(track, solved(track)) if m.ahead)
        self.assertEqual(ahead, 6)  # Approach, pen down and the end of the line, twice.
        self.assertAlmostEqual(waiting.total_s - timeline.total_s, ahead * 0.14, places=6)

    def test_position_follows_the_times(self):
        track = build_track([SQUARE], [0, 0, 1], 30, 5)
        timeline = plot_timeline(track, robot_moves(track, solved(track)), 10, 10, 50)
        self.assertEqual(timeline.position(0.0), timeline.index[0])
        self.assertEqual(timeline.position(timeline.total_s + 5), len(track.points) - 1)
        middle = timeline.position(timeline.total_s / 2)
        self.assertTrue(0 < middle < len(track.points) - 1)

    def test_free_curves_are_defined_before_the_first_move(self):
        """The first SPLINE_SLOTS curves are defined before the first move, with the arm still;
        a later one only once the curve SPLINE_SLOTS before it has ended, and the arm waits."""
        from types import SimpleNamespace
        track = SimpleNamespace(points=np.column_stack([np.arange(401.0), np.zeros(401), np.zeros(401)]))

        def move(path, end, points=0):
            return SimpleNamespace(path=path, point_index=end, points=[[0.0] * 6] * points, drawing=True,
                                   blend=False, ahead=False)
        # A long first curve (300 mm, 3 points), then 1 mm lines and curves of 50, 50 and 150 points.
        moves = [move("joint", 0), move("spline", 300, 3), move("linear", 301), move("spline", 302, 50),
                 move("linear", 303), move("spline", 304, 50), move("linear", 305), move("spline", 306, 150)]
        original, slots = timing.SPLINE_POINT_DEFINE_S, timing.SPLINE_SLOTS
        try:
            timing.SPLINE_POINT_DEFINE_S = 0.0
            free = plot_timeline(track, moves, 10, 10, 100).total_s
            timing.SPLINE_POINT_DEFINE_S = 0.01
            upfront = plot_timeline(track, moves, 10, 10, 100)
            timing.SPLINE_SLOTS = 3
            three = plot_timeline(track, moves, 10, 10, 100).total_s
        finally:
            timing.SPLINE_POINT_DEFINE_S, timing.SPLINE_SLOTS = original, slots
        self.assertGreaterEqual(timing.SPLINE_SLOTS, 4)
        # All four curves (253 points) before the first move (before the way to the start),
        # so not in the plot's time but reported apart; nothing later.
        self.assertAlmostEqual(upfront.define_s, 2.53, places=6)
        self.assertAlmostEqual(upfront.total_s, free, places=6)
        # With three numbers, curve 4 (1.5 s) is defined only once curve 1 has ended (about
        # 3.8 s), so the arm, there soon after, waits for it.
        self.assertGreater(three - free, 0.2)


class TurnTests(unittest.TestCase):
    """Tool turns: every turn, also about the flange's own axis (J6 alone, VerticalHolder), at
    TURN_DEG_S_PER_PERCENT (robot V4, 2026-12-17: J6 30 deg/s at 10%)."""

    @staticmethod
    def forward(q):
        """A toy wrist: J4 about the base x axis, then J6 about the flange's z axis."""
        poses = np.repeat(np.eye(4)[None], len(q), axis=0)
        for n, (j4, j6) in enumerate(zip(q[:, 3], q[:, 5])):
            c4, s4, c6, s6 = math.cos(j4), math.sin(j4), math.cos(j6), math.sin(j6)
            poses[n, :3, :3] = np.array([[1, 0, 0], [0, c4, -s4], [0, s4, c4]]) @ \
                np.array([[c6, -s6, 0], [s6, c6, 0], [0, 0, 1]])
        return poses

    def test_turns_count_linear_and_arc_moves_only(self):
        from types import SimpleNamespace
        moves = [SimpleNamespace(path=path, joints=joints) for path, joints in (
            ("joint", [0, 0, 0, 0, 0, 0]), ("linear", [0, 0, 0, 0, 0, 10]),  # J6 alone.
            ("linear", [0, 0, 0, 10, 0, 10]),  # J4 alone.
            ("spline", [0, 0, 0, 10, 0, 40]))]  # Free curves never count.
        turns = timing.move_turns(self.forward, moves)
        self.assertEqual(turns[0], 0.0)
        self.assertAlmostEqual(turns[1], 10.0, places=6)
        self.assertAlmostEqual(turns[2], 10.0, places=6)
        self.assertEqual(turns[3], 0.0)

    def test_a_turn_on_the_spot_takes_its_trapezoid(self):
        from types import SimpleNamespace
        track = SimpleNamespace(points=np.zeros((3, 3)))
        moves = [SimpleNamespace(path="joint", point_index=0, drawing=True, blend=False, ahead=False),
                 SimpleNamespace(path="linear", point_index=1, drawing=True, blend=False, ahead=False),
                 SimpleNamespace(path="linear", point_index=2, drawing=True, blend=False, ahead=False)]
        turned = plot_timeline(track, moves, 10, 10, 10, turns=[0.0, 9.0, 0.0]).durations[1]
        rate, accel = timing.TURN_DEG_S_PER_PERCENT * 10, timing.TURN_DEG_S2_PER_PERCENT * 10
        expected = 9.0 / rate + rate / accel if rate ** 2 / accel < 9.0 else 2 * math.sqrt(9.0 / accel)
        self.assertAlmostEqual(turned, expected, places=6)


if __name__ == "__main__":
    unittest.main()
