"""Free curves (Move S): grouping a track's line moves between sharp corners, and the
RobSlave spline protocol (ClrSplinePoint / SetSplinePoint / Move S)."""
import math
import os
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import numpy as np

from denso_robot_ui.plotter.track import (MAX_SPLINE_POINTS, TrackSolution, build_track, corners,
                                          robot_moves)
from denso_robot_ui.robot.denso_client import DensoRobotClient
from denso_robot_ui.robot.motion import MotionRejected, MotionUncertain
from denso_robot_ui.tests.test_arcs import FakeRobSlave, circle_points


def solved(track):
    joints = np.arange(len(track.points) * 6, dtype=float).reshape(-1, 6) * 0.01
    return TrackSolution(joints, np.ones(len(joints), bool), np.zeros(len(joints), bool), [])


class SplineTrackTests(unittest.TestCase):
    def test_a_smooth_line_becomes_one_free_curve_through_every_waypoint(self):
        track = build_track([circle_points(15, 120, (300.0, 0.0, 50.0))], [0, 0, 1], 30, 5, splines=True)
        solution = solved(track)
        moves = robot_moves(track, solution, continuous=True)
        curves = [m for m in moves if m.path == "spline"]
        self.assertEqual(len(curves), 1)
        curve = curves[0]
        start = moves[moves.index(curve) - 1]
        self.assertEqual(start.label.split(",")[0], "pen down")
        self.assertEqual(curve.spline_start, start.point_index)
        np.testing.assert_allclose(curve.points, solution.joints[start.point_index:curve.point_index + 1])
        self.assertEqual(curve.joints, curve.points[-1])
        self.assertTrue(curve.drawing)
        self.assertFalse(curve.blend)  # The pen lifts next: a full stop.
        self.assertTrue(track.curve[curve.point_index])
        # Without free curves the same circle is many line moves.
        lines = build_track([circle_points(15, 120, (300.0, 0.0, 50.0))], [0, 0, 1], 30, 5)
        self.assertGreater(sum(m.path == "linear" for m in robot_moves(lines, solved(lines))), 10)

    def test_corners_are_found_on_the_drawing_not_on_tight_curves(self):
        self.assertEqual(corners(circle_points(15, 400), 40), [])
        self.assertEqual(corners(circle_points(2, 200), 40), [])  # A 2 mm radius is a curve.
        # A 90° corner drawn as three short segments counts once.
        rounded = np.array([[-20, 0, 0], [0, 0, 0], [0.2, 0.05, 0], [0.25, 0.25, 0], [0.25, 20, 0]], float)
        self.assertEqual(len(corners(rounded, 40)), 1)
        square = np.array([[0, 0, 0], [20, 0, 0], [20, 20, 0], [0, 20, 0], [0, 0, 0]], float)
        self.assertEqual(corners(square, 40), [1, 2, 3])
        self.assertEqual(corners(square, 95), [])

    def test_straight_sides_between_corners_stay_lines(self):
        square = np.array([[0, 0, 0], [20, 0, 0], [20, 20, 0], [0, 20, 0], [0, 0, 0]], float) + [300, 0, 50]
        track = build_track([square], [0, 0, 1], 30, 5, splines=True)
        moves = robot_moves(track, solved(track))
        self.assertEqual([m.path for m in moves if m.drawing][1:], ["linear"] * 4)
        # A wavy side between two 90° corners is one free curve.
        wave = np.array([[x, 3 * math.sin(x * math.pi / 20), 0] for x in np.linspace(0, 40, 200)])
        shape = np.vstack([[[0, -20, 0]], wave, [[40, 20, 0]]]) + [300, 0, 50]  # Corners of 65° and 115°.
        track = build_track([shape], [0, 0, 1], 30, 5, splines=True)
        moves = robot_moves(track, solved(track))
        self.assertEqual([m.path for m in moves if m.drawing][1:], ["linear", "spline", "linear"])

    def test_long_curves_are_split_within_the_point_limit_and_flow_on(self):
        track = build_track([circle_points(100, 600, (300.0, 0.0, 50.0))], [0, 0, 1], 30, 5, splines=True)
        moves = robot_moves(track, solved(track), continuous=True)
        curves = [m for m in moves if m.path == "spline"]
        self.assertGreater(len(curves), 1)
        self.assertTrue(all(len(m.points) <= MAX_SPLINE_POINTS for m in curves))
        sizes = [len(m.points) for m in curves]
        self.assertLessEqual(max(sizes) - min(sizes), 1)  # Split evenly.
        for first, second in zip(curves, curves[1:]):
            self.assertEqual(first.points[-1], second.points[0])
        self.assertEqual([m.blend for m in curves], [True] * (len(curves) - 1) + [False])


class SplineClientTests(unittest.TestCase):
    def setUp(self):
        self.patch = patch("denso_robot_ui.robot.denso_client.RC7Client")
        self.wire = self.patch.start().return_value
        self.addCleanup(self.patch.stop)
        self.wire.gettimeout.return_value = 3.0
        self.values = {"@CURRENT_ANGLE": [-80., -31., 83., 14., 66., 140., 0., 0.],
                       "@CURRENT_POSITION": [0.] * 6 + [5.], "@SERVO_ON": 1, "@STATUS": 3, "@EXTSPEED": 10.,
                       "@MODE": 4, "@AUTO_ENABLE": 1, "@PROTECTIVE_STOP": 1}
        self.robslave = FakeRobSlave(self.values)
        self.values["J4"] = [0.0] * 6
        for name in ("robot_getvariable", "controller_getvariable", "task_getvariable"):
            getattr(self.wire, name).side_effect = lambda owner, name, option: name
        self.wire.variable_getvalue.side_effect = lambda handle: self.values[handle]
        self.wire.variable_putvalue.side_effect = self.robslave.put
        self.comp = 1
        self.wire.robot_execute.side_effect = lambda robot, command, param=None: (
            self.comp if command == "MotionComp" else None)
        self.client = DensoRobotClient()
        self.client.connect("fake", 5007)
        start = np.array(self.values["@CURRENT_ANGLE"][:6])
        self.points = [(start + [0.1 * k, 0.05 * k, 0, 0, 0, 0]).tolist() for k in range(8)]

    def commands(self):
        return [v for h, v in self.robslave.writes if h == "T0"]

    def test_free_curve_is_defined_then_run_with_move_s(self):
        self.assertIn("Spline", self.client.move_joints(self.points[-1], 10., path="spline", via=self.points))
        self.wire.robot_move.assert_not_called()
        commands = self.commands()
        self.assertEqual(commands[0], [10007, 1, 0, 0, 0, 0, 0, 0, 0, -1])
        self.assertEqual(commands[1:-1], [[10008, 1, 2, 4, 0, 0, 0, 0, 0, -1]] * len(self.points))
        defined = [v for h, v in self.robslave.writes if h == "J4"]
        np.testing.assert_allclose(defined, self.points, atol=1e-4)
        # Move S, path @0, curve 1, do not wait, keep the speed.
        self.assertEqual(commands[-1], [1003, 0, 0, 1, 0, 0, 0, 1, 0, -1])
        self.assertTrue(self.client._motion_active)

    def test_prepared_curve_is_not_defined_again_and_curves_rotate(self):
        self.assertEqual(self.client.prepare_spline(self.points), 1)
        count = len(self.commands())
        self.client.move_joints(self.points[-1], 10., path="spline", via=self.points, share=50)
        self.assertEqual(len(self.commands()), count + 1)
        self.assertEqual(self.commands()[-1], [1003, 0, 0, 1, 0, 0, 0, 1, 50, -1])
        # The next curves (defined while the first runs) take curves 2, 3, then 1 again.
        following = [(np.array(p) + [0.8, 0.4, 0, 0, 0, 0]).tolist() for p in self.points]
        self.assertEqual(self.client.prepare_spline(following), 2)
        self.assertEqual(self.client.prepare_spline(self.points[::-1]), 3)
        self.assertEqual(self.client.prepare_spline(following[::-1]), 1)
        self.comp = 0
        self.client.queue_move(following[-1], self.points[-1], 10., path="spline", via=following, blend=True)
        self.assertEqual(self.commands()[-1], [1003, 0, -1, 2, 0, 0, 0, 1, 0, -1])

    def test_closed_curve_ends_where_it_starts(self):
        closed = self.points + self.points[-2::-1]  # Out and back: ends on its start.
        self.client.move_joints(closed[-1], 10., path="spline", via=closed)
        self.assertEqual(self.commands()[-1][0], 1003)
        with self.assertRaises(MotionRejected):  # Other paths still refuse a zero-length move.
            self.client.QUEUE_WAIT_S = 0.05
            self.client.queue_move(closed[-1], closed[-1], 10., path="linear")

    def test_bad_curves_are_rejected_before_anything_is_written(self):
        too_many = [(np.array(self.points[0]) + [0.01 * k, 0, 0, 0, 0, 0]).tolist() for k in range(201)]
        elsewhere = [(np.array(p) + [5, 0, 0, 0, 0, 0]).tolist() for p in self.points]
        for points, target in ((too_many, too_many[-1]), (elsewhere, elsewhere[-1]), (self.points, self.points[3])):
            with self.assertRaises(MotionRejected):
                self.client.move_joints(target, 10., path="spline", via=points)
        with self.assertRaises(MotionRejected):
            self.client.move_joints(self.points[-1], 10., path="spline")
        self.assertEqual(self.commands(), [])

    def test_robslave_that_stops_taking_commands_is_uncertain(self):
        self.robslave.hold = True  # Like a controller error: RobSlave no longer takes commands.
        self.client.QUEUE_WAIT_S = 0.05
        with self.assertRaises(MotionUncertain):
            self.client.prepare_spline(self.points)
        self.assertTrue(self.client._motion_uncertain)


if __name__ == "__main__":
    unittest.main()
