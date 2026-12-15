"""Generate picks the pen angle about the pen's own axis with the least wrist travel,
independent of where the arm is."""
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from denso_robot_ui.plotter import solve as solve_module
from denso_robot_ui.plotter.solve import (PEN_ANGLES_DEG, TrackSolution, pen_orientation, solve_track_best,
                                          wrist_travel_deg)

ANGLES = (0.0, 90.0, 180.0, 270.0)


def angle_of(orientation):
    """The pen angle a pen_orientation(0, down, angle) rotation was built with."""
    reference = orientation[:, 1]
    return float(np.degrees(np.arctan2(-reference[1], reference[0])) % 360)


def result(reachable, wrist_step, nan=False):
    joints = np.zeros((3, 6))
    joints[:, 4] = np.arange(3) * wrist_step
    if nan:
        joints[1:] = np.nan
    ok = np.full(3, reachable)
    return TrackSolution(joints, ok, ~ok, [] if reachable else ["problem"])


class FakeSolver:
    """solve_track stand-in: `works` maps a pen angle to (screen reachable, full reachable, wrist step)."""

    def __init__(self, works):
        self.works = works
        self.calls = []

    def __call__(self, model, track, seed, *args, orientation=None, screen=False, fail_fast=False, **kwargs):
        angle = round(angle_of(orientation))
        self.calls.append((angle, screen))
        screened, full, step = self.works.get(angle, (False, False, 0.0))
        reachable = screened if screen else full
        return result(reachable, step, nan=not reachable)


class PenAngleTests(unittest.TestCase):
    def search(self, works, **kwargs):
        solver = FakeSolver(works)
        track = SimpleNamespace(points=np.array([[300.0, 0.0, 100.0]]))

        def start_pose(model, point, orientation, *args):
            return np.array([0.0, 0.0, 90.0, 0.0, -60.0, angle_of(orientation)])
        with patch.object(solve_module, "solve_track", solver), \
                patch.object(solve_module, "_start_pose", start_pose):
            solution = solve_track_best(None, track, None, 0, (0.0, 0.0, -1.0), None,
                                        angles=ANGLES, wrists=(-60.0,), **kwargs)
        return solution, solver.calls

    def test_angles_cover_a_full_turn(self):
        self.assertEqual(PEN_ANGLES_DEG[:3], (0.0, 15.0, 30.0))
        self.assertEqual(len(PEN_ANGLES_DEG), 24)

    def test_orientation_points_the_pen_and_turns_about_it(self):
        down = np.array([0.0, 0.0, -1.0])
        for axis in range(3):
            for angle in (0.0, 45.0, 200.0):
                rotation = pen_orientation(axis, down, angle)
                np.testing.assert_allclose(rotation @ rotation.T, np.eye(3), atol=1e-12)
                self.assertAlmostEqual(np.linalg.det(rotation), 1.0)
                np.testing.assert_allclose(rotation[:, axis], down, atol=1e-12)
        self.assertAlmostEqual(angle_of(pen_orientation(0, down, 200.0)), 200.0)

    def test_least_wrist_travel_wins_not_the_first_that_works(self):
        works = {0: (True, True, 50.0), 90: (True, True, 10.0), 180: (True, True, 30.0)}
        solution, calls = self.search(works)
        self.assertEqual(solution.pen_angle_deg, 90.0)
        self.assertEqual(solution.wrist_travel_deg, 20.0)
        self.assertEqual(calls[-1], (90, False))  # Only the best is solved in full.

    def test_every_other_angle_first_then_neighbours_of_working_ones(self):
        _, calls = self.search({180: (True, True, 5.0)})
        screened = [angle for angle, screen in calls if screen]
        self.assertEqual(screened, [0, 180, 90, 270])
        _, calls = self.search({})
        self.assertEqual([angle for angle, screen in calls if screen], [0, 180])

    def test_collision_check_failure_tries_the_next_best(self):
        def check(solution):
            if solution.pen_angle_deg == 90.0:
                solution.ok[1], solution.failed[1] = False, True
            return True
        works = {90: (True, True, 10.0), 180: (True, True, 30.0)}
        solution, _ = self.search(works, check=check)
        self.assertEqual(solution.pen_angle_deg, 180.0)

        def check_fails_all(solution):
            solution.ok[1], solution.failed[1] = False, True
            return True
        solution, _ = self.search({0: (True, True, 20.0), 90: (True, True, 10.0)}, check=check_fails_all)
        self.assertEqual(solution.pen_angle_deg, 90.0)  # Only the check failed: the best one's report is kept.
        self.assertFalse(solution.reachable)

    def test_nothing_works_reports_the_first_angle_in_full(self):
        solution, calls = self.search({})
        self.assertFalse(solution.reachable)
        self.assertEqual(solution.pen_angle_deg, 0.0)
        self.assertEqual(calls[-1], (0, False))

    def test_cancel(self):
        solution, calls = self.search({}, cancelled=lambda: True)
        self.assertIsNone(solution)
        self.assertEqual(calls, [])

    def test_wrist_travel_skips_unsolved_rows(self):
        joints = np.zeros((4, 6))
        joints[:, 3:] = [[0, 0, 0], [10, -5, 0], [np.nan] * 3, [10, -5, 20]]
        joints[2, :] = np.nan
        self.assertEqual(wrist_travel_deg(joints), 35.0)


if __name__ == "__main__":
    unittest.main()


class PenTurnTests(unittest.TestCase):
    # Let the pen angle change: the pen-axis solve and the pen angle of a pose.

    @classmethod
    def setUpClass(cls):
        from pathlib import Path
        from denso_robot_ui.ui.robot_model import VP6242Model
        cls.model = VP6242Model(Path(__file__).resolve().parents[1] / "model" / "vp6242.urdf")

    def test_pen_angle_of_a_pen_orientation(self):
        from denso_robot_ui.plotter.solve import pen_angle_deg
        down = np.array([0.0, 0.0, -1.0])
        for axis in (0, 1, 2):
            for angle in (0.0, 75.0, 330.0):
                self.assertAlmostEqual(pen_angle_deg(pen_orientation(axis, down, angle), axis, down), angle, places=6)

    def test_pen_axis_solve_keeps_the_pen_down_and_turns_little(self):
        from denso_robot_ui.plotter.solve import _solve_pen_axis, pen_angle_deg
        down, offset = np.array([0.0, 0.0, -1.0]), np.array([0.05, 0.0, 0.01])
        seed = np.array([0.0, 30.0, 100.0, 0.0, -40.0, 0.0])
        pose = self.model.kinematics.forward(np.radians(seed)[None, :])[0]
        tip = pose[:3, 3] + pose[:3, :3] @ offset
        joints, position_error, axis_error = _solve_pen_axis(self.model, seed, tip + [0.0, 0.0, -0.01], offset, 0,
                                                             down)
        self.assertLess(position_error, 1e-5)
        self.assertLess(axis_error, 0.05)
        turned = self.model.kinematics.forward(np.radians(joints)[None, :])[0, :3, :3]
        self.assertAlmostEqual(abs(turned[:, 0] @ down), 1.0, places=6)


class BalancedCornerTurnTests(unittest.TestCase):
    """Rotate pen along line round a closed outline (TestVectorImage, 2026-12-15): turning
    the same way at every 90° corner added up to 360°+ and ran J4 out of range."""

    def square_track(self, loops=1):
        from denso_robot_ui.plotter.solve import along_line_track
        from denso_robot_ui.plotter.track import build_track
        corners = [(0, 0), (20, 0), (20, 20), (0, 20)] * loops + [(0, 0)]
        stroke = np.array([(x, y, 0.0) for x, y in corners], float)
        track = build_track([stroke], np.array([0.0, 0.0, 1.0]), 5.0, 5.0)
        return along_line_track(track, 0, np.array([0.0, 0.0, -1.0]), 30.0)

    def test_a_closed_square_keeps_the_pen_within_one_corner_turn(self):
        angles = self.square_track(loops=3).pen_angle
        self.assertLessEqual(np.ptp(angles), 90.0 + 1e-6)  # Was 3 × 360° turned one way.

    def test_short_turns_still_take_the_short_way(self):
        from denso_robot_ui.plotter.solve import _balanced_unwrap
        np.testing.assert_allclose(_balanced_unwrap([0, 30, 60, 130, 170], 180), [0, 30, 60, 130, 170])  # Short way.
        self.assertLessEqual(np.ptp(_balanced_unwrap([0, 90, 180, 270, 360, 450], 180)), 90.0)  # Either way: balanced.
