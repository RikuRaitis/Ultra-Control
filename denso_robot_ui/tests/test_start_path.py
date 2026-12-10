import unittest
from pathlib import Path

import numpy as np

from denso_robot_ui import config
from denso_robot_ui.plotter.start_path import NAMES, start_moves
from denso_robot_ui.ui.robot_model import VP6242Model

TOOL = (0.0, 0.0, 0.1)  # Pen 100 mm out from the flange, metres.
NORMAL = np.array([0.0, 0.0, 1.0])
SAFE_MM = 30.0


class StartPathTests(unittest.TestCase):
    """The way to the plot's start goes up, across and down, never below the safe height."""

    @classmethod
    def setUpClass(cls):
        cls.model = VP6242Model(Path(__file__).resolve().parents[1] / "model" / "vp6242.urdf")
        cls.start = [10.0, 20.0, 100.0, 0.0, 60.0, 10.0]  # Pen pointing down, in front of the base.
        cls.paper = cls.tip(cls.start) - NORMAL * SAFE_MM  # The start is at the safe height.

    @classmethod
    def tip(cls, joints):
        return cls.model.tcp_pose(dict(zip(NAMES, joints)), np.array(TOOL))[:3, 3] * 1000.0

    def height(self, joints):
        return float((self.tip(joints) - self.paper) @ NORMAL)

    def moved(self, joints, shift_mm):
        """`joints` with the pen moved by `shift_mm`, orientation kept."""
        flange = self.model.tcp_pose(dict(zip(NAMES, joints)))
        solved, error, _ = self.model.solve_flange_pose(joints, flange[:3, 3] + np.asarray(shift_mm) / 1000.0,
                                                        flange[:3, :3])
        self.assertLess(error, 1e-4)
        return list(solved)

    def plan(self, current):
        return start_moves(self.model, TOOL, current, self.start, NORMAL, self.paper,
                           dict(config.JOINT_LIMITS), SAFE_MM)

    def lowest(self, current, moves):
        heights, previous = [], np.asarray(current, float)
        for joints, path, _ in moves:
            target = np.asarray(joints, float)
            if path == "linear":  # Straight line: its ends are its lowest points.
                heights += [self.height(previous), self.height(target)]
            else:
                heights += [self.height(previous + (target - previous) * t) for t in np.linspace(0, 1, 100)]
            previous = target
        return min(heights)

    def test_pen_on_paper_lifts_first_and_ends_at_the_start(self):
        current = self.moved(self.start, (80.0, -60.0, -SAFE_MM))  # Pen down elsewhere on the paper.
        self.assertAlmostEqual(self.height(current), 0.0, delta=0.2)
        moves = self.plan(current)
        self.assertEqual(moves[0][1:], ("linear", "lift"))
        self.assertEqual(moves[-1][2], "start position")
        np.testing.assert_allclose(moves[-1][0], self.start, atol=1e-9)
        # Only the lift starts below the safe height; every later point stays above it.
        self.assertGreaterEqual(self.lowest(moves[0][0], moves[1:]), SAFE_MM - 0.5)
        # The lift goes straight up: the pen keeps its place on the paper.
        np.testing.assert_allclose(self.tip(moves[0][0])[:2], self.tip(current)[:2], atol=0.2)

    def test_arm_high_above_crosses_at_its_own_height(self):
        current = self.moved(self.start, (-40.0, 20.0, 140.0))  # Higher than the highest crossing tried.
        moves = self.plan(current)
        self.assertNotEqual(moves[0][2], "lift")
        self.assertGreaterEqual(self.lowest(current, moves), SAFE_MM - 0.5)
        np.testing.assert_allclose(moves[-1][0], self.start, atol=1e-9)

    def test_already_at_the_start(self):
        self.assertEqual(self.plan(self.start), [(self.start, "joint", "start position")])


    def test_simulate_preview_follows_the_same_path(self):
        """Simulate plays the start moves: linear legs keep the flange on a straight line."""
        from denso_robot_ui.ui import motion_preview
        current = self.moved(self.start, (80.0, -60.0, -SAFE_MM))
        moves = self.plan(current)
        planned = motion_preview.plan(self.model, current, [(j, p) for j, p, _ in moves], 30.0, 100.0)
        self.assertEqual(len(planned), len(moves))
        frames = planned[0][0]  # The lift: straight up.
        tips = np.array([self.tip(list(f)) for f in frames])
        np.testing.assert_allclose(tips[:, :2] - tips[0, :2], 0.0, atol=0.3)
        self.assertGreater(len(frames), 5)
        np.testing.assert_allclose(motion_preview.pose_at(planned, 1e9), self.start, atol=1e-9)


if __name__ == "__main__":
    unittest.main()
