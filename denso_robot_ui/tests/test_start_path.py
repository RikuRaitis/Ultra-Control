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

    def test_simulate_joint_move_takes_its_slowest_joint(self):
        """Per-joint preview speeds (J6 faster, as measured on the robot): the slowest joint sets the time."""
        from denso_robot_ui.ui import motion_preview
        from denso_robot_ui.ui.run_engine import PREVIEW_JOINT_SPEED_DEG_S
        speeds = PREVIEW_JOINT_SPEED_DEG_S * 0.1  # 10%.
        turn_j6 = np.array(self.start) + [0, 0, 0, 0, 0, 90.0]
        planned = motion_preview.plan(self.model, self.start, [(turn_j6, "joint")], speeds, 80.0)
        self.assertAlmostEqual(motion_preview.total_s(planned), 90.0 / speeds[5])  # 3 s, as on the robot.
        both = turn_j6 + [90.0, 0, 0, 0, 0, 0]
        planned = motion_preview.plan(self.model, self.start, [(both, "joint")], speeds, 80.0)
        self.assertAlmostEqual(motion_preview.total_s(planned), 90.0 / speeds[0])  # J1 is slower.
        planned = motion_preview.plan(self.model, self.start, [(both, "joint")], 30.0, 80.0)
        self.assertAlmostEqual(motion_preview.total_s(planned), 3.0)  # One speed for every joint.


class ToolBoxStartPathTests(unittest.TestCase):
    """The near-crash of 2026-12-11 13:45 (T17, lift 5 mm): the crossing flipped the wrist and the
    pen holder swung about 24 mm below the table while the pen tip stayed above the safe height."""

    TOOL = np.array([76.9, 0.0, 23.0]) / 1000.0  # The user's calibrated pen, along flange +X.
    LIFTED = [-29.11521984, 78.72987998, 94.18393822, -148.92113428, -96.07745081, 3.65175875]
    ABOVE_START = [-21.96866587, 74.79691121, 107.78941212, -6.97570169, 87.43279395, -179.68600014]
    PAPER = (0.0, 0.0, 5.0)
    SAFE_MM = 5.0

    @classmethod
    def setUpClass(cls):
        from denso_robot_ui.robot.collision import TOOL_BOX_MM, tool_box_corners_mm
        cls.model = VP6242Model(Path(__file__).resolve().parents[1] / "model" / "vp6242.urdf")
        cls.corners = tool_box_corners_mm(TOOL_BOX_MM)

    def box_low(self, joints):
        flange = self.model.tcp_pose(dict(zip(NAMES, joints)))
        points = self.corners / 1000.0 @ flange[:3, :3].T + flange[:3, 3]
        return float(points[:, 2].min() * 1000.0 - self.PAPER[2])

    def lowest_box(self, current, moves):
        lows, previous = [], np.asarray(current, float)
        for joints, _, _ in moves:
            target = np.asarray(joints, float)
            lows += [self.box_low(previous + (target - previous) * t) for t in np.linspace(0, 1, 100)]
            previous = target
        return min(lows)

    def plan(self, box):
        return start_moves(self.model, self.TOOL, self.LIFTED, self.ABOVE_START, (0.0, 0.0, 1.0), self.PAPER,
                           dict(config.JOINT_LIMITS), self.SAFE_MM, box)

    def test_without_the_box_the_holder_hits_the_table(self):
        moves = [(self.ABOVE_START, "joint", "travel to start")]  # The move sent on the robot.
        self.assertLess(self.lowest_box(self.LIFTED, moves), -self.PAPER[2])  # Below the table.

    def test_with_the_box_the_crossing_is_raised(self):
        moves = self.plan(self.corners)
        self.assertEqual(moves[0][2], "lift")
        # The box stays above the paper's safe height, less how far it hangs below the tip at the start.
        tip = self.model.tcp_pose(dict(zip(NAMES, self.ABOVE_START)), self.TOOL)[2, 3] * 1000.0 - self.PAPER[2]
        hang = min(0.0, self.box_low(self.ABOVE_START) - tip)
        self.assertGreaterEqual(self.lowest_box(self.LIFTED, moves), self.SAFE_MM - 0.5 + hang - 1.0)
        np.testing.assert_allclose(moves[-1][0], self.ABOVE_START, atol=1e-9)


if __name__ == "__main__":
    unittest.main()


class NearestWristTests(unittest.TestCase):
    """Robot 2026-12-15: the way to the start turned the pen a full circle (J6) or flipped the
    wrist when the plan's equivalent pose was on the other side of the arm's."""
    LIMITS = {"J4": (-160.0, 160.0), "J5": (-120.0, 120.0), "J6": (-360.0, 360.0)}

    @staticmethod
    def moves(*wrists):
        from denso_robot_ui.plotter.track import RobotMove
        poses = [[10, 80, 110, j4, j5, j6] for j4, j5, j6 in wrists]
        first = RobotMove(poses[0], "joint", "start", 0)
        curve = RobotMove(poses[-1], "spline", "line", 1, points=poses)
        arc = RobotMove(poses[-1], "arc", "line", 2, via=poses[-1])
        return [first, curve, arc]

    def test_j6_turns_a_whole_turn_towards_the_arm(self):
        from denso_robot_ui.plotter.track import nearest_wrist, shift_wrist
        moves = self.moves((0, 80, 179.9), (0, 80, 170.0))
        choice = nearest_wrist(moves, [10, 80, 110, 0, 80, -172.8], self.LIMITS)
        self.assertEqual(choice, (False, 0.0, -360.0))
        shift_wrist(moves, *choice)
        self.assertAlmostEqual(moves[0].joints[5], -180.1)
        self.assertAlmostEqual(moves[1].points[-1][5], -190.0)
        self.assertAlmostEqual(moves[2].via[5], -190.0)
        self.assertEqual(moves[1].joints[:5], [10, 80, 110, 0, 80])

    def test_the_wrist_flips_to_the_arms_side_with_the_same_pose(self):
        from pathlib import Path
        from denso_robot_ui.plotter.track import nearest_wrist, shift_wrist
        from denso_robot_ui.ui.robot_model import VP6242Model
        model = VP6242Model(Path(__file__).resolve().parents[1] / "model" / "vp6242.urdf")
        # The 2026-12-15 case: the plan's start J4 85.2, J5 -91.7, J6 19.8; the arm J4 2.2, J5 87.6, J6 -180.1.
        moves = self.moves((85.2, -91.7, 19.8), (80.0, -95.0, 25.0))
        before = [list(p) for p in moves[1].points]
        choice = nearest_wrist(moves, [17.2, 86.5, 96.0, 2.2, 87.6, -180.1], self.LIMITS)
        self.assertEqual(choice, (True, -180.0, -180.0))
        shift_wrist(moves, *choice)
        np.testing.assert_allclose(moves[0].joints[3:], [-94.8, 91.7, -160.2])
        for old, new in zip(before, moves[1].points):
            a, b = (model.tcp_pose(dict(zip(NAMES, q))) for q in (old, new))
            np.testing.assert_allclose(a, b, atol=1e-9)  # The same flange pose.

    def test_nothing_changes_when_near_already_or_past_the_limits(self):
        from denso_robot_ui.plotter.track import nearest_wrist
        self.assertEqual(nearest_wrist(self.moves((0, 80, 179.9), (0, 80, 170.0)), [10, 80, 110, 0, 80, 175.0],
                                       self.LIMITS), (False, 0.0, 0.0))
        # Flipped, J4 would pass ±160 (the plot spans J4 -30..30): stays as planned.
        self.assertFalse(nearest_wrist(self.moves((-30, 80, 0), (30, 80, 0)), [10, 80, 110, 0, -80, 180],
                                       self.LIMITS)[0])
