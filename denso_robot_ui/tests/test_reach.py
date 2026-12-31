"""Skip unreachable lines: the parts of the lines the pen can draw (plotter/reach.py)."""
import json
import math
from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np

from denso_robot_ui import config
from denso_robot_ui.plotter.reach import (LIFT_COST_MM, ReachPlanner, cut_path, joined, left_out, path_length,
                                          solve_reachable, turns)
from denso_robot_ui.plotter.solve import J5_MIN_DEG, _waypoint_problem, pen_orientation
from denso_robot_ui.plotter.timing import JOINT_SPEED_DEG_S, plot_timeline
from denso_robot_ui.plotter.track import build_track, robot_moves
from denso_robot_ui.ui.robot_model import VP6242Model

URDF = next(Path(__file__).resolve().parents[2].glob("**/vp6242*.urdf"))
UP = np.array([0.0, 0.0, 1.0])
LIMITS = {"J1": (-160, 160), "J2": (-120, 120), "J3": (19, 160), "J4": (-160, 160), "J5": (-120, 120),
          "J6": (-360, 360)}
ON_J6 = (np.array([0.0, 0.0, 0.16]), 2)     # As VerticalHolder: the pen on J6's axis.
OFF_J6 = (np.array([0.07, 0.0, 0.10]), 0)   # As HorizontalHolder: across J6, beside its axis.


def line(*points):
    return [("line", np.array(points, float))]


def circle(x, y, radius, count=2000):
    angle = np.linspace(0.0, 2 * math.pi, count + 1)
    points = np.column_stack([x + radius * np.cos(angle), y + radius * np.sin(angle), np.zeros(count + 1)])
    points[-1] = points[0]
    return [("arc", points)]


class CutTests(unittest.TestCase):
    path = [("line", np.array([[0.0, 0, 0], [10, 0, 0]])), ("line", np.array([[10.0, 0, 0], [10, 10, 0]]))]

    def test_cut_keeps_the_segments(self):
        part = cut_path(self.path, 4.0, 12.0)
        self.assertEqual([kind for kind, _ in part], ["line", "line"])
        np.testing.assert_allclose(joined(part), [[4, 0, 0], [10, 0, 0], [10, 2, 0]])
        np.testing.assert_allclose(joined(cut_path(self.path, 12.0, 4.0)), [[10, 2, 0], [10, 0, 0], [4, 0, 0]])
        whole = cut_path(self.path, 0.0, 20.0)
        self.assertIs(whole[0][1], self.path[0][1])  # A whole segment is not touched.

    def test_a_cut_arc_is_the_same_arc_past_the_seam(self):
        path = circle(300.0, 0.0, 50.0)
        length = path_length(path)
        part = joined(cut_path(path, length - 40.0, length + 60.0))
        self.assertAlmostEqual(path_length([("arc", part)]), 100.0, places=3)
        np.testing.assert_allclose(np.hypot(part[:, 0] - 300.0, part[:, 1]), 50.0, atol=1e-3)

    def test_left_out_is_the_rest(self):
        plan = {"pieces": [{"line": 0, "from": 12.0, "to": 4.0}]}
        rest = left_out([self.path, self.path], plan)
        self.assertEqual([round(path_length([("line", part)]), 6) for part in rest], [4.0, 8.0, 20.0])


class PlannerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = VP6242Model(URDF)

    def planner(self, paths, tool=ON_J6, checker=None):
        offset, axis = tool
        return ReachPlanner(self.model, paths, UP, 30.0, 5.0, offset, axis, -UP, LIMITS, checker=checker)

    def solve(self, paths, tool=ON_J6, checker=None, **turn):
        planner = self.planner(paths, tool, checker)

        def rebuild(plan):
            json.dumps(plan)  # Saved in settings.json.
            cut = [cut_path(paths[piece["line"]], piece["from"], piece["to"]) for piece in plan["pieces"]]
            return build_track([joined(path) for path in cut], UP, 30.0, 5.0, splines=True, paths3d=cut,
                               pieces=plan["pieces"], end_lift_mm=plan["end_lift"])
        solution, track = solve_reachable(planner, rebuild, (tool[0], tool[1], -UP, LIMITS), **turn)
        if solution is not None:
            self.assertTrue(solution.reachable, solution.problems)
            rows = np.radians(solution.joints)
            tips = self.model.kinematics.forward(rows, tool[0])[:, :3, 3] * 1000
            np.testing.assert_allclose(tips, track.points, atol=0.05)
        return solution, track

    def test_poses_put_the_pen_on_the_point(self):
        for offset, axis in (ON_J6, OFF_J6):
            planner = self.planner([line((250, -80, 0), (330, 90, 0))], (offset, axis))
            sampled = planner.lines[0]
            self.assertTrue(sampled.reach.any())
            for s, a, w in np.argwhere(sampled.reach)[::97]:
                pose = self.model.kinematics.forward(np.radians(sampled.joints[s, a, w][None].astype(float)), offset)[0]
                np.testing.assert_allclose(pose[:3, 3] * 1000, sampled.points[s], atol=0.01)
                np.testing.assert_allclose(pose[:3, :3], pen_orientation(axis, -UP, planner.angles[a]), atol=1e-5)

    def test_a_line_is_drawn_up_to_the_limit(self):
        # Out of reach beyond about X 430 mm: one line was left out as a whole before.
        solution, track = self.solve([line((300, 0, 0), (600, 0, 0))])
        self.assertEqual(track.stroke_count, 1)
        drawn = track.points[track.down]
        self.assertGreater(drawn[:, 0].max(), 424.0)
        self.assertLess(drawn[:, 0].max(), 431.0)
        np.testing.assert_allclose(drawn[:, 1:], 0.0, atol=1e-9)  # Still the same line.

    def test_a_line_never_passes_the_wrist_singularity(self):
        # With the pen on J6 pointing down, J5 passes 0° about 210 mm from the axis: the RC7
        # refuses a line across it (607F, robot figure mismatch; robot, 2026-12-17).
        solution, track = self.solve([line((300, 0, 0), (150, 0, 0))])
        j5 = solution.joints[:, 4]
        self.assertTrue((np.abs(j5) >= J5_MIN_DEG).all())
        self.assertTrue((j5 > 0).all() or (j5 < 0).all())  # One wrist figure for the whole plot.
        drawn = track.points[track.down]
        self.assertGreater(drawn[:, 0].min(), 225.0)  # The far side of 0° is left out.
        self.assertGreater(drawn[:, 0].max(), 295.0)

    def test_lift_pen_to_change_arm_configuration(self):
        # One line near the base, one far out: with the pen on J6 pointing down they need
        # opposite signs of J5 (about 210 mm from the axis J5 is 0°).
        paths = [line((140, -20, 0), (140, 20, 0)), line((320, 20, 0), (320, -20, 0))]
        solution, track = self.solve(paths)  # Skip unreachable lines.
        self.assertEqual(track.stroke_count, 1)  # One wrist: one line left out.
        self.assertIsNone(track.joint)
        solution, track = self.solve(paths, change_config=True)
        self.assertEqual(track.stroke_count, 2)  # Both, the whole drawing.
        self.assertEqual(int(track.joint.sum()), 1)
        at = int(np.flatnonzero(track.joint)[0])
        j5 = solution.joints[:, 4]
        self.assertTrue(np.sign(j5[:at]).ptp() == 0 and np.sign(j5[at:]).ptp() == 0)
        self.assertLess(j5[0] * j5[-1], 0.0)  # The wrist changed sides in the joint move.
        self.assertTrue((np.abs(j5) >= J5_MIN_DEG).all())
        moves = robot_moves(track, solution, continuous=True)
        changes = [m for m in moves[1:] if m.path == "joint"]
        self.assertEqual(len(changes), 1)
        self.assertEqual(changes[0].point_index, at)
        before = moves[moves.index(changes[0]) - 1]
        self.assertFalse(before.blend)  # The arm stops before and after the joint move.
        self.assertFalse(changes[0].blend)
        # The joint move starts at the safe height (30 mm; the far line rises that far) and ends at the
        # pen-up height (5 mm; 30 mm above the near line J5 is under 5°).
        self.assertAlmostEqual(float(track.points[at, 2]), 5.0, places=6)
        self.assertAlmostEqual(float(track.points[at - 1, 2]), 30.0, places=6)
        # Planned and timed: the joint move lasts as long as its slowest joint needs at 10%.
        timeline = plot_timeline(track, moves, 10.0, 10.0, 10.0)
        number = moves.index(changes[0])
        change = np.abs(np.subtract(changes[0].joints, moves[number - 1].joints))
        self.assertGreaterEqual(timeline.durations[number], (change / (JOINT_SPEED_DEG_S * 0.1)).max() - 1e-9)

    def test_the_solver_refuses_the_wrist_singularity(self):
        limits = [LIMITS[f"J{i}"] for i in range(1, 7)]
        point = np.zeros(3)
        near = np.array([0.0, 40.0, 100.0, 0.0, 3.0, 0.0])
        self.assertIn("wrist singularity", _waypoint_problem(0, point, near, 0.0, 0.0, limits, None, ""))
        before, after = near.copy(), near.copy()
        before[4], after[4] = 6.0, -6.0
        self.assertIn("wrist flips", _waypoint_problem(1, point, after, 0.0, 0.0, limits, before, ""))
        after[4] = 9.0
        self.assertIsNone(_waypoint_problem(1, point, after, 0.0, 0.0, limits, before, ""))

    def test_a_line_that_comes_back_is_drawn_in_two_pieces(self):
        # A V whose tip is out of reach.
        path = line((300, -100, 0), (500, 0, 0)) + line((500, 0, 0), (300, 100, 0))
        solution, track = self.solve([path])
        self.assertEqual(track.stroke_count, 2)
        rest = left_out([path], solution.plan)
        self.assertEqual(len(rest), 1)
        self.assertGreater(np.hypot(rest[0][:, 0], rest[0][:, 1]).min(), 425.0)

    def test_a_closed_line_is_one_piece_across_its_seam(self):
        path = circle(345.0, 0.0, 100.0)  # Starts at its far side, at X 445: out of reach.
        half = len(path[0][1]) // 2
        points = np.vstack([path[0][1][half:-1], path[0][1][:half + 1]])  # Now at its near side.
        solution, track = self.solve([[("arc", points)]])
        self.assertEqual(track.stroke_count, 1)
        self.assertTrue((track.via[track.key & track.down] >= 0).all())  # Still arcs (Move C).
        drawn = track.points[track.down]
        np.testing.assert_allclose(np.hypot(drawn[:, 0] - 345.0, drawn[:, 1]), 100.0, atol=0.01)

    def test_turning_the_pen_draws_more(self):
        # With the pen beside J6 each pen angle reaches a different side.
        path = [line((330, -330, 0), (330, 330, 0))]
        fixed, _ = self.solve(path, OFF_J6)
        turned, track = self.solve(path, OFF_J6, turn_drawing=True)
        self.assertGreater(turned.plan["drawn_mm"], fixed.plan["drawn_mm"] + 10.0)
        self.assertFalse(any(map(turns, fixed.plan["pieces"])))
        self.assertGreater(turned.pen_angle_change_deg, 5.0)
        steps = np.abs(np.diff(track.pen_angle))
        self.assertLessEqual(steps.max(), 10.0 + 1e-6)

    def test_turning_only_while_up_keeps_the_angle_while_drawing(self):
        paths = [line((330, -330, 0), (330, 330, 0))]
        fixed, _ = self.solve(paths, OFF_J6)
        raised, track = self.solve(paths, OFF_J6, turn_up=True)
        self.assertFalse(any(map(turns, raised.plan["pieces"])))
        self.assertGreater(raised.plan["drawn_mm"], fixed.plan["drawn_mm"] + 10.0)
        turning = np.flatnonzero(np.abs(np.diff(track.pen_angle)) > 1e-9) + 1
        self.assertTrue(len(turning))
        self.assertFalse(track.down[turning].any())

    def test_one_angle_per_line_draws_the_whole_drawing(self):
        paths = [line((280, y, 0), (320, y + 15, 0)) for y in (-40, 0, 40)]
        solution, track = self.solve(paths, turn_up=True)
        self.assertEqual(sorted(piece["line"] for piece in solution.plan["pieces"]), [0, 1, 2])
        self.assertAlmostEqual(solution.plan["drawn_mm"], solution.plan["total_mm"])
        self.assertFalse(np.abs(np.diff(track.pen_angle)).any())  # No line needs another angle.

    def test_only_the_line_that_needs_it_takes_another_angle(self):
        planner = self.planner([line((280, y, 0), (320, y + 15, 0)) for y in (-40, 0, 40)])
        free = planner.line_plan()["pieces"]
        angle = next(piece["angles"][0][1] for piece in free if piece["line"] == 1)
        away = np.abs((planner.angles - angle + 180) % 360 - 180)
        planner.lines[0].blocked[:, away > 2.0] = planner.lines[2].blocked[:, away > 2.0] = True
        planner.lines[1].blocked[:, away < 12.0] = True
        pieces = planner.line_plan()["pieces"]
        by_line = {piece["line"]: piece["angles"] for piece in pieces}
        self.assertEqual(by_line[0], by_line[2])
        self.assertAlmostEqual(abs(by_line[1][0][1] - by_line[0][0][1]), 15.0)
        turned = next(piece for piece in pieces if piece["line"] == 1 or piece["travel"])
        self.assertTrue(turned["travel"] or pieces[0]["line"] == 1)
        planner.lines[1].blocked[:] = True  # No angle draws it: plan() must look for its parts.
        self.assertIsNone(planner.line_plan())

    def test_the_guard_decides_where_the_quick_test_sees_a_collision(self):
        paths = [line((280, y, 0), (320, y + 15, 0)) for y in (-40, 0, 40)]

        def plan(collisions):
            class Quick:  # Sees a collision in every pose, as it may where parts are only close.
                checker = SimpleNamespace(collisions=lambda joints: collisions)

                def __call__(self, joints):
                    return np.ones(len(joints), bool)
            return self.planner(paths, checker=Quick()).line_plan()
        self.assertEqual(sorted(piece["line"] for piece in plan([])["pieces"]), [0, 1, 2])
        self.assertIsNone(plan([("tool", "J2")]))  # A real one: no angle draws the line.

    def test_turning_only_while_drawing_keeps_the_angle_in_the_air(self):
        paths = [line((330, -330, 0), (330, -30, 0)), line((330, 30, 0), (330, 330, 0))]
        _, track = self.solve(paths, OFF_J6, turn_drawing=True)
        turning = np.flatnonzero(np.abs(np.diff(track.pen_angle)) > 1e-9) + 1
        self.assertTrue(track.down[turning].all())

    def test_whole_drawing_or_nothing_without_skip(self):
        self.assertEqual(self.solve([line((300, 0, 0), (600, 0, 0))], whole=True, turn_up=True), (None, None))

    def test_only_lines_where_the_pen_turns(self):
        pieces = [{"line": 0, "angles": [[0.0, 10.0], [50.0, 60.0]], "travel": None},
                  {"line": 1, "angles": [[0.0, 60.0], [50.0, 60.0]], "travel": None}]
        paths = [circle(300.0, 0.0, 30.0), circle(300.0, 80.0, 30.0)]
        track = build_track([joined(path) for path in paths], UP, 30.0, 5.0, splines=True, paths3d=paths,
                            pieces=pieces, end_lift_mm=5.0)
        arcs = track.via >= 0
        self.assertFalse(arcs[track.stroke == 1].any())
        self.assertTrue(arcs[track.stroke == 2].any())
        self.assertEqual(len(track.pen_angle), len(track.points))
        self.assertAlmostEqual(track.pen_angle[np.flatnonzero(track.stroke == 1)[-1]], 60.0)
        self.assertAlmostEqual(track.points[-1, 2], 5.0)  # end_lift_mm.

    def test_collisions_are_left_out(self):
        class Wall:  # Collides with the arm turned past J1 = 5°.
            def __call__(self, joints):
                return joints[:, 0] > 5.0
        solution, track = self.solve([line((300, -60, 0), (300, 120, 0))], checker=Wall())
        top = track.points[track.down][:, 1].max()
        self.assertLess(top, 300.0 * math.tan(math.radians(5.0)) + 0.5)
        self.assertGreater(top, 20.0)

    def test_quick_collisions_agree_with_the_guard(self):
        from denso_robot_ui.plotter.reach import QuickCollisions
        from denso_robot_ui.robot.collision import SelfCollisionChecker
        checker = SelfCollisionChecker(self.model)
        checker.set_tool_box({"x_up": 30.0, "x_down": 30.0, "y": 60.0, "z": 160.0})
        joints = np.random.default_rng(3).uniform([-90, -60, 40, -150, -110, 0], [90, 110, 155, 150, 110, 1], (80, 6))
        exact = np.array([bool(checker.collisions(row)) for row in joints])
        quick = QuickCollisions(checker)(joints)
        self.assertTrue(exact.any() and not exact.all())
        self.assertFalse((exact & ~quick).any())       # Nothing the guard refuses is planned here...
        self.assertLessEqual((quick & ~exact).sum(), 4)  # ...and next to nothing else is refused.

    def test_quick_collisions_coarse_shapes_change_nothing(self):
        from denso_robot_ui.plotter.reach import QuickCollisions
        from denso_robot_ui.robot.collision import SelfCollisionChecker
        checker = SelfCollisionChecker(self.model)
        checker.set_tool_box({"x_up": 30.0, "x_down": 30.0, "y": 60.0, "z": 160.0})
        joints = np.random.default_rng(5).uniform([-90, -60, 40, -150, -110, 0], [90, 110, 155, 150, 110, 1], (300, 6))
        quick = QuickCollisions(checker)
        coarse = quick(joints)
        self.assertLess(max(len(c) for c in quick.coarse[0]), 100)  # The arm's parts have up to 2000 corners.
        quick.coarse = (quick.vertices, quick.axes, quick.reach)  # The parts' own shapes only.
        self.assertTrue(coarse.any() and not coarse.all())
        np.testing.assert_array_equal(coarse, quick(joints))

    def test_nothing_within_reach(self):
        self.assertEqual(self.solve([line((700, 0, 0), (800, 0, 0))]), (None, None))

    def test_no_crumbs(self):
        planner = self.planner([line((300, 0, 0), (340, 0, 0))])
        planner.lines[0].blocked[3:38] = True  # Leaves about 2 mm at each end, less the margin.
        plan = planner.plan()
        for piece in (plan["pieces"] if plan else ()):
            self.assertGreaterEqual(abs(piece["to"] - piece["from"]), LIFT_COST_MM)


if __name__ == "__main__":
    unittest.main()
