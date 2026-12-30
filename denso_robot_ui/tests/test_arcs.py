"""Arc moves: line/arc fitting, arc tracks and moves, RobSlave Move C protocol, plot on the mock."""
import math
import os
import unittest
from ctypes import c_float
from unittest.mock import MagicMock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import numpy as np

from denso_robot_ui.plotter.track import (_circle, arc_point, smooth_points, arc_tangents, build_track,
                                          fit_segments, robot_moves)
from denso_robot_ui.plotter.solve import TrackSolution
from denso_robot_ui.robot.denso_client import DensoRobotClient
from denso_robot_ui.robot.motion import MotionRejected, MotionUncertain
from denso_robot_ui.robot.robot_worker import RobotWorker


def circle_points(radius, count, center=(0.0, 0.0, 0.0), turns=1.0):
    angles = np.linspace(0, 2 * math.pi * turns, count)
    return np.c_[radius * np.cos(angles), radius * np.sin(angles), np.zeros(count)] + center


def fitted(points, segments, samples=200):
    out, previous = [points[0]], points[0]
    for end, via in segments:
        if via is None:
            out += list(previous + (end - previous) * np.linspace(0, 1, samples)[1:, None])
        else:
            out += [arc_point(previous, via, end, f) for f in np.linspace(0, 1, samples)[1:]]
        previous = end
    return np.array(out)


class CollinearArcTests(unittest.TestCase):
    def test_circle_is_none_for_collinear_points(self):
        a, b, c = (np.array([x, 0.0, 0.0]) for x in (0.0, 5.0, 10.0))
        self.assertIsNone(_circle(a, b, c))

    def test_collinear_arc_piece_is_drawn_as_a_line(self):
        piece = np.c_[np.linspace(0, 20, 41), np.zeros(41), np.zeros(41)]
        track = build_track(None, [0, 0, 1], 5, 5, splines=True, paths3d=[[("arc", piece)]])
        self.assertEqual(track.via.max(), -1)  # No arc: nothing to pass through.
        drawn = track.points[track.down]
        np.testing.assert_allclose(drawn[-1], piece[-1], atol=1e-9)
        self.assertLess(np.abs(drawn[:, 1:]).max(), 1e-9)

    def test_smooth_points_arc_follows_the_circle(self):
        points = circle_points(10, 9, turns=0.5)
        dense, _ = smooth_points("arc", points)
        np.testing.assert_allclose(np.linalg.norm(dense[:, :2], axis=1), 10, atol=1e-9)
        np.testing.assert_allclose(dense[-1], points[-1], atol=1e-9)


class FitTests(unittest.TestCase):
    def test_circle_becomes_two_arcs_within_tolerance(self):
        points = circle_points(20, 252)
        segments = fit_segments(points, 0.2)
        arcs = [via for _, via in segments if via is not None]
        self.assertEqual(len(arcs), 2)
        self.assertLessEqual(len(segments), 3)
        path = fitted(points, segments)
        self.assertLess(np.abs(np.linalg.norm(path[:, :2], axis=1) - 20).max(), 0.2)
        np.testing.assert_allclose(path[-1], points[-1], atol=1e-9)
        # Without arcs the same circle needs many straight pieces.
        self.assertGreater(len(fit_segments(points, 0.2, arcs=False)), 20)

    def test_straight_lines_and_corners_stay_lines(self):
        line = np.c_[np.linspace(0, 50, 101), np.zeros(101), np.zeros(101)]
        self.assertEqual([via for _, via in fit_segments(line)], [None])
        zigzag = np.array([[0, 0, 0], [5, 5, 0], [10, 0, 0], [15, 5, 0], [20, 0, 0]], float)
        self.assertEqual([via for _, via in fit_segments(zigzag)], [None] * 4)

    def test_arc_never_bulges_over_a_sparse_straight_side(self):
        points = []
        for k, (cx, cy) in enumerate([(30, 10), (-30, 10), (-30, -10), (30, -10)]):
            for a in np.linspace(k * math.pi / 2, (k + 1) * math.pi / 2, 40):
                points.append([cx + 5 * math.cos(a), cy + 5 * math.sin(a), 0])
        points = np.array(points + [points[0]], float)
        segments = fit_segments(points, 0.2)
        self.assertEqual(sum(via is not None for _, via in segments), 4)  # The four corners.
        # Every point of the fitted path stays near the drawing's own polyline.
        drawing = fitted(points, [(p, None) for p in points[1:]], samples=400)
        path = fitted(points, segments)
        nearest = np.min(np.linalg.norm(path[::5, None, :] - drawing[None, ::2, :], axis=2), axis=1)
        self.assertLess(nearest.max(), 0.3)

    def test_arc_tangents(self):
        start, via, end = np.array([10., 0, 0]), np.array([0., 10, 0]), np.array([-10., 0, 0])
        first, last = arc_tangents(start, via, end)
        np.testing.assert_allclose(first, [0, 1, 0], atol=1e-12)
        np.testing.assert_allclose(last, [0, -1, 0], atol=1e-12)
        np.testing.assert_allclose(arc_point(start, via, end, 0.5), via, atol=1e-12)


class ArcTrackTests(unittest.TestCase):
    def setUp(self):
        self.center = np.array([300.0, 0.0, 50.0])
        self.track = build_track([circle_points(20, 252, self.center)], [0, 0, 1], 30, 5, arcs=True)

    def test_arcs_have_a_via_waypoint_at_mid_sweep(self):
        track = self.track
        arcs = np.flatnonzero(track.via >= 0)
        self.assertEqual(len(arcs), 2)
        for end in arcs:
            self.assertTrue(track.key[end])
            via = track.via[end]
            self.assertFalse(track.key[via])
            self.assertAlmostEqual(np.linalg.norm(track.points[via] - self.center), 20, places=9)
            start = np.flatnonzero(track.key[:end])[-1]
            # The via waypoint is halfway along the arc's waypoints.
            self.assertEqual(via - start, end - via)
        drawn = track.points[track.down]
        self.assertLess(np.abs(np.linalg.norm(drawn - self.center, axis=1) - 20).max(), 1e-9)
        # Without arcs (the default) no via points exist.
        lines = build_track([circle_points(20, 252, self.center)], [0, 0, 1], 30, 5)
        self.assertTrue((lines.via < 0).all())

    def test_robot_moves_carry_the_via_joints_and_blend_along_tangents(self):
        track = self.track
        joints = np.arange(len(track.points) * 6, dtype=float).reshape(-1, 6) * 0.01
        solution = TrackSolution(joints, np.ones(len(joints), bool), np.zeros(len(joints), bool), [])
        moves = robot_moves(track, solution, continuous=True)
        arcs = [m for m in moves if m.path == "arc"]
        self.assertEqual(len(arcs), 2)
        for move in arcs:
            self.assertEqual(move.via, joints[track.via[move.point_index]].tolist())
        # The circle's pieces meet tangentially, so every drawing move passes into the next;
        # the last one before the pen lifts stops exactly.
        drawing = [m for m in moves if track.down[m.point_index]]
        self.assertEqual([m.blend for m in drawing], [True] * (len(drawing) - 1) + [False])
        self.assertEqual(moves[moves.index(arcs[0]) + 1].path, "arc")


    def test_a_tiny_arc_goes_as_a_line(self):
        """Robot, 2026-12-30: an arc whose via joints were within 0.01° of its start was refused
        and stopped the plot. Its end was far enough away to be kept."""
        track = self.track
        joints = np.arange(len(track.points) * 6, dtype=float).reshape(-1, 6) * 0.01
        first = int(np.flatnonzero(track.via >= 0)[0])
        start = int(np.flatnonzero(track.key[:first])[-1])
        joints[track.via[first]] = joints[start] + 0.005  # The via is on the start.
        solution = TrackSolution(joints, np.ones(len(joints), bool), np.zeros(len(joints), bool), [])
        moves = robot_moves(track, solution, continuous=True)
        move = next(m for m in moves if m.point_index == first)
        self.assertEqual(move.path, "linear")
        self.assertIsNone(move.via)
        self.assertEqual(sum(m.path == "arc" for m in moves), 1)  # The other arc stays an arc.

class FakeRobSlave:
    """RobSlave's command variables: takes a T0 command at once unless `hold` is set."""

    def __init__(self, values):
        self.values = values
        self.hold = False
        self.writes = []
        values.update({"T0": [0.0] * 9 + [-1.0], "I0": 2, "J2": [0.0] * 6, "J3": [0.0] * 6})

    def put(self, handle, value):
        value = [v.value if isinstance(v, c_float) else v for v in value]
        self.writes.append((handle, value))
        self.values[handle] = value
        if handle == "T0" and value[0] > 0 and not self.hold:
            self.values["T0"] = [0.0] * 9 + [-1.0]
            self.values["I0"] = 2


class ArcClientTests(unittest.TestCase):
    def setUp(self):
        self.patch = patch("denso_robot_ui.robot.denso_client.RC7Client")
        self.wire = self.patch.start().return_value
        self.addCleanup(self.patch.stop)
        self.wire.gettimeout.return_value = 3.0
        self.values = {"@CURRENT_ANGLE": [-80., -31., 83., 14., 66., 140., 0., 0.],
                       "@CURRENT_POSITION": [0.] * 6 + [5.], "@SERVO_ON": 1, "@STATUS": 3, "@EXTSPEED": 10.,
                       "@MODE": 4, "@AUTO_ENABLE": 1, "@PROTECTIVE_STOP": 1}
        self.robslave = FakeRobSlave(self.values)
        for name in ("robot_getvariable", "controller_getvariable", "task_getvariable"):
            getattr(self.wire, name).side_effect = lambda owner, name, option: name
        self.wire.variable_getvalue.side_effect = lambda handle: self.values[handle]
        self.wire.variable_putvalue.side_effect = self.robslave.put
        self.comp = 1
        self.wire.robot_execute.side_effect = lambda robot, command, param=None: (
            self.comp if command == "MotionComp" else None)
        self.client = DensoRobotClient()
        self.client.connect("fake", 5007)
        self.end = self.values["@CURRENT_ANGLE"][:6]; self.end[0] += 1.0
        self.via = list(self.values["@CURRENT_ANGLE"][:6]); self.via[0] += 0.5; self.via[1] += 0.2

    def test_arc_writes_robslave_move_c_with_joint_poses(self):
        self.assertIn("Arc", self.client.move_joints(self.end, 10., path="arc", via=self.via, blend=True))
        self.wire.robot_move.assert_not_called()
        writes = dict((h, v) for h, v in self.robslave.writes)
        np.testing.assert_allclose(writes["J2"], self.via, atol=1e-4)
        np.testing.assert_allclose(writes["J3"], self.end, atol=1e-4)
        # Move C (1002), J poses (2), via J2, @P pass (-1), end J3, do not wait (1), keep speed.
        self.assertEqual(writes["T0"], [1002, 2, 0, 2, 0, -1, 3, 1, 0, -1])
        self.assertEqual([h for h, _ in self.robslave.writes], ["J2", "J3", "T0"])
        self.assertTrue(self.client._motion_active)
        # A queued arc ending exactly (@0) uses path 0.
        following = list(self.end); following[0] += 1.0
        middle = list(self.end); middle[0] += 0.5; middle[1] += 0.2
        self.comp = 0
        self.client.queue_move(following, self.end, 10., path="arc", via=middle)
        self.assertEqual(self.robslave.writes[-1][1][5], 0)

    def test_speed_share_sends_robslave_move_l_and_move_c(self):
        self.client.move_joints(self.end, 10., path="linear", blend=True, share=50)
        self.wire.robot_move.assert_not_called()
        # Move L (1001), J pose (2), @P (-1), J3, do not wait (1), internal speed 50% for this move.
        self.assertEqual([h for h, _ in self.robslave.writes], ["J3", "T0"])
        self.assertEqual(self.robslave.writes[-1][1], [1001, 2, -1, 3, 0, 0, 0, 1, 50, -1])
        np.testing.assert_allclose(self.robslave.writes[0][1], self.end, atol=1e-4)
        following = list(self.end); following[0] += 1.0
        middle = list(self.end); middle[0] += 0.5; middle[1] += 0.2
        self.comp = 0
        self.client.queue_move(following, self.end, 10., path="arc", via=middle, share=25)
        self.assertEqual(self.robslave.writes[-1][1][8], 25)
        # No share: an ordinary Robot_Move, as before.
        further = list(following); further[0] += 1.0
        self.client.queue_move(further, following, 10., path="linear")
        self.wire.robot_move.assert_called_once()

    def test_speed_share_is_checked(self):
        for path, share in (("joint", 50), ("linear", 0.5), ("linear", 150)):
            with self.assertRaises(MotionRejected):
                self.client.move_joints(self.end, 10., path=path, share=share)
        self.assertEqual(self.robslave.writes, [])
        self.wire.robot_move.assert_not_called()

    def test_arc_needs_a_via_point_and_a_free_robslave(self):
        with self.assertRaises(MotionRejected):
            self.client.move_joints(self.end, 10., path="arc")
        self.values["T0"] = [1001.0] + [0.0] * 8 + [-1.0]  # Another command still pending.
        with self.assertRaises(MotionRejected):
            self.client.move_joints(self.end, 10., path="arc", via=self.via)
        self.assertFalse(any(h == "T0" for h, _ in self.robslave.writes))
        self.assertFalse(self.client._motion_active)

    def test_stop_withdraws_an_arc_robslave_has_not_taken(self):
        self.client.move_joints(self.end, 10., path="arc", via=self.via, blend=True)
        self.comp = 0
        self.robslave.hold = True  # RobSlave is busy with the running move.
        following = list(self.end); following[0] += 1.0
        middle = list(self.end); middle[0] += 0.5; middle[1] += 0.2
        with self.assertRaises(MotionRejected):
            self.client.queue_move(following, self.end, 10., path="arc", via=middle, cancelled=lambda: True)
        # Written, then withdrawn because Stop came first; the run itself is still active.
        self.assertEqual(self.values["T0"][0], 0)
        self.assertTrue(self.client._motion_active)
        self.assertFalse(self.client._motion_uncertain)

    def test_feedback_is_read_while_robslave_holds_a_queued_move(self):
        # 2026-12-14 (Project_status 10.1 #2): the wait behind the running move can last a whole
        # move; feedback (reads only) continues meanwhile instead of leaving a gap.
        self.client.move_joints(self.end, 10., path="arc", via=self.via, blend=True)
        self.comp = 0  # The first move is running.
        self.robslave.hold = True
        reads = []

        def feedback():
            reads.append(self.values["T0"][0])
            if len(reads) == 3:  # The running move starts its blend: RobSlave takes the command.
                self.values["T0"] = [0.0] * 9 + [-1.0]
                self.values["I0"] = 2

        self.client.between_steps = feedback
        following = list(self.end); following[0] += 1.0
        middle = list(self.end); middle[0] += 0.5; middle[1] += 0.2
        self.client.queue_move(following, self.end, 10., path="arc", via=middle, blend=True,
                               cancelled=lambda: False)
        self.assertEqual(reads, [self.client.RBS_MOVE_C] * 3)  # Read while the command waited in T0.
        self.assertFalse(self.client._motion_uncertain)

    def test_feedback_poll_while_a_move_waits_in_t0_keeps_the_motion_active(self):
        # Review 2026-12-14 (Project_status 10.1 #12): a status poll in that wait saw MotionComp 1
        # for the move before and ended the motion, so Stop no longer skipped the queued move.
        self.client.move_joints(self.end, 10., path="arc", via=self.via, blend=True)
        self.comp = 0
        self.robslave.hold = True
        polled = []

        def feedback():
            self.comp = 1  # The move before has ended; RobSlave has not yet taken the next.
            polled.append(self.client.motion_status().moving)
            self.assertTrue(self.client._motion_active)
            self.values["T0"] = [0.0] * 9 + [-1.0]
            self.values["I0"] = 2

        self.client.between_steps = feedback
        following = list(self.end); following[0] += 1.0
        middle = list(self.end); middle[0] += 0.5; middle[1] += 0.2
        self.client.queue_move(following, self.end, 10., path="arc", via=middle, blend=True,
                               cancelled=lambda: False)
        self.assertEqual(polled, [True])
        self.assertTrue(self.client._motion_active)  # The taken move runs.
        self.assertFalse(self.client._sending)

    def test_robslave_error_is_uncertain(self):
        def refuse(handle, value):
            FakeRobSlave.put(self.robslave, handle, value)
            if handle == "T0":
                self.values["I0"] = -1
        self.wire.variable_putvalue.side_effect = refuse
        with self.assertRaises(MotionUncertain):
            self.client.move_joints(self.end, 10., path="arc", via=self.via)


class ArcWorkerTests(unittest.TestCase):
    def test_guard_allows_arcs_only_on_a_prechecked_track(self):
        client, checker = MagicMock(), MagicMock()
        worker = RobotWorker(client, checker, collision_guard_enabled=True)
        target = (1.0, 2.0, 3.0, 4.0, 5.0, 6.0)
        with self.assertRaises(MotionRejected):
            worker._validate_collision_path((0,) * 6, target, "arc")
        worker.set_prechecked([target])
        worker._validate_collision_path((0,) * 6, target, "arc")
        checker.validate_path.assert_not_called()


if __name__ == "__main__":
    unittest.main()
