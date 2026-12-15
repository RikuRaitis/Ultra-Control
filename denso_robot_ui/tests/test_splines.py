"""Free curves (Move S): grouping a track's line moves between sharp corners, and the
RobSlave spline protocol (ClrSplinePoint / SetSplinePoint / Move S)."""
import math
import os
import time
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import numpy as np

from denso_robot_ui.plotter.track import MAX_SPLINE_POINTS, build_track, corners, robot_moves
from denso_robot_ui.plotter.solve import TrackSolution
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

    def test_definition_waits_for_a_free_command_slot_only_once(self):
        """T0 is empty after a point is done, so it is not read again before the next (10.1 #16)."""
        waits = []
        wait = self.client._wait_rbs_free
        self.client._wait_rbs_free = lambda *args: waits.append(1) or wait(*args)
        self.client.prepare_spline(self.points)
        self.assertEqual(len(waits), 1)  # Only before the first command.

    def test_prepared_curve_is_not_defined_again_and_curves_rotate(self):
        self.assertEqual(self.client.prepare_spline(self.points), 1)
        count = len(self.commands())
        self.client.move_joints(self.points[-1], 10., path="spline", via=self.points, share=50)
        self.assertEqual(len(self.commands()), count + 1)
        self.assertEqual(self.commands()[-1], [1003, 0, 0, 1, 0, 0, 0, 1, 50, -1])
        # The next curves (defined while the first runs) take curves 2, 3, ..., 20, then 1 again.
        self.assertEqual(self.client.SPLINE_CURVES, tuple(range(1, 21)))
        following = [(np.array(p) + [0.8, 0.4, 0, 0, 0, 0]).tolist() for p in self.points]
        self.assertEqual(self.client.prepare_spline(following), 2)
        self.assertEqual(self.client.prepare_spline(self.points[::-1]), 3)
        for curve in range(4, 21):
            shifted = [(np.array(p) + [0.01 * curve, 0, 0, 0, 0, 0]).tolist() for p in self.points]
            self.assertEqual(self.client.prepare_spline(shifted), curve)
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

    def test_queued_move_waits_as_long_as_the_running_move(self):
        """A long travel move keeps RobSlave busy for longer than QUEUE_WAIT_S: the queued
        move waits while MotionComp says the arm is still moving (a plot stopped on this)."""
        import threading
        self.client.move_joints(self.points[-1], 10., path="spline", via=self.points)
        self.comp = 0  # Still moving.
        self.client.QUEUE_WAIT_S = 0.05
        # A queued move waits in RobSlave's command slot until the running move is done.
        self.values["T0"] = [1001.0] + [0.0] * 8 + [-1.0]
        release = threading.Timer(0.4, lambda: self.values.update({"T0": [0.0] * 9 + [-1.0]}))
        release.start()
        self.addCleanup(release.cancel)
        following = [(np.array(p) + [0.8, 0.4, 0, 0, 0, 0]).tolist() for p in self.points]
        before = len(self.commands())
        # Defining the next curve and queuing its Move S both wait for RobSlave; no exception.
        self.client.queue_move(following[-1], self.points[-1], 10., path="spline", via=following, blend=True)
        self.assertGreater(len(self.commands()), before + len(following))
        self.assertEqual(self.commands()[-1][0], 1003)

    def test_written_move_waits_while_robslave_runs_a_long_move(self):
        """RobSlave takes a written Move S only once its previous pass move has started,
        which can be longer than QUEUE_WAIT_S: no withdraw while the arm still moves."""
        import threading
        self.client.move_joints(self.points[-1], 10., path="spline", via=self.points)
        following = [(np.array(p) + [0.8, 0.4, 0, 0, 0, 0]).tolist() for p in self.points]
        self.client.prepare_spline(following)
        self.comp = 0  # Still moving.
        self.client.QUEUE_WAIT_S = 0.05
        self.robslave.hold = True  # Written, but not taken yet.

        def take():
            self.values.update({"T0": [0.0] * 9 + [-1.0], "I0": 2})
        release = threading.Timer(0.4, take)
        release.start()
        self.addCleanup(release.cancel)
        self.client.queue_move(following[-1], self.points[-1], 10., path="spline", via=following, blend=True)
        self.assertEqual(self.commands()[-1][0], 1003)
        self.assertNotIn([0] * 9 + [-1], self.commands()[-1:])  # Not withdrawn.

    def test_written_move_is_withdrawn_when_the_arm_has_stopped(self):
        self.client.move_joints(self.points[-1], 10., path="spline", via=self.points)
        following = [(np.array(p) + [0.8, 0.4, 0, 0, 0, 0]).tolist() for p in self.points]
        self.client.prepare_spline(following)
        self.client.QUEUE_WAIT_S = 0.05
        self.robslave.hold = True
        with self.assertRaises(MotionRejected):
            self.client.queue_move(following[-1], self.points[-1], 10., path="spline", via=following, blend=True)
        self.assertEqual(self.commands()[-1], [0] * 9 + [-1])

    def test_controller_error_ends_the_wait_for_a_written_move(self):
        """A controller error halts RobSlave while MotionComp still says moving (pendant
        0x685B, 2026-12-10): the wait ends at once instead of hanging the run."""
        self.client.move_joints(self.points[-1], 10., path="spline", via=self.points)
        following = [(np.array(p) + [0.8, 0.4, 0, 0, 0, 0]).tolist() for p in self.points]
        self.client.prepare_spline(following)
        self.comp = 0  # Never reports complete.
        self.robslave.hold = True
        self.values["@STATUS"] = 1  # RobSlave halted.
        with self.assertRaisesRegex(MotionUncertain, "RobSlave stopped"):
            self.client.queue_move(following[-1], self.points[-1], 10., path="spline", via=following, blend=True)
        self.assertTrue(self.client._motion_uncertain)

    def test_stop_never_waits_without_limit_for_an_unknown_command(self):
        self.client.move_joints(self.points[-1], 10., path="spline", via=self.points)
        following = [(np.array(p) + [0.8, 0.4, 0, 0, 0, 0]).tolist() for p in self.points]
        self.client.prepare_spline(following)
        self.comp = 0
        self.client.SKIP_WAIT_S = 0.2
        real_put = self.robslave.put

        def put(handle, value):  # T0 then holds a command the app does not know.
            real_put(handle, value)
            if handle == "T0":
                self.values["T0"] = [999.0] + [0.0] * 8 + [-1.0]
        self.wire.variable_putvalue.side_effect = put
        with self.assertRaisesRegex(MotionUncertain, "neither took nor released"):
            self.client.queue_move(following[-1], self.points[-1], 10., path="spline", via=following,
                                   blend=True, cancelled=lambda: True)

    def _busy_while_t0_holds_a_command(self):
        class Busy(Exception):
            hresult = DensoRobotClient.BUSY_HRESULT

        def execute(robot, command, param=None):
            if command == "MotionComp":
                return self.comp
            if command == "MotionSkip" and self.values["T0"][0] > 0:
                raise Busy()
        self.wire.robot_execute.side_effect = execute

    def test_stop_withdraws_a_waiting_command_before_motionskip(self):
        """Robot 2026-12-15 (10.1 #20): Stop during a free curve with the next move in T0.
        RobSlave refuses MotionSkip while T0 holds a command; the read must not fail."""
        self.client.move_joints(self.points[-1], 10., path="spline", via=self.points)
        self.client._continuous = True
        self.comp = 0
        self.values["T0"] = [1001.0] + [0.0] * 8 + [-1.0]  # Written, not yet taken.
        self._busy_while_t0_holds_a_command()
        self.client.request_stop()
        status = self.client.motion_status()
        self.assertTrue(status.moving)
        self.assertEqual(self.values["T0"][0], 0)  # Withdrawn.
        self.assertIn("MotionSkip", [c.args[1] for c in self.wire.robot_execute.call_args_list])

    def test_a_busy_refusal_while_stopping_is_tried_again_not_a_fault(self):
        self.client.move_joints(self.points[-1], 10., path="spline", via=self.points)
        self.client._continuous = True
        self.comp = 0
        self._busy_while_t0_holds_a_command()
        real_put = self.robslave.put

        def keep(handle, value):  # RobSlave takes the command just as it is withdrawn.
            real_put(handle, value)
            if handle == "T0":
                self.values["T0"] = [1001.0] + [0.0] * 8 + [-1.0]
        self.wire.variable_putvalue.side_effect = keep
        self.values["T0"] = [1001.0] + [0.0] * 8 + [-1.0]
        self.client.request_stop()
        started = time.monotonic()
        self.assertTrue(self.client.motion_status().moving)
        self.assertLess(time.monotonic() - started, 0.5)  # Not the 2 s SKIP_WAIT_S.
        self.client._last_skip -= 1
        self.client._skips = self.client.MAX_SKIPS
        with self.assertRaisesRegex(MotionUncertain, "repeated MotionSkip"):
            self.client.motion_status()

    def test_high_path_accuracy_is_switched_once_before_a_move(self):
        self.client.high_path_accuracy = True
        self.client.move_joints(self.points[1], 10., path="linear")
        self.assertEqual(self.commands()[0], [10086] + [0] * 8 + [-1])  # Before the move.
        self.client._motion_active = False  # The move finished.
        before = len(self.commands())
        self.client.move_joints(self.points[2], 10., path="linear")
        self.assertNotIn(10086, [c[0] for c in self.commands()[before:]])  # Already on.
        self.client._motion_active = False
        self.client.high_path_accuracy = False
        self.client.move_joints(self.points[3], 10., path="linear")
        self.assertIn([10087] + [0] * 8 + [-1], self.commands())
        self.client.disconnect()  # Unknown after a reconnect: sent again.
        self.client.connect("fake", 5007)
        self.client.move_joints(self.points[4], 10., path="linear")
        self.assertEqual(self.commands()[-1], [10087] + [0] * 8 + [-1])

    def test_refused_high_path_accuracy_sends_no_move(self):
        self.client.high_path_accuracy = True
        real_put = self.robslave.put

        def refuse(handle, value):
            real_put(handle, value)
            if handle == "T0" and self.robslave.writes[-1][1][0] == 10086:
                self.values["I0"] = -1
        self.wire.variable_putvalue.side_effect = refuse
        with self.assertRaisesRegex(MotionRejected, "high path accuracy on"):
            self.client.move_joints(self.points[1], 10., path="linear")
        self.wire.robot_move.assert_not_called()
        self.assertFalse(self.client._motion_active)

    def test_stop_applies_until_the_next_request_then_the_plot_predefines(self):
        """Review 2026-12-14: a Stop left the flag set, so the next plot's curves were refused
        before its first move. A new request clears it on the GUI thread (clear_stop); the
        worker never clears it, so a Stop pressed while a request is on its way is kept."""
        self.client.move_joints(self.points[-1], 10., path="spline", via=self.points)
        self.client.halt()
        self.client.motion_status()  # Complete.
        following = [(np.array(p) + [0.8, 0.4, 0, 0, 0, 0]).tolist() for p in self.points]
        with self.assertRaisesRegex(MotionRejected, "Stop requested"):
            self.client.prepare_spline(following, in_turn=True)  # The Stop still applies.
        self.client.clear_stop()  # The next plot is started.
        self.client.begin_run()
        self.assertEqual(self.client.prepare_spline(following, in_turn=True), 1)
        # A Stop while a move is on its way is not overwritten by the move itself.
        self.client.request_stop()
        with self.assertRaises(MotionRejected):
            self.client.move_joints(following[-1], 10., path="spline", via=following)

    def test_identical_curves_in_a_plot_get_their_own_numbers(self):
        """Review 2026-12-14: an identical curve took the first one's number without moving the
        rotation on, so curve k + 20 could redefine a number whose Move S was still waiting."""
        curves = [[(np.array(p) + [0.01 * k, 0, 0, 0, 0, 0]).tolist() for p in self.points] for k in range(25)]
        plot = curves[:5] + [curves[2]] + curves[5:]  # The third curve twice.
        self.client.begin_run()
        numbers = [self.client.prepare_spline(c, in_turn=True) for c in plot]
        self.assertEqual(numbers, [k % 20 + 1 for k in range(len(plot))])  # Curve k + 20 reuses curve k's.
        # The same plot again: curves still on their numbers are not defined again.
        self.client.begin_run()
        count = len(self.commands())
        self.assertEqual(self.client.prepare_spline(plot[6], in_turn=True), 1)  # Curve 7 is on number 7 now, not 1.
        self.assertGreater(len(self.commands()), count)  # So it is defined again, on number 1.
        self.client.begin_run()
        small = [c for c in curves[:3]]
        for k, curve in enumerate(small):
            self.client.prepare_spline(curve, in_turn=True)
        self.client.begin_run()
        count = len(self.commands())
        self.assertEqual([self.client.prepare_spline(c, in_turn=True) for c in small], [1, 2, 3])
        self.assertEqual(len(self.commands()), count)  # On their numbers already: nothing sent.

    def test_definition_yields_to_feedback_between_points_and_stop_ends_it(self):
        steps = []
        self.client.between_steps = lambda: steps.append(len(self.commands()))
        self.client.SPLINE_FEEDBACK_S = 0.0  # Every point.
        self.client.prepare_spline(self.points)
        self.assertEqual(len(steps), len(self.points))  # One yield per point, T0 free each time.
        # At the normal interval a fast definition reads feedback once, after the first point.
        del self.client.SPLINE_FEEDBACK_S
        steps.clear()
        start = len(self.commands())
        self.client.prepare_spline([(np.array(p) + [0.3, 0, 0, 0, 0, 0]).tolist() for p in self.points])
        self.assertEqual(steps, [start + 2])  # Clear, then the first point.
        # Stop (here from the yield, as the GUI does from its own thread) ends it at the next point.
        before = len(self.commands())
        self.client.between_steps = self.client.request_stop
        following = [(np.array(p) + [0.8, 0.4, 0, 0, 0, 0]).tolist() for p in self.points]
        with self.assertRaisesRegex(MotionRejected, "Stopped while defining"):
            self.client.prepare_spline(following)
        self.assertEqual(len(self.commands()), before + 2)  # Clear and the first point only.
        self.assertFalse(self.client._motion_uncertain)

    def test_cancelled_flag_ends_definition_between_points(self):
        calls = []
        def cancelled():
            calls.append(1)
            return len(calls) > 3
        with self.assertRaisesRegex(MotionRejected, "Stopped while defining"):
            self.client.prepare_spline(self.points, cancelled=cancelled)
        self.assertLess(len(self.commands()), len(self.points))

    def test_definition_in_parts_carries_on_and_keeps_its_curve_number(self):
        """With a budget, a definition stops after a part (one point at least) and the next
        call carries on; other curves can be defined meanwhile, in their own numbers."""
        start = len(self.commands())
        self.assertIsNone(self.client.prepare_spline(self.points, budget_s=0.0))
        self.assertEqual(len(self.commands()), start + 2)  # Clear and one point.
        following = [(np.array(p) + [0.8, 0.4, 0, 0, 0, 0]).tolist() for p in self.points]
        self.assertEqual(self.client.prepare_spline(following), 2)  # Another curve, its own number.
        while (curve := self.client.prepare_spline(self.points, budget_s=0.0)) is None:
            pass
        self.assertEqual(curve, 1)
        ones = [c for c in self.commands()[start:] if c[0] in (10007, 10008) and c[1] == 1]
        self.assertEqual(ones, [[10007, 1, 0, 0, 0, 0, 0, 0, 0, -1]]
                         + [[10008, 1, 2, 4, 0, 0, 0, 0, 0, -1]] * len(self.points))
        self.assertEqual(self.client.prepare_spline(self.points), 1)  # Defined: nothing sent.
        self.assertEqual(len(self.commands()), start + 2 + len(self.points) + 1 + len(self.points) - 1)
        # A move that needs a curve still being defined finishes it without a budget.
        third = [(np.array(p) + [0.3, 0.1, 0, 0, 0, 0]).tolist() for p in self.points]
        self.assertIsNone(self.client.prepare_spline(third, budget_s=0.0))
        self.assertEqual(self.client.prepare_spline(third), 3)
        # Stop drops a part-defined curve: the next request starts it again from the clear.
        fourth = [(np.array(p) + [0.5, 0.2, 0, 0, 0, 0]).tolist() for p in self.points]
        self.assertIsNone(self.client.prepare_spline(fourth, budget_s=0.0))
        self.client.request_stop()
        with self.assertRaises(MotionRejected):
            self.client.prepare_spline(fourth, budget_s=0.0)
        self.assertEqual(self.client._partial, {})

    def test_robslave_that_stops_taking_commands_is_uncertain(self):
        self.robslave.hold = True  # Like a controller error: RobSlave no longer takes commands.
        self.client.QUEUE_WAIT_S = 0.05
        with self.assertRaises(MotionUncertain):
            self.client.prepare_spline(self.points)
        self.assertTrue(self.client._motion_uncertain)


class PassPointTests(unittest.TestCase):
    def test_near_duplicate_pass_points_are_dropped(self):
        from denso_robot_ui.plotter.track import _distinct_joints, MIN_PASS_POINT_STEP_DEG
        rows = [[0, 0, 0, 0, 0, 0], [1, 0, 0, 0, 0, 0], [1.005, 0, 0, 0, 0, 0], [2, 0, 0, 0, 0, 0],
                [2.004, 0, 0, 0, 0, 0]]
        kept = _distinct_joints(rows)
        self.assertEqual([r[0] for r in kept], [0, 1, 2.004])  # The end stays; the point before it goes.
        steps = [max(abs(a - b) for a, b in zip(p, q)) for p, q in zip(kept, kept[1:])]
        self.assertTrue(all(step >= MIN_PASS_POINT_STEP_DEG for step in steps))
        closed = [[0, 0, 0, 0, 0, 0], [5, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0]]  # Ends where it starts.
        self.assertEqual(_distinct_joints(closed), [[0.0] * 6, [5.0, 0, 0, 0, 0, 0], [0.0] * 6])


if __name__ == "__main__":
    unittest.main()
