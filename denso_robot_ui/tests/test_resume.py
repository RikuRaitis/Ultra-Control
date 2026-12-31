"""Continue a plot that stopped on an error (plotter/resume.py, ui/plot_run.py)."""
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from denso_robot_ui import config
from denso_robot_ui.plotter.resume import resume_moves
from denso_robot_ui.plotter.start_path import NAMES
from denso_robot_ui.plotter.track import smooth_points, stand_in_curve
from denso_robot_ui.robot.motion import MotionRejected
from denso_robot_ui.tests import test_plotter

SHAPES_SVG = (b'<svg xmlns="http://www.w3.org/2000/svg" width="60mm" height="40mm" viewBox="0 0 60 40">'
              b'<path d="M2 2 H20 V12"/><circle cx="12" cy="28" r="8"/><ellipse cx="42" cy="20" rx="14" ry="8"/></svg>')


class ContinueTests(unittest.TestCase):
    setUpClass = classmethod(test_plotter.PlotterTabTests.setUpClass.__func__)
    setUp, tearDown = test_plotter.PlotterTabTests.setUp, test_plotter.PlotterTabTests.tearDown
    wait_for = test_plotter.PlotterTabTests.wait_for

    def generate(self, guard=False):
        shapes = Path(self.directory.name) / "shapes.svg"
        shapes.write_bytes(SHAPES_SVG)
        self.window.self_collision_guard.setChecked(guard)
        self.window.speed.setValue(100)
        self.plotter.load_file(str(shapes))
        self.plotter.generate_track()
        self.wait_for(lambda: self.plotter.worker is None, timeout=60)
        self.assertTrue(self.plotter.solution.reachable, self.plotter.track_status.text())

    def tip(self, joints):
        view = self.window.robot_view
        return view.model.tcp_pose(dict(zip(NAMES, map(float, joints[:6]))), view.tool_offset)[:3, 3] * 1000.0

    def drawn(self, moves, k):
        """Dense points of the whole move k, about 0.1 mm apart."""
        dense = smooth_points(moves[k].path if moves[k].path == "spline" else "linear",
                             self.plotter.track.points[moves[k - 1].point_index:moves[k].point_index + 1])[0]
        at = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(dense, axis=0), axis=1))]
        fine = np.linspace(0.0, at[-1], int(at[-1] / 0.1) + 2)
        return np.column_stack([np.interp(fine, at, dense[:, axis]) for axis in range(3)])

    def resume(self, moves, index, tip, first=1):
        plotter, frame = self.plotter, self.plotter.frame()
        normal = frame.normal()
        return resume_moves(self.window.robot_view.model, self.window.robot_view.tool_offset, plotter.track,
                            plotter.solution.joints, moves, index, first, tip, normal,
                            float(normal @ [frame.x, frame.y, frame.z]), 5.0, dict(config.JOINT_LIMITS))

    def test_every_line_arc_and_curve_goes_on_from_where_the_pen_is(self):
        self.generate()
        moves = self.plotter.robot_moves(self.plotter.solution)
        drawing = [k for k in range(1, len(moves)) if moves[k].path != "joint" and moves[k].drawing
                   and "pen down" not in moves[k].label.lower()
                   and np.ptp(self.plotter.track.points[moves[k - 1].point_index:moves[k].point_index + 1], axis=0)[:2].max() > 1]
        self.assertEqual({moves[k].path for k in drawing}, {"linear", "arc", "spline"})
        for k in drawing:
            dense = self.drawn(moves, k)
            for share in (0.1, 0.5, 0.9):
                for late in (0, 1):  # The feedback may already be at the next move.
                    with self.subTest(move=moves[k].label, path=moves[k].path, share=share, late=late):
                        stopped = dense[int(share * (len(dense) - 1))] + [0.0, 0.0, 0.02]
                        rest = self.resume(moves, min(k + late, len(moves) - 1), stopped)
                        self.assertTrue(rest.on_line)
                        landing, cut = rest.moves[:2]
                        down = self.tip(landing.joints)
                        # Down on the line, at the pen or up to one waypoint before it: no gap.
                        self.assertLess(np.linalg.norm(dense - down, axis=1).min(), 0.1)
                        back = np.linalg.norm(down - stopped)
                        self.assertLess(back, 0.2 if cut.path == "spline" else 2.6)
                        self.assertAlmostEqual(self.tip(rest.entry)[2] - down[2], 5.0, delta=0.15)
                        self.assertEqual(cut.joints, moves[k].joints)
                        self.assertEqual(rest.moves[2:], moves[k + 1:])  # Nothing left out.
                        self.assertEqual(moves[rest.skipped:], rest.moves[2:])
                        if cut.path == "arc":
                            self.assertLess(np.linalg.norm(dense - self.tip(cut.via), axis=1).min(), 0.1)
                        if cut.path == "spline":  # The cut curve keeps to the line.
                            np.testing.assert_allclose(cut.points[0], landing.joints)
                            fit = stand_in_curve([self.tip(q) for q in cut.points])
                            self.assertIsNotNone(fit)
                            curve = fit[0](np.linspace(0, fit[1][-1], 400))
                            off = np.linalg.norm(curve[:, None] - dense[None], axis=2).min(axis=1)
                            self.assertLess(off.max(), 0.15)

    def test_in_the_air_it_goes_on_with_the_next_line(self):
        self.generate()
        moves = self.plotter.robot_moves(self.plotter.solution)
        self.assertIsNone(self.resume(moves, 0, self.tip(moves[0].joints)))  # Nothing drawn: start again.
        paper = self.plotter.frame().z
        lifted = [k for k in range(2, len(moves))
                  if all(self.tip(moves[j].joints)[2] - paper > 3 for j in (k - 1, k))]
        self.assertTrue(lifted)
        for k in lifted:  # Between two lines.
            middle = (self.tip(moves[k].joints) + self.tip(moves[k - 1].joints)) / 2
            rest = self.resume(moves, k, middle)
            self.assertFalse(rest.on_line)
            self.assertEqual(rest.moves, moves[k:])
            self.assertEqual(rest.entry, moves[k - 1].joints)

    def fail_at(self, client, number):
        """The robot stops with an error when the run's move `number` is sent; returns the sent list."""
        sent = []
        for name in ("move_joints", "queue_move"):
            original = getattr(type(client), name).__get__(client)

            def send(targets, *args, _original=original, **kwargs):
                if len(sent) == number:
                    sent.append(None)
                    client.halt(); client._motors_on = False; client._robs_slave_running = False
                    raise MotionRejected("Error 6071 (test)")
                sent.append((kwargs.get("path", "joint"), list(targets)))
                return _original(targets, *args, **kwargs)
            setattr(client, name, send)
        return sent

    def wait_stopped(self):
        """An error has stopped the plot, and the feedback shows the robot off."""
        self.wait_for(lambda: self.plotter.interrupted is not None and not self.window._can_run, timeout=60)
        self.plotter._stop_box.close()

    def connect(self):
        self.window.connection_button.click()
        self.wait_for(lambda: self.window.have_state, timeout=10)
        self.window.tabs.setCurrentWidget(self.plotter)

    def test_continue_after_an_error_finishes_the_plot(self):
        self.generate(guard=True)
        self.connect()
        window, plotter, client = self.window, self.plotter, self.window.client
        moves, _, _ = plotter.run_plan(from_joints=plotter._arm_joints())
        self.assertTrue(window.stop_choice.isHidden())
        sent = self.fail_at(client, len(moves) // 2)
        plotter.plot_or_stop()
        self.wait_stopped()
        # Stop is the default; Continue is chosen with the arrow, then the button pressed.
        self.assertFalse(window.stop_choice.isHidden())
        self.assertEqual(window.execute.text(), "Stop")
        window.continue_action.setChecked(True)
        self.assertEqual(window.execute.text(), "Continue")
        window.move_or_stop()
        self.wait_for(lambda: client._robs_slave_running and client._motors_on, timeout=15)
        self.wait_for(lambda: plotter.interrupted is None and window.sequence is None, timeout=90)
        self.assertRegex(plotter.track_status.text(), r"^Plot complete", list(window.recent_messages)[-8:])
        after = [entry for entry in sent[sent.index(None) + 1:]]
        self.assertEqual([path for path, _ in after][-3:], [m.path for m in moves][-3:])
        np.testing.assert_allclose(self.tip(after[-1][1]), self.tip(moves[-1].joints), atol=0.1)
        self.assertTrue(window.stop_choice.isHidden())
        self.assertTrue(window.stop_action.isChecked())  # The default again.

    def test_the_ways_to_and_from_the_start_are_checked_for_self_collision(self):
        self.generate(guard=True)
        window, plotter = self.window, self.plotter
        middle = list(map(float, plotter.solution.joints[len(plotter.solution.joints) // 2]))
        window.client._joints = list(middle)  # The pen low: up, across and down to the start.
        self.connect()
        moves, _, _ = plotter.run_plan(from_joints=plotter._arm_joints())
        lead, back = plotter._plan_lead, plotter._plan_back
        self.assertGreater(lead, 1)
        self.assertGreater(back, 1)
        checker, checked, refuse = window.worker.collision_checker, [], []
        validate = checker.validate_path

        def record(current, target, **options):
            checked.append(tuple(np.round(target[:6], 6)))
            if refuse and checked[-1] == refuse[0]:
                raise MotionRejected("Self-collision guard: test overlap")
            return validate(current, target, **options)
        checker.validate_path = record
        plotter.plot_or_stop()
        self.wait_for(lambda: window.sequence is None, timeout=90)
        self.assertRegex(plotter.track_status.text(), r"^Plot complete", list(window.recent_messages)[-8:])
        ways = [tuple(np.round(m.joints[:6], 6)) for m in moves[:lead] + moves[len(moves) - back:]]
        self.assertEqual(checked, ways)  # These, and nothing Generate has checked.
        # One that collides is not sent: the arm stays where the move before it ended.
        self.wait_for(lambda: window._can_run)
        window.client._joints = list(middle)
        self.wait_for(lambda: np.allclose(plotter._arm_joints(), window.client._joints, atol=1e-3))
        moves, _, _ = plotter.run_plan(True, plotter._arm_joints())
        self.assertGreater(len(moves), 1)
        refuse.append(tuple(np.round(moves[1].joints[:6], 6)))
        plotter.go_to_start()
        self.wait_for(lambda: window.sequence is None, timeout=60)
        self.assertIn("rejected", plotter.track_status.text())
        np.testing.assert_allclose(window.client._joints, moves[0].joints, atol=0.02)
        plotter._stop_box.close()

    def test_old_feedback_does_not_start_the_continued_plot(self):
        self.generate()
        self.connect()
        window, plotter = self.window, self.plotter
        self.fail_at(window.client, 6)
        plotter.plot_or_stop()
        self.wait_stopped()
        starts = []
        with patch.object(plotter, "_resume", lambda: starts.append(window.client._motors_on)):
            window._can_run = True  # As a sample from before the error shows it.
            plotter.continue_plot()
            self.assertEqual(starts, [])
            self.wait_for(lambda: starts, timeout=15)
        self.assertEqual(starts, [True])  # Only once the motors were on again.
        plotter.forget_interrupted()

    def test_a_second_error_can_be_continued_and_stop_ends_it(self):
        self.generate()
        self.connect()
        window, plotter, client = self.window, self.plotter, self.window.client
        self.fail_at(client, 6)
        plotter.plot_or_stop()
        self.wait_stopped()
        run = plotter.interrupted
        self.fail_at(client, 1)  # On the way back to the line: it goes on from the same place again.
        window.continue_action.setChecked(True)
        window.move_or_stop()
        self.wait_for(lambda: plotter.plotting, timeout=15)
        self.wait_stopped()
        self.assertIs(plotter.interrupted, run)
        self.fail_at(client, 5)
        window.continue_action.setChecked(True)
        window.move_or_stop()
        self.wait_for(lambda: plotter.plotting, timeout=15)
        self.wait_stopped()
        window.stop_action.setChecked(True)
        window.move_or_stop()
        self.assertIsNone(plotter.interrupted)
        self.assertTrue(window.stop_choice.isHidden())
        self.assertIsNone(window.sequence)
        self.wait_for(lambda: window.execute.text() == "Execute", timeout=5)

    def test_the_users_stop_and_a_new_toolpath_offer_no_continue(self):
        self.generate()
        self.connect()
        window, plotter = self.window, self.plotter
        plotter.plot_or_stop()
        self.wait_for(lambda: window.sequence is not None and window.sequence["index"] > 0, timeout=30)
        window.move_or_stop()
        self.wait_for(lambda: window.sequence is None)
        self.assertIsNone(plotter.interrupted)
        self.assertTrue(window.stop_choice.isHidden())
        self.fail_at(window.client, 4)
        self.wait_for(lambda: window._can_run)
        plotter.plot_or_stop()
        self.wait_stopped()
        plotter.scale.setValue(90.0)
        self.assertIsNone(plotter.interrupted)
        self.assertTrue(window.stop_choice.isHidden())


if __name__ == "__main__":
    unittest.main()
