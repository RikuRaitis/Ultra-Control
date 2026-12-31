"""Pause and Continue with the arrow beside the move button (ui/pause.py, ui/plot_run.py)."""
import time
import unittest

import numpy as np

from denso_robot_ui.tests import test_plotter, test_resume


class PauseTests(unittest.TestCase):
    setUpClass = classmethod(test_plotter.PlotterTabTests.setUpClass.__func__)
    setUp, tearDown = test_plotter.PlotterTabTests.setUp, test_plotter.PlotterTabTests.tearDown
    wait_for = test_plotter.PlotterTabTests.wait_for
    generate, connect, tip = (getattr(test_resume.ContinueTests, name) for name in ("generate", "connect", "tip"))

    def spin(self, seconds):
        until = time.monotonic() + seconds
        self.wait_for(lambda: time.monotonic() > until)

    def choices(self):
        window = self.window
        return [a.text() for a in window.stop_choice.menu().actions() if a.isVisible()] \
            if not window.stop_choice.isHidden() else []

    def start_plot(self):
        self.generate(guard=True)
        self.connect()
        self.wait_for(lambda: self.window._can_run)
        self.moves, _, _ = self.plotter.run_plan(from_joints=self.plotter._arm_joints())
        self.plotter.plot_or_stop()
        self.wait_for(lambda: self.plotter._run_index >= len(self.moves) // 2, timeout=60)

    def pause_plot(self):
        self.assertEqual(self.choices(), ["Pause"])
        self.assertEqual(self.window.execute.text(), "Stop")  # The button itself stays Stop.
        self.window.pause_action.trigger()
        self.assertIsNone(self.window.sequence)
        self.assertIsNone(getattr(self.plotter, "_stop_box", None))  # No error dialog.
        self.wait_for(lambda: self.window._can_run)
        self.assertEqual(self.window.execute.text(), "Continue")
        self.assertEqual(self.choices(), ["Stop", "Continue"])

    def test_a_paused_plot_stands_still_and_then_finishes(self):
        self.start_plot()
        window, plotter = self.window, self.plotter
        self.pause_plot()
        still = list(window.client._joints)
        self.spin(0.5)
        np.testing.assert_allclose(window.client._joints, still)
        self.assertTrue(window.client._motors_on)
        np.testing.assert_allclose(plotter.interrupted["tip"], self.tip(still), atol=0.1)
        # The pen may be moved away meanwhile (another tab); it comes back to the line.
        window.tabs.setCurrentWidget(window.joint_page)
        self.assertEqual(window.execute.text(), "Execute")
        window.tabs.setCurrentWidget(plotter)
        window.move_or_stop()
        self.wait_for(lambda: plotter.interrupted is None and window.sequence is None, timeout=90)
        self.assertRegex(plotter.track_status.text(), r"^Plot complete", list(window.recent_messages)[-8:])
        self.assertEqual(self.choices(), [])

    def test_the_pen_can_be_jogged_up_during_a_pause(self):
        self.start_plot()
        window, plotter = self.window, self.plotter
        paper = plotter.frame().z
        self.wait_for(lambda: self.tip(window.client._joints)[2] < paper + 0.1 and window.sequence is not None, timeout=30)
        self.pause_plot()
        rest = self.tip(window.client._joints)
        self.wait_for(lambda: np.linalg.norm(plotter.interrupted["tip"] - rest) < 0.1)
        plotter.pen_step(10.0)
        self.wait_for(lambda: self.tip(window.client._joints)[2] > rest[2] + 9.0 and window._can_run, timeout=20)
        self.assertEqual(window.execute.text(), "Continue")
        np.testing.assert_allclose(plotter.interrupted["tip"], rest, atol=0.1)  # Not where it was jogged to.
        window.move_or_stop()
        self.wait_for(lambda: window.sequence is not None, timeout=10)
        run = plotter._run
        down = self.tip(run["moves"][run["lead"]].joints)  # The first move after the way back: pen down.
        self.assertLess(np.linalg.norm((down - rest)[:2]), 5.0)  # The mock cuts across arcs, so not exact.
        self.assertAlmostEqual(down[2], paper, delta=0.2)
        self.wait_for(lambda: window.sequence is None, timeout=90)
        self.assertRegex(plotter.track_status.text(), r"^Plot complete", list(window.recent_messages)[-8:])

    def test_stop_ends_a_paused_plot(self):
        self.start_plot()
        self.pause_plot()
        self.window.stop_action.setChecked(True)
        self.assertEqual(self.window.execute.text(), "Stop")
        self.window.move_or_stop()
        self.assertIsNone(self.plotter.interrupted)
        self.assertEqual((self.window.execute.text(), self.choices()), ("Execute", []))

    def test_a_simulated_plot_freezes_and_runs_on(self):
        self.generate()
        window, plotter = self.window, self.plotter
        window.simulate_mode.setChecked(True)
        window.tabs.setCurrentWidget(plotter)
        window.move_or_stop()
        self.wait_for(lambda: plotter.sim["t"] > 0.2)
        self.assertEqual(self.choices(), ["Pause"])
        window.pause_action.trigger()
        at = plotter.sim["t"]
        self.assertEqual(window.execute.text(), "Continue")
        self.spin(0.5)
        self.assertEqual(plotter.sim["t"], at)
        window.move_or_stop()
        self.wait_for(lambda: plotter.sim["t"] > at)
        self.assertLess(plotter.sim["t"], at + 0.4)  # Without the pause's time.
        self.assertEqual((window.execute.text(), self.choices()), ("Stop", ["Pause"]))
        window.pause_action.trigger()
        window.stop_action.setChecked(True)
        window.move_or_stop()
        self.assertIsNone(plotter.sim)
        self.assertEqual(self.choices(), [])

    def far_move(self, speed=20):
        window = self.window
        self.connect()
        window.tabs.setCurrentWidget(window.joint_page)
        self.wait_for(lambda: window._can_run)
        window.self_collision_guard.setChecked(False)
        window.speed.setValue(speed)
        target = [float(v) for v in window.client._joints]
        target[0] += 40.0
        return target

    def test_a_single_move_goes_on_to_its_target(self):
        window = self.window
        target = self.far_move()
        window._copy_joint_targets(target)
        window.move_or_stop()
        self.wait_for(lambda: window.snapshot.motion.moving)
        self.assertEqual(self.choices(), ["Pause"])
        window.pause_action.trigger()
        self.wait_for(lambda: window._can_run)
        self.assertGreater(abs(window.client._joints[0] - target[0]), 1.0)
        self.assertEqual(window.execute.text(), "Continue")
        window.move_or_stop()
        self.wait_for(lambda: abs(window.client._joints[0] - target[0]) < 0.01, timeout=30)
        self.wait_for(lambda: self.choices() == [])

    def test_a_new_move_replaces_a_paused_one(self):
        window = self.window
        target = self.far_move()
        window._copy_joint_targets(target)
        window.move_or_stop()
        self.wait_for(lambda: window.snapshot.motion.moving)
        window.pause_action.trigger()
        self.wait_for(lambda: window._can_run)
        window.jog_step(window.axis_rows[1], 1.0)
        self.assertIsNone(window.paused)
        self.wait_for(lambda: window._can_run)
        self.assertEqual(window.execute.text(), "Execute")

    def test_a_pause_while_the_move_is_being_sent_is_kept(self):
        window = self.window
        target = self.far_move()
        window._copy_joint_targets(target)
        window.move_or_stop()
        self.assertTrue(window.move_pending)
        window.pause_action.trigger()
        self.assertIsNotNone(window.paused)
        self.wait_for(lambda: window._can_run)
        window.move_or_stop()
        self.wait_for(lambda: abs(window.client._joints[0] - target[0]) < 0.01, timeout=30)

    def test_a_cycle_goes_on_to_the_point_it_was_moving_to(self):
        window = self.window
        target = self.far_move()
        home = [float(v) for v in window.client._joints]
        window.sequence = seq = {"names": ["A", "B"], "joints": [target, home], "index": 0, "repeat": True, "cycle": 1,
                                 "phase": "idle", "kind": "Cycle", "moved": False}
        window._send_sequence_move()
        self.wait_for(lambda: seq["index"] == 1 and window.snapshot.motion.moving, timeout=30)
        window.pause_action.trigger()
        self.assertIsNone(window.sequence)
        self.wait_for(lambda: window._can_run)
        window.move_or_stop()
        self.assertIs(window.sequence, seq)
        self.assertEqual(seq["index"], 1)
        self.wait_for(lambda: seq["cycle"] == 2 and seq["index"] == 0, timeout=30)
        window.stop()


if __name__ == "__main__":
    unittest.main()
