"""Start from move: the plot starts at a chosen robot move (Plotter tab; plotter/resume.py start_at)."""
import unittest

import numpy as np

from denso_robot_ui.plotter.resume import _draws, start_at
from denso_robot_ui.tests import test_plotter, test_resume


class StartFromTests(unittest.TestCase):
    setUpClass = classmethod(test_plotter.PlotterTabTests.setUpClass.__func__)
    setUp, tearDown = test_plotter.PlotterTabTests.setUp, test_plotter.PlotterTabTests.tearDown
    wait_for = test_plotter.PlotterTabTests.wait_for
    generate, connect, tip = (getattr(test_resume.ContinueTests, name) for name in ("generate", "connect", "tip"))

    def middle(self, share=0.5):
        """A drawing move about `share` through the plot whose move before it draws too when there is one."""
        moves, track = self.plotter._start_moves, self.plotter.track
        drawing = [k for k in range(2, len(moves)) if _draws(track, moves, k)]
        return drawing[int(share * (len(drawing) - 1))]

    def test_the_field_goes_from_0_to_the_last_drawing_move_and_new_toolpaths_start_at_0(self):
        plotter = self.plotter
        self.assertEqual((plotter.start_move.maximum(), plotter.start_move.isEnabled()), (0, False))
        self.generate()
        moves = plotter._start_moves
        self.assertEqual((plotter.start_move.minimum(), plotter.start_move.value()), (0, 0))
        top = plotter.start_move.maximum()
        self.assertTrue(_draws(plotter.track, moves, top))
        self.assertFalse(any(_draws(plotter.track, moves, k) for k in range(top + 1, len(moves))))
        holder = next(h for h in plotter.spin_sliders if h.spin is plotter.start_move)
        self.assertEqual((holder.slider.minimum(), holder.slider.maximum()), (0, top))
        self.assertIn("whole plot", plotter.start_info.text())
        holder.slider.setValue(self.middle())
        self.assertEqual(plotter.start_move.value(), self.middle())
        self.assertIn(moves[self.middle()].label, plotter.start_info.text())
        self.assertTrue(self.window.robot_view.plotter_items["start_from"].visible())
        plotter.show_moves()  # A speed change keeps it.
        self.assertEqual(plotter.start_move.value(), self.middle())
        plotter.invalidate_track()
        self.assertEqual((plotter.start_move.value(), plotter.start_move.maximum()), (0, 0))
        self.assertFalse(self.window.robot_view.plotter_items["start_from"].visible())

    def test_every_move_can_be_the_start(self):
        self.generate()
        plotter, view = self.plotter, self.window.robot_view
        moves, track, paper = plotter._start_moves, plotter.track, plotter.frame().z
        whole, _, _ = plotter.run_plan()
        for k in range(plotter.start_move.maximum() + 1):
            with self.subTest(move=k, label=moves[k].label):
                plotter.start_move.setValue(k)
                run, _, _ = plotter.run_plan()
                if k <= 1:
                    self.assertEqual([m.joints for m in run], [m.joints for m in whole])
                    continue
                self.assertGreater(self.tip(run[0].joints)[2], paper + 0.5)  # Never starts on the paper.
                entry, rest, first = start_at(view.model, view.tool_offset, track, moves, k, plotter.frame().normal(),
                                              5.0, dict(test_resume.config.JOINT_LIMITS))
                self.assertEqual(rest[-(len(moves) - first):], moves[first:])  # Nothing after it is left out.
                skipped = [j for j in range(k, first) if _draws(track, moves, j)]
                self.assertEqual(skipped, [])
                if _draws(track, moves, k):  # The pen comes straight down where the move begins.
                    np.testing.assert_allclose(rest[0].joints, moves[k - 1].joints)
                    np.testing.assert_allclose(self.tip(entry.joints)[:2], self.tip(rest[0].joints)[:2], atol=0.1)
                # Each move keeps its own planned duration.
                durations = plotter.plot_durations(run)
                back = plotter._plan_back
                self.assertEqual(durations[len(run) - back - (len(moves) - first):len(run) - back],
                                 plotter.timeline.durations[first:])

    def test_the_robot_plots_only_from_there(self):
        self.generate(guard=True)
        self.connect()
        window, plotter = self.window, self.plotter
        self.wait_for(lambda: window._can_run)
        k = self.middle()
        plotter.start_move.setValue(k)
        sent = test_resume.ContinueTests.fail_at(self, window.client, -1)  # Records; never fails.
        plotter.plot_or_stop()
        self.assertTrue(plotter.plotting)
        self.wait_for(lambda: not plotter.start_move.isEnabled(), timeout=2)  # Locked while plotting.
        self.wait_for(lambda: window.sequence is None, timeout=90)
        self.assertRegex(plotter.track_status.text(), r"^Plot complete", list(window.recent_messages)[-8:])
        run = plotter._run["moves"]
        self.assertEqual(len([m for m in run if m.path == "arc" or m.path == "spline"]),
                         len([m for m in plotter._start_moves[k:] if m.path in ("arc", "spline")]))
        self.assertLessEqual(len(sent), len(run))
        first = plotter.track.points[plotter._start_waypoint()]
        drawn = plotter._drawn_until(float(len(plotter.track.points)))
        np.testing.assert_allclose(drawn[0][0], first, atol=0.2)

    def test_simulate_and_go_to_start_use_it(self):
        self.generate()
        window, plotter = self.window, self.plotter
        window.simulate_mode.setChecked(True)
        window.tabs.setCurrentWidget(plotter)
        plotter.start_move.setValue(self.middle())
        place = plotter.track.points[plotter._start_waypoint()]
        window.preview_rate = 1000.0
        plotter.go_to_start()
        self.wait_for(lambda: window._preview_move is None)
        window.preview_rate = 1.0
        self.assertLess(np.linalg.norm((self.tip([s.value() for s in window.joint_spins]) - place)[:2]), 0.5)
        plotter.simulate_or_stop()
        begin = plotter._start_time_s()
        self.assertGreater(begin, 0.0)
        self.assertGreaterEqual(plotter.sim["t"], begin)
        self.assertLess(plotter.sim["t"], begin + 0.5)
        self.assertLess(np.linalg.norm(self.tip([s.value() for s in window.joint_spins]) - place), 60.0)
        plotter.stop_simulation()


if __name__ == "__main__":
    unittest.main()
