"""Plot recordings (plotter/recording.py) and the robot test tools (tools/)."""
import contextlib
import io
import json
import tempfile
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

from denso_robot_ui.plotter.recording import analyse, recording_folder, save_recording
from denso_robot_ui.tools import plot_report, robot_feedback_check, robot_probe


class RecordingTests(unittest.TestCase):
    def test_saved_recording_is_analysed(self):
        with tempfile.TemporaryDirectory() as root:
            # Plan: pen down along X from 0 to 100 mm at Z 0; travel above it.
            plan = np.array([[x, 0.0, 0.0] for x in np.linspace(0, 100, 101)] + [[100.0, 0.0, 5.0]])
            down = [True] * 101 + [False]
            times = np.r_[np.linspace(0, 2, 101), 2.5]
            # Feedback: the pen 0.2 mm beside the line, 50 mm/s, 20 samples a second.
            samples = [(10.0 + k * 0.05, (k * 0.1,) * 6, (0.0,) * 6) for k in range(41)]
            tips = {k * 0.1: np.array([k * 2.5, 0.2, 0.0]) for k in range(41)}
            folder = recording_folder(root, "line test.svg")
            self.assertIn("line_test", folder.name)
            save_recording(folder, samples, 10.0, lambda joints: tips[joints[0]], plan, down, times,
                           {"estimate_s": 2.5, "draw_speed_mm_s": 50.0})
            result = analyse(folder)
            self.assertEqual(result["samples"], 41)
            self.assertEqual(result["drawing_samples"], 41)
            self.assertAlmostEqual(result["deviation_mm"]["max"], 0.2, places=3)
            self.assertAlmostEqual(result["drawing_speed_mm_s"]["median"], 50.0, places=1)
            self.assertAlmostEqual(result["measured_s"], 2.0, places=3)
            self.assertEqual(result["measured_to"], "last motion")  # The lift was not recorded.
            self.assertIsNone(result["return_s"])
            self.assertAlmostEqual(result["sample_interval_s"]["median"], 0.05, places=3)
            self.assertTrue((folder / "analysis.csv").exists())
            # The report finds the newest recording.
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                self.assertEqual(plot_report.main([str(folder)]), 0)
            self.assertEqual(json.loads(output.getvalue().split("\n", 1)[1])["samples"], 41)
            self.assertEqual(plot_report.newest(root), folder)

    def test_return_to_start_is_timed_apart_from_the_plot(self):
        """The estimate covers the plan's first point to its last (the lift); the way to the
        start before it and a return after it are reported apart (to_start_s, return_s)."""
        with tempfile.TemporaryDirectory() as root:
            # Plan: start 5 mm above the line, the line, the lift (as a plot's plan).
            plan = np.array([[0.0, 0.0, 5.0]] + [[x, 0.0, 0.0] for x in np.linspace(0, 100, 101)]
                            + [[100.0, 0.0, 5.0]])
            down = [False] + [True] * 101 + [False]
            times = np.r_[0.0, 0.1 + np.linspace(0, 2, 101), 2.5]
            # Way to the start 0–0.25 s, still there to 0.35 s; pen down and line 0.4–2.4 s, lift to
            # 2.65 s, still to 2.9 s, return to X 0 at Z 5 by 3.9 s (samples every 0.05 s).
            path = [np.array([0.0, 0.0, 30.0 - 5.0 * k]) for k in range(6)] + [np.array([0.0, 0.0, 5.0])] * 2
            path += [np.array([k * 2.5, 0.0, 0.0]) for k in range(41)]
            path += [np.array([100.0, 0.0, 5.0 * k / 5]) for k in range(1, 6)]
            path += [np.array([100.0, 0.0, 5.0])] * 5
            path += [np.array([100.0 - 5.0 * k, 0.0, 5.0]) for k in range(1, 21)]
            samples = [(10.0 + k * 0.05, (float(k),) * 6, (0.0,) * 6) for k in range(len(path))]
            folder = recording_folder(root, "return.svg")
            save_recording(folder, samples, 10.0, lambda joints: path[int(joints[0])], plan, down, times,
                           {"estimate_s": 2.5, "draw_speed_mm_s": 50.0})
            result = analyse(folder)
            self.assertEqual(result["measured_to"], "plan end")
            self.assertAlmostEqual(result["to_start_s"], 0.35, places=3)  # Until the last sample at the start.
            self.assertAlmostEqual(result["measured_s"], 2.65 - 0.35, places=3)
            self.assertAlmostEqual(result["return_s"], 3.9 - 2.65, places=3)


class ProbeTests(unittest.TestCase):
    def test_pose_text_and_dry_run(self):
        self.assertEqual(robot_probe.pose_text((1, 2, 3, 180, 0, 90, 5), "@E", ", S=50"),
                         "@E P(1.000, 2.000, 3.000, 180.000, 0.000, 90.000, 5), S=50")
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            robot_probe.main(["rbs", "--t0", "10086,1"])  # Dry run: no connection.
        self.assertIn("[10086.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0]", output.getvalue())
        self.assertIn("Dry run", output.getvalue())

    def test_chain_limits(self):
        for moves in ("100,0,0", "1,0,0;1,0,0;1,0,0;1,0,0;1,0,0;1,0,0", "1,0"):
            with self.assertRaises(SystemExit):
                robot_probe.main(["chain", "--moves", moves])
        with self.assertRaises(SystemExit):
            robot_probe.main(["chain", "--moves", "10,0,0", "--speed", "50"])

    def test_summary_finds_the_corner(self):
        # Through (10, 0) to (10, 10), cutting the corner by 1 mm.
        path = [(x, 0.0) for x in np.linspace(0, 9, 10)] + [(9.6, 0.4), (10.0, 1.0)] + \
               [(10.0, y) for y in np.linspace(2, 10, 9)]
        rows = [(k * 0.05, (0,) * 6, (x, y, 0.0, 0, 0, 0)) for k, (x, y) in enumerate(path)]
        lines = robot_probe.summary(rows, [np.array([10.0, 0.0, 0.0])])
        self.assertIn("corner 1: closest 0.566 mm", lines[1])



class FeedbackCheckTests(unittest.TestCase):
    def run_check(self, *argv):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            code = robot_feedback_check.main(list(argv))
        return code, output.getvalue()

    def test_plan_only_without_a_stage(self):
        with patch.object(robot_feedback_check, "RC7Client") as client:
            code, text = self.run_check()
        self.assertEqual(code, 0)
        self.assertIn("nothing connected", text)
        client.assert_not_called()

    def test_two_connections_only_read_and_close(self):
        wires = []

        def make(*_):
            wire = MagicMock()
            wire.variable_getvalue.return_value = [1.0] * 6 + [5.0]
            wires.append(wire)
            return wire

        with patch.object(robot_feedback_check, "RC7Client", side_effect=make):
            code, text = self.run_check("--two", "--seconds", "0.3", "--hz", "50")
        self.assertEqual(code, 0, text)
        self.assertEqual(len(wires), 2)
        self.assertIn("connection 2:", text)
        self.assertIn("differ by 0.0000", text)
        for wire in wires:
            wire.variable_putvalue.assert_not_called()  # Reads only.
            wire.robot_execute.assert_not_called()
            wire.service_stop.assert_called_once()
            wire.close.assert_called_once()

    def test_refused_second_connection_closes_the_first(self):
        wires = []

        def make(*_):
            wire = MagicMock()
            if wires:
                wire.service_start.side_effect = ConnectionError("refused")
            wires.append(wire)
            return wire

        with patch.object(robot_feedback_check, "RC7Client", side_effect=make):
            code, text = self.run_check("--two", "--seconds", "0.1")
        self.assertEqual(code, 1)
        self.assertIn("REFUSED", text)
        wires[0].service_stop.assert_called_once()
        wires[0].close.assert_called_once()

if __name__ == "__main__":
    unittest.main()
