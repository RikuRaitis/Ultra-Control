"""The analysis and the shared session of the robot test scripts (denso_robot_ui/tools)."""
import unittest

import numpy as np

from denso_robot_ui.tools.robot_self_motion_check import step_report


class SelfMotionReportTests(unittest.TestCase):
    def samples(self, joint1):
        return [(i * 0.05, (float(v), 0.0, 0.0, 0.0, 30.0, 0.0), ()) for i, v in enumerate(joint1)]

    def test_reports_tip_error_standstill_and_pause(self):
        # Step 1: 1 s of motion at 10 deg/s with a 0.3 s standstill; 0.5 s pause; step 2: 1 s even.
        one = np.concatenate((np.arange(10) * 0.5, np.full(6, 4.5), 4.5 + np.arange(1, 11) * 0.5))
        still = np.full(10, one[-1])
        two = one[-1] + np.arange(1, 21) * 0.5
        samples = self.samples(np.concatenate((one, still, two, np.full(5, two[-1]))))
        middle = 0.05 * (len(one) + 5)
        tip_of = lambda q: np.array([q[0] * 0.01, 0.0, 0.0])  # noqa: E731
        rows = step_report(samples, [(0.0, middle), (middle, 9.0)], tip_of, np.zeros(3))
        self.assertAlmostEqual(rows[0]["still_s"], 0.3, delta=0.06)
        self.assertEqual(rows[1]["still_s"], 0.0)
        self.assertAlmostEqual(rows[1]["pause_s"], 0.5, delta=0.06)
        self.assertAlmostEqual(rows[0]["tip_off_mm"], one[-1] * 0.01, places=3)

    def test_a_step_without_motion_has_no_values(self):
        rows = step_report(self.samples(np.zeros(20)), [(0.0, 1.0)], lambda q: np.zeros(3), np.zeros(3))
        self.assertIsNone(rows[0]["tip_off_mm"])


if __name__ == "__main__":
    unittest.main()
