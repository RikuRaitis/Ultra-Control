"""The analysis and the shared session of the robot test scripts (denso_robot_ui/tools)."""
import unittest

import numpy as np

from denso_robot_ui.tools.robot_self_motion_check import run_report


class SelfMotionReportTests(unittest.TestCase):
    """robot_self_motion_check judges the whole open-ended run (2026-12-16)."""

    def samples(self, joint1):
        return [(i * 0.05, (float(v), 0.0, 0.0, 0.0, 30.0, 0.0), ()) for i, v in enumerate(joint1)]

    def test_reports_tip_error_standstill_and_the_speed_at_joins(self):
        # 1 s at 10 deg/s, a 0.3 s standstill, 1 s at 10 deg/s from 1.3 s, then 1 s at 5 deg/s from 2.3 s.
        one = np.arange(20) * 0.5
        still = np.full(6, one[-1])
        two = one[-1] + np.arange(1, 21) * 0.5
        slow = two[-1] + np.arange(1, 21) * 0.25
        samples = self.samples(np.concatenate((one, still, two, slow, np.full(5, slow[-1]))))
        tip_of = lambda q: np.array([q[0] * 0.01, 0.0, 0.0])  # noqa: E731
        report = run_report(samples, [1.35, 2.35], tip_of, np.zeros(3), window_s=0.8)  # In "two", then in "slow".
        self.assertAlmostEqual(report["still_s"], 0.3, delta=0.06)
        self.assertAlmostEqual(report["tip_off_mm"], slow[-1] * 0.01, places=3)
        self.assertAlmostEqual(report["median_deg_s"], 10.0, delta=0.5)
        self.assertGreater(report["join_speed"][0], 0.9)  # Even speed after the first join.
        self.assertLess(report["join_speed"][1], 0.6)     # The slower part after the second.

    def test_a_run_without_motion_has_no_report(self):
        self.assertIsNone(run_report(self.samples(np.zeros(20)), [], lambda q: np.zeros(3), np.zeros(3)))


if __name__ == "__main__":
    unittest.main()
