import csv
import tempfile
import unittest
from pathlib import Path

import numpy as np

from denso_robot_ui.tools.robot_plot_check import join_report


def _write(path, header, rows):
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(header)
        writer.writerows(rows)


class JoinReportTests(unittest.TestCase):
    def test_a_slowdown_at_the_join_shows_against_the_plan(self):
        # Pen along X at 50 mm/s, down to 20 mm/s within 3 mm of the join at x = 50; plan: no slowdown.
        x = np.arange(0.0, 100.0, 0.5)
        speed = np.where(np.abs(x - 50.0) <= 3.0, 20.0, 50.0)
        t = np.concatenate(([0.0], np.cumsum(np.diff(x) / speed[1:])))
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            header = ["t"] + [f"j{i}" for i in range(1, 7)] + ["x", "y", "z", "rx", "ry", "rz", "tip_x", "tip_y", "tip_z"]
            _write(folder / "feedback.csv", header,
                   [[f"{a:.4f}"] + [0] * 12 + [f"{b:.3f}", 0, 5] for a, b in zip(t, x)])
            _write(folder / "plan.csv", ["t_plan", "x", "y", "z", "down"],
                   [[f"{b / 50.0:.4f}", f"{b:.3f}", 0, 5, 1] for b in x])
            join = join_report(folder, [{"kind": "L→C", "line": "line 1/1", "point": [50.0, 0.0, 5.0]}])[0]
        self.assertAlmostEqual(join["cruise_mm_s"], 50.0, delta=1.0)
        self.assertAlmostEqual(join["lowest_mm_s"], 20.0, delta=2.0)
        self.assertAlmostEqual(join["window_plan_s"], 0.2, delta=0.01)
        self.assertAlmostEqual(join["extra_s"], 6 / 20 + 4 / 50 - 0.2, delta=0.03)
        self.assertLess(join["closest_mm"], 0.01)


if __name__ == "__main__":
    unittest.main()
