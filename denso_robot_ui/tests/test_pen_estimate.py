"""Estimated pen track (plotter/pen_estimate.py, v2): it reproduces the measurements it was fitted to."""
import math
import unittest

import numpy as np

from denso_robot_ui.plotter.pen_estimate import blend_start_mm, corner_cut_mm, estimate_pen_track


def square(blend, side=50):
    """Two blended 90° corners of a square's three sides; the last side stops."""
    return [("linear", np.array([[0, 0, 0], [side, 0, 0.0]]), blend),
            ("linear", np.array([[side, 0, 0], [side, side, 0.0]]), blend),
            ("linear", np.array([[side, side, 0], [0, side, 0.0]]), False)]


def cut(track, corner):
    return float(np.linalg.norm(track - np.asarray(corner, float), axis=1).min())


class PenEstimateTests(unittest.TestCase):
    def test_blended_corners_follow_the_t14_photos(self):
        """T14's 30 mm lines (C3 2026-12-17, P1–P5 2026-12-18): a 90° corner cut about 1 mm at 10%,
        3 (C3) to 5 mm (P1) at 20%, 4–6.5 mm at 30/30, 30/10 and 40/40; 10/30 nearly sharp."""
        for (speed, accel), low, high in (((80, 550), 0.6, 1.4), ((160, 1100), 3.0, 5.0), ((240, 1650), 4.0, 6.5),
                                          ((240, 550), 4.0, 6.5), ((320, 2200), 4.0, 6.5), ((80, 1650), 0.0, 0.5)):
            track = estimate_pen_track(square(True, 30), speed, accel)[0]
            self.assertTrue(low <= cut(track, (30, 0, 0)) <= high, (speed, accel, cut(track, (30, 0, 0))))
            self.assertAlmostEqual(cut(track, (30, 30, 0)), cut(track, (30, 0, 0)), delta=0.05)

    def test_slower_acceleration_cuts_more(self):
        fast, slow = (cut(estimate_pen_track(square(True), 80, a)[0], (50, 0, 0)) for a in (1100, 275))
        self.assertLess(fast, slow)

    def test_numeric_pass_and_stops(self):
        """@n passes 0.354 × n mm from a 90° corner (T10); a stop leaves it exact."""
        self.assertAlmostEqual(cut(estimate_pen_track(square(3), 80, 550)[0], (50, 0, 0)), 1.06, delta=0.05)
        self.assertAlmostEqual(cut(estimate_pen_track(square(False), 80, 550)[0], (50, 0, 0)), 0.0)
        self.assertEqual(blend_start_mm(False, 80, 550), 0.0)

    def test_sharper_turns_cut_more(self):
        self.assertLess(corner_cut_mm(45, 5.0), corner_cut_mm(90, 5.0))
        self.assertLess(corner_cut_mm(90, 5.0), corner_cut_mm(170, 5.0))
        self.assertAlmostEqual(corner_cut_mm(90, 1.0), 0.354, places=3)

    def test_a_corner_never_takes_more_than_half_a_move(self):
        short = [("linear", np.array([[0, 0, 0], [4, 0, 0.0]]), True),
                 ("linear", np.array([[4, 0, 0], [4, 50, 0.0]]), False)]
        track = estimate_pen_track(short, 240, 1650)[0]
        self.assertTrue(np.allclose(track[0], [0, 0, 0]))  # The stroke still starts where it did.
        self.assertGreater(cut(track, (2, 0, 0)), -1)
        self.assertLess(np.abs(track[:, 0]).max(), 4.0 + 1e-9)

    def test_arcs_are_drawn_inside_at_speed(self):
        """Within 0.5 mm at 80 mm/s, 2.5–3.6 mm inside at 400 mm/s on a 15 mm radius."""
        t = np.linspace(0, math.pi, 61)
        arc = np.c_[15 * np.cos(t), 15 * np.sin(t), 0 * t]
        for speed, low, high in ((80, 0.0, 0.5), (400, 2.5, 3.6)):
            track = estimate_pen_track([("arc", arc, False)], speed, 550)[0]
            inside = 15 - float(np.linalg.norm(track[30, :2]))
            self.assertTrue(low <= inside <= high, (speed, inside))
        lines = estimate_pen_track([("linear", arc, False)], 400, 550)[0]
        self.assertTrue(np.allclose(lines, arc))  # Lines (and a polyline sent as lines) stay as drawn.

    def test_separate_strokes_stay_apart(self):
        pieces = [("linear", np.array([[0, 0, 0], [10, 0, 0.0]]), False),
                  ("linear", np.array([[0, 20, 0], [10, 20, 0.0]]), False)]
        self.assertEqual(len(estimate_pen_track(pieces, 80, 550)), 2)


if __name__ == "__main__":
    unittest.main()
