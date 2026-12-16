"""Reach limit (reach_map.py, Tool tab, 3D view), 2026-12-16."""
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
from PySide6.QtWidgets import QApplication

from denso_robot_ui import config
from denso_robot_ui.plotter import reach_map as rm
from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.tests import make_test_tool
from denso_robot_ui.ui.ultra_window import UltraWindow
from denso_robot_ui.ui.view_panel import default_styles


def ring(inner=120.0, outer=250.0, gap_deg=None):
    """A reach function: a ring, open towards -X over `gap_deg` (J1 cannot point there)."""
    def reachable(points):
        r = np.hypot(points[:, 0], points[:, 1])
        ok = (r >= inner) & (r <= outer)
        if gap_deg is not None:
            ok &= np.abs(np.degrees(np.arctan2(points[:, 1], -points[:, 0]))) > gap_deg / 2
        return ok
    return reachable


def bends(line):
    steps = np.diff(line, axis=0)
    steps = steps[np.linalg.norm(steps, axis=1) > 1e-9]
    turn = np.degrees(np.abs(np.arctan2(np.cross(steps[:-1], steps[1:]), np.sum(steps[:-1] * steps[1:], axis=1))))
    return turn


class OutlineTests(unittest.TestCase):
    def test_an_open_ring_is_one_line_out_along_the_outer_edge_and_back_along_the_inner(self):
        line = rm.trace_reach(ring(120.0, 250.0, gap_deg=40.0))
        np.testing.assert_allclose(line[0], line[-1])
        radii = np.hypot(*line.T)
        self.assertLess(abs(radii.max() - 250), rm.EDGE_MM + 0.1)  # The edges to EDGE_MM, not to the ray step.
        self.assertLess(abs(radii.min() - 120), rm.EDGE_MM + 0.1)
        # Smooth arcs: no steps along the edges (only the two ends turn sharply).
        self.assertLessEqual(int(np.sum(bends(line) > 20)), 4)
        self.assertGreater(rm.area_mm2(np.column_stack([line, np.zeros(len(line))])),
                           0.95 * (320 / 360) * np.pi * (250 ** 2 - 120 ** 2))

    def test_a_full_ring_is_joined_round_its_hole(self):
        """The inner edge is joined to the outer edge by a bridge: still one continuous line."""
        line = rm.trace_reach(ring(120.0, 250.0))
        radii = np.hypot(*line.T)
        for inside in (radii < 121, radii > 249):  # Both edges, all the way round.
            angles = np.sort(np.arctan2(line[inside, 1], line[inside, 0]))
            gaps = np.diff(np.concatenate([angles, angles[:1] + 2 * np.pi]))
            self.assertLess(gaps.max(), np.radians(4 * rm.AZIMUTH_STEP_DEG))  # Simplified: arc points may be left out.
        self.assertLessEqual(int(np.sum(bends(line) > 20)), 4)

    def test_nothing_reachable_gives_none(self):
        self.assertIsNone(rm.trace_reach(lambda points: np.zeros(len(points), bool)))

    def test_svg_round_trip_in_robot_coordinates(self):
        line = np.array([[100.0, -50.0], [300.0, -50.0], [300.0, 150.0], [100.0, 150.0], [100.0, -50.0]])
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / rm.REACH_FILE
            rm.write_reach_svg(path, line, {"paper_height_mm": 12.5, "tool": "T"})
            text = path.read_text(encoding="utf-8")
            self.assertIn('id="reach"', text)
            self.assertIn("M 100.00,50.00", text)  # SVG y is -robot Y.
            points, info = rm.read_reach_svg(path)
        np.testing.assert_allclose(points[:, :2], line)
        np.testing.assert_allclose(points[:, 2], 12.5)
        self.assertEqual(info["tool"], "T")
        self.assertIsNone(rm.read_reach_svg(Path(folder) / "missing.svg"))


class ReachTabTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        cls.app.setQuitOnLastWindowClosed(False)

    def setUp(self):
        self.folder = make_test_tool("Reach tool")
        with patch.object(config, "TOOL_PATH", str(self.folder)), \
                patch.object(config, "VIEW_ITEMS", default_styles(), create=True), \
                patch.object(config, "POINTS", [], create=True):
            self.window = UltraWindow(MockRobotClient(), mock=True)
        self.tab = self.window.tool_tab

    def tearDown(self):
        self.window.close()
        deadline = time.monotonic() + 10
        while self.window.thread.isRunning() and time.monotonic() < deadline:
            self.app.processEvents(); time.sleep(0.01)
        self.app.processEvents()

    def test_a_saved_reach_limit_is_shown_and_update_saves_one(self):
        item = self.window.robot_view.plotter_items["reach"]
        self.assertFalse(item.visible())
        self.assertIn("No reach limit yet", self.tab.reach_label.text())
        ring = np.array([[200.0 * np.cos(a), 200.0 * np.sin(a)] for a in np.linspace(0, 2 * np.pi, 50)])
        fake = lambda *args, **kwargs: (rm.write_reach_svg(Path(self.folder) / rm.REACH_FILE, ring,  # noqa: E731
                                                           {"paper_height_mm": 3.0, "tool": "Reach tool",
                                                            "generated": "now"}),
                                        rm.read_reach_svg(Path(self.folder) / rm.REACH_FILE))[1]
        with patch.object(rm, "generate_reach", fake):
            self.tab.update_reach()
            deadline = time.monotonic() + 10
            while self.tab._reach_job is not None and time.monotonic() < deadline:
                self.app.processEvents(); time.sleep(0.01)
        self.assertTrue(item.visible())
        self.assertIn("paper height 3 mm", self.tab.reach_label.text())
        self.tab.select_none()  # No tool: nothing shown.
        self.assertFalse(item.visible())
        self.assertFalse(self.tab.reach_button.isEnabled())


if __name__ == "__main__":
    unittest.main()
