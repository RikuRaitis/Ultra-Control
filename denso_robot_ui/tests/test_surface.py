"""Surfaces (Surface tab, user 2026-12-30): flat planes taught with the pen tip, shown in the 3D view,
plotted on by the Plotter with the pen perpendicular to them."""
import json
import math
import os
from pathlib import Path
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import numpy as np
from PySide6.QtWidgets import QMessageBox

from denso_robot_ui.plotter.surface import (Surface, SurfaceError, SurfacePoint, convex_hull, fit_plane,
                                            inside_outline, surface_from_dict, surface_to_dict, surfaces_from_settings)
from denso_robot_ui.plotter.track import place
from denso_robot_ui.tests import test_plotter  # The module, not its TestCase: no second collection.

# A plane through (300, 0, 50) rising 5° along robot X.
SLOPE = math.tan(math.radians(5.0))


def on_slope(x, y, z0=50.0):
    return [x, y, z0 + (x - 300.0) * SLOPE]


class SurfaceModelTests(unittest.TestCase):
    def test_plane_fit_normal_flatness_and_frame(self):
        points = [on_slope(260, -40), on_slope(340, -40), on_slope(340, 40), on_slope(260, 40)]
        plane = fit_plane(points)
        np.testing.assert_allclose(plane.normal, [-math.sin(math.radians(5)), 0, math.cos(math.radians(5))], atol=1e-9)
        self.assertAlmostEqual(plane.tilt_deg, 5.0, places=6)
        self.assertLess(plane.flatness_mm, 1e-9)
        self.assertAlmostEqual(plane.height_at(320, 10), 50 + 20 * SLOPE, places=9)
        frame = plane.frame(320, 10)
        np.testing.assert_allclose(frame.normal(), plane.normal, atol=1e-9)
        # A 10 mm square in workspace mm lands on the plane, 10 mm a side along it.
        square = np.array([[320, 10], [330, 10], [330, 20], [320, 20]], float)
        placed = place([square], np.array([320.0, 10.0]), frame)[0]
        self.assertLess(np.abs((placed - plane.centre) @ plane.normal).max(), 1e-9)
        self.assertAlmostEqual(np.linalg.norm(placed[1] - placed[0]), 10.0, places=9)
        np.testing.assert_allclose(placed[0], [320, 10, frame.z], atol=1e-9)
        self.assertAlmostEqual(placed[3][1] - placed[0][1], 10.0, places=9)  # Workspace Y is robot Y.
        # The outline: the convex hull, closed.
        outline = plane.outline(points + [on_slope(300, 0)])
        self.assertEqual(len(outline), 5)
        np.testing.assert_allclose(outline[0], outline[-1])

    def test_not_a_plane_and_not_flat(self):
        with self.assertRaises(SurfaceError):
            fit_plane([[0, 0, 0], [100, 0, 0]])
        with self.assertRaises(SurfaceError):
            fit_plane([[0, 0, 0], [50, 0, 0], [100, 0, 0.001]])  # In a line.
        bent = fit_plane([[0, 0, 0], [100, 0, 0], [100, 100, 0], [0, 100, 2.0]])
        self.assertGreater(bent.flatness_mm, 0.4)

    def test_normal_points_to_the_pen_side_and_flips(self):
        up = fit_plane([[0, 0, 5], [100, 0, 5], [0, 100, 5]])
        self.assertGreater(up.normal[2], 0.99)
        self.assertLess(fit_plane([[0, 0, 5], [100, 0, 5], [0, 100, 5]], flip=True).normal[2], -0.99)
        wall = fit_plane([[400, -50, 0], [400, 50, 0], [400, 0, 100]])  # A wall facing the robot.
        np.testing.assert_allclose(wall.normal, [-1, 0, 0], atol=1e-9)
        with self.assertRaises(SurfaceError):
            wall.frame(400, 0)  # Steeper than the Plotter plots on.

    def test_hull_and_inside(self):
        hull = convex_hull([[0, 0], [10, 0], [10, 10], [0, 10], [5, 5]])
        self.assertEqual(len(hull), 4)
        np.testing.assert_array_equal(inside_outline([[5, 5], [10, 5], [11, 5]], hull), [True, True, False])

    def test_settings_round_trip(self):
        surface = Surface("Board", [SurfacePoint("P1", [1, 2, 3], [0, 10, 20, 30, 40, 50]),
                                    SurfacePoint("P2", [4, 5, 6])], flip=True)
        again = surface_from_dict(json.loads(json.dumps(surface_to_dict(surface))))
        self.assertEqual(surface_to_dict(again), surface_to_dict(surface))
        self.assertIsNone(again.points[1].joints)
        surfaces, problems = surfaces_from_settings([surface_to_dict(surface), {"points": []}, "bad"])
        self.assertEqual([s.name for s in surfaces], ["Board"])
        self.assertEqual(len(problems), 2)


class SurfaceTabTests(unittest.TestCase):
    setUpClass = classmethod(test_plotter.PlotterTabTests.setUpClass.__func__)
    setUp = test_plotter.PlotterTabTests.setUp
    tearDown = test_plotter.PlotterTabTests.tearDown
    wait_for = test_plotter.PlotterTabTests.wait_for

    def teach(self, points):
        """A surface with these pen-tip points, as if stored from the target (Simulate)."""
        tab = self.window.surface_tab
        self.window.simulate_mode.setChecked(True)
        tab.add_surface()
        for xyz in points:
            self.window.robot_view.solve_target_xyz_mm(xyz)  # Moves the view's target.
            self.window._show_joint_target([self.window.robot_view.target[f"joint{i}"] for i in range(1, 7)])
            tab.add_point_from_pen()
        return tab.selected()

    def test_teach_edit_delete_and_save(self):
        tab, window = self.window.surface_tab, self.window
        self.assertEqual(window.tabs.tabText(window.tabs.indexOf(tab)), "Surface")
        surface = self.teach([on_slope(260, -40), on_slope(340, -40), on_slope(300, 40)])
        self.assertEqual([p.name for p in surface.points], ["PA", "PB", "PC"])
        for point, wanted in zip(surface.points, [on_slope(260, -40), on_slope(340, -40), on_slope(300, 40)]):
            np.testing.assert_allclose(point.xyz, wanted, atol=0.2)
            self.assertEqual(len(point.joints), 6)
        self.assertIn("tilt 5.0°", tab.fit_label.text())
        # Typed by hand: the value changes and the joints no longer apply.
        tab.table.selectRow(2)
        tab.table.cellWidget(2, 3).setValue(80.0)
        self.assertEqual(surface.points[2].xyz[2], 80.0)
        self.assertIsNone(surface.points[2].joints)
        tab.delete_point()
        self.assertEqual(len(surface.points), 2)
        self.assertIn("Not a plane yet", tab.fit_label.text())
        self.assertFalse(tab.jog_buttons[0].isEnabled())
        # Recompute from joints: the stored joints give the pen tip again.
        surface.points[0].xyz = [0.0, 0.0, 0.0]
        tab.recompute_from_joints()
        np.testing.assert_allclose(surface.points[0].xyz, on_slope(260, -40), atol=0.2)
        saved = tab.settings()
        self.assertEqual(saved["SURFACE_SELECTED"], surface.name)
        self.assertEqual(saved["SURFACES"][-1]["points"][0]["name"], "PA")
        with patch.object(QMessageBox, "question", return_value=QMessageBox.Yes):
            tab.delete_surface()
        self.assertEqual([s.name for s in tab.surfaces], ["Ground", "Paper"])

    def test_shown_in_the_3d_view(self):
        self.teach([on_slope(260, -40), on_slope(340, -40), on_slope(340, 40), on_slope(260, 40)])
        view = self.window.robot_view
        self.wait_for(lambda: len(view._surfaces) == 3 and view._surfaces[-1]["outline"] is not None
                      and len(view._surfaces[-1]["outline"]) == 5, timeout=5)
        shown = view._surfaces[-1]
        self.assertTrue(shown["selected"])
        np.testing.assert_allclose(np.linalg.norm(shown["disc"] - shown["centre"], axis=1), 500.0)  # 50 cm round it,
        np.testing.assert_allclose((shown["disc"] - shown["centre"]) @ shown["normal"], 0.0, atol=1e-9)  # on its plane.
        self.assertTrue(view.surface_fill_item.visible() and view.surface_line_item.visible())
        self.assertEqual(len(view.surface_label_items), 4)
        view.set_item_visible("surfaces", False)
        self.assertFalse(view.surface_line_item.visible())

    def test_pen_perpendicular_and_jog_along_the_normal(self):
        window = self.window
        surface = self.teach([on_slope(300, 0), on_slope(260, -40), on_slope(340, -40), on_slope(340, 40),
                              on_slope(260, 40)])  # The first, in the middle, is previewed below.
        plane = fit_plane(surface.xyz())
        view = window.robot_view
        pen = self.plotter.pen_axis.currentData()

        def pen_axis():
            return view.model.tcp_pose(view.target, view.tool_offset)[:3, pen]

        # Show selected as target: the pen tip on the point, the pen into the surface.
        window.surface_tab.table.selectRow(0)
        window.surface_tab.preview_point()
        tip = view.model.tcp_pose(view.target, view.tool_offset)[:3, 3] * 1000.0
        np.testing.assert_allclose(tip, surface.points[0].xyz, atol=0.2)
        self.assertGreater(float(pen_axis() @ -plane.normal), math.cos(math.radians(0.5)))
        # Jog +10 mm along the normal: the pen tip moves 10 mm straight out.
        window.surface_tab.jog_along_normal(10.0)
        moved = view.model.tcp_pose(view.target, view.tool_offset)[:3, 3] * 1000.0
        np.testing.assert_allclose(moved - tip, plane.normal * 10.0, atol=0.2)
        # Orientation lock into the surface: the locked tool axis stays perpendicular to it.
        self.wait_for(lambda: window.cartesian_surface.findData(surface.name) >= 0, timeout=5)
        window.cartesian_surface.setCurrentIndex(window.cartesian_surface.findData(surface.name))
        window.orientation.setCurrentIndex(1)
        self.assertEqual(window.selected_down_axis(), pen)
        window.xyz[0].setValue(window.xyz[0].value() + 5.0)
        np.testing.assert_allclose(window.down_vector(), -plane.normal, atol=1e-9)
        self.assertGreater(float(pen_axis() @ -plane.normal), math.cos(math.radians(1.0)))

    def test_plot_on_a_surface(self):
        plotter = self.plotter
        surface = self.teach([on_slope(260, -40), on_slope(340, -40), on_slope(340, 40), on_slope(260, 40)])
        plane = fit_plane(surface.xyz())
        plotter.add_file(str(self.svg))
        self.wait_for(lambda: plotter.paper_on.findData(surface.name) >= 0, timeout=5)  # After the tab's 80 ms.
        plotter.paper_on.setCurrentIndex(plotter.paper_on.findData(surface.name))
        self.assertIn("tilt", plotter.surface_info.text())
        frame = plotter.frame()
        np.testing.assert_allclose(frame.normal(), plane.normal, atol=1e-9)
        plotter.generate_track()
        self.wait_for(lambda: plotter.worker is None, timeout=180)
        self.assertIsNotNone(plotter.solution, plotter.track_status.text())
        track = plotter.track
        down = track.points[track.down]
        self.assertLess(np.abs((down - plane.centre) @ plane.normal).max(), 1e-6)  # Drawn on the surface.
        lifted = track.points[~track.down]
        self.assertGreater(((lifted - plane.centre) @ plane.normal).max(), 4.0)  # Lifts along its normal.
        # The pen into the surface at every waypoint.
        view = self.window.robot_view
        pen = plotter.pen_axis.currentData()
        for joints in plotter.solution.joints[::25]:
            axis = view.model.tcp_pose({f"joint{i}": v for i, v in enumerate(joints, 1)}, view.tool_offset)[:3, pen]
            self.assertGreater(float(axis @ -plane.normal), math.cos(math.radians(1.0)))
        # Saved: the surface drawn on, also in a workspace file.
        self.assertEqual(plotter.settings()["PLOTTER_SURFACE"], surface.name)
        path = Path(self.directory.name) / "on surface.workspace.json"
        self.assertTrue(plotter.save_workspace(str(path)))
        self.assertEqual(json.loads(path.read_text(encoding="utf-8"))["surface"]["name"], surface.name)
        # Too few points: Generate refuses and says why.
        del surface.points[2:]
        self.window.surface_tab._fill_table(); self.window.surface_tab._changed()
        self.wait_for(lambda: "Can't plot" in plotter.surface_info.text(), timeout=5)
        plotter.generate_track()
        self.assertIsNone(plotter.worker)
        # Opening the file elsewhere brings the surface back.
        del self.window.surface_tab.surfaces[1:]; self.window.surface_tab._fill_list()
        plotter.open_workspace(str(path))
        self.assertEqual(plotter.on_surface(), surface.name)
        self.assertEqual(len(self.window.surface_tab.surface(surface.name).points), 4)


if __name__ == "__main__":
    unittest.main()
