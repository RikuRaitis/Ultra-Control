"""Surfaces across the window: Plot to, Cartesian section, Settings checkboxes, selecting and deleting
in the 3D view, the View panel, the sliders and the tab row (user, 2026-12-31)."""
import json
import unittest
from unittest.mock import patch

import numpy as np
from PySide6.QtCore import QPoint, qInstallMessageHandler
from PySide6.QtTest import QTest

from denso_robot_ui import config
from denso_robot_ui.plotter.surface import GROUND_NAME, surface_at, surface_to_dict, with_ground
from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.tests import test_plotter
from denso_robot_ui.ui.spin_slider import SpinSlider
from denso_robot_ui.ui.ultra_window import UltraWindow

REACHED = [1.66, 64.83, 109.09, 13.55, -84.01, -1.43]  # The pen can stand upright here.


class SurfaceUiTests(unittest.TestCase):
    setUpClass = classmethod(test_plotter.PlotterTabTests.setUpClass.__func__)
    tearDown = test_plotter.PlotterTabTests.tearDown
    wait_for = test_plotter.PlotterTabTests.wait_for

    def setUp(self):
        with patch.multiple(config, create=True, POINTS=[], CARTESIAN_SURFACE=None, CARTESIAN_PERPENDICULAR=False,
                            TOOL_DOWN_AXIS=None):
            test_plotter.PlotterTabTests.setUp(self)
        tab = self.window.surface_tab
        self.plotter.plot_on(GROUND_NAME)
        tab.select(tab.surface("Paper"))  # The one those tests plot on.
        tab.delete_surface(ask=False)
        self.wait_for(lambda: list(self.window.surface_checks) == [GROUND_NAME], timeout=5)

    def board(self, name="Board", z=60.0):
        self.window.surface_tab.add(surface_at(name, z, 10.0, 5.0))
        self.wait_for(lambda: name in self.window.surface_checks, timeout=5)
        return self.window.surface_tab.surface(name)

    def test_the_ground_is_always_there(self):
        tab = self.window.surface_tab
        self.assertEqual([s.name for s in tab.surfaces], [GROUND_NAME])
        tab.select(tab.surfaces[0])
        tab.delete_surface(ask=False)
        self.assertEqual([s.name for s in tab.surfaces], [GROUND_NAME])
        plane = tab.surfaces[0].plane()
        np.testing.assert_allclose([*plane.normal, plane.centre[2]], [0, 0, 1, 0], atol=1e-12)
        # A taught Ground at Z 0 gives way to it; one elsewhere keeps its points under another name.
        self.assertEqual(len(with_ground([surface_at(GROUND_NAME, 0.0)])), 1)
        self.assertEqual([s.name for s in with_ground([surface_at(GROUND_NAME, 30.0)])], [GROUND_NAME, "Ground A"])

    def test_plotting_follows_the_chosen_surface(self):
        plotter, board = self.plotter, self.board()
        plotter.plot_on("Board")
        frame, plane = plotter.frame(), board.plane()
        np.testing.assert_allclose(frame.normal(), plane.normal, atol=1e-9)
        self.assertAlmostEqual(float(plane.normal @ (np.array([frame.x, frame.y, frame.z]) - plane.centre)), 0.0, places=6)
        self.assertEqual(plotter.settings()["PLOTTER_SURFACE"], "Board")
        self.window.surface_tab.select(board)
        self.window.surface_tab.delete_surface(ask=False)
        self.assertIsNone(plotter.surface_plane()[0])  # Missing, not silently another height.

    def test_an_old_paper_height_and_tilt_become_a_surface(self):
        old = {"x": 280.0, "y": 10.0, "z": 42.0, "rx": 3.0, "ry": -2.0, "rz": 15.0, "scale": 1.0}
        with patch.multiple(config, create=True, SURFACES=[], PLOTTER_SURFACE=None, PLOTTER_PLACEMENT=old,
                            PLOTTER_WORKSPACE=None, PLOTTER_DRAWING=None, PLOTTER_TOOLPATH=None, PLOTTER_FILE=""):
            window = UltraWindow(MockRobotClient(), mock=True)
        try:
            frame = window.plotter.frame()
            self.assertNotEqual(window.plotter.on_surface(), GROUND_NAME)
            np.testing.assert_allclose([frame.z, frame.rx, frame.ry], [42.0, 3.0, -2.0], atol=1e-3)
        finally:
            window.close()
            self.wait_for(lambda: not window.thread.isRunning())

    def test_each_surface_has_its_own_collision_checkbox(self):
        window, board = self.window, self.board()
        self.assertEqual(list(window.surface_checks), [GROUND_NAME, "Board"])
        self.assertFalse(window.surface_checks["Board"].isChecked())  # Taught ones: off until chosen.
        self.board("Second", 120.0)
        window.surface_checks["Board"].click()
        self.assertTrue(board.check)
        self.assertIn("surface Board", [name for name, _, _ in window.checked_planes()])
        self.assertNotIn("surface Second", [name for name, _, _ in window.checked_planes()])
        window.check_surface(GROUND_NAME, False)
        self.assertEqual([name for name, _, _ in window.checked_planes()], ["surface Board"])
        self.assertTrue(surface_to_dict(board)["check"])
        window.surface_tab.select(board)
        window.surface_tab.delete_surface(ask=False)
        self.wait_for(lambda: list(window.surface_checks) == [GROUND_NAME, "Second"], timeout=5)
        self.assertEqual(window.checked_planes(), [])

    def test_perpendicular_holds_the_tool_to_the_chosen_surface(self):
        window, board = self.window, self.board()
        window._copy_joint_targets(REACHED)
        self.assertIsNone(window.selected_down_axis())  # Free.
        window.cartesian_surface.setCurrentIndex(window.cartesian_surface.findData("Board"))
        window.orientation.setCurrentIndex(1)
        np.testing.assert_allclose(window.down_vector(), -board.plane().normal, atol=1e-6)

        def off():
            view = window.robot_view
            axis = view.model.tcp_pose(view.target)[:3, window.tool_axis()]
            return np.degrees(np.arccos(min(1.0, abs(float(axis @ board.plane().normal)))))
        self.assertLess(off(), 0.1)
        window.xyz[0].setValue(window.xyz[0].value() + 10.0)
        self.assertLess(off(), 0.1)

    def test_everything_selected_can_be_deleted_and_brought_back(self):
        window, plotter, board = self.window, self.plotter, self.board()
        tab = window.surface_tab
        plotter.paper_size.setCurrentIndex(2)
        plotter.add_object_data("square.svg", test_plotter.SQUARE_SVG)
        window.points_tab.append_point("A", [300.0, 0.0, 100.0])
        window.points_tab.append_point("B", [320.0, 0.0, 100.0])

        def state():
            return ([s.name for s in tab.surfaces], [len(s.points) for s in tab.surfaces], plotter.paper_size.currentData(),
                    window.points(), len(plotter.objects))
        for item in (("surface", board), ("surface_point", board, board.points[1]), ("paper",), ("point", 0)):
            with self.subTest(item=item[0]):
                before = state()
                window.pick(item)
                self.assertEqual(window.picked, item)
                window.delete_picked()
                self.assertIsNone(window.picked)
                self.assertNotEqual(state(), before)
                self.assertTrue(window.undo_delete())
                self.assertEqual(state(), before)
        before = state()
        window.pick(("surface", board))
        plotter.select_object(plotter.objects[0])
        self.assertIsNone(window.picked)  # One thing at a time.
        window.delete_picked()
        self.assertEqual(plotter.objects, [])
        self.assertTrue(window.undo_delete())
        self.assertEqual(state(), before)

    def test_the_selected_drawing_has_a_yellow_frame(self):
        plotter, view = self.plotter, self.window.robot_view
        plotter.add_object_data("square.svg", test_plotter.SQUARE_SVG)
        plotter.add_object_data("second.svg", test_plotter.SQUARE_SVG)
        first, second = plotter.objects
        frame, fill = view.plotter_items["selected"], view.selected_fill_item
        for obj in (first, second):
            plotter.select_object(obj)
            self.assertTrue(frame.visible() and fill.visible())
        view.set_item_visible("outline", False)
        self.assertTrue(frame.visible())  # Hiding the Paper outline leaves the selection shown.
        plotter.select_object(None)
        self.assertFalse(frame.visible() or fill.visible())
        plotter.select_object(first)
        self.window.delete_picked()
        plotter.select_object(None)
        self.assertFalse(frame.visible() or fill.visible())

    def test_view_panel_has_one_row_per_surface_and_none_per_point(self):
        window, board = self.window, self.board()
        window.points_tab.append_point("A", [300.0, 0.0, 100.0])
        window.points_tab.refresh_view()
        panel = window.robot_view.panel
        self.assertEqual({group: [entry["label"] for entry in rows] for group, rows in panel.instances.items() if rows},
                         {"surfaces": [GROUND_NAME, "Board"]})
        self.assertTrue(panel.rows["surfaces"].isHidden())  # No row above them: only one per surface.
        self.assertEqual(panel.open_menu("surfaces").editor.key, "surfaces")  # Their style: right click.
        panel.menu.close()
        window._toggle_instance("surfaces", 0)
        panel.toggle_group("surfaces")  # The group's eye: all hidden, then as they were.
        self.assertEqual([s.visible for s in window.surface_tab.surfaces], [False, False])
        self.assertFalse(panel.group_shown("surfaces"))
        panel.toggle_group("surfaces")
        self.assertEqual([s.visible for s in window.surface_tab.surfaces], [False, True])
        window._toggle_instance("surfaces", 0)
        window._toggle_instance("surfaces", 1)
        self.assertFalse(board.visible)
        self.assertNotIn(("surface_point", board.points[0]), [i[::2] for i in [self.marker(board)] if i])
        self.assertFalse(surface_to_dict(board)["visible"])
        window._toggle_instance("surfaces", 1)
        self.assertTrue(board.visible)

    def marker(self, board):
        view = self.window.robot_view
        pixel = view.view.screen_point(np.asarray(board.points[0].xyz) / 1000.0)
        return view.marker_at(pixel.x(), pixel.y()) if pixel is not None else None

    def test_view_panel_scrolls_only_when_it_has_to(self):
        self.window.resize(1300, 1000)
        self.window.show()
        panel = self.window.robot_view.panel
        for number in range(4):
            self.board(f"Board {number}")
            self.app.processEvents()
            self.assertGreaterEqual(panel.scroll.viewport().height(), panel.body.sizeHint().height())
            self.assertFalse(panel.scroll.verticalScrollBar().isVisible())
        for group in list(panel.group_bodies):
            panel.set_group_collapsed(group, False)
        self.window.resize(1300, 500)
        QTest.qWait(50)
        if panel.body.sizeHint().height() > panel.scroll.viewport().height():
            self.assertTrue(panel.scroll.verticalScrollBar().isVisible())  # No room: it scrolls.

    def test_reach_line_belongs_to_its_surface_and_tool(self):
        window, board = self.window, self.board()
        tab = window.surface_tab
        ring = board.plane().disc()[::8]
        board.reach = {"tool": window.tool_tab.tool.name, "generated": "2026-12-31 10:00", "line": ring.tolist()}
        self.assertEqual(len(tab.reach_line(board)), len(ring))
        saved = json.loads(json.dumps(surface_to_dict(board)))
        self.assertEqual(len(saved["reach"]["line"]), len(ring))
        board.reach["tool"] = "another tool"
        self.assertIsNone(tab.reach_line(board))

    def test_sliders_mark_their_special_values_from_the_left_edge(self):
        marked = [s for s in self.plotter.findChildren(SpinSlider) if s.slider.marks]
        self.assertTrue(marked)
        for slider in marked:
            self.assertEqual(slider.slider.marks[0], slider.slider.minimum())
            self.assertEqual(slider.slider.marks, sorted(slider.slider.marks))

    def test_tabs_and_mode_buttons_share_their_edges(self):
        window = self.window
        window.resize(1450, 900)
        window.show()
        QTest.qWait(100)

        def edge(widget, right=False):
            return widget.mapTo(window, QPoint(widget.width() if right else 0, 0)).x()
        rows = {}
        for button in window.tabs.titles.buttons():
            rows.setdefault(button.y(), []).append(button)
        for row in rows.values():
            row.sort(key=lambda b: b.x())
            self.assertEqual((edge(row[0]), edge(row[-1], True)),
                             (edge(window.simulate_mode), edge(window.execute_mode, True)))

    def test_building_the_window_gives_no_qt_warnings(self):
        warnings = []
        previous = qInstallMessageHandler(lambda _kind, _context, text: warnings.append(text))
        try:
            window = UltraWindow(MockRobotClient(), mock=True)
            window.show()
            QTest.qWait(50)
        finally:
            qInstallMessageHandler(previous)
        window.close()
        self.wait_for(lambda: not window.thread.isRunning())
        self.assertEqual([text for text in warnings if "mapTo" in text], [])

    def test_workspace_buttons_are_icons_with_hints(self):
        box = self.plotter
        for name in ("load_button", "remove_button", "up_button", "down_button", "edit_text_button", "open_button",
                     "save_button"):
            button = getattr(box, name)
            self.assertFalse(button.icon().isNull(), name)
            self.assertTrue(button.toolTip() and button.accessibleName(), name)
        self.assertEqual(len({b.mapTo(box, QPoint(0, 0)).y() for b in (box.load_button, box.save_button)}), 1)


if __name__ == "__main__":
    unittest.main()
