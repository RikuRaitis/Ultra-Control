"""Angles & target rows (AxisRow), the tool-tip ball and the robots' drawing order."""
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from OpenGL.GL import GL_LEQUAL, GL_LESS
from PySide6.QtCore import QPoint, QPointF, QSignalBlocker, Qt
from PySide6.QtGui import QWheelEvent
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.ui.axis_row import AxisRow
from denso_robot_ui.ui.ultra_window import UltraWindow


def wheel(widget, modifiers=Qt.NoModifier, notches=1):
    event = QWheelEvent(QPointF(5, 5), QPointF(5, 5), QPoint(0, 0), QPoint(0, 120 * notches),
                        Qt.NoButton, modifiers, Qt.NoScrollPhase, False)
    QApplication.sendEvent(widget, event)
    return event


class AxisRowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def row(self):
        return AxisRow("J1", -160, 160, decimals=2, suffix=" °", scale=10, small_step=0.1, big_step=5.0)

    def test_wheel_changes_values_only_with_ctrl_or_shift(self):
        row = self.row()
        for widget in (row.spin, row.slider):
            row.spin.setValue(0)
            event = wheel(widget)
            self.assertFalse(event.isAccepted())  # Passed on: the scroll area scrolls.
            self.assertEqual(row.spin.value(), 0)
        wheel(row.spin, Qt.ControlModifier)
        self.assertAlmostEqual(row.spin.value(), 0.1)
        wheel(row.spin, Qt.ShiftModifier, notches=2)
        self.assertAlmostEqual(row.spin.value(), 10.1)
        row.slider.setValue(0)
        wheel(row.slider, Qt.ControlModifier)
        self.assertEqual(row.slider.value(), 1)  # 0.1° in slider steps.
        wheel(row.slider, Qt.ShiftModifier, notches=-1)
        self.assertEqual(row.slider.value(), -49)

    def test_actual_value_marker_and_reset(self):
        row = self.row()
        resets = []
        row.reset_requested.connect(lambda: resets.append(True))
        self.assertFalse(row.reset.isEnabled())
        self.assertIsNone(row.slider.marker())
        row.set_actual(12.34)
        self.assertEqual(row.slider.marker(), 123)
        self.assertIn(row.actual.text(), ("12,3 °", "12.3 °"))  # One decimal; all of them in the tooltip.
        self.assertTrue("12,34" in row.actual.toolTip() or "12.34" in row.actual.toolTip())
        self.assertTrue(row.reset.isEnabled())
        row.reset.click()
        self.assertEqual(resets, [True])
        row.set_actual(None)
        self.assertEqual(row.actual.text(), "—")
        self.assertFalse(row.reset.isEnabled())

    def test_target_and_actual_boxes_have_one_width_in_every_row(self):
        rows = (self.row(), AxisRow("X", -650, 650, decimals=1, suffix=" mm", small_step=1, big_step=10))
        widths = {box.width() for row in rows for box in (row.spin, row.actual)}
        self.assertEqual(len(widths), 1)


class AnglesTabTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        cls.app.setQuitOnLastWindowClosed(False)

    def setUp(self):
        from denso_robot_ui import config
        from denso_robot_ui.ui.view_panel import default_styles
        # Independent of the saved camera mode and view styles in settings.json.
        settings = patch.multiple(config, create=True, VIEW_MODE="3d", VIEW_ITEMS=default_styles(), VIEW_PANEL=None)
        settings.start()
        self.addCleanup(settings.stop)
        self.window = UltraWindow(MockRobotClient(), mock=True)

    def tearDown(self):
        self.window.close()
        deadline = time.monotonic() + 3
        while self.window.thread.isRunning() and time.monotonic() < deadline:
            QTest.qWait(10)
        self.app.processEvents()

    def test_rows_show_actual_and_reset_to_it(self):
        window = self.window
        window.snapshot = SimpleNamespace(joints=[30, 10, 60, 0, 40, 0], motion=None)
        window.have_state = True
        window.robot_view.set_current(window.snapshot.joints)
        window._show_actual_rows()
        self.assertEqual(window.joint_rows[0].slider.marker(), 300)
        np.testing.assert_allclose([row.actual_value for row in window.xyz_rows],
                                   window.robot_view.current_tcp_mm(), atol=1e-9)
        window.joint_rows[0].reset.click()
        self.assertEqual(window.joint_spins[0].value(), 30)
        window.xyz_rows[1].reset.click()
        self.assertAlmostEqual(window.xyz[1].value(), round(window.xyz_rows[1].actual_value, 1), places=6)
        window.clear_state()
        self.assertTrue(all(row.actual_value is None for row in window.joint_rows + window.xyz_rows))

    def test_simulate_mode_sends_nothing(self):
        window = self.window
        self.assertTrue(window.simulate_mode.isChecked())  # Start-up default.
        window.connection_button.click()
        deadline = time.monotonic() + 10
        while not window.have_state and time.monotonic() < deadline:
            self.app.processEvents(); time.sleep(0.01)
        self.assertTrue(window.have_state)
        # (Go to start works in Simulate: it plays the move on the target robot.)
        for button in (window.test_tab.probe_button, window.test_tab.info_button):
            self.assertFalse(button.isEnabled(), button.text())
        moves = []
        window.move_requested.connect(lambda *args: moves.append(args))
        # Simulate plays the move on the target preview only.
        self.assertEqual(window.execute.text(), "Simulate")
        window.joint_spins[0].setValue(window.joint_spins[0].value() + 10)
        window.execute.click()
        self.assertEqual(window.execute.text(), "Stop")
        deadline = time.monotonic() + 10
        while window._preview_move is not None and time.monotonic() < deadline:
            self.app.processEvents(); time.sleep(0.01)
        self.assertIsNone(window._preview_move)
        self.assertEqual(moves, [])
        self.assertAlmostEqual(window.robot_view.target["joint1"], window.joint_spins[0].value())
        self.assertEqual(window.execute.text(), "Simulate")
        execute_width = window.execute.width()
        # Interpolation (on the Settings tab), speed and acceleration are editable on any tab while idle.
        window.tabs.setCurrentWidget(window.plotter)
        self.assertTrue(window.path_type.isEnabled())
        self.assertTrue(window.speed.isEnabled() and window.acceleration.isEnabled())
        window.tabs.setCurrentWidget(window.points_page)
        self.assertTrue(window.speed.isEnabled())
        window.tabs.setCurrentWidget(window.joint_page)
        window.execute_mode.click()  # Starts RobSlave and turns the motors on.
        self.assertFalse(window.simulate_mode.isChecked())
        deadline = time.monotonic() + 10
        while window._robot_step is not None and time.monotonic() < deadline:
            self.app.processEvents(); time.sleep(0.01)
        self.assertTrue(window.client._motors_on and window.client._robs_slave_running)
        self.assertEqual(window.execute_mode.text(), "Execute")  # Green: ready.
        self.assertTrue(window.execute.isEnabled())
        self.assertEqual((window.execute.text(), window.execute.width()), ("Execute", execute_width))
        self.assertTrue(window.settings_page.isAncestorOf(window.self_collision_guard))  # Since 2026-12-14.

    def test_restriction_kept_by_the_wrist_for_j1_to_j3(self):
        window, view = self.window, self.window.robot_view
        window.tool_axis = lambda: 2  # A tool whose axis is the flange's Z.
        names = [f"joint{i}" for i in range(1, 7)]
        window._copy_joint_targets([0, 30, 90, 0, 60, 0])  # Flange Z axis down.
        with QSignalBlocker(window.orientation):
            window.orientation.setCurrentIndex(1)  # Perpendicular to the Ground.
        for joint, value in ((0, 25), (1, 40), (2, 100)):
            window.joint_spins[joint].setValue(value)
            self.assertEqual(window.orientation_text(), "Perpendicular to Ground")
            self.assertEqual(window.joint_spins[joint].value(), value)
            pose = view.model.tcp_pose(dict(zip(names, [s.value() for s in window.joint_spins])))
            self.assertLess(np.degrees(np.arccos(np.clip(-pose[2, 2], -1, 1))), 0.5)
        window.joint_spins[4].setValue(30)  # J5 sets the orientation itself.
        self.assertEqual(window.orientation.currentText(), "Free")

    def test_copied_targets_keep_the_restriction_only_if_they_satisfy_it(self):
        window = self.window
        window.tool_axis = lambda: 2
        with QSignalBlocker(window.orientation):
            window.orientation.setCurrentIndex(1)
        window._copy_joint_targets([10, 30, 90, 0, 60, 0])  # As copying from the robot: flange Z axis down.
        self.assertEqual(window.orientation_text(), "Perpendicular to Ground")
        window._copy_joint_targets([10, 30, 90, 0, 30, 0])  # The tool is tilted: the restriction cannot hold.
        self.assertEqual(window.orientation.currentText(), "Free")

    def test_tabs_scroll_on_their_own_and_never_sideways(self):
        window = self.window
        for index in range(window.tabs.count()):
            scroll, page = window.tabs.scroll_area(index), window.tabs.widget(index)
            self.assertIs(scroll.widget(), page)
            self.assertEqual(scroll.horizontalScrollBarPolicy(), Qt.ScrollBarAlwaysOff)
            self.assertGreaterEqual(scroll.minimumSizeHint().width(),  # The panel cannot get narrower.
                                    page.minimumSizeHint().width() + scroll.verticalScrollBar().sizeHint().width())
        self.assertEqual(window.tabs.indexOf(window.plotter), 1)
        window.tabs.setCurrentWidget(window.points_page)
        self.assertIs(window.tabs.currentWidget(), window.points_page)

    def connect(self):
        window = self.window
        window.connection_button.click()
        deadline = time.monotonic() + 10
        while not window.have_state and time.monotonic() < deadline:
            self.app.processEvents(); time.sleep(0.01)
        self.assertTrue(window.have_state)

    def wait_idle(self):
        window = self.window
        deadline = time.monotonic() + 20
        while (window.move_pending or (window.snapshot.motion and window.snapshot.motion.moving))                 and time.monotonic() < deadline:
            self.app.processEvents(); time.sleep(0.01)
        self.app.processEvents()

    def test_execute_moves_only_from_the_jog_step_buttons(self):
        window = self.window
        self.assertFalse(hasattr(window, "live_mode"))  # The Jog checkbox is gone.
        moves = []
        window.move_requested.connect(lambda *args: moves.append(args))
        self.connect()
        window.execute_mode.setChecked(True)
        window.tabs.setCurrentWidget(window.joint_page)
        # Target edits (joint fields, the surface plotted on) are not sent.
        window.joint_spins[0].setValue(window.joint_spins[0].value() + 5)
        window.plotter.plot_at_height(-20)
        self.app.processEvents()
        self.assertEqual(moves, [])
        # A jog step button moves the robot straight away, from its actual pose.
        actual = list(window.snapshot.joints[:6])
        window.joint_rows[0].step_buttons[1].click()  # +1
        self.assertEqual(len(moves), 1)
        self.assertAlmostEqual(moves[0][0][0], actual[0] + 1, places=1)
        self.assertAlmostEqual(moves[0][0][1], actual[1], places=1)  # The unsent edit is dropped.
        self.wait_idle()

    def test_a_linear_move_never_takes_j5_across_zero(self):
        """Robot 2026-12-17: joint jogs went out as Linear moves and J5 -6.9 -> +3.1 deg stopped
        the RC7 (607F, the wrist figure changes); such a move is refused, a joint move is sent."""
        window = self.window
        moves = []
        window.move_requested.connect(lambda *args: moves.append(args))
        window.snapshot = SimpleNamespace(joints=(0.0, 30.0, 120.0, 0.0, -6.9, 0.0), motion=None)
        window.have_state = True
        messages = []
        window.message = messages.append
        window.path_type.setCurrentIndex(window.path_type.findData("linear"))
        window._request_move((0.0, 30.0, 120.0, 0.0, 3.1, 0.0), "Jog step")
        self.assertEqual(moves, [])
        self.assertIn("607F", messages[-1])
        self.assertFalse(window.move_pending)
        window._request_move((0.0, 30.0, 120.0, 0.0, -9.0, 0.0), "Jog step")  # Same sign: sent.
        self.assertEqual(len(moves), 1)
        window.move_pending = False
        window.path_type.setCurrentIndex(window.path_type.findData("joint"))
        window._request_move((0.0, 30.0, 120.0, 0.0, 3.1, 0.0), "Jog step")  # A joint move may cross.
        self.assertEqual(len(moves), 2)
        window.move_pending = False

    def test_during_a_run_feedback_is_followed_every_sample_and_shown_at_the_display_rate(self):
        """Robot 2026-12-17 (B11): drawn at every feedback sample, the shown app sent plot moves
        about 2x slower than the scripts. The run follows each sample; the screen catches up."""
        from denso_robot_ui.robot.models import RobotState
        from denso_robot_ui.ui.ultra_window import RUN_DISPLAY_MS
        window = self.window
        followed = []
        window._run_feedback = lambda state, motion: followed.append(state.joints[0])
        window.show_state(RobotState((0.0,) * 7, (1.0, 30.0, 120.0, 0.0, -20.0, 0.0)))
        self.assertEqual(window.robot_view.current["joint1"], 1.0)  # No run: shown at once.
        window.sequence = {"phase": "moving", "kind": "Points"}
        for j1 in (2.0, 3.0, 4.0):
            window.show_state(RobotState((0.0,) * 7, (j1, 30.0, 120.0, 0.0, -20.0, 0.0)))
        self.assertEqual(followed, [1.0, 2.0, 3.0, 4.0])
        self.assertEqual(window.snapshot.joints[0], 4.0)
        self.assertEqual(window.robot_view.current["joint1"], 1.0)  # Shown less often during a run ...
        QTest.qWait(RUN_DISPLAY_MS + 50)
        self.assertEqual(window.robot_view.current["joint1"], 4.0)  # ... but the latest sample is shown.
        window.sequence = None

    def test_plotter_pen_z_row_shows_and_moves_the_pen_tip(self):
        window, plotter = self.window, self.window.plotter
        self.assertIsNone(plotter.pen_row.actual_value)
        self.connect()
        tip = window.robot_view.model.tcp_pose(window.robot_view.current, window.robot_view.tool_offset)[2, 3]
        self.assertAlmostEqual(plotter.pen_row.actual_value, tip * 1000, places=6)  # Above the Ground: Z.
        window._copy_joint_targets([1.66, 64.83, 109.09, 13.55, -84.01, -1.43])  # Low enough for the pen to stand upright.
        before = plotter.pen_target_z()
        plotter.pen_row.spin.setValue(before - 5.0)  # Lower the pen tip 5 mm (target only).
        self.assertAlmostEqual(plotter.pen_target_z(), before - 5.0, delta=0.1)
        self.assertLess(plotter.off_perpendicular_deg(), 0.1)  # And turned perpendicular.
        self.assertAlmostEqual(plotter.pen_row.spin.value(), plotter.pen_target_z(), places=1)
        window.xyz[2].setValue(window.xyz[2].value() + 3.0)  # A Cartesian Z edit shows in Pen Z.
        self.assertAlmostEqual(plotter.pen_row.spin.value(), plotter.pen_target_z(), places=1)
        plotter.plot_at_height(40.0)  # Another surface: the height above it.
        self.assertAlmostEqual(plotter.pen_row.spin.value(), window.robot_view.model.tcp_pose(
            window.robot_view.target, window.robot_view.tool_offset)[2, 3] * 1000 - 40.0, delta=0.06)

    def test_tool_tip_ball_marks_the_cartesian_target_point(self):
        window, view = self.window, self.window.robot_view
        from denso_robot_ui.tests import make_test_tool
        window.tool_tab.select_none()  # No tool: the Cartesian point is the flange.
        tip = view.tool_tip_items[1].transform().column(3)
        np.testing.assert_allclose([tip.x(), tip.y(), tip.z()], view.model.tcp_pose(view.target)[:3, 3], atol=1e-6)
        window.tool_tab.load(make_test_tool())  # A tool: its TCP.
        self.assertTrue(window.cartesian_at_tool())
        tip = view.tool_tip_items[1].transform().column(3)
        np.testing.assert_allclose([tip.x(), tip.y(), tip.z()], view.target_tcp_mm() / 1000, atol=1e-6)

    def test_last_pose_is_shown_until_feedback(self):
        from unittest.mock import patch
        from denso_robot_ui import config
        saved = [10.0, 20.0, 80.0, 0.0, 45.0, -30.0]
        with patch.object(config, "LAST_ROBOT_JOINTS", saved, create=True):
            window = UltraWindow(MockRobotClient(), mock=True)
        try:
            names = [f"joint{i}" for i in range(1, 7)]
            self.assertEqual([window.robot_view.current[n] for n in names], saved)
            self.assertEqual([s.value() for s in window.joint_spins], saved)
            self.assertFalse(window.targets_initialized)  # The first feedback still sets the targets.
            self.assertTrue(all(row.actual_value is None for row in window.joint_rows))
        finally:
            window.close()
        # The last feedback is saved also after a disconnect (review 2026-12-14).
        with patch.object(config, "LAST_ROBOT_JOINTS", saved, create=True):
            window = UltraWindow(MockRobotClient(), mock=True)
        try:
            window.connection_button.click()
            deadline = time.monotonic() + 20
            while not window.have_state and time.monotonic() < deadline:
                QTest.qWait(10)
            self.assertTrue(window.have_state)
            last = [round(float(v), 3) for v in window.snapshot.joints[:6]]
            window.clear_state("disconnected")
            self.assertIsNone(window.snapshot)
            with patch.object(config, "save_settings") as save:
                window.save_settings()
            self.assertEqual(save.call_args.kwargs["LAST_ROBOT_JOINTS"], last)
        finally:
            window.close()
        with patch.object(config, "LAST_ROBOT_JOINTS", [999, 0, 0, 0, 0, 0], create=True):
            window = UltraWindow(MockRobotClient(), mock=True)  # Out of limits: ignored.
            try:
                # Inside the patch: after it the saved pose is whatever an earlier test left.
                self.assertIsNone(window._last_pose())
            finally:
                window.close()

    def click(self, row, button=Qt.LeftButton):
        from PySide6.QtGui import QMouseEvent
        row.mousePressEvent(QMouseEvent(QMouseEvent.MouseButtonPress, QPointF(2, 2), QPointF(2, 2), button, button,
                                        Qt.NoModifier))

    def test_view_panel_lists_every_item_in_groups(self):
        from denso_robot_ui.ui.view_panel import GROUPS, ITEMS
        panel = self.window.robot_view.panel
        self.assertTrue(panel.isVisibleTo(self.window.robot_view))  # Always there, even without a plot.
        self.assertEqual(set(panel.rows), set(ITEMS))
        self.assertEqual(list(panel.group_buttons), [key for key, _, _ in GROUPS])
        panel.group_buttons["toolpath"].click()  # Collapse a group...
        self.assertFalse(panel.group_bodies["toolpath"].isVisibleTo(panel))
        self.assertIn("toolpath", panel.panel_settings()["collapsed_groups"])
        panel.group_buttons["toolpath"].click()  # ...and expand it.
        self.assertTrue(panel.group_bodies["toolpath"].isVisibleTo(panel))
        panel.collapse_button.click()
        self.assertFalse(panel.scroll.isVisibleTo(panel))
        self.assertTrue(panel.panel_settings()["collapsed"])

    def test_drawing_is_coloured_by_segment_type(self):
        from denso_robot_ui.ui.view_panel import light_shade, rgba
        view = self.window.robot_view
        line = np.array([[300.0, 0, 50], [310, 0, 50]])
        view.set_plotter_layer("drawing", [("line", line), ("arc", line + 1), ("line", line + 2)])
        lines, arcs = view.plotter_items["drawing"].items["line"], view.plotter_items["drawing"].items["arc"]
        base = rgba(view.style("drawing_line")["color"], view.style("drawing_line")["opacity"])
        np.testing.assert_allclose(lines.color[0], base)                               # First line: bright.
        np.testing.assert_allclose(lines.color[2], (*light_shade(base), base[3]))     # Second line: light.
        np.testing.assert_allclose(arcs.color[0], rgba(view.style("drawing_arc")["color"], 0.95))
        view.panel.set_style("drawing_arc", width=5.0, color="#ff0000")  # Each type has its own style.
        self.assertEqual(arcs.width, 5.0)
        self.assertEqual(lines.width, 2.0)
        np.testing.assert_allclose(arcs.color[0], (1.0, 0.0, 0.0, 0.95))

    def test_clicking_an_item_hides_it(self):
        view = self.window.robot_view
        move = np.array([[300.0, 0, 50], [310, 5, 50]])
        view.set_plotter_moves([("linear", move), ("spline", move + 1)])
        view.set_plotter_layer("pen_down", move)
        row = view.panel.rows["move_spline"]
        self.click(row)
        self.assertFalse(view.style("move_spline")["visible"])
        self.assertFalse(row.swatch.style["visible"])  # The X over the colour boxes.
        self.assertEqual(len(view.plotter_items["track_moves"].pos), 2)  # Only the line move is left.
        view.toggle_item("move_linear")
        self.assertFalse(view.plotter_items["track_moves"].visible())
        view.toggle_item("pen_down")
        self.assertFalse(view.plotter_items["pen_down"].visible())
        for key in ("move_spline", "move_linear", "pen_down"):
            view.toggle_item(key)
        self.assertTrue(view.plotter_items["pen_down"].visible() and view.plotter_items["track_moves"].visible())
        view.toggle_item("grid")
        self.assertFalse(view.grid_item.visible())

    def test_right_click_menu_changes_the_style(self):
        view = self.window.robot_view
        view.set_plotter_layer("waypoints", np.array([[300.0, 0, 50], [310, 0, 50]]))
        menu = view.panel.open_menu("waypoints")
        controls = menu.editor.controls
        self.assertEqual(set(controls), {"opacity", "color", "marker", "size", "reset"})
        controls["opacity"].setValue(40)
        controls["marker"].setCurrentIndex(controls["marker"].findData("cross"))
        controls["size"].setValue(14)
        layer = view.plotter_items["waypoints"]
        self.assertEqual((layer.marker, layer.size), ("cross", 14.0))
        self.assertAlmostEqual(layer.color[3], 0.4)
        controls["reset"].click()
        self.assertEqual((layer.marker, layer.size), ("dot", 5.0))
        line_menu = view.panel.open_menu("travel")
        self.assertEqual(set(line_menu.editor.controls), {"opacity", "color", "width", "reset"})
        line_menu.editor.controls["width"].setValue(4.0)
        self.assertEqual(view.style("travel")["width"], 4.0)
        self.assertEqual(set(view.panel.open_menu("scale_bar").editor.controls), {"reset"})

    def test_panel_snaps_to_the_nearest_corner(self):
        view = self.window.robot_view
        self.window.resize(1400, 900)
        self.window.show()
        self.app.processEvents()
        panel, gl = view.panel, view.view
        panel.load(panel.styles, {"corner": "top_left"})  # The default (the saved corner may differ).
        self.assertEqual(panel.state["corner"], "top_left")
        self.assertEqual((panel.x(), panel.y()), (12, 12))  # Top left: the 3D / 2D switch is top right.
        switch = view.mode_switch
        self.assertEqual(switch.x() + switch.width(), gl.width() - 12)
        self.assertEqual(switch.y(), 12)
        self.assertEqual(gl.compass_rect().right(), gl.width() - 12)
        panel.set_collapsed(True)  # Header only: the full list can be nearly as tall as the view.
        self.app.processEvents()
        panel.move(20, gl.height() - panel.height() - 40)  # Dropped near the lower left.
        panel.snap()
        self.assertEqual(panel.state["corner"], "bottom_left")
        self.assertEqual(panel.x(), 12)
        self.assertEqual(panel.y() + panel.height(), gl.height() - 12)
        panel.move(gl.width() - panel.width() - 10, 30)
        panel.snap()
        self.assertEqual(panel.state["corner"], "top_right")
        self.assertGreater(panel.y(), 100)  # Top right: under the 3D / 2D switch and the compass.

    def test_each_view_mode_keeps_its_robot_opacity(self):
        view = self.window.robot_view
        self.app.processEvents()  # The saved view mode is applied after start-up.
        view.set_view_mode("3d")
        view.set_live_opacity(0.8)
        view.set_target_opacity(0.4)
        view.mode_buttons["2d"].click()
        view.set_live_opacity(0.1)
        view.set_target_opacity(0.0)
        view.mode_buttons["3d"].click()
        self.assertEqual(view._robot_alpha, [0.8, 0.4])
        self.assertIn("80%", view.panel.rows["robot"].label.text())
        view.mode_buttons["2d"].click()
        self.assertEqual(view._robot_alpha, [0.1, 0.0])
        view.mode_buttons["2d"].click()  # Refit only: the opacities stay.
        self.assertEqual(view._robot_alpha, [0.1, 0.0])
        saved = view.panel.style_settings()
        self.assertEqual((saved["robot"]["opacity"], saved["robot"]["opacity_2d"]), (0.8, 0.1))
        self.assertEqual((saved["robot_target"]["opacity"], saved["robot_target"]["opacity_2d"]), (0.4, 0.0))

    def test_overlays_stay_shown_when_the_robot_body_is_hidden(self):
        view = self.window.robot_view
        self.app.processEvents()
        for mode in ("2d", "3d"):
            view.set_view_mode(mode)
            for key in ("tcp_marker_target", "flange_axes_target", "tcp_axes_target", "tool_box_target",
                        "joint_centers_target"):
                view.set_item_visible(key, True)
            view.set_target_opacity(0.0)
            self.assertEqual(view._robot_alpha[1], 0.0, mode)
            self.assertTrue(view.tool_tip_items[1].visible(), mode)
            self.assertTrue(view.tcp_axis_items[1].visible(), mode)
            self.assertTrue(view.tool_axis_items[1].visible(), mode)
            self.assertTrue(view.joint_center_items[1].visible(), mode)
            parts = [item for _, item in view.tool_part_items[1]]
            edges, _ = view.tool_box_items[1]
            self.assertTrue(any(item.visible() for item in parts) or edges.visible(), mode)
            view.set_item_visible("tcp_marker_target", False)
            self.assertFalse(view.tool_tip_items[1].visible(), mode)

    def test_panel_width_stays_the_same(self):
        view = self.window.robot_view
        self.window.resize(1400, 900)
        self.window.show()
        self.app.processEvents()
        panel = view.panel
        width = panel.width()
        for group in ("actual", "target", "scene", "points", "drawing", "toolpath", "run"):
            panel.set_group_collapsed(group, True)
            self.assertEqual(panel.width(), width, group)
        panel.set_collapsed(True)
        self.assertEqual(panel.width(), width)
        panel.set_collapsed(False)
        view.set_live_opacity(0.05)  # "5%" is narrower than "100%".
        self.assertEqual(panel.width(), width)

    def test_points_have_their_own_group(self):
        from denso_robot_ui.ui.view_panel import GROUP_ITEMS
        self.assertEqual(GROUP_ITEMS["points"], ("points", "points_path"))
        self.assertNotIn("points", GROUP_ITEMS["scene"])

    def test_robot_body_click_hides_and_restores_per_mode(self):
        view = self.window.robot_view
        self.app.processEvents()
        view.set_view_mode("3d")
        view.set_live_opacity(0.7)
        row = view.panel.rows["robot"]
        self.click(row)
        self.assertEqual(view._robot_alpha[0], 0.0)
        self.assertFalse(row.swatch._opacity())  # X over the icon.
        view.mode_buttons["2d"].click()
        view.set_live_opacity(0.3)
        self.click(row)
        self.click(row)
        self.assertEqual(view._robot_alpha[0], 0.3)  # 2D brings back its own opacity...
        view.mode_buttons["3d"].click()
        self.click(row)
        self.assertEqual(view._robot_alpha[0], 0.7)  # ...and 3D its own.
        menu = view.panel.open_menu("robot")  # Right click still opens the menu.
        self.assertIn("opacity", menu.editor.controls)
        saved = view.panel.style_settings()["robot"]
        self.assertEqual((saved["previous_opacity"], saved["previous_opacity_2d"]), (0.7, 0.3))

    def test_group_eye_hides_the_group_and_brings_back_what_was_shown(self):
        view = self.window.robot_view
        panel = view.panel
        view.toggle_item("world_axes")  # Hidden before: stays hidden after the eye.
        eye = panel.group_eyes["scene"]
        eye.click()
        self.assertFalse(any(panel.is_shown(k) for k in ("grid", "world_axes", "scale_bar")))
        self.assertFalse(view.grid_item.visible())
        self.assertEqual(panel.panel_settings()["group_restore"]["scene"], ["grid", "scale_bar"])
        eye.click()
        self.assertTrue(panel.is_shown("grid") and panel.is_shown("scale_bar"))
        self.assertFalse(panel.is_shown("world_axes"))
        view.set_live_opacity(0.6)
        panel.group_eyes["actual"].click()  # The robot body goes to 0 % with its group.
        self.assertEqual(view._robot_alpha[0], 0.0)
        self.assertFalse(view.tool_tip_items[0].visible())
        panel.group_eyes["actual"].click()
        self.assertEqual(view._robot_alpha[0], 0.6)
        self.assertTrue(panel.is_shown("tcp_marker"))

    def test_simulated_pen_does_not_cover_the_tcp_marker(self):
        window, view = self.window, self.window.robot_view
        self.assertTrue(window.cartesian_at_tool())  # The test tool is loaded.
        view.set_plotter_layer("sim_pen", np.array([[300.0, 0, 50]]))
        self.assertTrue(view.tool_tip_items[1].visible())
        self.assertFalse(view.plotter_items["sim_pen"].visible())  # The red ball stays red.
        view.set_tool_tip_visible(False, 1)
        self.assertTrue(view.plotter_items["sim_pen"].visible())  # No marker: the dot shows the pen.
        view.set_tool_tip_visible(True, 1)
        self.assertFalse(view.plotter_items["sim_pen"].visible())
        view.set_target_opacity(0.0)  # The marker stays without its robot body: the ball stays red.
        self.assertFalse(view.plotter_items["sim_pen"].visible())
        view.set_target_opacity(0.55)
        self.assertFalse(view.plotter_items["sim_pen"].visible())
        # The marker at the flange, not at the pen (on the view: the window also clears the toolpath).
        view.set_tool(view.tool_offset * 1000.0, False)
        self.assertTrue(view.plotter_items["sim_pen"].visible())

    def test_motion_button_is_stop_while_a_jog_step_moves(self):
        window = self.window
        self.connect()
        window.execute_mode.setChecked(True)
        window.joint_rows[0].step_buttons[0].click()  # +10
        self.assertEqual(window.execute.text(), "Stop")
        self.assertTrue(window.execute.isEnabled())
        self.wait_idle()
        self.assertEqual(window.execute.text(), "Execute")

    def test_faint_robot_does_not_hide_the_other(self):
        view = self.window.robot_view
        view.set_live_opacity(0.02)
        view.set_target_opacity(0.95)
        live, target = view.solid_items[0][1], view.target_items[0][1]
        self.assertEqual(target.depthValue(), 0)  # The more opaque robot is drawn first...
        self.assertEqual(live.depthValue(), 1)    # ...and the faint one where the depth is equal.
        self.assertEqual(target._GLGraphicsItem__glOpts["glDepthFunc"], (GL_LESS,))
        self.assertEqual(live._GLGraphicsItem__glOpts["glDepthFunc"], (GL_LEQUAL,))
        view.set_live_opacity(1.0)
        self.assertEqual(live.depthValue(), 0)
        self.assertEqual(target.depthValue(), 1)

    def test_tool_tip_ball_follows_the_tool_and_setting(self):
        window, view = self.window, self.window.robot_view
        self.assertTrue(window.cartesian_at_tool())  # The test tool is loaded.
        window.joint_spins[1].setValue(25)
        tip = view.tool_tip_items[1].transform().column(3)
        np.testing.assert_allclose([tip.x(), tip.y(), tip.z()], view.target_tcp_mm() / 1000, atol=1e-6)
        self.assertTrue(view.tool_tip_items[1].visible())
        self.click(view.panel.rows["tcp_marker"])  # Live robot only.
        self.assertFalse(view.tool_tip_items[0].visible())
        self.assertTrue(view.tool_tip_items[1].visible())
        self.click(view.panel.rows["tcp_marker_target"])
        self.assertFalse(any(item.visible() for item in view.tool_tip_items))
        view.set_tool_tip_visible(True)
        view.set_target_opacity(0.0)
        self.assertTrue(view.tool_tip_items[1].visible())  # Shown without its robot body.
        view.set_target_opacity(0.55)
        view.panel.set_style("tcp_marker_target", size=8.0, color="#00ff00")  # Radius in mm, colour.
        scale = view.tool_tip_items[1].transform()
        self.assertAlmostEqual(scale.column(0).length(), 2.0, places=5)
        np.testing.assert_allclose(view.tool_tip_items[1].opts["color"][:3], (0.0, 1.0, 0.0))

if __name__ == "__main__":
    unittest.main()
