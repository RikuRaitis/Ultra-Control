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
        # Independent of the saved camera mode, legend choices and opacities in settings.json.
        settings = patch.multiple(config, create=True, VIEW_MODE="3d", LEGEND_HIDDEN=[],
                                  LIVE_ROBOT_OPACITY=1.0, TARGET_ROBOT_OPACITY=0.55,
                                  LIVE_ROBOT_OPACITY_2D=1.0, TARGET_ROBOT_OPACITY_2D=0.55)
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
        for button in (window.motor_toggle, window.slave_toggle, window.test_tab.probe_button,
                       window.test_tab.info_button, window.plotter.start_button):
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
        # Path type, speed and acceleration only count on Angles & target and Points.
        window.tabs.setCurrentWidget(window.plotter)
        self.assertFalse(window.speed.isEnabled() or window.acceleration.isEnabled() or window.path_type.isEnabled())
        window.tabs.setCurrentWidget(window.points_page)
        self.assertTrue(window.speed.isEnabled())
        window.tabs.setCurrentWidget(window.joint_page)
        window.execute_mode.click()
        self.assertFalse(window.simulate_mode.isChecked())
        self.assertTrue(window.execute.isEnabled())
        self.assertEqual((window.execute.text(), window.execute.width()), ("Execute", execute_width))
        self.assertIs(window.self_collision_guard.parentWidget(), window.simulate_mode.parentWidget())
        self.assertTrue(window.slave_toggle.isEnabled() or window.motor_toggle.isEnabled())

    def test_restriction_kept_by_the_wrist_for_j1_to_j3(self):
        window, view = self.window, self.window.robot_view
        names = [f"joint{i}" for i in range(1, 7)]
        window._copy_joint_targets([0, 30, 90, 0, 60, 0])  # Flange Z axis down.
        with QSignalBlocker(window.axis_down):
            window.axis_down.setCurrentIndex(1)  # Tool Z down.
        for joint, value in ((0, 25), (1, 40), (2, 100)):
            window.joint_spins[joint].setValue(value)
            self.assertEqual(window.axis_down.currentText(), "Tool Z down")
            self.assertEqual(window.joint_spins[joint].value(), value)
            pose = view.model.tcp_pose(dict(zip(names, [s.value() for s in window.joint_spins])))
            self.assertLess(np.degrees(np.arccos(np.clip(-pose[2, 2], -1, 1))), 0.5)
        window.joint_spins[4].setValue(30)  # J5 sets the orientation itself.
        self.assertEqual(window.axis_down.currentText(), "Free")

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

    def test_live_mode_sends_target_changes_and_only_on_two_tabs(self):
        window = self.window
        moves = []
        window.move_requested.connect(lambda *args: moves.append(args))
        self.assertFalse(window.live_mode.isEnabled())  # Not connected.
        self.connect()
        window.tabs.setCurrentWidget(window.points_page)
        self.assertFalse(window.live_mode.isEnabled())
        window.tabs.setCurrentWidget(window.joint_page)
        self.assertTrue(window.live_mode.isEnabled())
        window.live_mode.click()
        self.assertEqual(moves, [])  # Entering Live starts from the actual pose.
        np.testing.assert_allclose([s.value() for s in window.joint_spins], window.snapshot.joints[:6], atol=0.01)
        self.assertFalse(window.execute.isEnabled())
        window.joint_spins[0].setValue(window.joint_spins[0].value() + 5)
        self.assertEqual(len(moves), 1)
        self.assertAlmostEqual(moves[0][0][0], window.joint_spins[0].value(), places=2)
        self.wait_idle()
        # The plotter's paper Z moves the pen tip in Live mode.
        window.tabs.setCurrentWidget(window.plotter)
        self.assertTrue(window.live_mode.isChecked())
        before = window.robot_view.model.tcp_pose(window.robot_view.target, window.robot_view.tool_offset)[:3, 3]
        window.plotter.place_spins["z"].setValue(before[2] * 1000 - 20)
        after = window.robot_view.model.tcp_pose(window.robot_view.target, window.robot_view.tool_offset)[:3, 3]
        np.testing.assert_allclose(after * 1000, before * 1000 - [0, 0, 20], atol=0.05)
        self.assertEqual(len(moves), 2)
        window.tabs.setCurrentWidget(window.tool_page)
        self.assertTrue(window.simulate_mode.isChecked())  # Leaving the two tabs ends Live.
        self.assertFalse(window.live_mode.isEnabled())

    def test_plotter_paper_z_row_shows_the_pen_tip(self):
        window, plotter = self.window, self.window.plotter
        self.assertIsNone(plotter.z_row.actual_value)
        self.connect()
        tip = window.robot_view.model.tcp_pose(window.robot_view.current, window.robot_view.tool_offset)[2, 3]
        self.assertAlmostEqual(plotter.z_row.actual_value, tip * 1000, places=6)
        plotter.z_row.reset.click()
        self.assertAlmostEqual(plotter.place_spins["z"].value(), round(tip * 1000, 1), places=6)
        self.assertEqual(plotter.z_row.slider.value(), round(plotter.place_spins["z"].value() * 10))

    def test_tool_tip_ball_marks_the_cartesian_target_point(self):
        window, view = self.window, self.window.robot_view
        window.set_cartesian_at_tool(False)
        tip = view.tool_tip_items[1].transform().column(3)
        np.testing.assert_allclose([tip.x(), tip.y(), tip.z()], view.model.tcp_pose(view.target)[:3, 3], atol=1e-6)
        window.set_cartesian_at_tool(True)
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
        with patch.object(config, "LAST_ROBOT_JOINTS", [999, 0, 0, 0, 0, 0], create=True):
            window = UltraWindow(MockRobotClient(), mock=True)  # Out of limits: ignored.
        try:
            self.assertIsNone(window._last_pose())
        finally:
            window.close()

    def test_plot_setting_hides_and_restores_the_plotter_layers(self):
        window, view = self.window, self.window.robot_view
        outline = np.array([[250, -50, 100], [350, -50, 100], [350, 50, 100], [250, 50, 100], [250, -50, 100]], float)
        view.set_plotter_layer("outline", outline)
        view.set_plotter_moves([("spline", outline[:3])])
        window.show_plot.setChecked(False)
        self.assertFalse(any(item.visible() for item in view.plotter_items.values()))
        view.set_plotter_layer("drawing", [outline[:2]])  # New data stays hidden too.
        self.assertFalse(view.plotter_items["drawing"].visible())
        window.show_plot.setChecked(True)
        self.assertTrue(all(view.plotter_items[key].visible() for key in ("outline", "drawing", "track_moves")))

    def test_legend_lists_every_plot_colour_and_fits(self):
        from denso_robot_ui.ui.robot_view import LEGEND_ENTRIES
        view = self.window.robot_view
        view.set_plotter_moves([("spline", np.array([[300.0, 0, 50], [310, 5, 50], [320, 0, 50]]))])
        self.assertTrue(view.legend.isVisibleTo(view))
        texts = [row.label.text() for row in view.legend.rows.values()]
        self.assertEqual(texts, [text for _, _, _, text in LEGEND_ENTRIES])
        self.assertGreaterEqual(view.legend.sizeHint().height(),
                                len(LEGEND_ENTRIES) * view.legend.fontMetrics().height())

    def test_drawing_is_coloured_by_segment_type(self):
        from denso_robot_ui.ui.robot_view import DRAWING_COLORS
        view = self.window.robot_view
        line = np.array([[300.0, 0, 50], [310, 0, 50]])
        view.set_plotter_layer("drawing", [("line", line), ("arc", line + 1), ("line", line + 2)])
        colors = view.plotter_items["drawing"].color
        np.testing.assert_allclose(colors[0], DRAWING_COLORS["line"][0])   # First line: bright.
        np.testing.assert_allclose(colors[2], DRAWING_COLORS["arc"][0])
        np.testing.assert_allclose(colors[4], DRAWING_COLORS["line"][1])   # Second line: light.
        self.assertTrue(view.legend.isVisibleTo(view))  # A drawing alone shows the legend.

    def test_legend_click_hides_a_type(self):
        from PySide6.QtGui import QMouseEvent
        view = self.window.robot_view
        move = np.array([[300.0, 0, 50], [310, 5, 50]])
        view.set_plotter_moves([("linear", move), ("spline", move + 1)])
        view.set_plotter_layer("pen_down", move)
        row = view.legend.rows["move_spline"]
        click = QMouseEvent(QMouseEvent.MouseButtonPress, QPointF(2, 2), QPointF(2, 2), Qt.LeftButton,
                            Qt.LeftButton, Qt.NoModifier)
        row.mousePressEvent(click)
        self.assertEqual(view.hidden_legend, {"move_spline"})
        self.assertTrue(row.swatch.hidden)  # The X over the colour boxes.
        self.assertEqual(len(view.plotter_items["track_moves"].pos), 2)  # Only the line move is left.
        view.toggle_legend_entry("move_linear")
        self.assertFalse(view.plotter_items["track_moves"].visible())
        self.assertTrue(view.legend.isVisibleTo(view))  # Still there to show them again.
        view.toggle_legend_entry("pen_down")
        self.assertFalse(view.plotter_items["pen_down"].visible())
        view.set_hidden_legend([])
        self.assertTrue(view.plotter_items["pen_down"].visible() and view.plotter_items["track_moves"].visible())
        self.assertFalse(row.swatch.hidden)

    def test_each_view_mode_keeps_its_robot_opacity(self):
        window, view = self.window, self.window.robot_view
        self.app.processEvents()  # The saved view mode is applied after start-up.
        view.set_view_mode("3d")
        window.live_opacity.setValue(80); window.target_opacity.setValue(40)
        view.mode_buttons["2d"].click()
        window.live_opacity.setValue(10); window.target_opacity.setValue(0)
        view.mode_buttons["3d"].click()
        self.assertEqual((window.live_opacity.value(), window.target_opacity.value()), (80, 40))
        self.assertAlmostEqual(view._robot_alpha[0], 0.8)
        view.mode_buttons["2d"].click()
        self.assertEqual((window.live_opacity.value(), window.target_opacity.value()), (10, 0))
        view.mode_buttons["2d"].click()  # Refit only: the opacities stay.
        self.assertEqual(window.live_opacity.value(), 10)
        self.assertEqual(window._opacity_settings(), dict(LIVE_ROBOT_OPACITY=0.8, TARGET_ROBOT_OPACITY=0.4,
                                                          LIVE_ROBOT_OPACITY_2D=0.1, TARGET_ROBOT_OPACITY_2D=0.0))

    def test_jog_button_is_stop_while_moving(self):
        window = self.window
        self.connect()
        window.live_mode.click()
        self.assertFalse(window.execute.isEnabled())  # Jog: moves go by themselves.
        window.joint_spins[0].setValue(window.joint_spins[0].value() + 20)
        self.assertEqual(window.execute.text(), "Stop")
        self.assertTrue(window.execute.isEnabled())
        self.wait_idle()
        self.assertFalse(window.execute.isEnabled())

    def test_faint_robot_does_not_hide_the_other(self):
        window, view = self.window, self.window.robot_view
        window.live_opacity.setValue(2)
        window.target_opacity.setValue(95)
        live, target = view.solid_items[0][1], view.target_items[0][1]
        self.assertEqual(target.depthValue(), 0)  # The more opaque robot is drawn first...
        self.assertEqual(live.depthValue(), 1)    # ...and the faint one where the depth is equal.
        self.assertEqual(target._GLGraphicsItem__glOpts["glDepthFunc"], (GL_LESS,))
        self.assertEqual(live._GLGraphicsItem__glOpts["glDepthFunc"], (GL_LEQUAL,))
        window.live_opacity.setValue(100)
        self.assertEqual(live.depthValue(), 0)
        self.assertEqual(target.depthValue(), 1)

    def test_tool_tip_ball_follows_the_tool_and_setting(self):
        window, view = self.window, self.window.robot_view
        window.set_cartesian_at_tool(True)
        window.joint_spins[1].setValue(25)
        tip = view.tool_tip_items[1].transform().column(3)
        np.testing.assert_allclose([tip.x(), tip.y(), tip.z()], view.target_tcp_mm() / 1000, atol=1e-6)
        self.assertTrue(view.tool_tip_items[1].visible())
        window.show_tool_tip.setChecked(False)  # Live robot only.
        self.assertFalse(view.tool_tip_items[0].visible())
        self.assertTrue(view.tool_tip_items[1].visible())
        window.show_tool_tip_target.setChecked(False)
        self.assertFalse(any(item.visible() for item in view.tool_tip_items))
        window.show_tool_tip.setChecked(True); window.show_tool_tip_target.setChecked(True)
        window.target_opacity.setValue(0)
        self.assertFalse(view.tool_tip_items[1].visible())  # Hidden with its robot.


if __name__ == "__main__":
    unittest.main()
