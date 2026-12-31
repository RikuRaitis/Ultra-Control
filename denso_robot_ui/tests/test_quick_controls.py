"""Jog step buttons, preset poses and the mouse wheel guard (2026-12-10)."""
import time
import unittest
import numpy as np
from unittest.mock import patch

from PySide6.QtCore import QPoint, QPointF, Qt
from PySide6.QtGui import QWheelEvent
from PySide6.QtWidgets import QApplication

from denso_robot_ui import config
from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.ui.ultra_window import UltraWindow
from denso_robot_ui.ui.view_panel import default_styles


def wheel(widget, modifiers=Qt.NoModifier):
    event = QWheelEvent(QPointF(5, 5), QPointF(widget.mapToGlobal(QPoint(5, 5))), QPoint(), QPoint(0, -120),
                        Qt.NoButton, modifiers, Qt.NoScrollPhase, False)
    QApplication.sendEvent(widget, event)


class QuickControlTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        cls.app.setQuitOnLastWindowClosed(False)

    def setUp(self):
        with patch.object(config, "VIEW_ITEMS", default_styles(), create=True), \
                patch.object(config, "PLOTTER_FILE", "", create=True), \
                patch.object(config, "PLOTTER_DRAWING", None, create=True), \
                patch.object(config, "PLOTTER_WORKSPACE", None, create=True), \
                patch.object(config, "PRESET_POSES", [{"name": "Home", "joints": [0, 0, 90, 0, 90, 0]}],
                             create=True):
            self.window = UltraWindow(MockRobotClient(), mock=True)
        self.window.resize(1200, 800)
        self.window.path_type.setCurrentIndex(self.window.path_type.findData("joint"))

    def tearDown(self):
        self.window.close()
        deadline = time.monotonic() + 10
        while self.window.thread.isRunning() and time.monotonic() < deadline:
            self.app.processEvents()
            time.sleep(0.01)
        self.app.processEvents()

    def wait_for(self, condition, timeout=20):
        deadline = time.monotonic() + timeout
        while not condition():
            self.assertLess(time.monotonic(), deadline, "timed out")
            self.app.processEvents()
            time.sleep(0.01)

    def connect(self):
        self.window.connection_button.click()
        self.wait_for(lambda: self.window.have_state)

    def test_jog_steps_move_the_target_in_simulate(self):
        window = self.window
        row = window.joint_rows[0]
        self.assertEqual([b.text() for b in row.step_buttons], ["+10", "+1", "−1", "−10"])
        start = row.spin.value()
        row.step_buttons[0].click()
        self.assertAlmostEqual(row.spin.value(), start + 10)
        row.step_buttons[3].click(); row.step_buttons[2].click()
        self.assertAlmostEqual(row.spin.value(), start - 1)
        x = window.xyz_rows[0]
        before = x.spin.value()
        x.step_buttons[1].click()
        self.assertAlmostEqual(x.spin.value(), before + 1, places=1)

    def test_jog_step_moves_the_robot_from_its_actual_pose_in_execute(self):
        window = self.window
        self.connect()
        window.execute_mode.setChecked(True)
        self.wait_for(lambda: window._can_run)
        actual = list(window.snapshot.joints[:6])
        window.joint_spins[1].setValue(actual[1] + 20)  # An unsent target change is dropped.
        window.joint_rows[0].step_buttons[1].click()
        self.wait_for(lambda: not window.move_pending and abs(window.snapshot.joints[0] - (actual[0] + 1)) < 0.05)
        self.assertAlmostEqual(window.snapshot.joints[1], actual[1], places=1)

    def test_only_the_plotters_pen_z_steps_ignore_the_ground(self):
        window, plotter = self.window, self.window.plotter
        self.assertFalse(hasattr(plotter, "ground_check"))  # Only on the Settings tab since 2026-12-17.
        window.check_surface("Ground", True)
        window.self_collision_guard.setChecked(True)
        window.collision_checker().set_tool_shapes([])
        window._copy_joint_targets([1.66, 64.83, 109.09, 13.55, -84.01, -1.43])
        plotter.pen_step(0.0)  # Upright on the Ground: Pen Z refuses a tilted pen in Execute.
        window.client._joints = [spin.value() for spin in window.joint_spins]
        self.connect()
        window.execute_mode.setChecked(True)
        self.wait_for(lambda: window._can_run)
        sent = {"checked": [], "ground free": []}
        window.move_requested.connect(lambda *args: sent["checked"].append(args))
        window.ground_free_move_requested.connect(lambda *args: sent["ground free"].append(args))
        z = lambda: window.robot_view.model.tcp_pose(
            dict(zip([f"joint{i}" for i in range(1, 7)], window.snapshot.joints)), window.robot_view.tool_offset)[2, 3] * 1000
        checker, start = window.collision_checker(), z()
        # A ground that the arm is already below: only the ground stands in the way.
        with patch.object(checker, "ground_depths", lambda joints: {("ground", "link6"): 0.005 + 0.0001 * joints[1]}):
            window.xyz_rows[2].step_buttons[2].click()  # -1 mm on the Angles & target tab.
            self.assertEqual(sent, {"checked": [], "ground free": []})
            self.assertTrue(any("ground" in m and "not sent" in m for m in window.recent_messages))
            plotter.pen_row.step_buttons[2].click()  # -1 mm on the Plotter tab.
            self.assertEqual((len(sent["checked"]), len(sent["ground free"])), (0, 1))
            self.wait_for(lambda: not window.move_pending and z() < start - 0.5)
        self.assertFalse(window.worker._ignore_ground)  # For that move only.

    def test_xyz_jog_step_without_an_exact_pose_is_not_sent_in_execute(self):
        """Review 2026-12-14: near the edge of reach the closest IK pose was sent at once."""
        from types import SimpleNamespace
        from unittest.mock import patch
        window = self.window
        self.connect()
        window.execute_mode.setChecked(True)
        self.wait_for(lambda: window._can_run)
        actual = list(window.snapshot.joints[:6])
        off = SimpleNamespace(converged=False, position_error=0.004, orientation_error_deg=0.0)
        sent = []
        window.move_requested.connect(lambda *args: sent.append(args))
        with patch.object(window.robot_view, "solve_target_xyz_mm",
                          lambda xyz, axis=None, down=None: ([v + 2.0 for v in actual], off)):
            window.xyz_rows[0].step_buttons[1].click()
        self.assertEqual(sent, [])
        np.testing.assert_allclose([s.value() for s in window.joint_spins], actual, atol=0.01)
        self.assertTrue(any("jog step not sent" in m for m in window.recent_messages))

    def test_preset_poses(self):
        window = self.window
        self.assertEqual(window.pose_buttons[0].text(), "Home")
        self.assertTrue(window.pose_buttons[0].isEnabled())
        self.assertFalse(window.pose_buttons[1].isEnabled())  # Not set yet.
        window.preview_rate = 20.0
        before = [s.value() for s in window.joint_spins]
        window.pose_buttons[0].click()  # Simulate: the target travels there.
        self.assertEqual([round(v) for v in window._simulated_target], [0, 0, 90, 0, 90, 0])
        self.assertIsNotNone(window._preview_move)  # Played, not a jump:
        np.testing.assert_allclose([s.value() for s in window.joint_spins], before, atol=0.01)  # Starts here.
        # Exactly half way, however long the test took since the click (a PTP preview is short).
        window._preview_move["t0"] = time.monotonic() - window._preview_move["duration"] / 2 / window.preview_rate
        window._preview_step()  # Half way: Angles & target shows the simulated pose.
        shown = [s.value() for s in window.joint_spins]
        np.testing.assert_allclose(shown, [window.robot_view.target[f"joint{i}"] for i in range(1, 7)], atol=0.006)
        self.assertGreater(np.abs(np.array(shown) - [0, 0, 90, 0, 90, 0]).max(), 0.5)
        self.wait_for(lambda: window._preview_move is None)
        self.assertEqual([round(s.value(), 6) for s in window.joint_spins], [0, 0, 90, 0, 90, 0])
        self.assertAlmostEqual(window.robot_view.target["joint3"], 90, places=2)
        # Stop half way: the target stays where the move stopped, as the real arm does (2026-12-14).
        window.joint_spins[0].setValue(40)
        window.joint_spins[1].setValue(-30)
        window.preview_rate = 1.0
        window.move_or_stop()  # Simulate: plays the move to the target.
        self.assertIsNotNone(window._preview_move)
        window._preview_move["t0"] = time.monotonic() - window._preview_move["duration"] / 2
        window._preview_step()
        stopped = [s.value() for s in window.joint_spins]
        window.move_or_stop()  # Stop.
        self.assertIsNone(window._preview_move)
        np.testing.assert_allclose([s.value() for s in window.joint_spins], stopped, atol=1e-9)
        np.testing.assert_allclose([window.robot_view.target[f"joint{i}"] for i in range(1, 7)], stopped, atol=1e-6)
        self.assertGreater(abs(stopped[0] - 40), 1.0)
        window.joint_spins[0].setValue(30)
        window.pose_names[1].setText("Pen change")
        window.set_pose(1, [s.value() for s in window.joint_spins])
        self.assertTrue(window.pose_buttons[1].isEnabled())
        self.assertEqual(window.pose_buttons[1].text(), "Pen change")
        saved = window.preset_poses()
        self.assertEqual(saved[1]["name"], "Pen change")
        self.assertAlmostEqual(saved[1]["joints"][0], 30)
        self.assertIsNone(saved[2]["joints"])
        self.connect()
        window.execute_mode.setChecked(True)
        self.wait_for(lambda: window._can_run)
        window.path_type.setCurrentIndex(window.path_type.findData("linear"))
        sent = []
        window.move_requested.connect(lambda *args: sent.append(args))
        window.pose_buttons[0].click()  # Execute: the robot goes there.
        self.assertEqual(sent[0][2], "joint")  # Always PTP: a pose may be in another arm configuration.
        self.wait_for(lambda: not window.move_pending and abs(window.snapshot.joints[2] - 90) < 0.05, 30)

    def test_wheel_scrolls_the_tab_until_a_field_is_clicked(self):
        window = self.window
        window.show()
        window.tabs.setCurrentWidget(window.plotter)
        window.resize(1200, 400)  # The Plotter page scrolls.
        self.app.processEvents()
        # A real wheel event gives WheelFocus widgets focus before any filter sees it, so
        # fields must not take focus from the wheel.
        for field in (window.plotter.place_spins["x"], window.plotter.pen_axis, window.plotter.speed_units,
                      window.path_type, window.speed, window.plotter.draw_speed):
            self.assertNotEqual(field.focusPolicy() & Qt.WheelFocus, Qt.WheelFocus, field.accessibleName())
        spin = window.plotter.place_spins["x"]
        area = window.tabs.scroll_area(window.tabs.indexOf(window.plotter))
        value, scrolled = spin.value(), area.verticalScrollBar().value()
        wheel(spin.lineEdit())
        self.assertEqual(spin.value(), value)
        self.assertGreater(area.verticalScrollBar().value(), scrolled)
        spin.setFocus()
        self.app.processEvents()
        if spin.hasFocus():  # Focus needs an active window; not every test platform gives one.
            wheel(spin)
            self.assertNotEqual(spin.value(), value)


if __name__ == "__main__":
    unittest.main()
