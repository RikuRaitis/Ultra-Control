import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import time
import unittest
from pathlib import Path
from PySide6.QtCore import QThread, QTimer
from PySide6.QtTest import QTest
from PySide6.QtGui import QFont, QFontDatabase
from PySide6.QtWidgets import QApplication
from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.ui.main_window import MainWindow


class RecordingMock(MockRobotClient):
    def __init__(self):
        super().__init__()
        self.calls = []
        self.fail_reads = False

    def record(self, operation):
        self.calls.append((operation, QThread.currentThread()))

    def connect(self, ip, port):
        self.record("connect")
        time.sleep(0.12)
        super().connect(ip, port)

    def get_pose(self):
        self.record("read")
        if self.fail_reads:
            raise ConnectionError("Injected link loss")
        return (*super().get_pose(), 123.0)

    def get_joint_positions(self):
        return (*super().get_joint_positions(), 777.0, 888.0)

    def disconnect(self):
        self.record("disconnect")
        super().disconnect()

    def move_joints(self, targets, speed, token=None):
        self.record("move")
        # Extra values in the display fixture are not real additional axes.
        original = self.get_joint_positions
        self.get_joint_positions = lambda: original()[:6]
        try:
            return super().move_joints(targets, speed, token)
        finally:
            self.get_joint_positions = original

    def halt(self):
        self.record("halt")
        return super().halt()

    def start_robs_slave(self):
        self.record("start_robs_slave")
        return super().start_robs_slave()

    def set_motors(self, enabled):
        self.record("set_motors")
        return super().set_motors(enabled)


class GuiTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        cls.app.setQuitOnLastWindowClosed(False)
        cls.app.setStyle("Fusion")
        # Windows offscreen platform does not discover system fonts itself.
        for name in ("segoeui.ttf", "consola.ttf"):
            font = Path("C:/Windows/Fonts") / name
            if font.exists():
                QFontDatabase.addApplicationFont(str(font))
        cls.app.setFont(QFont("Segoe UI", 9))

    def setUp(self):
        self.client = RecordingMock()
        self.window = MainWindow(self.client, mock=True)
        self.window.show()

    def wait_for(self, condition, timeout=3000):
        deadline = time.monotonic() + timeout / 1000
        while not condition() and time.monotonic() < deadline:
            QTest.qWait(10)
        self.assertTrue(condition(), "Timed out waiting for Qt condition")

    def tearDown(self):
        self.window.close()
        self.wait_for(lambda: not self.window.thread.isRunning())
        self.app.processEvents()

    def connect(self):
        self.window.connect_button.click()
        self.wait_for(lambda: self.window._have_state)

    def test_feedback_targets_gating_and_threads(self):
        w = self.window
        self.assertEqual(self.client.calls, [])  # Startup does not connect.
        self.assertFalse(w.motion_enabled.isChecked())
        self.assertFalse(w.move_button.isEnabled())
        ticks = []
        timer = QTimer()
        timer.timeout.connect(lambda: ticks.append(1))
        timer.start(10)
        self.connect()
        timer.stop()
        self.assertGreater(len(ticks), 3)  # UI ticks during slow worker connect.
        self.assertFalse(w.connect_button.isEnabled())
        self.assertIn("123.0", w.pose_extra.text())
        self.assertIn("888.0", w.joint_extra.text())
        w.rows[0].slider.setValue(1234)
        self.assertAlmostEqual(w.rows[0].spin.value(), 12.34)
        w.rows[1].spin.setValue(-7.89)
        self.assertEqual(w.rows[1].slider.value(), -789)
        QTest.qWait(450)
        self.assertAlmostEqual(w.rows[0].spin.value(), 12.34)
        self.assertNotIn("move", [name for name, _ in self.client.calls])
        w.start_robs_slave_button.click()
        self.wait_for(lambda: "start_robs_slave" in [name for name, _ in self.client.calls])
        self.wait_for(lambda: "MOCK: RobSlave started" in w.log_area.toPlainText())
        w.motor_requested.emit(True)
        self.wait_for(lambda: "set_motors" in [name for name, _ in self.client.calls])
        self.wait_for(lambda: "MOCK: motors ON" in w.log_area.toPlainText())
        # Worker independently rejects a request when the checkbox is off.
        w.move_requested.emit((0,) * 6, 1.0, w.permission.token())
        self.wait_for(lambda: "Move rejected" in w.log_area.toPlainText())
        self.assertNotIn("move", [name for name, _ in self.client.calls])
        w.sync_button.click()
        w.rows[5].spin.setValue(w.rows[5].spin.value() + 0.5)
        w.speed.setValue(0.1)
        w.motion_enabled.setChecked(True)
        w.move_button.click()
        self.wait_for(lambda: "move" in [name for name, _ in self.client.calls])
        self.wait_for(lambda: "MOCK move accepted" in w.log_area.toPlainText())
        self.wait_for(lambda: w._last_state.motion.moving)
        self.assertFalse(w.move_button.isEnabled())
        w.halt_button.click()
        self.wait_for(lambda: "halt" in [name for name, _ in self.client.calls])
        self.wait_for(lambda: not w._last_state.motion.moving)
        # Optional artifact for visual review; contains only fake data.
        screenshot = Path(__file__).resolve().parents[1] / "gui-mock.png"
        self.assertTrue(w.grab().save(str(screenshot)))
        w.disconnect_button.click()
        self.wait_for(lambda: w.connection_state == "Disconnected")
        self.assertFalse(w.motion_enabled.isChecked())
        self.assertFalse(w._have_state)
        self.connect()
        self.assertAlmostEqual(w.rows[0].spin.value(), -80.0)
        self.assertFalse(w.motion_enabled.isChecked())
        self.assertTrue(all(thread != self.app.thread() for _, thread in self.client.calls))

    def test_poll_failure_and_reconnect(self):
        self.connect()
        self.client.fail_reads = True
        self.wait_for(lambda: self.window.connection_state == "Error")
        self.assertFalse(self.window._have_state)
        self.assertFalse(self.window.move_button.isEnabled())
        self.assertIn("Injected link loss", self.window.log_area.toPlainText())
        before = len(self.client.calls)
        QTest.qWait(300)
        self.assertEqual(before, len(self.client.calls))  # No reconnect loop.
        self.client.fail_reads = False
        self.connect()

    def test_move_button_explains_permission_after_motor_on(self):
        w = self.window
        self.connect()
        self.assertEqual(w.speed.maximum(), 100.)
        self.assertEqual(w.speed.value(), 1.)
        w.speed.setValue(100.)
        self.assertEqual(w.speed.value(), 100.)
        w.start_robs_slave_button.click()
        self.wait_for(lambda: not w._robs_slave_start_pending)
        self.assertFalse(w.move_button.isEnabled())
        self.assertIn("motors OFF", w.motion_status_label.text())
        w.motion_enabled.setChecked(True)
        w.motor_requested.emit(True)
        self.wait_for(lambda: w._last_state.motion.ready)
        self.assertFalse(w.motion_enabled.isChecked())
        self.assertFalse(w.move_button.isEnabled())
        self.assertIn("Check Motion Enabled", w.motion_status_label.text())
        w.motion_enabled.setChecked(True)
        self.assertTrue(w.move_button.isEnabled())
        self.assertIn("Ready", w.motion_status_label.text())
        w.motion_enabled.setChecked(False)
        self.assertFalse(w.move_button.isEnabled())
        self.assertNotIn("move", [name for name, _ in self.client.calls])

    def test_close_while_connecting(self):
        self.window.connect_button.click()
        self.window.close()
        self.wait_for(lambda: not self.window.thread.isRunning())
        self.assertFalse(self.client.is_connected())

    def test_disconnect_while_connecting(self):
        self.window.connect_button.click()
        self.window.disconnect_button.click()
        self.wait_for(lambda: self.window.connection_state == "Disconnected")
        self.assertFalse(self.client.is_connected())
        self.assertFalse(self.window._have_state)


if __name__ == "__main__":
    unittest.main()
