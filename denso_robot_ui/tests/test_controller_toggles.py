import os
import time
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QMessageBox
from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.ui.ultra_window import UltraWindow


class ControllerToggleTests(unittest.TestCase):
    def test_confirmed_state_and_start_stop_cycle(self):
        app = QApplication.instance() or QApplication([])
        client = MockRobotClient()
        window = UltraWindow(client, mock=True)
        window.execute_mode.setChecked(True)
        # Independent of the saved settings: a plain joint move without the path guard.
        window.path_type.setCurrentIndex(window.path_type.findData("joint"))
        window.self_collision_guard.setChecked(False)
        # Slow enough that the mock is still moving when the test checks for it.
        window.speed.setValue(5)

        def wait_for(condition):
            deadline = time.monotonic() + 3
            while not condition() and time.monotonic() < deadline:
                QTest.qWait(10)
            self.assertTrue(condition())

        try:
            self.assertFalse(window.motor_toggle.isEnabled())
            self.assertEqual(window.safety_light.text(), "Safety: Unknown")
            window.connection_button.click()
            wait_for(lambda: window.have_state)
            self.assertTrue(window.slave_toggle.isChecked())
            self.assertFalse(client._motors_on)
            self.assertIsNone(client._target)
            self.assertTrue(window.execute.isEnabled())
            with patch.object(QMessageBox, "warning") as confirmation:
                window.motor_toggle.click()
                confirmation.assert_not_called()
            self.assertFalse(window.motor_toggle.isChecked())
            wait_for(lambda: not window.motor_pending)
            self.assertTrue(window.motor_toggle.isChecked())
            self.assertFalse(window.slave_toggle.isEnabled())
            self.assertFalse(hasattr(window, "motion"))
            self.assertIsNone(client._target)
            self.assertTrue(window.execute.isEnabled())
            window.joint_spins[5].setValue(window.joint_spins[5].value() + 5)
            self.assertEqual(window.execute.text(), "Execute")
            window.execute.click()
            self.assertEqual(window.execute.text(), "Stop")
            self.assertTrue(window.execute.isEnabled())
            wait_for(lambda: not window.move_pending)
            self.assertIsNotNone(client._target)
            self.assertEqual(window.execute.text(), "Stop")
            self.assertTrue(window.execute.isEnabled())
            window.execute.click()
            wait_for(lambda: client._target is None and window.execute.text() == "Execute")
            window.motor_toggle.click()
            wait_for(lambda: not window.motor_pending)
            self.assertFalse(window.motor_toggle.isChecked())
            window.joint_spins[5].setValue(window.joint_spins[5].value() + 5)
            self.assertEqual(window.execute.text(), "Execute")
            window.execute.click()
            self.assertEqual(window.execute.text(), "Stop")
            self.assertTrue(window.execute.isEnabled())
            wait_for(lambda: not window.move_pending)
            self.assertTrue(window.motor_toggle.isChecked())
            self.assertIsNotNone(client._target)
            self.assertEqual(window.execute.text(), "Stop")
            self.assertTrue(window.execute.isEnabled())
            window.execute.click()
            wait_for(lambda: client._target is None and window.execute.text() == "Execute")
            window.motor_toggle.click()
            wait_for(lambda: not window.motor_pending)
            window.slave_toggle.click()
            wait_for(lambda: not window.start_pending)
            self.assertFalse(window.slave_toggle.isChecked())
            self.assertEqual(window.safety_light.text(), "Safety: OK")
            window.connection_button.click()
            wait_for(lambda: window.state == "Disconnected")
            self.assertEqual(window.safety_light.text(), "Safety: Unknown")
            self.assertFalse(window.slave_toggle.isEnabled())
        finally:
            window.close()
            wait_for(lambda: not window.thread.isRunning())
            app.processEvents()


if __name__ == "__main__":
    unittest.main()
