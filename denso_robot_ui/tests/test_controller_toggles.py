"""Execute connects, starts RobSlave and turns the motors on; Simulate turns them off; a
dropped condition turns Execute yellow, and pressing it again recovers (2026-12-10)."""
import os
import time
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication
from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.ui.ultra_window import UltraWindow


class ExecuteButtonTests(unittest.TestCase):
    def test_execute_enables_and_simulate_disables_the_robot(self):
        app = QApplication.instance() or QApplication([])
        client = MockRobotClient()
        window = UltraWindow(client, mock=True)
        window.path_type.setCurrentIndex(window.path_type.findData("joint"))
        window.self_collision_guard.setChecked(False)
        window.speed.setValue(5)

        def wait_for(condition, timeout=5):
            deadline = time.monotonic() + timeout
            while not condition() and time.monotonic() < deadline:
                QTest.qWait(10)
            self.assertTrue(condition())

        try:
            self.assertTrue(window.simulate_mode.isChecked())
            self.assertEqual(window.state, "Disconnected")
            self.assertFalse(hasattr(window, "motor_toggle") or hasattr(window, "safety_light"))
            # Execute from scratch: connect, RobSlave, motors.
            window.execute_mode.click()
            self.assertTrue(window.execute_mode.isChecked())
            self.assertTrue(window.execute_mode.text().startswith("Execute ·"))  # Yellow while starting.
            # Connect, RobSlave and motors in one go: allow for a slow or loaded machine.
            wait_for(lambda: window._robot_step is None, timeout=15)
            self.assertTrue(client._connected and client._robs_slave_running and client._motors_on)
            self.assertEqual(window.execute_mode.text(), "Execute")  # Green.
            self.assertNotIn("#e0a000", window.execute_mode.styleSheet())
            # A move works straight away.
            window.joint_spins[5].setValue(window.joint_spins[5].value() + 5)
            window.execute.click()
            wait_for(lambda: not window.move_pending)
            window.execute.click()  # Stop.
            wait_for(lambda: client._target is None and window.execute.text() == "Execute")
            # Motors dropped (pendant, error): yellow with the reason; pressing recovers.
            client._motors_on = False
            wait_for(lambda: "Motors off" in window.execute_mode.text())
            self.assertIn("#e0a000", window.execute_mode.styleSheet())
            window.execute_mode.click()
            wait_for(lambda: client._motors_on and window.execute_mode.text() == "Execute")
            # Simulate: motors off, then RobSlave stopped; the connection stays.
            window.simulate_mode.click()
            wait_for(lambda: window._robot_step is None)
            self.assertFalse(client._motors_on or client._robs_slave_running)
            self.assertEqual(window.state, "Connected")
            # Execute while connected: RobSlave and motors again.
            window.execute_mode.click()
            wait_for(lambda: window._robot_step is None and client._motors_on)
            # Lost connection: yellow "not connected".
            window.connection_button.click()
            wait_for(lambda: window.state == "Disconnected")
            self.assertIn("not connected", window.execute_mode.text())
        finally:
            window.close()
            wait_for(lambda: not window.thread.isRunning())
            app.processEvents()


if __name__ == "__main__":
    unittest.main()
