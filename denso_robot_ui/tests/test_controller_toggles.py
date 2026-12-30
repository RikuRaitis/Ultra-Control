"""Execute connects, starts RobSlave and turns the motors on; Simulate turns them off; a
dropped condition turns Execute yellow, and pressing it again recovers (2026-12-10)."""
import os
import time
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication
from denso_robot_ui.ui.button_styles import MOVE_COLORS, WARNING_COLOR, button_color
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
            self.assertNotEqual(button_color(window.execute_mode), WARNING_COLOR)
            # A move works straight away.
            window.joint_spins[5].setValue(window.joint_spins[5].value() + 5)
            window.execute.click()
            wait_for(lambda: not window.move_pending)
            window.execute.click()  # Stop.
            wait_for(lambda: client._target is None and window.execute.text() == "Execute")
            # Motors dropped (pendant, error): yellow with the reason; pressing recovers.
            client._motors_on = False
            wait_for(lambda: "Motors off" in window.execute_mode.text())
            self.assertEqual(button_color(window.execute_mode), WARNING_COLOR)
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



class MotorAndRobSlaveButtonTests(unittest.TestCase):
    """Settings tab: Motors and RobSlave by hand (back on 2026-12-14)."""

    def test_buttons_follow_the_controller(self):
        app = QApplication.instance() or QApplication([])
        client = MockRobotClient()
        window = UltraWindow(client, mock=True)

        def wait_for(condition, timeout=10):
            deadline = time.monotonic() + timeout
            while not condition() and time.monotonic() < deadline:
                QTest.qWait(10)
            self.assertTrue(condition())

        try:
            self.assertFalse(window.motor_button.isEnabled() or window.slave_button.isEnabled())  # Not connected.
            window.connection_button.click()  # Connecting starts RobSlave; motors stay off.
            wait_for(lambda: window.have_state and client._robs_slave_running)
            wait_for(lambda: window.motor_button.isEnabled())
            self.assertEqual(window.motor_button.text(), "Motors OFF")
            self.assertEqual(window.slave_button.text(), "RobSlave running")
            self.assertEqual(button_color(window.slave_button), MOVE_COLORS["simulate"])  # Running: green.
            self.assertEqual(button_color(window.motor_button), "")  # Off: plain.
            window.motor_button.click()
            wait_for(lambda: client._motors_on and window.motor_button.text() == "Motors ON")
            self.assertEqual(button_color(window.motor_button), MOVE_COLORS["execute"])  # On: red.
            self.assertFalse(window.slave_button.isEnabled())  # RobSlave stops only with the motors off.
            window.motor_button.click()
            wait_for(lambda: not client._motors_on and window.slave_button.isEnabled())
            window.slave_button.click()
            wait_for(lambda: not client._robs_slave_running and window.slave_button.text() == "RobSlave stopped")
            self.assertEqual(button_color(window.slave_button), "")
            self.assertFalse(window.motor_button.isEnabled())  # Motors on needs RobSlave.
            window.slave_button.click()
            wait_for(lambda: client._robs_slave_running and window.motor_button.isEnabled())
        finally:
            window.close()
            wait_for(lambda: not window.thread.isRunning())


if __name__ == "__main__":
    unittest.main()


class MoveResultThreadTests(unittest.TestCase):
    def test_a_move_result_is_handled_on_the_gui_thread(self):
        """Robot, 2026-12-30: a refused plot move ended the plot on the worker thread (Qt: "Timers
        cannot be stopped from another thread"). The worker's move_result must reach the window queued."""
        import threading
        from unittest.mock import patch
        from PySide6.QtCore import QThread
        from denso_robot_ui.ui.run_engine import RunEngineMixin

        app = QApplication.instance() or QApplication([])
        window = UltraWindow(MockRobotClient(), mock=True)
        seen = []
        try:
            with patch.object(RunEngineMixin, "move_result", lambda self, accepted: seen.append(QThread.currentThread())):
                thread = threading.Thread(target=window.worker.move_result.emit, args=(False,))
                thread.start(); thread.join()
                deadline = time.monotonic() + 5
                while not seen and time.monotonic() < deadline:
                    QTest.qWait(10)
            self.assertEqual(seen, [app.thread()])
        finally:
            window.close()
