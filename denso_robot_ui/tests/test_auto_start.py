import os
import unittest
from unittest.mock import Mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtWidgets import QApplication
from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.robot.motion import MotionRejected
from denso_robot_ui.robot.robot_worker import RobotWorker


class AutoStartTests(unittest.TestCase):
    def setUp(self):
        self.app = QApplication.instance() or QApplication([])
        self.client = MockRobotClient()
        self.client.start_robs_slave = Mock(wraps=self.client.start_robs_slave)
        self.worker = RobotWorker(self.client)
        self.states = []
        self.messages = []
        self.worker.status.connect(self.states.append)
        self.worker.message.connect(self.messages.append)
        self.addCleanup(self.worker.cleanup)

    def test_connect_and_reconnect_start_once_without_motor_or_move(self):
        for _ in range(2):
            self.worker.connect_robot("mock", 5007, 5)
            self.assertEqual(self.states[-1], "Connected")
            self.assertTrue(self.client._robs_slave_running)
            self.assertFalse(self.client._motors_on)
            self.assertIsNone(self.client._target)
            self.worker.disconnect_robot()
        self.assertEqual(self.client.start_robs_slave.call_count, 2)

    def test_failed_initial_read_does_not_start(self):
        self.client.get_pose = Mock(side_effect=ConnectionError("read failed"))
        self.worker.connect_robot("mock", 5007, 5)
        self.client.start_robs_slave.assert_not_called()
        self.assertEqual(self.states[-1], "Error")

    def test_rejected_start_keeps_connection_and_reports_failure(self):
        self.client.start_robs_slave.side_effect = MotionRejected("controller denied")
        self.worker.connect_robot("mock", 5007, 5)
        self.assertEqual(self.states[-1], "Connected")
        self.assertFalse(self.client._robs_slave_running)
        self.assertTrue(any("Automatic RobSlave start rejected" in m for m in self.messages))

    def test_start_transport_failure_closes_connection(self):
        self.client.start_robs_slave.side_effect = TimeoutError("lost reply")
        self.worker.connect_robot("mock", 5007, 5)
        self.assertEqual(self.states[-1], "Error")
        self.assertFalse(self.client.is_connected())

    def test_execute_enables_motors_then_moves(self):
        self.worker.connect_robot("mock", 5007, 5)
        self.client.set_motors = Mock(wraps=self.client.set_motors)
        target = list(self.client.get_joint_positions())
        target[5] += 5
        self.worker.move(target, 1)
        self.client.set_motors.assert_called_once_with(True)
        self.assertTrue(self.client._motors_on)
        self.assertIsNotNone(self.client._target)
        self.client.halt()
        self.worker.move(target, 1)
        self.assertEqual(self.client.set_motors.call_count, 1)

    def test_invalid_target_does_not_enable_motors(self):
        self.worker.connect_robot("mock", 5007, 5)
        self.worker.move([999] * 6, 1)
        self.assertFalse(self.client._motors_on)
        self.assertIsNone(self.client._target)

    def test_unconfirmed_motor_on_does_not_move(self):
        self.worker.connect_robot("mock", 5007, 5)
        self.client.set_motors = Mock(return_value="Request acknowledged")
        target = list(self.client.get_joint_positions())
        target[5] += 5
        self.worker.move(target, 1)
        self.assertIsNone(self.client._target)
        self.assertTrue(any("not confirmed" in m for m in self.messages))
