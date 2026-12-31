"""Worker feedback during long client loops, Stop, and the shared collision check. Mock client only."""
import os
import time
import unittest
from unittest.mock import Mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtWidgets import QApplication
from denso_robot_ui.robot.mock_client import MockRobotClient
from denso_robot_ui.robot.motion import MotionRejected
from denso_robot_ui.robot.robot_worker import RobotWorker


class WorkerFeedbackTests(unittest.TestCase):
    def setUp(self):
        self.app = QApplication.instance() or QApplication([])
        self.client = MockRobotClient()
        self.client.between_steps = None
        self.worker = RobotWorker(self.client)
        self.states = []
        self.worker.state.connect(self.states.append)
        self.worker.connect_robot("mock", 5007, 50)
        self.addCleanup(self.worker.cleanup)
        self.states.clear()

    def test_client_loops_get_a_feedback_hook_that_respects_the_poll_interval(self):
        self.assertEqual(self.client.between_steps, self.worker._poll_between_steps)
        self.worker._last_poll = 0.0
        self.client.between_steps()
        self.assertEqual(len(self.states), 1)
        self.client.between_steps()  # Just read: not due again yet.
        self.assertEqual(len(self.states), 1)
        self.worker._last_poll -= 1.0
        self.client.between_steps()
        self.assertEqual(len(self.states), 2)

    def test_poll_uses_the_clients_low_rate_status_read(self):
        self.client.poll_motion_status = Mock(wraps=self.client.motion_status)
        self.worker.poll()
        self.client.poll_motion_status.assert_called_once()
        self.assertEqual(len(self.states), 1)
        self.client.poll_motion_status.reset_mock()
        self.worker.read_state()  # Commands read everything fresh.
        self.client.poll_motion_status.assert_not_called()

    def test_stop_reaches_the_client_while_the_worker_is_busy(self):
        self.client.request_stop = Mock()
        self.worker.cancel_pending_move()  # Called directly from the GUI thread.
        self.client.request_stop.assert_called_once()
        self.assertTrue(self.worker._move_cancelled.is_set())

    def test_continuous_move_check_does_not_reread_the_live_pose(self):
        checker = Mock()
        worker = RobotWorker(self.client, checker, collision_guard_enabled=True)
        self.client.get_joint_positions = Mock(side_effect=AssertionError("live pose must not be read"))
        worker._validate_collision_path((0.0,) * 6, (1.0,) * 6, "joint", recheck_pose=False)
        checker.validate_path.assert_called_once()
        self.client.get_joint_positions = Mock(return_value=(5.0,) * 6)
        with self.assertRaisesRegex(MotionRejected, "moved during"):
            worker._validate_collision_path((0.0,) * 6, (1.0,) * 6, "joint")

    def test_a_move_right_after_another_waits_until_the_arm_has_settled(self):
        """The arm creeps on after MotionComp; the next move was refused as "Robot moved"
        (robot, 2026-12-31: the way to the plot start, four times)."""
        rest = [0.04, 0.02, 0.005, 0.0, 0.0]
        self.client.get_joint_positions = lambda: (rest.pop(0) if rest else 0.0,) * 6
        worker = RobotWorker(self.client, Mock(), collision_guard_enabled=True)
        current = worker._settled_joints(self.client.get_joint_positions())
        worker._validate_collision_path(current, (1.0,) * 6, "joint")
        self.assertEqual(current, (0.0,) * 6)

    def test_free_curves_are_defined_in_order_in_parts_with_other_requests_between(self):
        calls = []
        def prepare(points, cancelled=None, budget_s=None, in_turn=False):
            calls.append(points)
            return None if calls.count(points) == 1 else 1  # Each curve takes two parts.
        self.client.prepare_spline = prepare
        self.worker.prepare_spline("A")
        self.worker.prepare_spline("B")
        self.assertEqual(calls, ["A"])  # One part, then back to the event loop.
        deadline = time.monotonic() + 2
        while len(calls) < 4 and time.monotonic() < deadline:
            self.app.processEvents()
        self.assertEqual(calls, ["A", "A", "B", "B"])
        self.assertEqual(len(self.worker._curves), 0)
        # Stop drops the curves still waiting.
        calls.clear()
        self.worker.prepare_spline("C")
        self.worker.prepare_spline("D")
        self.worker.cancel_pending_move()
        for _ in range(20):
            self.app.processEvents()
        self.assertEqual(calls, ["C"])

    def test_a_curve_sent_before_its_definition_is_not_defined_twice(self):
        """The move defines its own curve; the waiting request would define it again (10.1 #23)."""
        calls = []
        self.client.prepare_spline = lambda points, cancelled=None, budget_s=None, in_turn=False: calls.append(points)
        self.client.is_connected = Mock(return_value=True)
        self.client.queue_move = Mock()
        curve = [(0.0, 0.0, 90.0, 0.0, 30.0, v) for v in (0.0, 1.0)]
        other = [(0.0, 0.0, 90.0, 0.0, 30.0, v) for v in (1.0, 2.0)]
        self.worker.prepare_spline(curve)  # One part; the rest waits.
        self.worker.prepare_spline(other)
        handled = self.worker.curves_handled
        self.worker.queue_move(curve[-1], curve[0], 10.0, "spline", False, [tuple(p) for p in curve])
        self.client.queue_move.assert_called_once()
        self.assertEqual(list(self.worker._curves), [other])
        self.assertEqual(self.worker.curves_handled, handled + 1)  # The run engine counts it as done.


if __name__ == "__main__":
    unittest.main()
