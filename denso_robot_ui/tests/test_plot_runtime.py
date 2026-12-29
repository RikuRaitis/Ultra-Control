"""Plot runtime: track-wide self-collision check, prechecked moves, MotionComp advance, visible stops."""
import os
import unittest
from unittest.mock import MagicMock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import numpy as np

from denso_robot_ui import logging_setup
from denso_robot_ui.plotter.track import Track
from denso_robot_ui.plotter.solve import TrackSolution, check_track_collisions
from denso_robot_ui.robot.robot_worker import RobotWorker


def solution(joints):
    joints = np.asarray(joints, dtype=float)
    count = len(joints)
    return TrackSolution(joints, np.ones(count, bool), np.zeros(count, bool), [])


class TrackCollisionTests(unittest.TestCase):
    def setUp(self):
        self.track = Track(np.zeros((3, 3)), np.array([False, True, True]), 1,
                           stroke=np.array([1, 1, 2]))

    def test_clear_track_is_marked_checked(self):
        checker = MagicMock()
        checker.collisions.return_value = ()
        result = solution([[0] * 6, [0, 0, 0, 0, 3, 0], [0, 0, 0, 0, 3, 0]])
        self.assertTrue(check_track_collisions(checker, self.track, result))
        self.assertTrue(result.collision_checked)
        # The 3° step between waypoints 1 and 2 is sampled at 1°: 1 + 3 + 1 checks.
        self.assertEqual(checker.collisions.call_count, 5)

    def test_collision_between_waypoints_fails_that_line(self):
        checker = MagicMock()
        checker.collisions.side_effect = lambda q: (("link4", "link6"),) if q[4] < -109 else ()
        result = solution([[0, 0, 0, 0, -100, 0], [0, 0, 0, 0, -105, 0], [0, 0, 0, 0, -100, 0]])
        result.joints[2, 4] = -100
        result.joints[1, 4] = -112  # Beyond the guard's limit at this pose.
        self.assertTrue(check_track_collisions(checker, self.track, result))
        self.assertFalse(result.collision_checked)
        self.assertFalse(result.reachable)
        self.assertTrue(result.failed[1])
        self.assertIn("link4 / link6 overlap on line 1", result.problems[0])

    def test_first_only_stops_at_the_first_collision(self):
        """Enough to turn a candidate pen angle down (10.1 #26); the full check marks them all."""
        checker = MagicMock()
        checker.collisions.return_value = (("link4", "link6"),)
        first = solution([[0] * 6] * 3)
        self.assertTrue(check_track_collisions(checker, self.track, first, first_only=True))
        self.assertEqual(first.failed.tolist(), [True, False, False])
        self.assertEqual(checker.collisions.call_count, 1)
        every = solution([[0] * 6] * 3)
        self.assertTrue(check_track_collisions(checker, self.track, every))
        self.assertTrue(every.failed.all())

    def test_cancel(self):
        checker = MagicMock()
        checker.collisions.return_value = ()
        self.assertFalse(check_track_collisions(checker, self.track, solution([[0] * 6] * 3),
                                                cancelled=lambda: True))


class PrecheckedMoveTests(unittest.TestCase):
    def test_prechecked_targets_skip_the_per_move_check(self):
        client, checker = MagicMock(), MagicMock()
        worker = RobotWorker(client, checker, collision_guard_enabled=True)
        target = (1.0, 2.0, 3.0, 4.0, 5.0, 6.0000001)
        other = (1.0, 2.0, 3.0, 4.0, 5.0, 7.0)
        worker.set_prechecked([target])
        worker._validate_collision_path((0,) * 6, target, "linear")
        checker.validate_path.assert_not_called()
        client.get_joint_positions.return_value = (0,) * 6
        worker._validate_collision_path((0,) * 6, other, "linear")
        checker.validate_path.assert_called_once()
        worker.set_prechecked(None)
        worker._validate_collision_path((0,) * 6, target, "linear")
        self.assertEqual(checker.validate_path.call_count, 2)


class StopReasonTests(unittest.TestCase):
    def test_a_controller_error_is_not_called_lost_feedback(self):
        from denso_robot_ui.robot.motion import MotionUncertain

        class Refused(Exception):
            hresult = -2147467259  # 0x80004005: MotionComp refused (pendant 607D, 2026-12-10).
        reason = RobotWorker.stop_reason
        self.assertEqual(reason(Refused()), "controller error (HRESULT 0x80004005); check the pendant")
        self.assertIn("RobSlave stopped", reason(MotionUncertain(
            "Motion prerequisites lost: RobSlave not running (@STATUS=1); use Start RobSlave")))
        self.assertEqual(reason(TimeoutError("b-CAP receive timed out")), "controller feedback lost")

    def test_a_controller_error_behind_an_uncertain_move(self):
        """6673 on the pendant (2026-12-29): MotionComp refused while an arc was queued, the
        refusal wrapped in MotionUncertain. The plot said "controller feedback lost" and the
        log blamed Continuous motion."""
        from unittest.mock import MagicMock
        from denso_robot_ui.robot.motion import MotionUncertain

        class Refused(Exception):
            hresult = -2147467259

        def uncertain(*args, **kwargs):
            try:
                raise Refused()
            except Refused as exc:
                raise MotionUncertain("RobSlave move write failed; outcome unknown.") from exc
        try:
            uncertain()
        except MotionUncertain as exc:
            wrapped = exc
        self.assertEqual(RobotWorker.stop_reason(wrapped), "controller error (HRESULT 0x80004005); check the pendant")
        self.assertEqual(RobotWorker.stop_reason(MotionUncertain("RobSlave move write failed")),
                         "controller feedback lost")  # No code from the controller.

        worker = MagicMock()
        worker.controller_hresult = RobotWorker.controller_hresult
        worker.client.is_connected.return_value = True
        worker.client.queue_move.side_effect = uncertain
        worker._validate_collision_path = lambda *args, **kwargs: None
        RobotWorker.queue_move(worker, (0.0, 10.0, 90.0, 0.0, 30.0, 0.0), (0.0, 10.0, 90.0, 0.0, 30.0, 5.0), 10.0,
                               "linear", False)
        self.assertTrue(worker.fail.called, worker.message.emit.call_args)
        context = worker.fail.call_args[0][0]
        self.assertIn("controller error", context)
        self.assertNotIn("Continuous motion off", context)


class LogFileTests(unittest.TestCase):
    def test_tests_do_not_write_the_application_log(self):
        self.assertNotEqual(logging_setup.LOG_FILE, logging_setup.LOG_DIR / "app.log")


if __name__ == "__main__":
    unittest.main()
