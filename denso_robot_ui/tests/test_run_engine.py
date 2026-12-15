"""Run engine: when free curves are handed to the worker for definition. No window."""
import os
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import time

from PySide6.QtCore import QCoreApplication

from denso_robot_ui.ui.run_engine import QUEUE_HOLD_MARGIN_S, STOP_QUEUE_AHEAD_S, RunEngineMixin, SPLINE_SLOTS


class SplineRequestTests(unittest.TestCase):
    def setUp(self):
        self.engine = SimpleNamespace(spline_prepare_requested=Mock(), _via=RunEngineMixin._via)
        # Curves at moves 2, 4, 6, ...: two more than the controller keeps; lines between them.
        paths = ["joint", "linear"] + ["spline", "linear"] * (SPLINE_SLOTS + 2)
        self.seq = {"paths": paths, "joints": [[0.0] * 6] * len(paths), "index": 0, "sent": 0, "repeat": False,
                    "vias": [[(float(i),) * 6] * 3 if p == "spline" else None for i, p in enumerate(paths)]}

    def requested(self):
        return [call.args[0][0][0] for call in self.engine.spline_prepare_requested.emit.call_args_list]

    def prepare(self):
        RunEngineMixin._prepare_splines(self.engine, self.seq)

    def test_all_slots_at_once_then_each_when_the_curve_a_full_turn_before_has_ended(self):
        self.assertEqual(SPLINE_SLOTS, 20)
        curves = [float(2 + 2 * k) for k in range(SPLINE_SLOTS + 2)]
        self.prepare()
        self.assertEqual(self.requested(), curves[:SPLINE_SLOTS])
        self.seq["index"] = self.seq["sent"] = 2  # Curve 1 running: its number is still in use.
        self.prepare()
        self.assertEqual(self.requested(), curves[:SPLINE_SLOTS])
        self.seq["index"] = 3  # The arm has moved on from curve 1: the next curve may use its number.
        self.prepare()
        self.assertEqual(self.requested(), curves[:SPLINE_SLOTS + 1])
        self.prepare()  # Nothing twice.
        self.assertEqual(len(self.requested()), SPLINE_SLOTS + 1)

    def test_a_curve_whose_move_was_already_sent_is_not_requested(self):
        self.seq["sent"] = 4  # Moves up to 4 went out; their curves were defined with them.
        self.prepare()
        self.assertEqual(self.requested()[0], 6.0)

    def test_point_runs_request_nothing(self):
        self.seq["repeat"] = True
        self.prepare()
        self.assertEqual(self.requested(), [])


class QueueHoldTests(unittest.TestCase):
    """While a curve is being defined, the next move waits until shortly before the running
    move's planned end: a queued move would hold RobSlave's command slot T0 (2026-12-11)."""

    @classmethod
    def setUpClass(cls):
        cls.app = QCoreApplication.instance() or QCoreApplication([])

    def setUp(self):
        self.engine = SimpleNamespace(worker=SimpleNamespace(curves_handled=0), sequence=None, _continue_chain=Mock(),
                                      _curve_requests=0)
        self.engine._definitions_pending = lambda: RunEngineMixin._definitions_pending(self.engine)
        self.seq = {"index": 1, "sent": 1, "durations": [None, 2.0, 1.0], "started_at": {1: time.monotonic()}}
        self.engine.sequence = self.seq

    def hold(self):
        return RunEngineMixin._hold_queue(self.engine, self.seq)

    def test_a_long_move_holds_the_next_so_stop_stays_quick(self):
        """Robot 2026-12-15 (10.1 #20): a waiting move makes RobSlave refuse MotionSkip."""
        self.assertTrue(self.hold())
        self.seq["started_at"][1] = time.monotonic() - (2.0 - STOP_QUEUE_AHEAD_S) - 0.01
        self.assertFalse(self.hold())

    def test_a_curve_being_defined_holds_until_shortly_before_the_end(self):
        self.engine._curve_requests += 1  # Asked for; the worker has not even received it yet.
        self.seq["started_at"][1] = time.monotonic() - (2.0 - STOP_QUEUE_AHEAD_S) - 0.01
        self.assertTrue(self.hold())  # Points still go in while the arm moves.
        self.engine.worker.curves_handled += 1
        self.assertFalse(self.hold())

    def test_sends_once_the_running_move_is_near_its_end(self):
        self.engine._curve_requests += 1
        self.seq["started_at"][1] = time.monotonic() - (2.0 - QUEUE_HOLD_MARGIN_S) - 0.01
        self.assertFalse(self.hold())

    def test_no_hold_without_durations_or_with_a_move_already_queued(self):
        self.engine._curve_requests += 1
        self.seq["sent"] = 2
        self.assertFalse(self.hold())
        self.seq["sent"], self.seq["durations"] = 1, None
        self.assertFalse(self.hold())

    def test_a_queued_move_starts_at_the_earlier_of_feedback_and_plan(self):
        started = time.monotonic() - 5.0
        self.seq["started_at"] = {1: started}
        RunEngineMixin._mark_started(self.seq, 2)
        self.assertAlmostEqual(self.seq["started_at"][2], started + 2.0, places=6)


if __name__ == "__main__":
    unittest.main()
