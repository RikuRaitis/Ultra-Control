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

    def test_a_curve_joined_to_the_next_one_keeps_its_number_until_both_have_ended(self):
        """Curve 1 defined again while curve 2, joined to it, ran: 0x685B (robot, 2026-12-31)."""
        paths = ["joint", "linear", "spline", "spline"] + ["linear", "spline"] * SPLINE_SLOTS
        self.seq.update(paths=paths, joints=[[0.0] * 6] * len(paths),
                        vias=[[(float(i),) * 6] * 3 if p == "spline" else None for i, p in enumerate(paths)])
        self.prepare()
        self.seq["index"] = self.seq["sent"] = 3  # The second of the joined curves runs.
        self.prepare()
        self.assertEqual(len(self.requested()), SPLINE_SLOTS)
        self.seq["index"] = 4  # Both have ended: both numbers are free.
        self.prepare()
        self.assertEqual(len(self.requested()), SPLINE_SLOTS + 2)

    def test_a_long_chain_of_joined_curves_still_frees_numbers(self):
        paths = ["joint"] + ["spline"] * (3 * SPLINE_SLOTS)
        self.seq.update(paths=paths, joints=[[0.0] * 6] * len(paths),
                        vias=[[(float(i),) * 6] * 3 if p == "spline" else None for i, p in enumerate(paths)])
        for index in range(len(paths)):
            self.seq["index"] = self.seq["sent"] = index
            self.prepare()
            self.assertGreaterEqual(self.seq["prepared"], min(index + 5, len(paths) - 1))  # Always ahead.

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

    def test_no_hold_without_durations(self):
        self.engine._curve_requests += 1
        self.seq["durations"] = None
        self.assertFalse(self.hold())

    def test_a_move_behind_a_queued_one_waits_for_that_ones_end(self):
        """Robot 2026-12-17 (V2b): with step 6 already queued behind step 5, step 7 went to the
        worker at once; it went in when step 5 ended and waited a whole step behind step 6, so
        RobSlave refused Stop for 2 s. It now waits until shortly before step 6's planned end."""
        self.seq.update({"index": 1, "sent": 2, "durations": [None, 2.0, 3.0, 1.0]})
        now = time.monotonic()
        self.seq["started_at"][1] = now - 1.9  # Move 1 nearly done: move 2 waits 3 s behind it.
        self.assertTrue(self.hold())
        self.seq["started_at"][1] = now - (2.0 + 3.0 - STOP_QUEUE_AHEAD_S) - 0.01
        self.assertFalse(self.hold())
        self.seq["durations"] = [None, 2.0, None, 1.0]  # The queued move's time unknown: as before.
        self.assertFalse(self.hold())
        self.seq.update({"durations": [None, 0.1, 0.1, 1.0]})  # Short moves still go out at once.
        self.seq["started_at"][1] = now
        self.assertFalse(self.hold())

    def test_a_free_curve_has_started_only_near_the_end_of_the_one_before(self):
        """Robot 2026-12-17 (V2b): a free curve can pass near the next one's target, and the
        joint-distance test then counted the next move as started (and its hold) far too early."""
        start, end, after = [0.0] * 6, [10.0, 0, 0, 0, 0, 0], [12.0, 0, 0, 0, 0, 0]
        loop = [start, [11.5, 5.0, 0, 0, 0, 0], [11.5, -5.0, 0, 0, 0, 0], end]  # Passes by `after` early.
        engine = SimpleNamespace(_show_joint_target=Mock(), _update_sequence_status=Mock(),
                                 _mark_started=RunEngineMixin._mark_started)
        seq = {"index": 1, "sent": 2, "joints": [start, end, after], "paths": [None, "spline", "linear"],
               "vias": [None, loop, None], "started_at": {1: time.monotonic()}, "durations": None}
        engine.sequence = seq
        RunEngineMixin._track_chain(engine, (11.6, 1.0, 0, 0, 0, 0))  # Near `after`, early on the curve.
        self.assertEqual(seq["index"], 1)
        RunEngineMixin._track_chain(engine, (10.5, -0.2, 0, 0, 0, 0))  # The curve's end.
        self.assertEqual(seq["index"], 2)

    def test_a_move_running_ahead_of_plan_releases_the_hold(self):
        """Robot 2026-12-17 (B8): Self-motion steps ran 2-5x faster than planned and the arm stood
        still at every join; the feedback ends the hold once the move's end is near."""
        start, via_end = [0.0] * 6, [40.0, 0, 0, 0, 0, 0]
        self.seq.update({"joints": [start, via_end, [50.0, 0, 0, 0, 0, 0]], "paths": [None, "spline", "spline"],
                         "vias": [None, [start, [20.0, 0, 0, 0, 0, 0], via_end], None],
                         "durations": [None, 4.0, 1.0]})
        now = time.monotonic()
        self.seq["started_at"][1] = now - 0.6
        self.assertTrue(self.hold())  # No feedback yet: as planned.
        self.seq["live"] = (now, (10.0, 0, 0, 0, 0, 0))  # A quarter done in 0.6 s: 1.8 s left.
        self.assertTrue(self.hold())
        self.seq["live"] = (now, (36.0, 0, 0, 0, 0, 0))  # 90% done in 0.6 s: about 0.07 s left.
        self.assertFalse(self.hold())
        self.seq["live"] = (now, (2.0, 0, 0, 0, 0, 0))  # Too little done to tell: as planned.
        self.assertTrue(self.hold())

    def test_a_move_running_behind_plan_keeps_the_hold(self):
        """Past the planned end but only half done: the next move would wait half a move."""
        start, end = [0.0] * 6, [40.0, 0, 0, 0, 0, 0]
        self.seq.update({"joints": [start, end, [50.0, 0, 0, 0, 0, 0]], "paths": [None, "linear", "linear"],
                         "vias": [None, None, None], "durations": [None, 2.0, 1.0]})
        now = time.monotonic()
        self.seq["started_at"][1] = now - 2.0
        self.assertFalse(self.hold())  # No feedback: as planned, the end is near.
        self.seq["live"] = (now, (20.0, 0, 0, 0, 0, 0))  # Half done in 2 s: 2 s left.
        self.assertTrue(self.hold())

    def test_a_queued_move_starts_at_the_earlier_of_feedback_and_plan(self):
        started = time.monotonic() - 5.0
        self.seq["started_at"] = {1: started}
        RunEngineMixin._mark_started(self.seq, 2)
        self.assertAlmostEqual(self.seq["started_at"][2], started + 2.0, places=6)


if __name__ == "__main__":
    unittest.main()
