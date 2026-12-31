"""The run engine of the main window: point runs, plotter runs (start_moves), Stop, and the
Simulate preview of a move. Mixed into UltraWindow; its state (sequence, move_pending, ...) stays
on the window, which tests and the tabs read."""
from __future__ import annotations
import logging
import time
import numpy as np
from PySide6.QtCore import QTimer, Slot
from . import motion_preview
from ..plotter.timing import JOINT_SPEED_DEG_S, SPLINE_SLOTS, curve_released_after, speed_mm_s

LOG = logging.getLogger(__name__)
SEQUENCE_REACHED_DEG = 0.1  # Every joint within this of the point before moving on.
# MotionComp can report completion while the servos are still settling; the next
# move is only sent once two consecutive samples agree within SEQUENCE_STILL_DEG.
SEQUENCE_STILL_DEG = 0.01
SEQUENCE_SETTLE_S = 2.0
# Settling needs two samples after MotionComp; polling fast during runs keeps the
# robot from standing still between moves. The Polling setting applies again after.
RUN_POLL_HZ = 20
CONTINUOUS_LOOKAHEAD = 2  # Continuous motion: one move waiting at the RC7, the next being sent.
# The RC7 keeps free curves 1-20 (client SPLINE_CURVES, used in turn; robot_curve_check
# 2026-12-11): a curve is defined only when the one that last used its number has finished.
# A plot defines the first SPLINE_SLOTS curves before its first move, with the arm still:
# curve points need RobSlave's command slot T0, which a move queued ahead holds until the
# running move ends, so points defined during the plot made the arm wait before curves.
# SPLINE_SLOTS (20) comes from plotter/timing.py, so the estimate and the run agree.
DEFINE_POLL_MS = 50
# Each free-curve point is one command through RobSlave's single command slot T0, and a move
# queued ahead sits in T0 until the running move ends (app.log 2026-12-11 13:04: 46 ms per
# point, the arm waiting 0.2-1.2 s before 8 of 12 curves). While a curve is still being
# defined, the next move is therefore queued only this long before the running move's planned
# end, so the points go in while the arm moves. Too short loses that join's blend. 0.4 s held
# almost nothing: most logo moves take 0.1-0.4 s at 10% (robot, 2026-12-11 13:16).
QUEUE_HOLD_MARGIN_S = 0.15
# Stop latency (robot, 2026-12-15, 10.1 #20): while a move waits behind the running one, RobSlave
# refuses MotionSkip (busy) until the waiting move starts, so Stop took effect only at the end of
# the running move (2.0 s into a free curve). The next move is therefore queued only this long
# before the running move's planned end; Stop then waits at most about this long. Moves shorter
# than this are queued at once, as before.
STOP_QUEUE_AHEAD_S = 0.5
# A hold ends early when the feedback shows the running move further on than planned: its
# remaining time is then estimated from the share of its joint path already done (at least
# PROGRESS_MIN_SHARE of it, so the estimate is steady). Robot, 2026-12-17 (B8): Self-motion steps
# ran 2-5x faster than planned and the arm stood still at every join, up to 1.7 s. Only when the
# move is ahead of plan; the next move is still queued no earlier than about the margin before
# the running one's end, so Stop stays as quick as with the planned hold.
PROGRESS_MIN_SHARE = 0.2
# A queued free curve has started only once the arm is this far along the one before it (its
# own joint path). The joint-distance test alone fired early on Self-motion's curves, which
# don't run straight in joint space (robot, 2026-12-17 V2b).
SPLINE_DONE_SHARE = 0.9
# Simulate preview of Move: joint speeds J1-J6 at 100% (plotter/timing.py, also for a plot's joint moves).
PREVIEW_JOINT_SPEED_DEG_S = JOINT_SPEED_DEG_S


class RunEngineMixin:
    # ----- Runs over points and plotter moves -----
    def start_sequence(self, selected_only=False, repeat=False):
        if self.sequence is not None or not self._can_run:
            return
        points = self.points()
        if selected_only:
            row = self._selected_point_row()
            if row is None:
                self.message("Select a point first")
                return
            points = [points[row]]
        if not points:
            self.message("Add points first")
            return
        try:
            joints = self._solve_points(points, self._run_seed())
        except ValueError as exc:
            self.message(f"Run rejected: {exc}; no move sent")
            return
        self._schedule_points_view()  # Redraw from the same start pose as this run.
        self.plotter.stop_simulation()
        kind = "Cycle" if repeat else "Run" if len(points) > 1 else "Go to"
        self.sequence = {"names": [name for name, _ in points], "joints": joints, "index": 0,
                         "repeat": repeat, "cycle": 1, "phase": "idle", "kind": kind, "moved": False}
        self.message(f"{kind}: {', '.join(self.sequence['names'])} "
                     f"({self.path_type.currentText()}, {self.speed.value():g}%)")
        self._send_sequence_move()

    def start_moves(self, kind, names, joints, paths, status_label, on_move=None, blends=None,
                    prechecked=False, trust_motion_complete=False, vias=None, speed=None,
                    acceleration=None, shares=None, aheads=None, durations=None, first_prechecked=False,
                    open_end=False):
        """Run joint targets in order, each with its own path type (used by the plotter).
        Path "arc" moves need vias[i]: the joint position the arc passes through. Path
        "spline" moves (Move S) need vias[i]: the joint points of the free curve, from
        the previous target to this one; the next curve is defined while a move runs.

        speed (%) and acceleration (%, 0 = automatic) replace the Speed limit and
        Acceleration settings for this run only. shares[i] (%, linear and arc moves)
        slows move i to speed x share / 100 (None = full speed).

        Uses the same engine as point runs: every move waits until the robot has
        settled on its target, and Stop, a rejected move or lost feedback ends the run.
        on_move(index) is called when the robot starts each move.

        prechecked: the path through moves 1.. was self-collision checked in advance
        (the first move, from the live pose, is still checked by the worker). A list says it for
        each move: the worker checks the others as it sends them.
        first_prechecked: the first move's path was checked too, from the live pose it starts
        at (Self-motion's free curve, planned from the actual pose).
        trust_motion_complete: advance as soon as the controller reports the move
        complete (MotionComp), without waiting for the reported pose to settle; the
        pose feedback lags the controller by about 70 ms.

        blends[i] (continuous motion) lets move i pass into move i + 1: the next move
        is sent while move i runs, and at most one move waits behind the running one.
        A chain of blended moves ends with a normal move that settles on its target.
        aheads[i]: move i stops on its target, but move i + 1 is sent while it runs, so
        the arm starts it without waiting for the app.
        durations[i]: move i's planned duration (s, None unknown). While free curves are being
        defined, the next move is queued only QUEUE_HOLD_MARGIN_S before the running move's
        planned end, which keeps RobSlave's command slot free for the curve points.
        open_end: the run goes on with moves added by extend_moves (Self-motion plans each step
        while the one before runs): the last move is sent blended when blends says so, and when
        it has ended the run waits for more instead of ending (Stop ends it).
        """
        if self.sequence is not None or not self._can_run:
            self.message(f"{kind} rejected: controller not ready or another run is active")
            return False
        if not joints:
            return False
        self.plotter.stop_simulation()
        self.sequence = {"names": list(names), "joints": [list(j) for j in joints], "paths": list(paths),
                         "index": 0, "repeat": False, "cycle": 1, "phase": "idle", "kind": kind,
                         "moved": False, "noun": "", "status": status_label, "on_move": on_move,
                         "blends": list(blends) if blends and any(blends) else None,
                         "aheads": list(aheads) if aheads and any(aheads) else None,
                         "trust_comp": trust_motion_complete, "prechecked": prechecked,
                         "vias": list(vias) if vias else [None] * len(joints),
                         "speed": float(speed) if speed is not None else self.speed.value(),
                         "shares": list(shares) if shares and any(v is not None for v in shares) else None,
                         "restore_acceleration": acceleration is not None,
                         "durations": list(durations) if durations and any(d is not None for d in durations) else None,
                         "started_at": {}, "open": bool(open_end),
                         "first_prechecked": first_prechecked}
        if acceleration is not None:
            self.acceleration_requested.emit(float(acceleration) if acceleration else None)
        if prechecked:
            known = prechecked if isinstance(prechecked, (list, tuple)) else [True] * len(joints)
            # The worker knows moves by their target: one shared with a move not checked yet is left out.
            rounded = [tuple(round(float(v), 6) for v in j[:6]) for j in joints]
            unknown = {rounded[k] for k in range(1, len(joints)) if not known[k]}
            self.prechecked_requested.emit([tuple(j) for k, j in enumerate(joints) if known[k] and (k or first_prechecked)
                                            and rounded[k] not in unknown])
        continuous = ", continuous" if self.sequence["blends"] else ""
        self.message(f"{kind}: {len(joints)} moves ({self.sequence['speed']:g}%{continuous})")
        seq = self.sequence
        if not seq.get("repeat"):
            # A new run: an earlier Stop no longer applies, and curve numbers rotate from 1
            # (review 2026-12-14: a Stop left the next plot's curves refused).
            self.run_begin_requested.emit()
        self._prepare_splines(seq)
        if self._definitions_pending():
            seq["defining_since"] = time.monotonic()
            status_label.setText(f"{kind}: defining free curves before the first move…")
            QTimer.singleShot(DEFINE_POLL_MS, lambda: self._start_when_defined(seq))
        else:
            self._send_sequence_move()
        return True

    def extend_moves(self, kind, names, joints, paths, vias=None, blends=None, durations=None):
        """Add moves to the end of the running open-ended run (start_moves open_end) of `kind`;
        False when there is none. A move waiting at its end is sent at once; otherwise the new
        moves are queued as the run reaches them, blended onto the last one when it was."""
        seq = self.sequence
        if seq is None or seq["kind"] != kind or not seq.get("open") or not joints:
            return False
        count = len(joints)
        seq["names"].extend(names)
        seq["joints"].extend(list(j) for j in joints)
        seq["paths"].extend(paths)
        seq["vias"].extend(list(vias) if vias else [None] * count)
        for key, values in (("blends", blends), ("durations", durations)):
            if seq.get(key) is not None or values:
                seq[key] = (seq.get(key) or [None if key == "durations" else False] * (len(seq["joints"]) - count)) \
                    + list(values or [None if key == "durations" else False] * count)
        if seq.get("aheads"):
            seq["aheads"].extend([False] * count)
        if seq.get("shares"):
            seq["shares"].extend([None] * count)
        if seq.get("prechecked"):
            self.prechecked_requested.emit([tuple(j) for j in seq["joints"][0 if seq.get("first_prechecked") else 1:]])
        self._prepare_splines(seq)
        if seq["phase"] == "waiting":  # The last move had ended: start the new one.
            self._send_sequence_move()
        else:
            self._continue_chain()
        return True

    def _start_when_defined(self, seq):
        """The plot's first move goes out once the curves asked for at the start are defined."""
        if self.sequence is not seq:
            return  # Stopped meanwhile.
        if self._definitions_pending():
            QTimer.singleShot(DEFINE_POLL_MS, lambda: self._start_when_defined(seq))
            return
        LOG.info("Free curves defined before the first move in %.2f s", time.monotonic() - seq["defining_since"])
        self._send_sequence_move()

    @staticmethod
    def _step_name(seq):
        return f"{seq.get('noun', 'point ')}{seq['names'][seq['index']]}"

    def _send_sequence_move(self):
        seq = self.sequence
        joints = seq["joints"][seq["index"]]
        if seq.get("on_move"):
            seq["on_move"](seq["index"])
        self._show_joint_target(joints)
        # Already at this point (duplicate point, Go to the current point, one-point
        # cycle): the controller would reject a zero-length move, so count it as reached.
        # A closed free curve ends where it starts but is not a zero-length move.
        closed_curve = (seq.get("paths") or [None] * (seq["index"] + 1))[seq["index"]] == "spline"
        at_target = bool(self.snapshot) and max(
            abs(a - b) for a, b in zip(self.snapshot.joints[:6], joints)) < 0.01
        if not closed_curve and at_target:
            self._advance_sequence()
            return
        if not self._can_run:
            self.stop_sequence(f"stopped before {self._step_name(seq)}: controller not ready "
                               f"({self.readiness.text()})")
            return
        if not seq.get("fast_poll") and self.rate.value() < RUN_POLL_HZ:
            seq["fast_poll"] = True
            self.rate_requested.emit(RUN_POLL_HZ)
        seq["phase"] = "sent"
        seq["moved"] = True
        seq["last_joints"] = None
        seq["sent"] = seq["index"]
        seq.setdefault("started_at", {})[seq["index"]] = time.monotonic()
        if seq["index"] == 0 and self.snapshot:
            seq["first_from"] = list(self.snapshot.joints[:6])  # Where the first move starts.
        self._update_sequence_status()
        self.move_pending = True; self._update_controls()
        path = seq["paths"][seq["index"]] if "paths" in seq else self.path_type.currentData()
        blend = self._blends_after(seq, seq["index"])
        share = self._share(seq, seq["index"])
        speed = seq.get("speed", self.speed.value())
        if blend or path in ("arc", "spline") or share is not None:
            self.blend_move_requested.emit(tuple(joints), speed, path, blend,
                                           self._via(seq, seq["index"]), share)
        else:
            self.move_requested.emit(tuple(joints), speed, path)
        self._prepare_splines(seq)

    def _prepare_splines(self, seq):
        """Ask the worker to define coming free curves while the arm runs, as early as the
        controller allows: the first SPLINE_SLOTS (20) before the first move, then each one as
        soon as the curve SPLINE_SLOTS before it has finished (its number is free again)."""
        if seq.get("repeat"):
            return  # Point runs have no free curves.
        curves = seq.get("curves")
        if curves is None or seq.get("open"):  # An open-ended run gains moves.
            curves = seq["curves"] = [i for i, path in enumerate(seq.get("paths") or ()) if path == "spline"]
        count = seq.get("prepared", 0)
        while count < len(curves):
            move = curves[count]
            if count >= SPLINE_SLOTS and curve_released_after(seq["paths"], curves[count - SPLINE_SLOTS]) >= seq["index"]:
                break  # Its curve number may still be running or waiting, or be joined to a running curve.
            if move > seq.get("sent", -1):  # A move already sent defines its own curve.
                self._curve_requests = getattr(self, "_curve_requests", 0) + 1
                self.spline_prepare_requested.emit(self._via(seq, move))
            count += 1
        seq["prepared"] = count

    @staticmethod
    def _via(seq, index):
        via = seq.get("vias", [None] * (index + 1))[index]
        if via is None:
            return None
        if (seq.get("paths") or [None] * (index + 1))[index] == "spline":
            return [tuple(point) for point in via]
        return tuple(via)

    @staticmethod
    def _share(seq, index):
        shares = seq.get("shares")
        return shares[index] if shares else None

    @staticmethod
    def _blends_after(seq, index):
        """Move `index`'s pass into the next move: False, True (@P) or a numeric pass n (@n)."""
        blends = seq.get("blends")
        if blends and blends[index] and (index + 1 < len(seq["joints"]) or seq.get("open")):
            return blends[index]
        return False

    @classmethod
    def _queues_after(cls, seq, index):
        """Move index + 1 is sent while move `index` runs (blended or sent ahead)."""
        aheads = seq.get("aheads")
        return cls._blends_after(seq, index) or bool(aheads and aheads[index] and index + 1 < len(seq["joints"]))

    def _continue_chain(self):
        """Continuous motion: send the next move while the current one runs."""
        seq = self.sequence
        if seq is None or seq["phase"] not in ("moving", "settling") or self.move_pending:
            return
        sent = seq["sent"]
        if sent + 1 >= len(seq["joints"]):
            return  # The last move of an open-ended run: nothing to queue yet.
        # The RC7 holds one move behind the running one. The next is handed to the worker
        # already, which resends it while the controller is busy, so it goes out the
        # moment there is room, without waiting for a poll.
        if sent - seq["index"] >= CONTINUOUS_LOOKAHEAD or not self._queues_after(seq, sent):
            return
        if self._hold_queue(seq):
            return
        following = sent + 1
        seq["sent"] = following
        seq["queue"] = "sending"
        self.move_pending = True; self._update_controls()
        self.queue_move_requested.emit(tuple(seq["joints"][following]), tuple(seq["joints"][sent]),
                                       seq.get("speed", self.speed.value()), seq["paths"][following],
                                       self._blends_after(seq, following), self._via(seq, following),
                                       self._share(seq, following))
        self._prepare_splines(seq)

    def _definitions_pending(self):
        """Curves asked for and not yet defined or dropped. Counted, not read from the worker's
        queue: a request reaches the worker a moment after it is sent (queued signal), and the
        plot's first move went out before it (robot, 2026-12-11 13:30)."""
        worker = getattr(self, "worker", None)
        return bool(worker is not None and getattr(self, "_curve_requests", 0) > getattr(worker, "curves_handled", 0))

    def _hold_queue(self, seq):
        """True while the next move should wait (see QUEUE_HOLD_MARGIN_S while a free curve
        is being defined, STOP_QUEUE_AHEAD_S otherwise); a timer then tries again at the
        planned time. The next move waits behind the last move sent: the running one, or the one
        already queued behind it (then until shortly before *that* move's planned end: handed to
        the worker earlier, it went in the moment the running move ended and waited a whole move,
        so RobSlave refused Stop; robot, 2026-12-17 V2b)."""
        durations, running, behind = seq.get("durations"), seq["index"], seq["sent"]
        if not durations or behind not in (running, running + 1) \
                or any(durations[i] is None for i in range(running, behind + 1)):
            return False
        started = seq.get("started_at", {}).get(running)
        if started is None:
            return False
        defining = self._definitions_pending()
        margin = QUEUE_HOLD_MARGIN_S if defining else STOP_QUEUE_AHEAD_S
        queued_s = sum(durations[running + 1:behind + 1])  # The move already waiting, if any.
        planned = started + durations[running] + queued_s - margin - time.monotonic()
        # The feedback, once a share of the running move is done, says when it really ends: earlier
        # (B8: steps 2-5x faster than planned) or later (a slow move must not let the next one
        # wait a whole move behind it).
        ahead = RunEngineMixin._remaining_from_feedback(seq, running, started)
        remaining = planned if ahead is None else ahead + queued_s - margin
        if remaining <= 0:
            if ahead is not None and planned > 0:
                LOG.info("Next move queued from the feedback: move %d ends in about %.2f s, %.2f s before "
                         "its planned end", behind + 1, max(ahead + queued_s, 0.0),
                         planned + margin - max(ahead + queued_s, 0.0))
            return False
        if seq.get("hold_for") != (running, behind):
            seq["hold_for"] = (running, behind)
            LOG.info("Next move held %.2f s %s (move %d of %.2f s)", remaining,
                     "while a free curve is defined" if defining else "so Stop stays quick",
                     behind + 1, durations[behind])
            QTimer.singleShot(int(remaining * 1000) + 1, lambda: self.sequence is seq and self._continue_chain())
        return True

    @staticmethod
    def _remaining_from_feedback(seq, index, started):
        """Seconds left of running move `index` (one sent from its start), from the last feedback
        (seq["live"]: time and joints) and the share of the move's joint path done since `started`;
        None while less than PROGRESS_MIN_SHARE of it is done or without feedback."""
        live = seq.get("live")
        if live is None or live[0] <= started:
            return None
        share = RunEngineMixin._progress_share(seq, index, live[1])
        if share is None or share < PROGRESS_MIN_SHARE:
            return None
        return (live[0] - started) * (1.0 - share) / share - (time.monotonic() - live[0])

    @staticmethod
    def _progress_share(seq, index, joints):
        """Share (0-1) of move `index`'s joint path (through a free curve's or arc's points) done
        at `joints`: the nearest point on that path; None without a start."""
        start = seq["joints"][index - 1] if index > 0 else seq.get("first_from")
        if start is None:
            return None
        via = (seq.get("vias") or [None] * (index + 1))[index]
        path = (seq.get("paths") or [None] * (index + 1))[index]
        corners = [start] + (list(via[1:]) if path == "spline" and via else [via] if path == "arc" and via else []) \
            + [seq["joints"][index]]
        corners = np.asarray([np.asarray(c, float)[:6] for c in corners])
        legs = np.diff(corners, axis=0)
        lengths = np.linalg.norm(legs, axis=1)
        total = float(lengths.sum())
        if total < 1e-6:
            return None
        here = np.asarray(joints, float)[:6]
        best, done = np.inf, 0.0
        for k, (leg, length) in enumerate(zip(legs, lengths)):
            u = 0.0 if length < 1e-9 else float(np.clip((here - corners[k]) @ leg / length ** 2, 0.0, 1.0))
            distance = float(np.linalg.norm(corners[k] + u * leg - here))
            if distance < best:
                best, done = distance, float(lengths[:k].sum() + u * length)
        return done / total

    def _track_chain(self, joints):
        """Follow the robot through queued moves: it has started the next move once it
        is no farther from that move's target than the previous target is."""
        seq = self.sequence
        while seq["index"] < seq["sent"]:
            here, following = (np.asarray(seq["joints"][i][:6], float) for i in (seq["index"], seq["index"] + 1))
            if np.linalg.norm(np.asarray(joints[:6], float) - following) > np.linalg.norm(following - here) + 0.05:
                break
            if (seq.get("paths") or [None] * (seq["index"] + 1))[seq["index"]] == "spline":
                share = RunEngineMixin._progress_share(seq, seq["index"], joints)
                if share is not None and share < SPLINE_DONE_SHARE:
                    break  # Still on the curve: it can pass near the next target (V2b).
            seq["index"] += 1
            self._mark_started(seq, seq["index"])
            if seq.get("on_move"):
                seq["on_move"](seq["index"])
            self._show_joint_target(seq["joints"][seq["index"]])
            self._update_sequence_status()

    @staticmethod
    def _mark_started(seq, index):
        """A queued move has started: seen in the feedback (late, by its lag), or planned (the
        move before it started + its planned duration), whichever is earlier."""
        now, started, durations = time.monotonic(), seq.setdefault("started_at", {}), seq.get("durations")
        before = started.get(index - 1)
        if durations and before is not None and durations[index - 1] is not None:
            now = min(now, before + durations[index - 1])
        started.setdefault(index, now)

    @Slot(bool)
    def move_result(self, accepted):
        seq = self.sequence
        if seq is None:
            return
        if seq.get("queue") == "sending":
            seq["queue"] = None
            if not accepted:
                # The running move still ends on its own target.
                self.stop_sequence(f"continuous move to {seq['names'][seq['sent']]} was rejected")
            return
        if seq["phase"] != "sent":
            return
        if accepted:
            seq["phase"] = "moving"
        else:
            self.stop_sequence(f"move to {self._step_name(seq)} was rejected")

    def _sequence_feedback(self, joints):
        """Advance once the robot has settled on the point after MotionComp."""
        seq = self.sequence
        if seq.get("trust_comp"):
            self._advance_sequence()  # MotionComp is the controller's completion signal.
            return
        target = seq["joints"][seq["index"]]
        error = max(abs(a - b) for a, b in zip(joints[:6], target))
        last, seq["last_joints"] = seq.get("last_joints"), tuple(joints[:6])
        still = last is not None and max(abs(a - b) for a, b in zip(joints[:6], last)) < SEQUENCE_STILL_DEG
        if error <= SEQUENCE_REACHED_DEG and still:
            self._advance_sequence()
            return
        if seq["phase"] == "moving":
            seq["phase"] = "settling"
            seq["settle_deadline"] = time.monotonic() + SEQUENCE_SETTLE_S
        elif time.monotonic() >= seq["settle_deadline"]:
            state = "still moving" if not still else f"off by {error:.2f}°"
            self.stop_sequence(f"{self._step_name(seq)} was not reached ({state})")

    def _advance_sequence(self):
        seq = self.sequence
        seq["index"] += 1
        if seq["index"] >= len(seq["joints"]):
            if seq.get("open"):  # More moves to come (extend_moves).
                seq["phase"] = "waiting"
                self._update_controls()
                return
            if not seq["repeat"]:
                self.stop_sequence("complete", warning=False)
                return
            if not seq["moved"]:
                # Every point equals the current pose: cycling would never move.
                self.stop_sequence("stopped: all points are at the current position")
                return
            seq["index"] = 0
            seq["cycle"] += 1
            seq["moved"] = False
        self._send_sequence_move()

    def stop_sequence(self, reason, warning=True):
        seq, self.sequence = self.sequence, None
        if seq is not None:
            if seq.get("fast_poll"):
                self.rate_requested.emit(self.rate.value())
            if seq.get("prechecked"):
                self.prechecked_requested.emit(None)
            if seq.get("restore_acceleration"):
                self._acceleration_changed(self.acceleration.value())
            text = f"{seq['kind']} {reason}"
            seq.get("status", self.sequence_status).setText(text)
            self.message(text, logging.WARNING if warning else logging.INFO)
            if hasattr(self, "plotter"):
                self.plotter.run_ended(seq["kind"], text, warning and reason != "stopped by user")
            self.self_motion.run_ended(seq["kind"], text, warning and reason != "stopped by user")
        self._update_controls()

    def _update_sequence_status(self):
        seq = self.sequence
        cycle = f", cycle {seq['cycle']}" if seq["repeat"] else ""
        seq.get("status", self.sequence_status).setText(
            f"{seq['kind']}: moving to {seq['names'][seq['index']]} "
            f"({seq['index'] + 1}/{len(seq['names'])}{cycle})")

    def _run_feedback(self, state, motion):
        """Controller feedback during a run: follow queued moves, send the next one, or advance."""
        seq = self.sequence
        if seq is None or seq["phase"] not in ("moving", "settling") or not motion:
            return
        seq["live"] = (time.monotonic(), tuple(state.joints[:6]))
        if seq["index"] < seq.get("sent", seq["index"]):
            self._track_chain(state.joints)
        if not motion.moving and not self.move_pending:
            if seq["index"] < seq.get("sent", seq["index"]):
                # Stopped with moves sent: every sent move has finished.
                while seq["index"] < seq["sent"]:
                    seq["index"] += 1
                    if seq.get("on_move"):
                        seq["on_move"](seq["index"])
            self._sequence_feedback(state.joints)
        else:
            self._continue_chain()
        if self.sequence is seq:
            self._prepare_splines(seq)  # The arm may have finished a curve.

    # ----- Simulate preview -----
    def _start_preview(self, legs=None, start=None, speed=None, what="the move", planned=None, on_done=None,
                       joint_speed=None, ease="both"):
        """Simulate: the target robot plays moves along the real arm's path (joint moves in
        joint space, linear moves straight; ui/motion_preview.py). Nothing is sent.
        Default: from the robot's pose (live, or the last known one) to the target, with the
        Interpolation and Speed of the Motion box. `legs`: [(joints, "joint" | "linear")].
        `planned` (motion_preview.plan format) replaces the planning; `on_done()` is called when
        the preview ends by itself (not on Stop), and the start is not announced (Self-motion).
        `joint_speed` (%): joint legs at another speed than the linear ones (a plot's way to the
        start: joint moves run at the plot's external speed, linear legs at their Travel share).
        `ease` (with `planned`): see motion_preview.pose_at; a move started from the `on_done` of
        the one before goes on from that one's overrun, so the time runs on without a gap."""
        if planned is not None:
            carry, self._preview_carry = getattr(self, "_preview_carry", 0.0), 0.0
            self._preview_move = {"planned": planned, "t0": time.monotonic() - carry, "ease": ease,
                                  "duration": motion_preview.total_s(planned), "on_done": on_done}
            self.show_simulated_pose(motion_preview.pose_at(planned, carry * getattr(self, "preview_rate", 1.0), ease))
            self._preview_timer.start()
            self._update_controls()
            return
        names = [f"joint{i}" for i in range(1, 7)]
        if start is None:
            start = [self.robot_view.current[n] for n in names]
        if legs is None:
            legs = [([s.value() for s in self.joint_spins], self.path_type.currentData())]
        speed = self.speed.value() if speed is None else speed
        joint_speed = speed if joint_speed is None else joint_speed
        try:
            planned = motion_preview.plan(self.robot_view.model, start, legs,
                                          PREVIEW_JOINT_SPEED_DEG_S * joint_speed / 100.0, speed_mm_s(speed))
        except Exception as exc:  # A preview only: never stop the UI for it.
            LOG.warning("Preview of %s failed: %s", what, exc)
            return
        self._preview_move = {"planned": planned, "t0": time.monotonic(),
                              "duration": motion_preview.total_s(planned)}
        # Show the first frame now: the caller has already set the target to the end pose,
        # and the target robot would show it until the timer's first tick (a visible jump).
        self.show_simulated_pose(motion_preview.pose_at(planned, 0.0))
        self._preview_timer.start()
        self.message(f"Simulating {what}: about {self._preview_move['duration']:.1f} s")
        self._update_controls()

    def _preview_step(self):
        move = self._preview_move
        if move is None:
            return
        elapsed = (time.monotonic() - move["t0"]) * getattr(self, "preview_rate", 1.0)
        self.show_simulated_pose(motion_preview.pose_at(move["planned"], elapsed, move.get("ease", "both")))
        if elapsed >= move["duration"]:
            self._stop_preview()
            if move.get("on_done"):
                # A move started from on_done goes on from this one's overrun (real seconds).
                self._preview_carry = (elapsed - move["duration"]) / getattr(self, "preview_rate", 1.0)
                move["on_done"]()
                self._preview_carry = 0.0

    def _stop_preview(self, keep=False):
        """`keep`: Stop pressed, the target stays where the preview stopped (end_simulated_pose)."""
        self._preview_timer.stop()
        self._preview_move = None
        self.end_simulated_pose(keep=keep)
        self._update_controls()

    def cycle_or_stop(self):
        if self.sequence is not None and self.sequence["repeat"]:
            self.stop()
        else:
            self.start_sequence(repeat=True)
