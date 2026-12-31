"""Pause and Continue of whatever the move button runs (user, 2026-12-31).

Pause stops the arm as Stop does (MotionSkip: where it is, with its slowing-down distance) but keeps
what was left. A plot goes on through the same way as after an error (plot_run.py, plotter/resume.py);
a point run or cycle goes on to the point it was moving to; a single move is sent again; Self-motion
starts again from the pose it stopped in. In Simulate the preview freezes and runs on."""
from __future__ import annotations

import logging
import time

from PySide6.QtCore import QTimer

PAUSE_WAIT_S = 3.0  # Continue pressed while the arm still slows down: wait this long for it.


class PauseMixin:
    """Mixed into UltraWindow."""
    paused = None       # What Continue does; a paused plot is plotter.interrupted instead.
    _last_move = None   # (joints, speed, path, ignore_ground) of the single move under way.

    def _pausable(self):
        """What Pause would act on now: "simulation", "preview", "self-motion", "plot", "start",
        "run" or "move"; None when nothing runs, or nothing that can go on (a robot test)."""
        plotter = getattr(self, "plotter", None)
        if plotter is None or self._paused_simulation():
            return None
        if self.self_motion.running:
            return "self-motion"
        if plotter.sim is not None:
            return "simulation"
        if self._preview_move is not None:
            return "preview"
        if self.state != "Connected":
            return None
        seq = self.sequence
        if seq is not None:
            if plotter.plotting:
                return "plot" if seq["kind"] == "Plot" else "start"
            return None if "paths" in seq else "run"
        return "move" if self._last_move is not None else None

    def _paused_simulation(self):
        return self.paused is not None and self.paused["what"] in ("simulation", "preview")

    def pause_run(self):
        """Pause chosen with the arrow beside the move button: acts at once."""
        what, plotter = self._pausable(), self.plotter
        if what is None:
            return
        kept = {"what": what, "tab": self.tabs.currentWidget(), "execute": self.execute_mode.isChecked(),
                "sending": self.move_pending}
        if what == "simulation":
            plotter.sim_timer.stop()
            kept["object"] = plotter.sim
            plotter.track_status.setText(self.tr("Simulation paused."))
        elif what == "preview":
            self._preview_timer.stop()
            kept.update(object=self._preview_move, at=time.monotonic())
        elif what == "self-motion":
            self.self_motion.stop("paused")
        elif what == "move":
            kept["move"] = self._last_move
            self.stop("paused")
        else:
            kept["sequence"] = self.sequence
            self.stop("paused")  # A plot: plotter.run_ended keeps it as plotter.interrupted.
        self.paused = None if what == "plot" else kept
        self.continue_action.setChecked(True)  # The next press goes on.
        self.message("Plot paused where the pen is; Continue on the Plotter tab goes on" if what == "plot" else
                     f"Paused ({what}); Continue goes on")
        self._update_controls()

    def _paused_here(self):
        """Continue / Stop are offered for something paused on this tab (not a plot)."""
        return self.paused is not None and self.tabs.currentWidget() is self.paused["tab"]

    def _drop_stale_pause(self):
        """Something else was started, the mode changed or the controller was lost: nothing to continue."""
        kept = self.paused
        if kept is None:
            return
        kept["sending"] = kept.get("sending", False) and self.move_pending
        if kept["sending"]:
            return  # Paused while its own move was on its way to the robot.
        if self._paused_simulation():
            alive = kept["object"] is (self.plotter.sim if kept["what"] == "simulation" else self._preview_move)
        else:
            alive = (kept["execute"] == self.execute_mode.isChecked() and self.sequence is None
                     and not self.move_pending and not self.self_motion.running and self._preview_move is None
                     and self.plotter.sim is None and (not kept["execute"] or self.state == "Connected"))
        if not alive:
            self.paused = None

    def end_pause(self):
        """Stop chosen instead of Continue."""
        kept, self.paused = self.paused, None
        if kept["what"] == "simulation":
            self.plotter.stop_simulation("Simulation stopped.", keep=True)
        elif kept["what"] == "preview":
            self._stop_preview(keep=True)
        else:
            self.message("Stopped: it won't be continued")
        self._update_controls()

    def continue_paused(self, kept=None, since=None):
        kept = kept or self.paused
        if kept is None or self.paused is not kept:
            return  # Stopped or replaced meanwhile.
        what, now = kept["what"], time.monotonic()
        if what in ("simulation", "preview"):
            self.paused = None
            if what == "simulation":
                self.plotter.simulate_new_settings()
                kept["object"]["last"] = now
                self.plotter.sim_timer.start()
            else:
                kept["object"]["t0"] += now - kept["at"]
                self._preview_timer.start()
            self._update_controls()
            return
        if kept["execute"] and not self._can_run:
            since = since or now
            if now - since < PAUSE_WAIT_S:
                QTimer.singleShot(100, lambda: self.continue_paused(kept, since))
            else:
                self.message(f"Continue: the robot is not ready ({self.readiness.text() or 'no feedback'})", logging.WARNING)
            return
        self.paused = None
        if what == "self-motion":
            self.self_motion.start()
        elif what == "start":
            self.plotter.go_to_start()
        elif what == "move":
            joints, speed, path, ignore_ground = kept["move"]
            self._request_move(joints, "Move continued", path, ignore_ground, speed)
        else:
            self._continue_sequence(kept["sequence"])
        self._update_controls()

    def _continue_sequence(self, seq):
        """A paused point run or cycle: on to the point it was moving to, checked from where the arm is."""
        for key in ("fast_poll", "queue", "sent", "last_joints", "live", "settle_deadline"):
            seq.pop(key, None)
        seq["phase"] = "idle"
        self.sequence = seq
        self.message(f"{seq['kind']} continues at {self._step_name(seq)}")
        self._send_sequence_move()
