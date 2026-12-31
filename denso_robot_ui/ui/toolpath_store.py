"""Plotter tab: the generated toolpath saved in settings.json (PLOTTER_TOOLPATH) and restored
while the drawing, the settings and the solver are unchanged."""
from __future__ import annotations

import base64
import hashlib
import json
import logging
from pathlib import Path

import numpy as np

from .. import config
from ..plotter.solve import TrackSolution
from ..plotter.reach import left_out

LOG = logging.getLogger("denso_robot_ui.ui.plotter_tab")  # The plotter's log lines keep one name.

# A saved toolpath (PLOTTER_TOOLPATH) is reused only while these source files are unchanged:
# a change to the solver, the robot model, the pen path check or the self-collision check
# means solving again. Track building is not listed: the key hashes the built track itself.
SOLVER_SOURCES = tuple(Path(__file__).resolve().parents[1] / name for name in
                       ("plotter/solve.py", "plotter/arm_ik.py", "plotter/reach.py", "ui/robot_model.py", "ui/point_paths.py", "robot/collision.py"))


class ToolpathStoreMixin:
    """Mixed into PlotterTab (plotter_tab.py)."""

    def _restore_saved(self, key, tracks, lines_only):
        """The toolpath saved in settings for `key`, its track rebuilt from its plan when it
        left parts out; None when there is none (or it no longer fits)."""
        saved = getattr(config, "PLOTTER_TOOLPATH", None)
        if not isinstance(saved, dict) or saved.get("key") != key or bool(saved.get("lines_only")) != lines_only:
            return None
        plan = self._saved_plan()
        if plan is None:
            track, turn_track = self.track, self._turn_track
        elif self._rebuilt[1] is not None and self._rebuilt[0] == plan:
            track, turn_track = self._rebuilt[1]  # Built by TrackBuilder, off the UI thread.
        else:
            try:
                track, turn_track = tracks(plan)
            except (KeyError, IndexError, TypeError, ValueError) as exc:
                LOG.warning("Saved plotter toolpath ignored: %s", exc)
                return None
        target = turn_track if lines_only else track
        if target is None:
            return None
        solution = self._saved_solution(key, len(target.points))
        if solution is not None:
            self.track, self._turn_track = target, turn_track
            solution.plan = plan
            self._skipped_strokes = [] if plan is None else left_out(tracks.source, plan)
        return solution

    @staticmethod
    def _saved_plan():
        """Skip unreachable lines: the plan (reach.py) of the saved toolpath; None: the whole drawing."""
        saved = getattr(config, "PLOTTER_TOOLPATH", None)
        plan = saved.get("plan") if isinstance(saved, dict) else None
        return plan if isinstance(plan, dict) else None

    def _solve_key(self, track, placement, guard, lines_only=False):
        """Fingerprint of everything the solve depends on (the solve does not depend on
        the arm's current pose): the built track, tool, pen axis and direction, joint
        limits, the self-collision guard and the solver's source files."""
        digest = hashlib.sha256()
        for values in (track.points, track.down, track.key, track.stroke, track.via, track.curve):
            digest.update(b"none" if values is None else np.ascontiguousarray(values).tobytes())
        inputs = [track.stroke_count, np.asarray(self.view.tool_offset, float).tolist(), self.pen_axis.currentData(),
                  (-placement.normal()).tolist(), repr(sorted(dict(config.JOINT_LIMITS).items(), key=repr)),
                  bool(guard), self.window.tool_key()]
        if lines_only:  # Rotate pen along line: a toolpath solved with the pen turning.
            inputs.append("lines only, pen turns")
        if self.skip_unreachable.isChecked():
            inputs.append("skip unreachable lines")
        if self.change_config.isChecked() and not self.rotate_along.isChecked():
            inputs.append("lift pen to change arm configuration")
        if any(self.turning()):
            inputs.append(["turn pen while up / drawing", *self.turning()])
        if self.rotate_along.isChecked():  # Also on the whole drawing's key: never restore a fixed-angle toolpath.
            inputs.append("rotate pen along line")
        digest.update(json.dumps(inputs).encode())
        for source in SOLVER_SOURCES:
            digest.update(source.read_bytes() if source.is_file() else b"missing")
        return digest.hexdigest()

    @staticmethod
    def _saved_solution(key, count):
        saved = getattr(config, "PLOTTER_TOOLPATH", None)
        if not isinstance(saved, dict) or saved.get("key") != key:
            return None
        try:
            joints = np.frombuffer(base64.b64decode(saved["joints"]), dtype="<f8").reshape(-1, 6).copy()
        except (KeyError, TypeError, ValueError) as exc:
            LOG.warning("Saved plotter toolpath ignored: %s", exc)
            return None
        if len(joints) != count or not np.isfinite(joints).all():
            return None
        return TrackSolution(joints, np.ones(count, bool), np.zeros(count, bool), [],
                             collision_checked=bool(saved.get("collision_checked")),
                             pen_angle_deg=saved.get("pen_angle_deg"), wrist_travel_deg=saved.get("wrist_travel_deg"),
                             lines_only=bool(saved.get("lines_only")),
                             pen_angle_change_deg=saved.get("pen_angle_change_deg"),
                             along_line=bool(saved.get("along_line")),
                             extra_keys=np.asarray(saved.get("extra_keys") or [], dtype=int))

    def _toolpath_setting(self):
        """The current reachable toolpath for settings.json, or None."""
        solution, key = self.solution, getattr(self, "_solution_key", None)
        if solution is None or key is None or not solution.reachable:
            return None
        return {"key": key,
                "joints": base64.b64encode(np.asarray(solution.joints, dtype="<f8").tobytes()).decode("ascii"),
                "collision_checked": bool(solution.collision_checked),
                "pen_angle_deg": solution.pen_angle_deg, "wrist_travel_deg": solution.wrist_travel_deg,
                "lines_only": bool(solution.lines_only), "pen_angle_change_deg": solution.pen_angle_change_deg,
                "along_line": bool(solution.along_line),
                "extra_keys": [] if solution.extra_keys is None else [int(i) for i in solution.extra_keys],
                "plan": solution.plan}
