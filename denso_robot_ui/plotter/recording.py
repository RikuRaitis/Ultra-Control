"""Plot recordings for robot tests (Project_status.md, Robot tests): the controller's feedback during a plot,
saved with the planned track, and a summary of how the pen followed it.

A recording is a folder with
- feedback.csv: one row per state read: time (s from the plot start), joints (deg),
  the controller's pose (@CURRENT_POSITION) and the pen tip from the app's robot model (mm);
- plan.csv: the planned pen path as the preview draws it, with the planned time (s from
  the end of the move to the start position) and whether the pen is down;
- run.json: the settings and moves of the plot.
"""
import csv
import json
import math
import time
from pathlib import Path

import numpy as np

JOINTS = [f"j{i}" for i in range(1, 7)]
POSE = ["x", "y", "z", "rx", "ry", "rz"]
TIP = ["tip_x", "tip_y", "tip_z"]
ON_PATH_MM = 1.0  # A sample this close to a pen-down stretch of the plan counts as drawing.
PLAN_END_MM = 0.5  # The plot has ended when the pen tip is this close to the plan's last point.
MIN_SPEED_GAP_S = 0.005  # No pen speed between samples closer in time than this.


def recording_folder(root, name):
    """A new folder under `root` named by the time and the drawing."""
    safe = "".join(c if c.isalnum() or c in "-_" else "_" for c in Path(name or "plot").stem)[:40]
    folder = Path(root) / f"{time.strftime('%Y%m%d-%H%M%S')}_{safe}"
    folder.mkdir(parents=True, exist_ok=True)
    return folder


def save_recording(folder, samples, start_time, tip_of, plan_points, plan_down, plan_times, info):
    """Write a recording. `samples`: [(monotonic time, joints, pose)]; `tip_of(joints)`:
    pen tip (mm); plan arrays per planned point; `info`: anything JSON-able."""
    folder = Path(folder)
    with open(folder / "feedback.csv", "w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["t"] + JOINTS + POSE + TIP)
        for at, joints, pose in samples:
            tip = tip_of(joints)
            writer.writerow([f"{at - start_time:.4f}"] + [f"{v:.5f}" for v in joints[:6]]
                            + [f"{v:.4f}" for v in list(pose[:6]) + [math.nan] * (6 - len(pose[:6]))]
                            + [f"{v:.4f}" for v in tip])
    with open(folder / "plan.csv", "w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["t_plan", "x", "y", "z", "down"])
        for point, down, at in zip(plan_points, plan_down, plan_times):
            writer.writerow([f"{at:.4f}", *(f"{v:.4f}" for v in point[:3]), int(bool(down))])
    (folder / "run.json").write_text(json.dumps(info, indent=2, ensure_ascii=False, default=float),
                                     encoding="utf-8")
    return folder


def _read(path):
    with open(path, newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    return {key: np.array([float(row[key]) for row in rows]) for key in (rows[0] if rows else {})}


def _segment_distance(points, a, b):
    """Distance from each of `points` to its nearest segment a[i]-b[i] (all segments)."""
    best = np.full(len(points), np.inf)
    ab = b - a
    lengths = np.maximum((ab * ab).sum(1), 1e-12)
    for start in range(0, len(points), 2000):  # Chunks keep memory small.
        p = points[start:start + 2000, None, :]
        t = np.clip(((p - a) * ab).sum(2) / lengths, 0.0, 1.0)
        nearest = a + t[..., None] * ab
        best[start:start + 2000] = np.linalg.norm(p - nearest, axis=2).min(1)
    return best


def analyse(folder, write_csv=True):
    """Summary of a recording: sampling, time, deviation from the plan while drawing and
    pen speed. Also writes analysis.csv (per sample: deviation and speed)."""
    folder = Path(folder)
    feedback, plan = _read(folder / "feedback.csv"), _read(folder / "plan.csv")
    info = json.loads((folder / "run.json").read_text(encoding="utf-8"))
    t = feedback["t"]
    tip = np.c_[feedback["tip_x"], feedback["tip_y"], feedback["tip_z"]]
    points = np.c_[plan["x"], plan["y"], plan["z"]]
    down = plan["down"] > 0.5
    pen_down = down[:-1] & down[1:]  # Plan segments drawn with the pen down.
    a, b = points[:-1][pen_down], points[1:][pen_down]
    deviation = _segment_distance(tip, a, b) if len(a) else np.full(len(tip), np.inf)
    drawing = deviation <= ON_PATH_MM
    steps = np.linalg.norm(np.diff(tip, axis=0), axis=1)
    gaps = np.diff(t)
    # Two samples a moment apart (the GUI reading feedback twice) gave speeds up to millions
    # of mm/s: no speed between samples closer than MIN_SPEED_GAP_S (Project_status 10.1 #2).
    speed = np.r_[np.nan, np.where(gaps >= MIN_SPEED_GAP_S, steps / np.maximum(gaps, 1e-6), np.nan)]
    moving = steps > 0.05  # Per step between neighbouring samples.
    # The estimate runs from the plan's first point (above the first line) to its last point
    # (the lift after the last line). The way to the start before it and a return to the start
    # after it are not in the plan, so they are timed on their own (to_start_s, return_s).
    measured, to_start, returned, measured_to = 0.0, None, None, "last motion"
    if moving.any():
        first, last = t[:-1][moving].min(), t[1:][moving].max()
        before = np.nonzero(drawing)[0][0] if drawing.any() else len(t)
        at_start = np.nonzero(np.linalg.norm(tip[:before] - points[0], axis=1) <= PLAN_END_MM)[0]
        if len(at_start) and t[at_start[-1]] > first:
            to_start, first = t[at_start[-1]] - first, t[at_start[-1]]
        measured = last - first
        after = np.nonzero(drawing)[0][-1] if drawing.any() else 0
        reached = np.nonzero(np.linalg.norm(tip[after:] - points[-1], axis=1) <= PLAN_END_MM)[0]
        if len(reached) and t[after + reached[0]] < last:
            end = t[after + reached[0]]
            measured, returned, measured_to = end - first, last - end, "plan end"
        elif np.linalg.norm(points[-1] - points[0]) <= PLAN_END_MM:
            returned = 0.0  # The plan ends at its start: no return move (TestVectorImage, 2026-12-15).
    result = {
        "samples": int(len(t)),
        "sample_interval_s": {"median": _round(np.median(gaps)) if len(gaps) else None,
                              "max": _round(gaps.max()) if len(gaps) else None},
        "estimate_s": info.get("estimate_s"),
        "measured_s": _round(measured),  # Comparable with estimate_s: the plan's start to its end.
        "to_start_s": _round(to_start),  # Motion before the plan's start (the way to it), not in the estimate.
        "measured_to": measured_to,  # "plan end", or "last motion" when the plan's end was not reached.
        "return_s": _round(returned),  # Motion after the plan's end (return to start), not in the estimate.
        "drawing_samples": int(drawing.sum()),
        "deviation_mm": _stats(deviation[drawing]),
        "drawing_speed_mm_s": _stats(speed[drawing & np.isfinite(speed)]),
        "planned_draw_speed_mm_s": info.get("draw_speed_mm_s"),
        "note": "Deviation: pen tip (app model, from feedback joints) to the planned pen-down path, "
                f"for samples within {ON_PATH_MM} mm of it. Speed: between neighbouring samples.",
    }
    if write_csv:
        with open(folder / "analysis.csv", "w", newline="", encoding="utf-8") as handle:
            writer = csv.writer(handle)
            writer.writerow(["t", "tip_x", "tip_y", "tip_z", "deviation_mm", "speed_mm_s", "drawing"])
            for row in zip(t, *tip.T, deviation, speed, drawing):
                writer.writerow([f"{row[0]:.4f}", *(f"{v:.4f}" for v in row[1:6]), int(row[6])])
    return result


def _round(value, digits=3):
    return None if value is None or not np.isfinite(value) else round(float(value), digits)


def _stats(values):
    values = np.asarray(values, dtype=float)
    if not len(values):
        return None
    return {"median": _round(np.median(values)), "p95": _round(np.percentile(values, 95)),
            "max": _round(values.max()), "min": _round(values.min())}
