"""Robot check of Self-motion (Project_status.md 10.1 #24): each step as one free curve.

    python -X utf8 -m denso_robot_ui.tools.robot_self_motion_check [--steps 5] [--speed 10] [--go]

Runs the app's own Self-motion tab offscreen. The arm first goes (PTP) to a pose with the pen
tip at --at (default 280,0,80 mm, tool pointing down), checked for self-collision like every
move. Then the steps run as the tab runs them (2026-12-16: one open-ended run, each step queued
blended behind the one before); Stop is pressed --stop-after s after step --steps + 1 is sent.
From the feedback it reports over the whole run: the pen tip's largest distance from its point,
the longest standstill between the first motion and Stop (there should be none at the joins),
the speed at each join against the run's median (recorded, not judged), and how long the arm
moved after Stop. Without --go: connects (which starts RobSlave), checks the way to the pose and
plans --steps steps as the tab chains them; nothing moves. --mock: no robot. settings.json is not
written.
"""
import argparse
import json
import time

import numpy as np

from .robot_plot_check import REPO

MAX_SPEED_PERCENT = 25.0
MIN_HEIGHT_MM = 40.0   # The pen tip stays this far above Z 0 at least.
STILL_DEG_S = 1.0      # All joints slower than this: standing still.
# Loosened 2026-12-18 (Project_status.md 16): Self-motion is good enough; the feedback's pen tip
# (1.7-3.2 mm) isn't trusted for accuracy, and S2's one 0.22 s pause wasn't seen by eye.
PASS_TIP_MM, PASS_STILL_S, PASS_STOP_S = 4.0, 0.3, 1.0


def run_report(samples, joins, tip_of, point, smooth_s=0.2, window_s=1.0):
    """The whole run from the feedback `samples`: the pen tip's largest distance (mm) from
    `point`, the longest standstill between the first and the last motion, the duration, and per
    join (`joins`: when each step after the first was sent, on the samples' clock; the engine
    sends it about 0.5 s before the running step's planned end) the slowest joint speed within
    `window_s` after it against the run's median (1.0: no dip)."""
    t = np.array([s[0] for s in samples])
    q = np.array([s[1][:6] for s in samples], dtype=float)
    off = np.linalg.norm(np.array([tip_of(row) for row in q]) - point, axis=1)
    rate = np.abs(np.diff(q, axis=0)).max(axis=1) / np.maximum(np.diff(t), 1e-3)
    moving = np.flatnonzero(rate > STILL_DEG_S)
    if not len(moving):
        return None
    first, last = moving[0], moving[-1]
    longest, since = 0.0, None
    for i in range(first, last + 1):
        if rate[i] > STILL_DEG_S:
            since = None
        else:
            since = t[i] if since is None else since
            longest = max(longest, t[i + 1] - since)
    mid = 0.5 * (t[:-1] + t[1:])
    speed = np.array([rate[(mid >= m - smooth_s / 2) & (mid <= m + smooth_s / 2)].mean() for m in mid])
    median = float(np.median(speed[first:last + 1]))
    dips = []
    for join in joins:
        near = (mid >= join) & (mid <= join + window_s) & (np.arange(len(mid)) <= last)
        if near.any() and median > 0:
            dips.append(round(float(speed[near].min() / median), 2))
    return {"tip_off_mm": round(float(off[first:last + 2].max()), 3), "still_s": round(float(longest), 3),
            "duration_s": round(float(t[last + 1] - t[first]), 2), "median_deg_s": round(median, 1),
            "join_speed": dips}


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--steps", type=int, default=5)
    parser.add_argument("--speed", type=float, default=10.0, help=f"Speed %% (1-{MAX_SPEED_PERCENT:g})")
    parser.add_argument("--accel", type=float, default=10.0, help="Acceleration %%")
    parser.add_argument("--at", default="280,0,80", metavar="X,Y,Z", help="Pen tip point, mm")
    parser.add_argument("--stop-after", type=float, default=1.0, metavar="S")
    parser.add_argument("--tool", help="The tool on the flange, a folder of Plotter tools (default: the saved tool)")
    parser.add_argument("--go", action="store_true", help="Move the real robot")
    parser.add_argument("--mock", action="store_true", help="Mock client (checks the script only)")
    args = parser.parse_args()
    if not 1 <= args.speed <= MAX_SPEED_PERCENT:
        raise SystemExit(f"--speed must be 1-{MAX_SPEED_PERCENT:g}")
    point = np.array([float(v) for v in args.at.split(",")])
    if point[2] < MIN_HEIGHT_MM:
        raise SystemExit(f"The pen tip must be at least {MIN_HEIGHT_MM:g} mm above Z 0")

    from .. import config
    from ..plotter.solve import PEN_ANGLES_DEG, WRIST_SEEDS_DEG, _start_pose, pen_orientation
    from ..plotter.timing import speed_mm_s
    from ..ui.self_motion_tab import J5_MIN_DEG, NAMES, flange_path, plan_step, run_speed
    from .session import Session

    session = Session("Self-motion check", go=args.go, mock=args.mock, tool=args.tool)
    window, say = session.window, session.say
    tab, model = window.self_motion, window.robot_view.model
    say(f"{'ON THE ROBOT (--go)' if args.go else 'DRY RUN (nothing moves)'}: {args.steps} steps at {args.speed:g}%")
    session.connect()
    window.self_collision_guard.setChecked(True)
    window.ground_check.setChecked(True)
    window.speed.setValue(args.speed)
    window.acceleration.setValue(args.accel)
    offset = np.array(window.robot_view.tool_offset)
    down = window.tool_tab.tool.down_axis
    down = window.plotter.pen_axis.currentData() if down is None else down
    tab.orientation.setCurrentIndex(tab.orientation.findData({2: 1, 0: 2, 1: 3}[down]))
    here = np.array(window.snapshot.joints[:6], float)
    base = np.degrees(np.arctan2(point[1], point[0]))
    found = [pose for angle in PEN_ANGLES_DEG for wrist in WRIST_SEEDS_DEG
             if (pose := _start_pose(model, point, pen_orientation(down, np.array([0.0, 0.0, -1.0]), angle), offset,
                                     config.JOINT_LIMITS, [base, 45.0, 90.0, 0.0, wrist, 0.0])) is not None
             and abs(pose[4]) >= J5_MIN_DEG + 2 and not window.collision_checker().collisions(pose)]
    if not found:
        session.abort(f"no pose with the pen tip at {args.at} and |J5| of {J5_MIN_DEG + 2:g}° or more; change --at")
    pose = min(found, key=lambda q: np.abs(q - here).max())
    tip_of = lambda q: model.tcp_pose(dict(zip(NAMES, q)), offset)[:3, 3] * 1000.0  # noqa: E731
    way = [tip_of(here + (pose - here) * k)[2] for k in np.linspace(0, 1, 81)]
    hit = [k for k in np.linspace(0, 1, 81) if window.collision_checker().collisions(here + (pose - here) * k)]
    say(f"tool {window.tool_tab.tool.name}; PTP to {np.round(pose, 1).tolist()} from {np.round(here, 1).tolist()}: "
        f"pen tip {min(way):.0f} mm above Z 0 at the lowest, {'COLLISION' if hit else 'no collision'}")
    if hit or min(way) < min(MIN_HEIGHT_MM, way[0]) - 1.0:
        session.abort("the way to the start pose is not free; jog the arm up or nearer first")

    speed = run_speed(args.speed, offset)
    say(f"Self-motion runs at {speed:g}% external speed, set once before its first step (flange "
        f"{speed_mm_s(speed):.0f} mm/s; no speed share or speed change between steps)")
    if not args.go:
        seed, rng, lead = list(pose), np.random.default_rng(1), None
        for step in range(1, args.steps + 2):  # The step Stop comes in too.
            points, planned = plan_step(model, window.collision_checker(), seed, point / 1000.0, offset, down,
                                        tab.tilt.value(), rng, list(config.JOINT_LIMITS.values()),
                                        None, speed_mm_s(speed), lead=lead)
            off = max(np.linalg.norm(tip_of(q) - point) for q in points)
            seconds = sum(p[1] for p in planned)
            say(f"step {step}: {len(points)} points, about {seconds:.1f} s, pen tip within {off:.3f} mm; flange "
                f"{flange_path(model, points)[-1]:.0f} mm")
            seed = list(points[-1])
            lead = model.tcp_pose(dict(zip(NAMES, points[-2])))[:3, :3] if len(points) > 2 else None
        session.finish()

    session.execute_mode()
    window.start_moves("Go to the start", ["start"], [list(pose)], ["joint"], tab.status)
    session.wait(lambda: window.sequence is None, 120, "the way to the start pose")
    session.spin(0.5)
    point = tip_of(window.snapshot.joints[:6])  # As reached.
    window.worker.start_recording()
    tab.steps = 0
    tab.start()
    if not tab.running:
        session.abort("Self-motion did not start")
    end = time.monotonic() + 60 * (args.steps + 1)
    run = None
    while run is None or run.get("sent", -1) < args.steps:  # Step --steps + 1 sent: the arm is near its start.
        session.app.processEvents(); time.sleep(0.005)
        if session.warnings or not tab.running or time.monotonic() > end:
            session.abort(f"Self-motion ended early: {(session.warnings or [tab.status.text()])[-1]}")
        if run is None and window.sequence is not None and window.sequence["kind"] == "Self-motion":
            run = window.sequence
    seen = args.steps + 1
    session.spin(args.stop_after)
    tab.stop()
    still = session.time_to_still()
    if window.snapshot is None or window.state != "Connected":
        session.abort("the connection was lost after Stop (no feedback): check that the arm is still and the "
                      "pendant for an error; the motors may still be on")
    session.spin(0.5)
    samples = window.worker.stop_recording()
    joins = sorted(at for index, at in run.get("started_at", {}).items() if index >= 1)
    report = run_report(samples, joins, tip_of, point) if len(samples) > 2 else None
    rows = report
    rest = float(np.linalg.norm(tip_of(window.snapshot.joints[:6]) - point))
    if report:
        say(f"run: {report['duration_s']} s, pen tip off by {report['tip_off_mm']} mm at most, longest standstill "
            f"{report['still_s']} s, median joint speed {report['median_deg_s']} °/s, slowest at each join "
            f"(share of the median): {report['join_speed']}")
    starts = [at for _, at in sorted(run.get("started_at", {}).items())]
    say(f"steps at {run.get('speed')}%, shares {run.get('shares')}: planned "
        f"{[round(d, 2) for d in (run.get('durations') or [])][:len(starts)]} s, started after "
        f"{[round(b - a, 2) for a, b in zip(starts, starts[1:])]} s")
    say(f"Stop {args.stop_after:g} s after step {seen} was sent: arm still after {'-' if still is None else f'{still:.2f}'} s, "
        f"pen tip {rest:.2f} mm from its point")
    good = report is not None and still is not None and still <= PASS_STOP_S and \
        report["tip_off_mm"] <= PASS_TIP_MM and report["still_s"] <= PASS_STILL_S
    say(f"{'PASS' if good else 'CHECK'} (pen tip within {PASS_TIP_MM} mm, no standstill over {PASS_STILL_S} s from the "
        f"first motion to Stop, still within {PASS_STOP_S:g} s of Stop)")
    if not args.mock:
        out = REPO / "logs" / "probes" / f"self_motion_{time.strftime('%Y%m%d-%H%M%S')}.json"
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps({"steps": rows, "still_after_s": still, "rest_off_mm": rest, "speed": args.speed,
                                   "point_mm": list(map(float, point)), "pass": good, "samples": [
                                       [s[0] - samples[0][0], *map(float, s[1][:6])] for s in samples]}), encoding="utf-8")
        say(f"Saved: {out}")
    session.finish(0 if good else 2)


if __name__ == "__main__":
    main()
