"""Robot check: plot a drawing with the pen lifted and report the pauses (Project_status.md,
Robot tests, "Free-curve definition fix"). Runs the app's own window code offscreen; nothing to
press in the UI.

    python -X utf8 -m denso_robot_ui.tools.robot_plot_check [--drawing FILE] [--runs 10/10,30/50] [--go]

Default drawing: testdata/Suunto-Logo.svg at its saved placement and scale (--scale 220 repeats
the 2026-12-11 logo plots). Each run is
"speed %/acceleration %"; the defaults repeat the user's two logo plots of 2026-12-11 (80 mm/s
at 500 mm/s², 240 mm/s at 2500 mm/s²). Pen lifted: paper height +5 mm. Default test settings:
free curves, arcs and lines on, blend on, sharp corner 40°, no corner stops, travel at draw
speed, return to start.

Without --go it is a dry run: it connects (which starts RobSlave), stays in Simulate, generates
the toolpath, checks the way to the start and prints the estimates; nothing moves. With --go it
switches to Execute (RobSlave and motors on), plots each run, then turns the motors off, stops
RobSlave and disconnects. Any warning or time-out stops the robot and ends the script.

Per run it prints, from app.log (send times, not robot feedback): each free curve's definition
time per point, every pause where the arm stood still waiting for the app (motion complete to the
next send, over 0.15 s), and the measured plot time against the estimate (plot recording,
plan start to plan end). Then, from the plot recording, how much the pen slows at each blended
join on the paper (L→C, L→S, C→L, ...): the pen tip's lowest speed within ±2 mm of the join and
the time to pass ±5 mm of it, measured against the plan. The feedback is not reliable at speed:
judge the joins on the robot by eye too. settings.json is not written. --mock runs against the
mock client.

Joins of the radius sweeps (Project_status.md 11.4): --drawing testdata/robot_tests/T17_line_arc_radii.svg
and T18_line_curve_radii.svg.

Stop (Project_status.md 11.5): --stop-after S presses Stop S seconds after the first run's first move is sent and
reports how long the arm took to stand still (feedback) and any move sent after Stop (app.log).
The next run then shows whether its free curves were defined before its first move again.

Pen on paper (11.3, photos): --lift 0. --shift DX,DY moves the drawing from its saved place (mm),
so several plots fit side by side on one sheet; --no-arcs plots curves as free curves only.

Corner rounding (numeric pass @n, Project_status.md 11.4 T20): --corner-rounding N sends @N at the
sharp corners (--corner-scope all: at every join on the paper). 0 (default) leaves it off.
--blend-pen-changes lands and lifts the pen with @1 instead of stopping (against ink dots).
--change-config: Lift pen to change arm configuration.
--high-path-accuracy on|off sets High path accuracy for the run (default: as saved in settings.json;
it was on in nearly every robot run up to 2026-12-16). A negative --shift is written --shift=-30,-70.

Reach (Project_status.md 11.4, T26): --skip-unreachable draws the parts within reach; --turn-up and
--turn-drawing let the pen turn to draw more. --tool picks the tool on the flange, whatever is saved.
"""
import argparse
import json
import re
import time
from datetime import datetime
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
PAUSE_S = 0.15
JOIN_MIN_MM = 2.0     # Lowest speed within this path distance of a join.
JOIN_WINDOW_MM = 5.0  # Time to pass this path distance before and after a join.
J5_MARGIN_DEG = 2.0   # Closer to 0° than this, the report warns (wrist singularity, Project_status.md 13).
KINDS = {"linear": "L", "arc": "C", "spline": "S"}


def lowest_points(window, plan, joints, plane=None):
    """Lowest pen tip and flange Z (mm) along the plan, each move sampled from the previous
    target (a joint move in joint space, where the pen does not go straight; the others along the
    flange's straight line, an arc or curve by its chord: same heights), and for the way to the
    start (the moves before the first drawing move). "box": the tool's lowest point (Tool tab:
    its 3D parts or the tool box); inf without a tool. With `plane` (a surface's Plane), heights
    are distances above that plane, along its normal, instead of Z."""
    from denso_robot_ui.ui.motion_preview import _linear_frames
    view = window.robot_view
    model, offset = view.model, view.tool_offset
    corners = window.tool_points_mm()
    corners = None if corners is None else corners / 1000.0
    low = {"tip": np.inf, "flange": np.inf, "box": np.inf, "start_tip": np.inf, "start_flange": np.inf,
           "start_box": np.inf, "start_moves": []}
    start = True
    previous = np.asarray(joints[:6], float)

    def height(points_m):
        if plane is None:
            return points_m[..., 2] * 1000.0
        return (points_m * 1000.0 - plane.centre) @ plane.normal

    for move in plan:
        target = np.asarray(move.joints[:6], float)
        start = start and not move.drawing
        if move.path == "joint":
            q = np.radians(previous + np.linspace(0.0, 1.0, 41)[:, None] * (target - previous))
        else:
            q = np.radians(_linear_frames(model, previous, target)[0])
        poses = model.kinematics.forward(q, None)
        flange = height(poses[:, :3, 3])
        tip = height(model.kinematics.forward(q, offset)[:, :3, 3])
        box = (np.inf if corners is None else
               float(height(np.einsum("nij,cj->nci", poses[:, :3, :3], corners) + poses[:, None, :3, 3]).min()))
        low["tip"], low["flange"] = min(low["tip"], tip.min()), min(low["flange"], flange.min())
        low["box"] = min(low["box"], box)
        if start:
            low["start_moves"].append((move.label, move.path, float(tip[0]), float(tip.min()), float(tip[-1]),
                                       float(flange.min()), box))
            low["start_tip"] = min(low["start_tip"], tip.min())
            low["start_flange"] = min(low["start_flange"], flange.min())
            low["start_box"] = min(low["start_box"], box)
        previous = target
    return low


def blended_joins(track, moves):
    """Blended joins on the paper: where one drawing move flows into the next."""
    joins = []
    for move, following in zip(moves, moves[1:]):
        if move.blend and track.down[move.point_index] and track.down[following.point_index]:
            i = move.point_index
            here = np.asarray(track.points[i][:3], dtype=float)
            if joins and np.linalg.norm(here - joins[-1]["point"]) <= 1e-6:
                continue  # Pen turns on the spot (rotate along) end on one spot: one join (B5, 2026-12-17).
            turn = None
            # Turn between the track segments either side of the join; skip points on the same spot.
            back = next((np.asarray(track.points[k][:3], dtype=float) for k in range(i - 1, -1, -1)
                         if np.linalg.norm(np.subtract(track.points[k][:3], here)) > 1e-6), None)
            ahead = next((np.asarray(track.points[k][:3], dtype=float) for k in range(i + 1, len(track.points))
                          if np.linalg.norm(np.subtract(track.points[k][:3], here)) > 1e-6), None)
            if back is not None and ahead is not None:
                a, b = here - back, ahead - here
                cos = float(a @ b / (np.linalg.norm(a) * np.linalg.norm(b)))
                turn = round(float(np.degrees(np.arccos(min(max(cos, -1.0), 1.0)))), 1)
            joins.append({"kind": f"{KINDS.get(move.path, move.path)}→{KINDS.get(following.path, following.path)}",
                          "line": move.label, "point": [float(v) for v in track.points[i][:3]], "turn_deg": turn})
    return joins


def simulated_s(window, start, moves, percent):
    """How long Simulate plays `moves` from `start` (ui/motion_preview.py, as Go to start and the
    return to start in Simulate), to compare with the robot's to_start_s / return_s."""
    from denso_robot_ui.plotter.timing import speed_mm_s
    from denso_robot_ui.ui import motion_preview
    from denso_robot_ui.ui.run_engine import PREVIEW_JOINT_SPEED_DEG_S
    if not moves:
        return 0.0
    planned = motion_preview.plan(window.robot_view.model, list(start), [(m.joints, m.path) for m in moves],
                                  PREVIEW_JOINT_SPEED_DEG_S * percent / 100.0, speed_mm_s(percent))
    return motion_preview.total_s(planned)


def _along(points):
    return np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))))


def _window_time(t, s, at, half):
    """Time to pass path distance at-half .. at+half (interpolated); None off the ends."""
    if at - half < s[0] or at + half > s[-1]:
        return None
    return float(np.interp(at + half, s, t) - np.interp(at - half, s, t))


def join_report(folder, joins):
    """Per join: measured lowest speed near it and time through it, against the plan."""
    from denso_robot_ui.plotter.recording import _read
    feedback, plan = _read(Path(folder) / "feedback.csv"), _read(Path(folder) / "plan.csv")
    tip = np.column_stack([feedback["tip_x"], feedback["tip_y"], feedback["tip_z"]])
    t = feedback["t"]
    keep = np.concatenate(([True], np.diff(t) > 1e-6))
    tip, t = tip[keep], t[keep]
    s = _along(tip)
    speed = np.gradient(s, t)  # mm/s; central differences.
    plan_points = np.column_stack([plan["x"], plan["y"], plan["z"]])
    plan_s, plan_t = _along(plan_points), plan["t_plan"]
    rows = []
    for join in joins:
        point = np.asarray(join["point"])
        near = int(np.argmin(np.linalg.norm(tip - point, axis=1)))
        miss = float(np.linalg.norm(tip[near] - point))
        at = s[near]
        around = np.abs(s - at) <= JOIN_MIN_MM
        before = (s >= at - 3 * JOIN_WINDOW_MM) & (s <= at - JOIN_WINDOW_MM)
        cruise = float(np.median(speed[before])) if before.any() else None
        lowest = float(speed[around].min()) if around.any() else None
        p_near = int(np.argmin(np.linalg.norm(plan_points - point, axis=1)))
        planned = _window_time(plan_t, plan_s, plan_s[p_near], JOIN_WINDOW_MM)
        measured = _window_time(t, s, at, JOIN_WINDOW_MM)
        rows.append({**join, "closest_mm": round(miss, 2),
                     "cruise_mm_s": None if cruise is None else round(cruise, 1),
                     "lowest_mm_s": None if lowest is None else round(lowest, 1),
                     "lowest_share": None if not cruise or lowest is None else round(lowest / cruise, 2),
                     "window_s": None if measured is None else round(measured, 3),
                     "window_plan_s": None if planned is None else round(planned, 3),
                     "extra_s": None if measured is None or planned is None else round(measured - planned, 3)})
    return rows


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--drawing", default=str(REPO / "testdata" / "Suunto-Logo.svg"))
    parser.add_argument("--scale", type=float, help="Drawing scale %% (default: as saved)")
    parser.add_argument("--runs", default="10/10,30/50", help="speed%%/acceleration%% per run, comma separated")
    parser.add_argument("--lift", type=float, default=5.0, help="Pen lifted this far above the paper, mm")
    parser.add_argument("--go", action="store_true", help="Move the real robot")
    parser.add_argument("--mock", action="store_true", help="Mock client (checks the script only)")
    parser.add_argument("--lines-only", action="store_true",
                        help="Move types: lines (L) only, no free curves or arcs (T22 join angles)")
    parser.add_argument("--corner-rounding", type=int, default=0, metavar="N",
                        help="Corner rounding: numeric pass @N (1-100) at sharp corners; 0 = off")
    parser.add_argument("--corner-scope", choices=("sharp", "all"), default="sharp",
                        help="Corner rounding at sharp corners only or at every join on the paper")
    parser.add_argument("--stop-after", type=float, metavar="S",
                        help="Press Stop this many seconds after the first run's first move is sent (Stop checks)")
    parser.add_argument("--blend-pen-changes", action="store_true",
                        help="Blend pen down and up: land and lift the pen with @1, no stop")
    parser.add_argument("--shift", default="0,0", metavar="DX,DY", help="Move the drawing by this much, mm")
    parser.add_argument("--at", metavar="X,Y[,RZ]", help="The drawing's place, mm and degrees, instead of the "
                                                         "saved one (robot tests: the same place every time)")
    parser.add_argument("--no-arcs", action="store_true", help="Arcs (C) off: curves as free curves (S)")
    parser.add_argument("--no-lines", action="store_true", help="Lines (L) off: straight lines as free curves (S)")
    parser.add_argument("--no-free-curves", action="store_true",
                        help="Free curves (S) off: curves fitted with arcs and lines within the Tolerance")
    parser.add_argument("--tolerance", type=float, metavar="MM", help="Tolerance (simplify), mm")
    parser.add_argument("--split-curve", type=float, metavar="DEG",
                        help="Split free curves at this turn, degrees (T28 curve corners)")
    parser.add_argument("--sharp-corner", type=float, metavar="DEG",
                        help="Stop corners sharper (the box) than this angle, degrees (the box as saved)")
    parser.add_argument("--rotate-along", action="store_true",
                        help="Rotate pen along line (lines only; the pen turns with the line's direction)")
    parser.add_argument("--skip-unreachable", action="store_true",
                        help="Skip unreachable lines: draw the parts within reach, leave out the rest")
    parser.add_argument("--turn-up", action="store_true", help="Turn pen while up (between lines)")
    parser.add_argument("--turn-drawing", action="store_true", help="Turn pen while drawing")
    parser.add_argument("--change-config", action="store_true",
                        help="Lift pen to change arm configuration (a joint move in the air where a line needs it)")
    parser.add_argument("--travel", type=float, metavar="PCT",
                        help="Travel speed %% (default: the draw speed); unequal speeds send a speed share per move")
    parser.add_argument("--timeout", type=float, metavar="S",
                        help="Stop a run that takes longer than this, s (default: 5 x the estimate + 120, at least 600)")
    parser.add_argument("--tool", help="The tool on the flange, a folder of Plotter tools (default: the saved tool)")
    parser.add_argument("--high-path-accuracy", choices=("on", "off"),
                        help="High path accuracy on or off (default: as saved in settings.json)")
    return parser.parse_args()


def log_lines(log_path):
    """app.log's lines, with the rotated app.log.1 first: the log can rotate during a run
    (2026-12-15, T24 run 2 read only the new file)."""
    path = Path(log_path)
    files = [path.with_name(path.name + ".1"), path]
    return [line for f in files if f.exists()
            for line in f.read_text(encoding="utf-8", errors="replace").splitlines()]


def log_report(log_path, since, until=None):
    """Free-curve definitions and pauses in app.log between `since` and `until` (datetimes)."""
    stamp = lambda line: datetime.strptime(line[:23], "%Y-%m-%d %H:%M:%S,%f")  # noqa: E731
    curves, pauses, complete, sent = [], [], None, False
    ahead = 0  # Free curves defined before the run's first move was sent.
    for line in log_lines(log_path):
        if not line[:4].isdigit():
            continue
        try:
            when = stamp(line)
        except ValueError:
            continue
        if when < since or until is not None and when > until:
            continue
        found = re.search(r"Free curve (\d+) defined: (\d+) points in ([\d.]+) s", line)
        if found:
            points, seconds = int(found.group(2)), float(found.group(3))
            curves.append({"curve": int(found.group(1)), "points": points, "s": seconds,
                           "ms_per_point": round(1000 * seconds / points, 1)})
            ahead += not sent
        if "Sending RC7" in line:
            sent = True
        if "Controller reports motion complete" in line:
            complete = when
        elif "Sending RC7" in line and complete is not None:
            gap = (when - complete).total_seconds()
            if gap > PAUSE_S:
                pauses.append({"at": line[11:23], "s": round(gap, 2), "next": line.split("Sending RC7 ", 1)[1][:40]})
            complete = None
    points = sum(c["points"] for c in curves)
    return {"curves": curves, "ms_per_point": round(1000 * sum(c["s"] for c in curves) / points, 1) if points else None,
            "pauses": pauses, "paused_s": round(sum(p["s"] for p in pauses), 2), "defined_ahead": ahead}


def sends_after(log_path, since):
    """Moves sent (app.log "Sending RC7" lines) after `since` (a datetime)."""
    sent = []
    for line in log_lines(log_path):
        if "Sending RC7" not in line or "MotionSkip" in line or not line[:4].isdigit():  # The stop itself.
            continue
        try:
            when = datetime.strptime(line[:23], "%Y-%m-%d %H:%M:%S,%f")
        except ValueError:
            continue
        if when > since:
            sent.append(line[11:23] + " " + line.split("Sending RC7 ", 1)[1][:60])
    return sent


def main():
    args = parse_args()
    from denso_robot_ui.plotter.reach import turns
    from denso_robot_ui.plotter.recording import analyse
    from denso_robot_ui.robot.denso_client import CORNER_PASS_MM_PER_N, MAX_PASS_N, pass_n
    from denso_robot_ui.tools.session import Session

    if not 0 <= args.corner_rounding <= MAX_PASS_N:
        raise SystemExit(f"--corner-rounding must be 0-{MAX_PASS_N}")
    runs = [tuple(float(v) for v in run.split("/")) for run in args.runs.split(",") if run.strip()]
    session = Session("Plot check", go=args.go, mock=args.mock, tool=args.tool)
    window, plotter, warnings, log_path = session.window, session.window.plotter, session.warnings, session.log_path
    app, say, spin, wait, abort = session.app, session.say, session.spin, session.wait, session.abort

    say(f"Plot check, {'ON THE ROBOT (--go)' if args.go else 'DRY RUN (nothing moves)'}: "
        f"{Path(args.drawing).name}, runs {args.runs}")
    session.connect()
    window.tabs.setCurrentWidget(plotter)
    for box, value in ((plotter.free_curves, True), (plotter.arc_moves, True), (plotter.line_moves, True),
                       (plotter.continuous, True), (plotter.corner_stops, False), (plotter.turn_up, args.turn_up),
                       (plotter.turn_drawing, args.turn_drawing),
                       (plotter.rotate_along, args.rotate_along),
                       (plotter.pen_change_blend, args.blend_pen_changes),
                       (plotter.return_to_start, True),
                       (plotter.skip_unreachable, args.skip_unreachable), (plotter.change_config, args.change_config),
                       (window.self_collision_guard, True),
                       (window.ground_check, True)):
        box.setChecked(value)
    plotter.sharp_corner.setValue(40)
    if args.high_path_accuracy:
        window.high_path_accuracy.setChecked(args.high_path_accuracy == "on")
    if args.lines_only:
        plotter.free_curves.setChecked(False)
        plotter.arc_moves.setChecked(False)
    if args.no_arcs:
        plotter.arc_moves.setChecked(False)
    if args.no_lines:
        plotter.line_moves.setChecked(False)
    if args.no_free_curves:
        plotter.free_curves.setChecked(False)
    if args.tolerance is not None:
        plotter.tolerance.setValue(args.tolerance)
    if args.split_curve is not None:
        plotter.split_curve.setValue(args.split_curve)
    if args.sharp_corner is not None:
        plotter.sharp_corner.setValue(args.sharp_corner)
    plotter.corner_rounding.setChecked(args.corner_rounding > 0)
    if args.corner_rounding > 0:
        plotter.corner_pass.setValue(args.corner_rounding * CORNER_PASS_MM_PER_N)
        plotter.corner_pass_scope.setCurrentIndex(1 if args.corner_scope == "all" else 0)
    plotter.speed_units.setCurrentIndex(plotter.speed_units.findData("%"))
    top = max([value for run in runs for value in run] + [args.travel or 0])
    if top > plotter.speed_top_percent():  # Limits' limit (20%): off for this run only.
        plotter.speed_limit.setChecked(False)
        say(f"speed limit off for this check: a run asks for {top:g}%")
    paper = plotter.place_spins["z"].value()
    plotter.load_file(str(Path(args.drawing)), quiet=True)
    plotter.place_spins["z"].setValue(paper + args.lift)
    if args.at:
        for key, value in zip(("x", "y", "rz"), args.at.split(",")):
            plotter.place_spins[key].setValue(float(value))
    shift = [float(v) for v in args.shift.split(",")]
    for key, delta in zip(("x", "y"), shift):
        plotter.place_spins[key].setValue(plotter.place_spins[key].value() + delta)
    if args.scale:
        plotter.scale.setValue(args.scale)
    plotter.generate_track()
    wait(lambda: plotter.worker is None, 300, "the toolpath")
    if plotter.solution is None or not plotter.solution.reachable:
        abort(f"not reachable: {plotter.track_status.text()}")
    moves = plotter.robot_moves(plotter.solution)
    curves = [m for m in moves if m.path == "spline"]
    joins = blended_joins(plotter.track, moves)
    say(f"Placement {plotter.placement()}, scale {plotter.scale.value():g}%; paper {paper:.1f} mm + {args.lift:g} mm "
        f"({'pen on the paper' if args.lift == 0 else 'pen lifted'}); "
        + (f"pen follows the line at {plotter.solution.pen_angle_deg:.0f}° to it, turning "
           f"{plotter.solution.pen_angle_change_deg:.0f}° in all; " if plotter.solution.along_line else "")
        + f"guard {'on' if window.self_collision_guard.isChecked() else 'OFF'}; high path accuracy "
        f"{'on' if window.high_path_accuracy.isChecked() else 'off'}; {len(moves)} moves, {len(curves)} free "
        f"curves, {sum(len(m.points) for m in curves)} points; {len(joins)} blended joins on the paper "
        f"({', '.join(sorted({j['kind'] for j in joins})) or 'none'}); corner rounding "
        + (f"@{args.corner_rounding} ({args.corner_scope}) at {sum(1 for m in moves if pass_n(m.blend))} joins"
           if args.corner_rounding > 0 else "off")
        + f"; pen down / up {'blended (@1)' if args.blend_pen_changes else 'stop'}")
    plan = plotter.solution.plan
    if plan is not None:
        say(f"drawn {100 * plan['drawn_mm'] / plan['total_mm']:.1f}% of the drawing in {len(plan['pieces'])} pieces, "
            f"{len(plotter._skipped_strokes)} parts left out; pen angle {plotter.solution.pen_angle_deg:.0f}°, changing "
            f"{plotter.solution.pen_angle_change_deg:.0f}°, {sum(map(turns, plan['pieces']))} pieces drawn while it turns; "
            f"the pen goes up to {np.hypot(*plotter.track.points[:, :2].T).max():.0f} mm from the robot's axis")
    j5 = np.abs(plotter.solution.joints[:, 4]).min() if (np.ptp(np.sign(plotter.solution.joints[:, 4])) == 0) else 0.0
    say("joints over the plot: " + ", ".join(f"J{i + 1} {low:.0f} to {high:.0f}°" for i, (low, high) in enumerate(
        zip(plotter.solution.joints.min(axis=0), plotter.solution.joints.max(axis=0))))
        + f"; J5 at least {j5:.1f}° from 0°" + (" - WRIST SINGULARITY: choose another place" if j5 < J5_MARGIN_DEG else ""))
    here = list(window.snapshot.joints[:6])
    now = lowest_points(window, [type("Pose", (), {"joints": here, "drawing": False, "label": "now",
                                                   "path": "joint"})()], here)
    say(f"at the current pose, above the paper height {paper:.1f} mm: pen tip {now['tip'] - paper:.1f} mm, "
        f"flange {now['flange'] - paper:.1f} mm, tool's lowest point {now['box'] - paper:.1f} mm "
        f"(measure these with a ruler to check the tool model)")
    if args.go:
        session.execute_mode()

    results = []
    for number, (speed, accel) in enumerate(runs, 1):
        plotter.draw_speed.setValue(speed)
        # Travel at draw speed unless --travel: then every move is sent with a speed share (60D0 check, 10.1).
        plotter.travel_speed.setValue(args.travel if args.travel else plotter.travel_speed.minimum())
        plotter.plot_acceleration.setValue(accel)
        spin(0.2)
        estimate = plotter.timeline.total_s
        say(f"--- Run {number}: speed {speed:g}%, acceleration {accel:g}%: estimate {estimate:.2f} s, "
            f"+{plotter.timeline.define_s:.2f} s defining free curves before the start")
        try:
            plan, shares, external = plotter.run_plan(False, list(window.snapshot.joints[:6]))
        except Exception as exc:  # NoSafeStart
            abort(f"no safe way to the start: {exc}")
        say(f"way to the start and plot: {len(plan)} moves" + (
            f"; external speed {external:g}%, speed shares sent {sorted({v for v in shares if v is not None})}%"
            if shares else ""))
        lead, rest = plotter._plan_lead, len(plotter.robot_moves(plotter.solution)) - 1
        sim_to_start = simulated_s(window, window.snapshot.joints[:6], plan[:lead], speed)
        back = plan[lead + rest:]
        sim_return = simulated_s(window, plan[lead + rest - 1].joints, back, speed) if back else None
        low = lowest_points(window, plan, list(window.snapshot.joints[:6]))
        say(f"lowest along every move (above the paper height {paper:.1f} mm): "
            f"pen tip {low['tip'] - paper:.1f} mm, flange {low['flange'] - paper:.1f} mm, "
            f"tool {low['box'] - paper:.1f} mm; "
            f"way to the start: pen tip {low['start_tip'] - paper:.1f} mm, flange {low['start_flange'] - paper:.1f} mm, "
            f"tool {low['start_box'] - paper:.1f} mm (tool {window.tool_tab.tool.name}: "
            f"{'3D parts' if window.tool_tab.has_parts else 'tool box'})")
        for label, path, first, lowest, last, flange, box in low["start_moves"]:
            say(f"    {label} ({path}): pen tip {first - paper:.1f} → {last - paper:.1f} mm, lowest {lowest - paper:.1f}; "
                f"flange lowest {flange - paper:.1f} mm, tool lowest {box - paper:.1f} mm")
        if not args.go:
            continue
        before = set((REPO / "logs" / "plots").glob("*"))
        since = datetime.now()
        plotter.run_on_robot()
        wait(lambda: plotter.plotting, 10, f"run {number} to start")
        stopped = still_s = None
        if args.stop_after is not None and number == 1:
            # Counted from the first move sent: on the robot the free curves are defined first
            # (2026-12-18 S6: 4.9 s, so Stop came 0.1 s into the travel to the start).
            wait(lambda: not plotter.plotting or (window.sequence or {}).get("moved"), 120,
                 f"run {number}'s first move")
            end = time.monotonic() + args.stop_after
            while plotter.plotting and time.monotonic() < end:
                app.processEvents(); time.sleep(0.01)
            if plotter.plotting:
                stopped = datetime.now()
                window.stop()
                still_s = session.time_to_still()
                say(f"run {number}: Stop pressed {args.stop_after:g} s after the first move was sent; arm still after "
                    f"{'-' if still_s is None else f'{still_s:.2f}'} s (feedback)")
            end = time.monotonic() + 30
            while plotter.plotting and time.monotonic() < end:
                app.processEvents(); time.sleep(0.01)
            spin(1.0)
            # The Stop pressed here, and the move whose collision check it cancelled (2026-12-18 S6).
            warnings[:] = [w for w in warnings if "stopped by user" not in w.lower()
                           and "cancelled during self-collision check" not in w.lower()]
        # 600 s fixed stopped V1 (2026-12-17) at move 524/919: the VerticalHolder turned 4x slower than planned.
        limit_s = args.timeout or max(600.0, 5 * estimate + 120)
        wait(lambda: not plotter.plotting, limit_s, f"run {number} to finish")
        spin(1.0)
        if stopped is not None:
            late = sends_after(log_path, stopped) if log_path else []
            say(f"run {number}: {len(late)} moves sent after Stop" + "".join(f"\n    {m}" for m in late))
            report = log_report(log_path, since, datetime.now()) if log_path else {}
            say(f"run {number}: {report.get('defined_ahead')} free curves defined before its first move")
            results.append({"run": number, "speed_percent": speed, "stopped_after_s": args.stop_after,
                            "still_after_s": still_s, "sent_after_stop": late, **report})
            continue
        new = sorted(set((REPO / "logs" / "plots").glob("*")) - before)
        if not new and args.mock:
            say(f"run {number}: {plotter.track_status.text()} (mock: no recording)")
            continue
        if not new:
            abort(f"run {number}: no recording saved ({plotter.track_status.text()})")
        summary = analyse(new[-1])
        ended = json.loads((new[-1] / "run.json").read_text(encoding="utf-8")).get("result", "")
        if "complete" not in str(ended).lower() or not summary["measured_s"] or summary["measured_s"] < 0:
            # 2026-12-15 13:34: a refused move ended the plot, and the script reported exit 0
            # with a negative plot time.
            abort(f"run {number} did not complete: {ended} ({new[-1].name})")
        report = log_report(log_path, since, datetime.now()) if log_path else {}
        ahead_s = sum(c["s"] for c in report.get("curves", [])[:report.get("defined_ahead", 0)])
        say(f"run {number}: defining the first free curves took {ahead_s:.2f} s, estimate "
            f"{plotter.timeline.define_s:.2f} s")
        result = {"define_s": round(ahead_s, 2), "define_estimate_s": round(plotter.timeline.define_s, 2), "run": number, "speed_percent": speed, "accel_percent": accel, "estimate_s": round(estimate, 2),
                  "measured_s": summary["measured_s"], "measured_to": summary.get("measured_to"),
                  "to_start_s": summary.get("to_start_s"), "return_s": summary.get("return_s"),
                  "simulated_to_start_s": round(sim_to_start, 2),
                  "simulated_return_s": None if sim_return is None else round(sim_return, 2),
                  "high_path_accuracy": window.high_path_accuracy.isChecked(),
                  **report, "recording": new[-1].name}
        results.append(result)
        say(f"run {number}: {report.get('defined_ahead')} free curves defined before its first move")
        say(f"run {number}: measured {summary['measured_s']} s against {estimate:.2f} s; definition "
            f"{report.get('ms_per_point')} ms per point; {len(report.get('pauses', []))} pauses, "
            f"{report.get('paused_s')} s in all ({new[-1].name})")
        off = summary.get("deviation_mm") or {}
        result["deviation_mm"], result["speed_mm_s"] = off, summary.get("drawing_speed_mm_s")
        say(f"    pen path (feedback): off the plan by {off.get('median')} mm median, {off.get('p95')} mm p95, "
            f"{off.get('max')} mm at most")
        say(f"    way to the start: measured {summary.get('to_start_s')} s, Simulate {sim_to_start:.2f} s; return: "
            f"measured {summary.get('return_s')} s, Simulate "
            f"{'-' if sim_return is None else f'{sim_return:.2f}'} s")
        for pause in report.get("pauses", []):
            say(f"    pause {pause['s']:.2f} s at {pause['at']} before {pause['next']}")
        if joins:
            result["joins"] = join_report(new[-1], joins)
            say(f"    joins (feedback, unreliable at speed): kind, line, lowest / cruise mm/s, "
                f"±{JOIN_WINDOW_MM:g} mm measured / plan s")
            for j in result["joins"]:
                say(f"    {j['kind']:4} {j['line']:<14} turn {j['turn_deg']}°: {j['lowest_mm_s']} / {j['cruise_mm_s']} mm/s "
                    f"({j['lowest_share']}); {j['window_s']} / {j['window_plan_s']} s (+{j['extra_s']}); "
                    f"closest sample {j['closest_mm']} mm")

    if results:
        out = REPO / "logs" / "plots" / f"plot_check_{time.strftime('%Y%m%d-%H%M%S')}.json"
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(results, indent=2), encoding="utf-8")
        say(f"Results saved: {out}")
    session.finish()


if __name__ == "__main__":
    main()
