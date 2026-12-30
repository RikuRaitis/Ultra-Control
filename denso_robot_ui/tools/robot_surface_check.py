"""Robot check T29 (Project_status.md 11.5): plotting on a surface taught with the pen tip (Surface tab).
Runs the app's own window code offscreen; nothing to press in the UI.

    python -X utf8 -m denso_robot_ui.tools.robot_surface_check --surface "Surface A" [--go]

The surface is one saved in settings.json (the Surface tab: teach it in the app, then close the
app), or one typed with --points "X,Y,Z;X,Y,Z;X,Y,Z[;...]" (pen tip, mm). The report gives its plane:
tilt, normal, flatness and each point's distance from the plane.

1. Points: the pen tip goes over each point in turn, --hover mm out along the normal (default 5;
   0 touches it), the pen perpendicular to the surface. From one point to the next the pen rises
   --clearance mm along the normal (default 30, Move L), crosses with a joint move and comes down
   again (Move L). At each point the arm waits --dwell s (default 3): measure the gap between pen
   and surface with a ruler or a feeler gauge; it should be --hover mm everywhere. The script prints
   the pen tip from the joint feedback (standing still, so reliable) against the point.
2. Plot: --drawing (default testdata/robot_tests/T29_surface.svg: a 40 mm square, a 30 mm circle,
   an S-curve) on the surface at --at X,Y,RZ (default: the middle of the surface, its saved
   rotation), --lift mm out along the normal (default 5; 0 draws), at --speed % (default 10).
   Checked before anything moves: every pen-down point on the (lifted) plane, the pen
   perpendicular to the surface at every waypoint, and the lowest pen tip, flange and tool above
   the surface along the whole run, the way to the start included. After the plot: measured time
   against the estimate (plot recording).

Without --go it is a dry run: it connects (which starts RobSlave), stays in Simulate, plans and
checks both parts and prints the reports; nothing moves. With --go it switches to Execute (RobSlave
and motors on), runs them, then turns the motors off, stops RobSlave and disconnects. Any warning,
time-out or failed check stops the robot and ends the script. --no-points or --no-plot skips a
part. --mock runs against the mock client. --tool picks the tool on the flange. settings.json is
not written: the lifted copy of the surface the plot uses is never saved.
"""
import argparse
import json
import math
import time
from datetime import datetime
from pathlib import Path

import numpy as np

from .robot_plot_check import J5_MARGIN_DEG, REPO, log_report, lowest_points

DRAWING = "testdata/robot_tests/T29_surface.svg"
PERPENDICULAR_DEG = 1.0  # The pen axis may be this far off the surface's normal.
ON_PLANE_MM = 0.05  # Pen-down points this close to the (lifted) plane.
NAMES = [f"joint{i}" for i in range(1, 7)]


def parse_points(text):
    points = []
    for item in text.split(";"):
        if item.strip():
            values = [float(v) for v in item.split(",")]
            if len(values) != 3:
                raise SystemExit(f"--points: X,Y,Z for each point, not {item!r}")
            points.append(values)
    if len(points) < 3:
        raise SystemExit("--points: at least 3 points")
    return points


def pen_angle_deg(window, joints, plane):
    """The angle (degrees) between the pen axis (Plotter tab) and into the surface."""
    view = window.robot_view
    pen = window.plotter.pen_axis.currentData()
    axis = view.model.tcp_pose(dict(zip(NAMES, joints)), view.tool_offset)[:3, pen]
    return math.degrees(math.acos(float(np.clip(axis @ -plane.normal, -1.0, 1.0))))


def tip_mm(window, joints):
    view = window.robot_view
    return view.model.tcp_pose(dict(zip(NAMES, joints)), view.tool_offset)[:3, 3] * 1000.0


def pen_pose(window, xyz_mm, plane, seeds):
    """Joints with the pen tip at `xyz_mm` and the pen into the surface, or None."""
    view = window.robot_view
    for seed in seeds:
        if seed is None:
            continue
        solution = view.model.solve_tcp_ik(np.asarray(xyz_mm, float) / 1000.0, dict(zip(NAMES, seed)),
                                           down_axis=window.plotter.pen_axis.currentData(),
                                           tool_offset=view.tool_offset, down_vector=-plane.normal)
        if solution.converged:
            return [float(solution.joint_deg[name]) for name in NAMES]
    return None


def within_limits(joints):
    from .. import config
    return all(low <= value <= high for value, (low, high) in zip(joints, config.JOINT_LIMITS.values()))


def collides_on_the_way(window, start, end, samples=41):
    checker = window.collision_checker()
    start, end = np.asarray(start, float), np.asarray(end, float)
    return any(checker.collisions(start + (end - start) * k) for k in np.linspace(0.0, 1.0, samples))


class Move:  # What lowest_points reads from a plan's move.
    def __init__(self, label, joints, path):
        self.label, self.joints, self.path, self.drawing = label, joints, path, False


def plan_points(session, surface, plane, args):
    """The point visits: [(point, [Move, ...] from the previous pose)], or abort."""
    window, say, abort = session.window, session.say, session.abort
    here = list(window.snapshot.joints[:6])
    visits, previous = [], here
    for point in surface.points:
        xyz = np.asarray(point.xyz, float)
        above = pen_pose(window, xyz + plane.normal * args.clearance, plane, [point.joints, previous, here])
        over = pen_pose(window, xyz + plane.normal * args.hover, plane, [above])
        if above is None or over is None:
            abort(f"point {point.name}: no pose with the pen perpendicular to the surface "
                  f"{args.hover:g} and {args.clearance:g} mm above it; the point may be out of reach")
        for name, joints in (("above", above), ("over", over)):
            if not within_limits(joints):
                abort(f"point {point.name} ({name}): outside the joint limits {np.round(joints, 1).tolist()}")
            if abs(joints[4]) < J5_MARGIN_DEG:
                abort(f"point {point.name} ({name}): J5 {joints[4]:.1f}° is near the wrist singularity")
        if above[4] * over[4] < 0:
            abort(f"point {point.name}: J5 changes sign on the straight move down (the RC7 stops with 607F)")
        moves = []
        if previous is not here:
            moves.append(Move(f"{previous_name} up", previous_above, "linear"))
        moves += [Move(f"{point.name} above", above, "joint"), Move(f"{point.name} over", over, "linear")]
        start = here if previous is here else previous_above
        if collides_on_the_way(window, start, above):
            abort(f"the joint move to above {point.name} collides (self-collision or ground)")
        low = lowest_points(window, moves, previous, plane)
        say(f"point {point.name} {np.round(xyz, 1).tolist()}: J5 {over[4]:.0f}°; lowest on the way above the "
            f"surface: pen tip {low['tip']:.1f} mm, flange {low['flange']:.1f} mm, tool {low['box']:.1f} mm")
        floor = args.hover if previous is not here else min(args.hover, lowest_points(
            window, [Move("now", here, "joint")], here, plane)["tip"])
        if low["tip"] < floor - 0.5 or low["box"] < min(0.0, floor - 0.5):
            abort(f"the way to {point.name} goes below the surface's hover height: choose another order "
                  "(Surface tab) or a larger --clearance")
        visits.append((point, moves))
        previous, previous_above, previous_name = over, above, point.name
    if visits:
        visits.append((None, [Move(f"{previous_name} up", previous_above, "linear")]))
    return visits


def run_points(session, visits, plane, args):
    from PySide6.QtWidgets import QLabel
    window, say, status = session.window, session.say, QLabel()
    for point, moves in visits:
        window.start_moves("Surface points", [m.label for m in moves], [m.joints for m in moves],
                           [m.path for m in moves], status)
        session.wait(lambda: window.sequence is None, 120, f"the move to {point.name if point else 'clear'}")
        if point is None:
            break
        session.spin(args.dwell)
        joints = list(window.snapshot.joints[:6])
        off = tip_mm(window, joints) - np.asarray(point.xyz, float)
        along = float(off @ plane.normal)
        say(f"point {point.name}: pen tip (feedback) {along:.2f} mm out along the normal (planned "
            f"{args.hover:g}), {np.linalg.norm(off - along * plane.normal):.2f} mm sideways; pen "
            f"{pen_angle_deg(window, joints, plane):.2f}° off the normal. Measure the gap now.")


def lifted(surface, plane, lift):
    """A copy of the surface `lift` mm out along its normal (never saved)."""
    from ..plotter.surface import Surface, SurfacePoint
    copy = Surface(f"{surface.name} +{lift:g} mm (check)", flip=surface.flip)
    copy.points = [SurfacePoint(p.name, list(np.asarray(p.xyz, float) + plane.normal * lift)) for p in surface.points]
    return copy


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--surface", help="a surface saved in settings.json (default: the one selected)")
    parser.add_argument("--points", help='a surface typed: "X,Y,Z;X,Y,Z;X,Y,Z" (pen tip, mm)')
    parser.add_argument("--flip", action="store_true", help="--points: flip the normal")
    parser.add_argument("--hover", type=float, default=5.0, help="pen tip over each point, mm (0 touches)")
    parser.add_argument("--clearance", type=float, default=30.0, help="pen rises this far between points, mm")
    parser.add_argument("--dwell", type=float, default=3.0, help="wait at each point, s")
    parser.add_argument("--drawing", default=DRAWING)
    parser.add_argument("--at", help="X,Y,RZ of the drawing (default: the middle of the surface)")
    parser.add_argument("--lift", type=float, default=5.0, help="plot this far out along the normal, mm (0 draws)")
    parser.add_argument("--speed", type=float, default=10.0, help="speed %% for the points and the plot")
    parser.add_argument("--no-points", action="store_true")
    parser.add_argument("--no-plot", action="store_true")
    parser.add_argument("--tool", help="the tool on the flange (Plotter tools folder name)")
    parser.add_argument("--go", action="store_true", help="move the robot")
    parser.add_argument("--mock", action="store_true", help="the mock client, not the robot")
    args = parser.parse_args()
    if args.hover < 0 or args.lift < 0 or args.clearance < max(args.hover, 10.0):
        raise SystemExit("--hover and --lift are 0 or more; --clearance at least 10 mm and above --hover")
    typed = parse_points(args.points) if args.points else None

    from ..plotter.surface import Surface, SurfacePoint, fit_plane
    from .session import Session
    session = Session("Surface check", go=args.go, mock=args.mock, tool=args.tool)
    window, say, wait, abort, spin = session.window, session.say, session.wait, session.abort, session.spin
    plotter, tab = window.plotter, window.surface_tab

    say(f"Surface check, {'ON THE ROBOT (--go)' if args.go else 'DRY RUN (nothing moves)'}")
    session.connect()
    window.self_collision_guard.setChecked(True)
    window.ground_check.setChecked(True)
    window.speed.setValue(args.speed)
    if typed:
        surface = Surface("Check surface", [SurfacePoint(f"P{i}", xyz) for i, xyz in enumerate(typed, 1)], args.flip)
        tab.surfaces.append(surface)
    else:
        surface = tab.surface(args.surface) if args.surface else tab.selected()
        if surface is None:
            abort(f"no surface {args.surface or '(none selected)'} in settings.json; saved: "
                  f"{[s.name for s in tab.surfaces] or 'none'}. Teach one on the Surface tab, or use --points")
    plane = fit_plane(surface.xyz(), surface.flip)
    say(f"{surface.name}: {len(surface.points)} points, tilt {plane.tilt_deg:.1f}°, normal "
        f"{np.round(plane.normal, 3).tolist()}, centre {np.round(plane.centre, 1).tolist()}, flatness "
        f"{plane.flatness_mm:.2f} mm; tool {window.tool_tab.tool.name}")
    for point, distance in zip(surface.points, plane.distances):
        say(f"    {point.name} {np.round(point.xyz, 1).tolist()}: {distance:+.2f} mm from the plane"
            + ("" if point.joints else " (typed: no stored joints)"))

    visits = [] if args.no_points else plan_points(session, surface, plane, args)
    if visits:
        say(f"points: {len(surface.points)} visits, {sum(len(m) for _, m in visits)} moves at {args.speed:g}%, "
            f"{args.dwell:g} s at each")

    if not args.no_plot:
        window.tabs.setCurrentWidget(plotter)
        for box, value in ((plotter.free_curves, True), (plotter.arc_moves, True), (plotter.line_moves, True),
                           (plotter.continuous, True), (plotter.corner_stops, False), (plotter.turn_up, False),
                           (plotter.turn_drawing, False), (plotter.rotate_along, False),
                           (plotter.pen_change_blend, False), (plotter.return_to_start, True),
                           (plotter.skip_unreachable, False), (plotter.change_config, False)):
            box.setChecked(value)
        copy = lifted(surface, plane, args.lift)
        tab.surfaces.append(copy)
        tab._fill_list(copy.name)
        tab._changed()
        wait(lambda: plotter.paper_on.findData(copy.name) >= 0, 5, "the lifted surface in Paper on")
        plotter.paper_on.setCurrentIndex(plotter.paper_on.findData(copy.name))
        drawn_on = plotter.surface_plane()[0]
        if drawn_on is None:
            abort(f"can't plot on {surface.name}: {plotter.surface_info.text()}")
        plotter.load_file(str(REPO / args.drawing), quiet=True)
        at = [float(v) for v in args.at.split(",")] if args.at else [plane.centre[0], plane.centre[1]]
        for key, value in zip(("x", "y", "rz"), at):
            plotter.place_spins[key].setValue(value)
        plotter.speed_units.setCurrentIndex(plotter.speed_units.findData("%"))
        plotter.draw_speed.setValue(args.speed)
        plotter.travel_speed.setValue(plotter.travel_speed.minimum())  # Travel at draw speed.
        if args.speed > plotter.speed_top_percent():
            plotter.speed_limit.setChecked(False)
        plotter.generate_track()
        wait(lambda: plotter.worker is None, 300, "the toolpath")
        if plotter.solution is None or not plotter.solution.reachable:
            abort(f"not reachable: {plotter.track_status.text()}")
        track = plotter.track
        down = np.asarray(track.points, float)[np.asarray(track.down, bool)][:, :3]
        heights = (down - plane.centre) @ plane.normal
        angles = [pen_angle_deg(window, joints, plane) for joints in plotter.solution.joints]
        say(f"plot: {Path(args.drawing).name} at {plotter.placement()}, {plotter.surface_info.text()}")
        say(f"pen-down points {heights.min():.2f} to {heights.max():.2f} mm above {surface.name} (planned "
            f"{args.lift:g}); pen up to {max(angles):.2f}° off its normal over {len(angles)} waypoints")
        if np.abs(heights - args.lift).max() > ON_PLANE_MM or max(angles) > PERPENDICULAR_DEG:
            abort("the toolpath is not on the surface with the pen perpendicular to it")
        j5 = np.abs(plotter.solution.joints[:, 4]).min()
        if np.ptp(np.sign(plotter.solution.joints[:, 4])) or j5 < J5_MARGIN_DEG:
            abort(f"J5 comes within {J5_MARGIN_DEG:g}° of 0° (wrist singularity): choose another --at")
        estimate = plotter.timeline.total_s
        say(f"estimate {estimate:.1f} s at {args.speed:g}%")

    def check_way(start):
        """The run from `start`: its lowest points above the surface; abort if it goes into it."""
        try:
            plan, _, _ = plotter.run_plan(False, list(start))
        except Exception as exc:  # NoSafeStart
            abort(f"no safe way to the start: {exc}")
        low = lowest_points(window, plan, list(start), plane)
        say(f"lowest along the run above {surface.name}: pen tip {low['tip']:.1f} mm, flange {low['flange']:.1f} mm, "
            f"tool {low['box']:.1f} mm; way to the start: pen tip {low['start_tip']:.1f} mm, tool "
            f"{low['start_box']:.1f} mm")
        if low["tip"] < args.lift - 0.5 or low["box"] < min(0.0, args.lift - 0.5):
            abort("the run goes below the lift height above the surface")

    if not args.no_plot:
        check_way(visits[-1][1][-1].joints if visits else window.snapshot.joints[:6])
    if not args.go:
        session.finish()

    session.execute_mode()
    if visits:
        run_points(session, visits, plane, args)
    if args.no_plot:
        session.finish()
    check_way(window.snapshot.joints[:6])  # From where the arm is now.
    log_path = session.log_path
    before = set((REPO / "logs" / "plots").glob("*"))
    since = datetime.now()
    plotter.run_on_robot()
    wait(lambda: plotter.plotting, 10, "the plot to start")
    wait(lambda: not plotter.plotting, max(600.0, 5 * estimate + 120), "the plot to finish")
    spin(1.0)
    new = sorted(set((REPO / "logs" / "plots").glob("*")) - before)
    if not new:
        if args.mock:
            say(f"plot: {plotter.track_status.text()} (mock: no recording)")
            session.finish()
        abort(f"no plot recording saved ({plotter.track_status.text()})")
    from ..plotter.recording import analyse
    summary = analyse(new[-1])
    ended = json.loads((new[-1] / "run.json").read_text(encoding="utf-8")).get("result", "")
    if "complete" not in str(ended).lower():
        abort(f"the plot did not complete: {ended} ({new[-1].name})")
    report = log_report(log_path, since, datetime.now()) if log_path else {}
    say(f"plot: measured {summary['measured_s']} s against {estimate:.1f} s; {len(report.get('pauses', []))} "
        f"pauses ({new[-1].name})")
    out = REPO / "logs" / "plots" / f"surface_check_{time.strftime('%Y%m%d-%H%M%S')}.json"
    out.write_text(json.dumps({"surface": surface.name, "tilt_deg": round(plane.tilt_deg, 2),
                               "flatness_mm": round(plane.flatness_mm, 3), "lift_mm": args.lift,
                               "estimate_s": round(estimate, 2), "measured_s": summary["measured_s"],
                               "recording": new[-1].name, **report}, indent=2), encoding="utf-8")
    say(f"Results saved: {out}")
    session.finish()


if __name__ == "__main__":
    main()
