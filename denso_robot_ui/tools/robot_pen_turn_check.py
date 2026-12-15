"""Robot test T25 (Project_status.md 11.2 #7): how fast the controller turns the pen about its own
axis, and how much a turning pen slows a line. The first measurements for the idea "pen angle
follows the line" (Project_status.md 7.3), which is not built. Tool 0 only (no controller tool),
Move L to a joint target, as the plotter sends; the app must be disconnected (one b-CAP client).

    python -X utf8 -m denso_robot_ui.tools.robot_pen_turn_check                 # dry run: reads only
    python -X utf8 -m denso_robot_ui.tools.robot_pen_turn_check --go            # moves the arm
    python -X utf8 -m denso_robot_ui.tools.robot_pen_turn_check --offline "j1,j2,j3,j4,j5,j6"

From the arm's pose, three moves there and back, at --speed % (default 10, at most 20) and 20% acceleration:
  A  the pen tip --distance mm along --direction, the pen angle fixed (the baseline);
  B  the same line while the pen turns --turn degrees about its own axis (the loaded tool's pen
     axis, Plotter tab setting);
  C  the pen turns --turn degrees on the spot (the tip held), the turn alone.
Per move it reports the move time and, from the joint feedback through the app's model, the pen
tip's median and peak speed, the pen's turn rate (°/s) and each joint's peak speed. B against A
gives the slow-down a turning pen costs; C gives the turn rate the controller allows at this
speed. With tool 0 the controller keeps the flange on a straight line, so in B and C the pen tip
leaves the line (shown as predicted); the pen is lifted, so nothing is drawn.

Before moving, the planned paths are checked with the app's model (robot_tool_check.check_paths):
joint limits (5° margin), |J5| >= 10°, self-collision and the pen tip at least 30 mm above the
paper. Jog the pen up first if needed. Ctrl+C stops the arm (MotionSkip); keep the pendant at hand.
"""
import argparse
import csv
import json
import sys
import time

import numpy as np

from .. import config
from ..logging_setup import LOG_DIR, setup_logging
from ..ui.robot_model import VP6242Model
from .robot_tool_check import URDF, check_paths, connect, plan, wait_until_still

ACCEL_PERCENT = 20.0
MAX_SPEED_PERCENT = 20.0


def pen_axis_index():
    return int(getattr(config, "PLOTTER_PEN_AXIS", 2))


def plans(model, joints, offset_mm, distance, direction, turn):
    """The three moves A, B, C (see the module text), each from `joints`."""
    q = np.radians(np.asarray(joints[:6], float))[None]
    rotation = model.kinematics.forward(q, None)[0][:3, :3]
    axis = rotation[:, pen_axis_index()]  # The pen's own axis, in the base frame.
    return {"A": plan(model, joints, offset_mm, distance, direction, 0.0, axis=axis),
            "B": plan(model, joints, offset_mm, distance, direction, turn, axis=axis),
            "C": plan(model, joints, offset_mm, 0.0, direction, turn, axis=axis)}


def analyse(model, rows, offset):
    """Move time, pen tip speeds, the pen's turn rate and the joints' peak speeds of one move."""
    t = np.array([r[0] for r in rows], float)
    joints = np.array([r[1] for r in rows], float)
    keep = np.concatenate(([True], np.diff(t) > 1e-6))
    t, joints = t[keep], joints[keep]
    moving = np.flatnonzero(np.abs(joints - joints[0]).max(axis=1) > 0.01)
    if len(moving) < 3:
        return {"moved": False}
    first, last = max(moving[0] - 1, 0), moving[-1]
    t, joints = t[first:last + 1], joints[first:last + 1]
    poses = model.kinematics.forward(np.radians(joints), None)
    tips = poses[:, :3, 3] + poses[:, :3, :3] @ np.asarray(offset, float)
    dt = np.maximum(np.diff(t), 1e-6)
    tip_speed = 1000 * np.linalg.norm(np.diff(tips, axis=0), axis=1) / dt
    axis = pen_axis_index()
    side = poses[:, :3, (axis + 1) % 3]
    turn = np.degrees(np.arccos(np.clip(np.einsum("ij,ij->i", side[1:], side[:-1]), -1.0, 1.0))) / dt
    joint_speed = np.abs(np.diff(joints, axis=0)) / dt[:, None]
    return {"moved": True, "time_s": round(float(t[-1] - t[0]), 3),
            "tip_median_mm_s": round(float(np.median(tip_speed)), 1),
            "tip_peak_mm_s": round(float(tip_speed.max()), 1),
            "turn_peak_deg_s": round(float(turn.max()), 1),
            "joint_peak_deg_s": [round(float(v), 1) for v in joint_speed.max(axis=0)],
            "samples": int(len(t)), "median_interval_ms": round(1000 * float(np.median(dt)), 1)}


def save(rows, name):
    folder = LOG_DIR / "probes"
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"{time.strftime('%Y%m%d-%H%M%S')}_T25_{name}.csv"
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["t"] + [f"j{i}" for i in range(1, 7)] + ["x", "y", "z", "rx", "ry", "rz"])
        for t, joints, pose in rows:
            writer.writerow([f"{t:.4f}"] + [f"{v:.5f}" for v in joints] + [f"{v:.4f}" for v in pose])
    return path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--distance", type=float, default=30.0, help="Pen tip move in A and B, mm (5–40)")
    parser.add_argument("--direction", default="1,0,0", help="Base direction of the move, x,y,z")
    parser.add_argument("--turn", type=float, default=45.0, help="Pen turn about its own axis, degrees (5–90)")
    parser.add_argument("--speed", type=float, default=10.0, help=f"External speed %% (1–{MAX_SPEED_PERCENT:g})")
    parser.add_argument("--go", action="store_true", help="Move the arm")
    parser.add_argument("--offline", help="Plan only, from these joints (degrees), without the controller")
    args = parser.parse_args(argv)
    if not 5.0 <= args.distance <= 40.0 or not 5.0 <= args.turn <= 90.0:
        sys.exit("--distance 5–40 mm, --turn 5–90°")
    if not 1.0 <= args.speed <= MAX_SPEED_PERCENT:
        sys.exit(f"--speed 1–{MAX_SPEED_PERCENT:g} %")
    config.load_settings()
    from ..robot.tool import ToolError, collision_shapes_mm, settings_tool, tool_meshes
    try:
        tool = settings_tool()
    except ToolError as exc:
        sys.exit(f"Tool not loaded: {exc}")
    offset_mm = [float(v) for v in tool.tcp_mm]
    paper_z = float(config.PLOTTER_PLACEMENT["z"])
    direction = [float(v) for v in args.direction.split(",")]
    model = VP6242Model(URDF)
    try:
        from ..robot.collision import SelfCollisionChecker
        checker = SelfCollisionChecker(model)
        checker.tool_wrist_check = bool(getattr(config, "COLLISION_TOOL_WRIST_CHECK", False))
        checker.ground_check = bool(getattr(config, "COLLISION_GROUND_CHECK", True))
        checker.set_tool_shapes(collision_shapes_mm(tool, tool_meshes(tool)))
    except Exception as exc:  # The plan is still printed; motion needs the check.
        print(f"Self-collision checker unavailable: {exc}")
        checker = None
    client = None
    if args.offline:
        joints = [float(v) for v in args.offline.split(",")]
    else:
        setup_logging()
        client = connect()
        joints = list(client.get_joint_positions()[:6])
    try:
        axis_name = "XYZ"[pen_axis_index()]
        pose = model.kinematics.forward(np.radians(np.asarray(joints[:6], float))[None], None)[0]
        tip_z = 1000 * float(pose[2, 3] + pose[2, :3] @ (np.asarray(offset_mm) / 1000.0))
        print(f"Joints {np.round(joints, 3).tolist()}; pen offset {offset_mm} mm (tool {tool.name}), pen along "
              f"Tool {axis_name}; pen tip {tip_z - paper_z:.1f} mm above the paper (height {paper_z:g} mm); "
              f"speed {args.speed:g}%, acceleration {ACCEL_PERCENT:g}%")
        moves = plans(model, joints, offset_mm, args.distance, direction, args.turn)
        problems = []
        for name, result in moves.items():
            only_tool0 = {**result, "paths": {0: result["paths"][0]}}
            found = check_paths(model, checker, only_tool0, paper_z)
            problems += [f"{name}: {p}" for p in found]
            what = {"A": f"tip {args.distance:g} mm, pen angle fixed",
                    "B": f"tip {args.distance:g} mm, pen turns {args.turn:g}°",
                    "C": f"pen turns {args.turn:g}° on the spot"}[name]
            print(f"  {name} ({what}): Move L to J({', '.join(f'{v:.3f}' for v in result['q_t'])}) and back; "
                  f"predicted pen tip off the line by {result['paths'][0]['deviation_mm']:.1f} mm (tool 0)")
        print("Path check: " + ("OK" if not problems and checker is not None else
                                "; ".join(problems) or "no self-collision check"))
        if client is None or not args.go:
            print("Dry run: nothing moved. --go moves the arm.")
            return
        if problems or checker is None:
            sys.exit("Not run: the path check did not pass")
        if client.motion_status().moving:
            sys.exit("The arm is moving; nothing sent")
        print(client.start_robs_slave())
        report = {"joints": [round(v, 4) for v in joints], "speed_percent": args.speed, "turn_deg": args.turn,
                  "distance_mm": args.distance, "pen_axis": axis_name}
        try:
            if not client.motion_status().motors_on:
                print(client.set_motors(True))
            client.acceleration = ACCEL_PERCENT
            started = time.perf_counter()
            for name, result in moves.items():
                for leg, target in (("there", result["q_t"]), ("back", result["q_s"])):
                    rows = []
                    print(f"  {name} {leg}: {client.move_joints([float(v) for v in target], args.speed, path='linear')}")
                    wait_until_still(client, rows, started)
                    found = analyse(model, rows, np.asarray(offset_mm) / 1000.0)
                    found["file"] = str(save(rows, f"{name}_{leg}"))
                    report[f"{name}_{leg}"] = found
                    if found["moved"]:
                        print(f"    {found['time_s']} s; pen tip median {found['tip_median_mm_s']}, peak "
                              f"{found['tip_peak_mm_s']} mm/s; pen turn peak {found['turn_peak_deg_s']} °/s; "
                              f"joint peaks {found['joint_peak_deg_s']} °/s")
            a, b = report.get("A_there", {}), report.get("B_there", {})
            if a.get("moved") and b.get("moved"):
                print(f"Turning the pen {args.turn:g}° made the {args.distance:g} mm line take "
                      f"{b['time_s'] / a['time_s']:.2f} × as long ({a['time_s']} → {b['time_s']} s)")
        except KeyboardInterrupt:
            client.halt()
            print("Stopped (MotionSkip).")
        finally:
            print(client.set_motors(False))
            print(client.stop_robs_slave())
        out = LOG_DIR / "probes" / f"{time.strftime('%Y%m%d-%H%M%S')}_T25_summary.json"
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(f"Saved {out}")
    finally:
        if client is not None:
            client.disconnect()


if __name__ == "__main__":
    main()
