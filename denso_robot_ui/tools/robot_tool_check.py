"""Robot test T16 (Project_status.md, Robot tests): the pen as the controller's tool.

Today the controller's tool is 0 (the flange): the app solves every target to joint angles
itself, and a controller Move L keeps the *flange* on the straight line. With the pen defined
as a controller tool, Move L should keep the *pen tip* on the line, even while the wrist turns.
This checks that, with the app disconnected (one b-CAP client):

    python -X utf8 -m denso_robot_ui.tools.robot_tool_check            # dry run: reads only
    python -X utf8 -m denso_robot_ui.tools.robot_tool_check --static   # stage A, no motion
    python -X utf8 -m denso_robot_ui.tools.robot_tool_check --go       # stages A and B
    python -X utf8 -m denso_robot_ui.tools.robot_tool_check --offline "j1,j2,j3,j4,j5,j6"  # plan only

Dry run: connects, reads the controller's tool, pose and joints, plans stage B from the arm's
current pose with the app's arm model and prints every command it would send. Nothing is written
and RobSlave is not started.

Stage A (--static, no motion): starts RobSlave, writes the pen offset (the loaded tool's TCP,
turned into the controller's flange frame) into P2, defines tool N with RobSlave TOOL (1151) and
selects it with CHANGETOOL (1150). Then the controller's @CURRENT_POSITION should be the pen tip
the app's model computes from the joints. Selects tool 0 again. The definition of tool N stays
on the controller: pick a number the site's programs don't use (they use 1 and 2).

Stage B (--go, after A agrees within 1 mm): motors on, 5% speed, 20% acceleration. From the arm's
pose, one Move L (joint target, as the plotter sends) moves the pen tip --distance mm along base
--direction while the pen tilts --tilt degrees about a horizontal axis through the tip, and one
Move L back; first with tool 0, then with tool N. Joints and the controller's pose are read as fast
as the link allows. The app's model predicts the tip path for both tools; the report gives the
pen tip's largest distance from the straight line, measured and predicted. Then tool 0, motors off,
RobSlave stopped. Ctrl+C stops the arm (MotionSkip); keep the pendant at hand.

Before moving, the planned paths for both tools are checked with the app's model: joint limits
(5° margin), |J5| >= 10°, self-collision, and the pen tip at least 30 mm above the paper.
"""
import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from .. import config
from ..logging_setup import LOG_DIR, setup_logging
from ..ui.robot_model import VP6242Model, axis_angle_matrix

URDF = Path(__file__).resolve().parents[1] / "model" / "vp6242.urdf"
SPEED_PERCENT, ACCEL_PERCENT = 5.0, 20.0
RBS_CHANGETOOL, RBS_DEFTOOL = 1150, 1151
TOOL_VARIABLE = 2           # P2: RobSlave's own scratch pose.
SITE_TOOLS = (1, 2)         # Used by the site's programs (suction cups, teaching pin): never redefined.
MIN_CLEARANCE_MM = 30.0     # Pen tip above the paper along both planned paths.
LIMIT_MARGIN_DEG, J5_MIN_DEG = 5.0, 10.0
AGREE_MM = 1.0              # Stage A: controller tip against the app's model.
SAMPLES = 41


def denso_rotation(rx, ry, rz, order="xyz"):
    """Rotation of a DENSO pose's RX, RY, RZ (degrees). "xyz": about base X, then Y, then Z
    (R = Rz Ry Rx), as we read DENSO's convention (unverified; stage A checks it)."""
    return Rotation.from_euler(order, [rx, ry, rz], degrees=True).as_matrix()


def plan(model, joints, offset_mm, distance_mm, direction, tilt_deg, axis=None):
    """Start and target of stage B, and the predicted paths for tool 0 and the pen tool.
    The pen turns `tilt_deg` about `axis` (base frame, through the pen tip); by default a
    horizontal axis across the move (robot_pen_turn_check passes the pen's own axis)."""
    q_s = np.asarray(joints[:6], float)
    offset = np.asarray(offset_mm, float) / 1000.0
    start = model.kinematics.forward(np.radians(q_s)[None], None)[0]
    r_s, flange_s = start[:3, :3], start[:3, 3]
    tip_s = flange_s + r_s @ offset
    move = np.asarray(direction, float) / np.linalg.norm(direction) * distance_mm / 1000.0
    if axis is None:
        axis = np.cross(move, [0.0, 0.0, 1.0])
        axis = axis / np.linalg.norm(axis) if np.linalg.norm(axis) > 1e-9 else np.array([1.0, 0.0, 0.0])
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    r_t = axis_angle_matrix(axis, math.radians(tilt_deg)) @ r_s
    tip_t = tip_s + move
    flange_t = tip_t - r_t @ offset
    q_t, position_error, rotation_error = model.solve_flange_pose(q_s, flange_t, r_t)
    if position_error > 1e-5 or rotation_error > 0.01:
        raise SystemExit(f"Target not solved (error {position_error * 1000:.3f} mm, {rotation_error:.3f}°)")
    turn = Slerp([0.0, 1.0], Rotation.from_matrix([r_s, r_t]))
    s = np.linspace(0.0, 1.0, SAMPLES)
    rotations = turn(s).as_matrix()
    flange_line = flange_s + s[:, None] * (flange_t - flange_s)
    tip_line = tip_s + s[:, None] * move
    paths = {
        # Tool 0: the controller keeps the flange on the line; the tip swings with the wrist.
        0: {"flange": flange_line, "rotation": rotations, "tip": flange_line + rotations @ offset},
        # The pen tool: the tip stays on the line; the flange swings.
        1: {"flange": tip_line - rotations @ offset, "rotation": rotations, "tip": tip_line},
    }
    for path in paths.values():
        path["deviation_mm"] = (1000 * line_distance(path["tip"], tip_s, tip_t).max() if distance_mm > 0 else
                                1000 * np.linalg.norm(path["tip"] - tip_s, axis=1).max())
    return {"q_s": q_s, "q_t": q_t, "tip_s": tip_s, "tip_t": tip_t, "r_s": r_s, "offset": offset,
            "paths": paths}


def line_distance(points, a, b):
    """Distance of each point from the segment a-b (same units)."""
    points = np.asarray(points, float)
    ab = b - a
    t = np.clip((points - a) @ ab / max(ab @ ab, 1e-18), 0.0, 1.0)
    return np.linalg.norm(points - (a + t[:, None] * ab), axis=1)


def check_paths(model, checker, result, paper_z_mm):
    """Joint limits, wrist singularity, self-collision and clearance along both planned paths."""
    lower = np.array([j.lower_deg for j in model.arm_joints]) + LIMIT_MARGIN_DEG
    upper = np.array([j.upper_deg for j in model.arm_joints]) - LIMIT_MARGIN_DEG
    problems = []
    for tool, path in result["paths"].items():
        name = "tool 0" if tool == 0 else "pen tool"
        q = result["q_s"].copy()
        for k, (flange, rotation, tip) in enumerate(zip(path["flange"], path["rotation"], path["tip"])):
            q, error, _ = model.solve_flange_pose(q, flange, rotation)
            if error > 1e-4:
                problems.append(f"{name}: no IK at {k / (SAMPLES - 1):.0%}")
                break
            if (q < lower).any() or (q > upper).any():
                problems.append(f"{name}: joint within {LIMIT_MARGIN_DEG:g}° of a limit at {k / (SAMPLES - 1):.0%}")
            if abs(q[4]) < J5_MIN_DEG:
                problems.append(f"{name}: |J5| {abs(q[4]):.1f}° < {J5_MIN_DEG:g}° at {k / (SAMPLES - 1):.0%}")
            if tip[2] * 1000 < paper_z_mm + MIN_CLEARANCE_MM:
                problems.append(f"{name}: pen tip {tip[2] * 1000 - paper_z_mm:.1f} mm above the paper "
                                f"at {k / (SAMPLES - 1):.0%} (needs {MIN_CLEARANCE_MM:g})")
            if checker is not None and checker.collisions(q):
                problems.append(f"{name}: self-collision at {k / (SAMPLES - 1):.0%}")
        if abs(q - result["q_t"]).max() > 1.0:
            problems.append(f"{name}: the path ends in another arm configuration")
    return sorted(set(problems))


def connect():
    from ..robot.denso_client import DensoRobotClient
    config.load_settings()
    client = DensoRobotClient()
    client.connect(config.CONTROLLER_IP, int(config.CONTROLLER_PORT))
    return client


def rbs(client, values):
    command = [float(v) for v in values] + [0.0] * (9 - len(values)) + [-1.0]
    print(f"  RobSlave T0 <- {[round(v, 4) for v in command]}")
    client._rbs_run(command, lambda: False)


def current_tool(client):
    return int(round(float(client._robot_value("@CURRENT_TOOL"))))


def stage_a(client, model, joints, offset_mm, tool):
    """Define and select the pen tool; compare the controller's tip with the app's model."""
    q = np.radians(np.asarray(joints[:6], float))[None]
    flange = model.kinematics.forward(q, None)[0]
    tip_app = 1000 * (flange[:3, 3] + flange[:3, :3] @ (np.asarray(offset_mm, float) / 1000))
    pose0 = np.asarray(client.get_pose()[:6], float)
    print(f"Tool 0 pose (controller): {np.round(pose0, 3).tolist()}")
    print(f"  flange position, controller - app model: {np.round(pose0[:3] - 1000 * flange[:3, 3], 3).tolist()} mm")
    r_ctrl = denso_rotation(*pose0[3:6])
    turned = math.degrees(Rotation.from_matrix(r_ctrl.T @ flange[:3, :3]).magnitude())
    print(f"  flange orientation, controller vs app model: {turned:.2f}° apart")
    # The pen offset as a vector in the controller's flange frame.
    base_vector = flange[:3, :3] @ np.asarray(offset_mm, float)
    offset_ctrl = r_ctrl.T @ base_vector
    print(f"Pen offset in the controller's flange frame: {np.round(offset_ctrl, 3).tolist()} mm "
          f"(app: {list(offset_mm)} mm in its flange frame)")
    handle = client._rbs_variable(f"P{TOOL_VARIABLE}")
    old = list(client._client.variable_getvalue(handle))
    value = [*offset_ctrl, 0.0, 0.0, 0.0] + old[6:]
    print(f"  P{TOOL_VARIABLE} <- {[round(float(v), 4) for v in value]} (was {[round(float(v), 4) for v in old]})")
    from ctypes import c_float
    client._client.variable_putvalue(handle, [c_float(float(v)) for v in value])
    rbs(client, [RBS_DEFTOOL, tool, TOOL_VARIABLE])
    rbs(client, [RBS_CHANGETOOL, tool])
    selected = current_tool(client)
    pose_n = np.asarray(client.get_pose()[:6], float)
    difference = float(np.linalg.norm(pose_n[:3] - tip_app))
    print(f"@CURRENT_TOOL {selected}; tool {tool} pose (controller): {np.round(pose_n, 3).tolist()}")
    print(f"  pen tip, controller - app model: {np.round(pose_n[:3] - tip_app, 3).tolist()} mm ({difference:.3f} mm)")
    print(f"  orientation change with the tool: {np.round(pose_n[3:] - pose0[3:], 3).tolist()}° (expected 0)")
    if difference > AGREE_MM:
        for order in ("XYZ", "zyx"):
            alt = denso_rotation(*pose0[3:6], order=order).T @ base_vector
            print(f"  (with RX/RY/RZ as {order!r} the offset would be {np.round(alt, 3).tolist()} mm)")
    rbs(client, [RBS_CHANGETOOL, 0])
    print(f"@CURRENT_TOOL {current_tool(client)} again")
    return {"tool_selected": selected, "tip_difference_mm": round(difference, 3),
            "offset_controller_mm": [round(float(v), 4) for v in offset_ctrl],
            "flange_difference_mm": [round(float(v), 3) for v in pose0[:3] - 1000 * flange[:3, 3]],
            "orientation_difference_deg": round(turned, 3)}


def wait_until_still(client, rows, started, timeout=60.0):
    end, checked = time.monotonic() + timeout, 0.0
    while True:
        pose, joints = client.get_pose(), client.get_joint_positions()
        now = time.perf_counter()
        rows.append((now - started, list(joints[:6]), list(pose[:6])))
        if now - checked >= 0.1:
            checked = now
            if not client.motion_status().moving:
                return
            if time.monotonic() > end:
                raise RuntimeError("the move did not finish in time")


def measured_deviation(model, rows, offset, tip_s, tip_t):
    """Largest distance of the pen tip (app model from the joints) from the straight line."""
    joints = np.radians(np.array([r[1] for r in rows], float))
    tips = model.kinematics.forward(joints, offset)[:, :3, 3]
    along = (tips - tip_s) @ (tip_t - tip_s) / max((tip_t - tip_s) @ (tip_t - tip_s), 1e-18)
    inside = (along > 0.02) & (along < 0.98)
    if not inside.any():
        return None
    return round(1000 * float(line_distance(tips[inside], tip_s, tip_t).max()), 3)


def stage_b(client, model, result, tool):
    """Move L there and back with tool 0, then with the pen tool; record and compare."""
    if not client.motion_status().motors_on:
        print(client.set_motors(True))
    client.acceleration = ACCEL_PERCENT
    started, report = time.perf_counter(), {}
    for selected in (0, tool):
        rbs(client, [RBS_CHANGETOOL, selected])
        rows = []
        for target in (result["q_t"], result["q_s"]):
            print(f"  tool {selected}: Move L to J({', '.join(f'{v:.3f}' for v in target)}) at {SPEED_PERCENT:g}%")
            print("   ", client.move_joints([float(v) for v in target], SPEED_PERCENT, path="linear"))
            wait_until_still(client, rows, started)
        after = current_tool(client)
        there = rows[:len(rows) // 2 + 1]
        deviation = measured_deviation(model, there, result["offset"], result["tip_s"], result["tip_t"])
        predicted = result["paths"][0 if selected == 0 else 1]["deviation_mm"]
        gaps = np.diff([r[0] for r in rows])
        print(f"  tool {selected}: pen tip off the straight line by {deviation} mm (predicted {predicted:.3f} mm); "
              f"@CURRENT_TOOL after the moves {after}; {len(rows)} samples, median {1000 * np.median(gaps):.1f} ms")
        report[f"tool_{selected}"] = {"deviation_mm": deviation, "predicted_mm": round(predicted, 3),
                                      "tool_after_moves": after, "samples": len(rows),
                                      "file": str(save(rows, f"tool{selected}"))}
    rbs(client, [RBS_CHANGETOOL, 0])
    return report


def save(rows, name):
    folder = LOG_DIR / "probes"
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"{time.strftime('%Y%m%d-%H%M%S')}_T16_{name}.csv"
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["t"] + [f"j{i}" for i in range(1, 7)] + ["x", "y", "z", "rx", "ry", "rz"])
        for t, joints, pose in rows:
            writer.writerow([f"{t:.4f}"] + [f"{v:.5f}" for v in joints] + [f"{v:.4f}" for v in pose])
    return path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--tool", type=int, default=9, help="Controller tool number for the pen (not 1 or 2)")
    parser.add_argument("--distance", type=float, default=30.0, help="Pen tip move, mm (5–40)")
    parser.add_argument("--direction", default="1,0,0", help="Base direction of the move, x,y,z")
    parser.add_argument("--tilt", type=float, default=30.0, help="Pen tilt during the move, degrees (5–30)")
    parser.add_argument("--static", action="store_true", help="Stage A: define and select the tool, no motion")
    parser.add_argument("--go", action="store_true", help="Stages A and B: moves the arm")
    parser.add_argument("--offline", help="Plan only, from these joints (degrees), without the controller")
    args = parser.parse_args(argv)
    if args.tool in SITE_TOOLS or not 3 <= args.tool <= 63:
        sys.exit(f"--tool: 3–63, not the site's tools {SITE_TOOLS}")
    if not 5.0 <= args.distance <= 40.0 or not 5.0 <= args.tilt <= 30.0:
        sys.exit("--distance 5–40 mm, --tilt 5–30°")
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
        print(f"Controller tool @CURRENT_TOOL {current_tool(client)}; pose {np.round(client.get_pose()[:6], 3).tolist()}")
    try:
        print(f"Joints {np.round(joints, 3).tolist()}; pen offset {offset_mm} mm (tool {tool.name}); paper height {paper_z:g} mm")
        result = plan(model, joints, offset_mm, args.distance, direction, args.tilt)
        print(f"Stage B: pen tip {args.distance:g} mm along {direction} with {args.tilt:g}° tilt; target "
              f"J({', '.join(f'{v:.3f}' for v in result['q_t'])})")
        for tool, path in result["paths"].items():
            print(f"  predicted, {'tool 0' if tool == 0 else 'pen tool'}: pen tip off the straight line by "
                  f"{path['deviation_mm']:.3f} mm")
        problems = check_paths(model, checker, result, paper_z)
        print("Path check: " + ("OK" if not problems and checker is not None else
                                "; ".join(problems) or "no self-collision check"))
        print(f"Stage A would define tool {args.tool} = the pen offset (P{TOOL_VARIABLE}, RobSlave {RBS_DEFTOOL}), "
              f"select it ({RBS_CHANGETOOL}), read the pose, and select tool 0 again.")
        if client is None or not (args.static or args.go):
            print("Dry run: nothing written, nothing moved. --static for stage A, --go for A and B.")
            return
        if client.motion_status().moving:
            sys.exit("The arm is moving; nothing sent")
        if current_tool(client) != 0:
            sys.exit("The controller's tool is not 0; nothing sent (unexpected: check the pendant)")
        print(client.start_robs_slave())
        summary = {"joints": [round(v, 4) for v in joints], "tool": args.tool, "offset_mm": offset_mm}
        try:
            summary["stage_a"] = stage_a(client, model, joints, offset_mm, args.tool)
            if args.go:
                if summary["stage_a"]["tip_difference_mm"] > AGREE_MM or summary["stage_a"]["tool_selected"] != args.tool:
                    print("Stage B not run: the controller's tip and the app's model disagree.")
                elif problems or checker is None:
                    print("Stage B not run: the path check did not pass.")
                else:
                    summary["stage_b"] = stage_b(client, model, result, args.tool)
        except KeyboardInterrupt:
            client.halt()
            print("Stopped (MotionSkip).")
        finally:
            try:
                rbs(client, [RBS_CHANGETOOL, 0])
            except Exception as exc:
                print(f"Selecting tool 0 again failed: {exc}; check @CURRENT_TOOL on the pendant")
            if args.go:
                print(client.set_motors(False))
                print(client.stop_robs_slave())
        out = LOG_DIR / "probes" / f"{time.strftime('%Y%m%d-%H%M%S')}_T16_summary.json"
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(summary, indent=2), encoding="utf-8")
        print(f"Saved {out}")
    finally:
        if client is not None:
            client.disconnect()


if __name__ == "__main__":
    main()
