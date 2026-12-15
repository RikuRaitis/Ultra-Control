"""Robot tests the app's tabs cannot send (Project_status.md, Robot tests: T10, T11, T13), and fast feedback
recording. Run it with the app disconnected from the controller (one b-CAP client).

Every command that moves the arm or writes to RobSlave only prints what it would send,
unless --go is given. Ctrl+C stops the arm (MotionSkip); keep the pendant at hand.

    py -3 -m denso_robot_ui.tools.robot_probe info
    py -3 -m denso_robot_ui.tools.robot_probe chain --moves "20,0,0;0,20,0" --pass "@E"
    py -3 -m denso_robot_ui.tools.robot_probe chain --moves "40,0,0" --option "NEXT" --suffix ", S=50"
    py -3 -m denso_robot_ui.tools.robot_probe rbs --t0 "10086,1"
    py -3 -m denso_robot_ui.tools.robot_probe record --seconds 20

chain: linear moves (Robot_Move comp 2) from the current pose, by the given offsets
(mm, base frame), keeping the orientation. Every move but the last starts with the pass
option (--pass, default @P), the last with @0. --suffix is added after each P(...) and
--option is Robot_Move's option text, so other syntaxes can be tried. The feedback is
saved as a CSV under logs/probes, with the closest approach to each corner.

--motioncomp (Project_status.md 11.2 #5, 10.1 #1): instead of the pose, poll MotionComp as fast
as the link allows while the moves run (the pose every 20th read), and report every change of
it. A 1 followed by more motion is the race: the controller said complete between a move and
the queued one. Use --pass @0 so each move stops exactly (T6).

rbs: one RobSlave command written to T0 (as the plotter writes Move L/C/S), for
example SetHighPathAccuracy (10086). Values after the command number fill T0 in order;
the rest are 0 and the last is -1. Its arguments are in userextension.pac (WINCAPS backup).

record: only reads feedback as fast as the link allows, for example while a move started
on the pendant runs.
"""
import argparse
import csv
import math
import sys
import time

import numpy as np

from .. import config
from ..logging_setup import LOG_DIR, setup_logging
from ..robot.denso_client import DensoRobotClient
from ..robot.motion import MotionRejected, MotionUncertain

MAX_SPEED_PERCENT = 25.0
MAX_OFFSET_MM = 60.0
MAX_MOVES = 5
STATUS_EVERY_S = 0.1  # Motion complete is checked this often (it takes several reads).


def pose_text(pose, prefix, suffix=""):
    values = ", ".join(f"{v:.3f}" for v in pose[:6])
    figure = f", {int(pose[6])}" if len(pose) > 6 else ""
    return f"{prefix} P({values}{figure}){suffix}".strip()


def connect():
    config.load_settings()
    client = DensoRobotClient()
    client.connect(config.CONTROLLER_IP, int(config.CONTROLLER_PORT))
    return client


def record(client, until, rows, started):
    """Append (t, joints, pose) rows until `until()` is true; returns the rows."""
    checked = 0.0
    while True:
        pose, joints = client.get_pose(), client.get_joint_positions()
        now = time.perf_counter()
        rows.append((now - started, joints[:6], pose[:6]))
        if now - checked >= STATUS_EVERY_S:
            checked = now
            if until():
                return rows


def record_motioncomp(client, started, settle_s=0.5, limit_s=60.0):
    """Poll MotionComp (raw) until it is 1 and the pose has not changed for `settle_s`.
    Returns [(t, complete, xyz or None)] and the changes of MotionComp with what followed."""
    samples, last_xyz, still_since, reads = [], None, None, 0
    end = time.perf_counter() + limit_s
    while time.perf_counter() < end:
        complete = client._client.robot_execute(client._robot, "MotionComp")
        xyz = None
        if reads % 20 == 0:
            xyz = np.array(client.get_pose()[:3], float)
        reads += 1
        now = time.perf_counter() - started
        samples.append((now, int(complete), xyz))
        if xyz is not None:
            if last_xyz is not None and np.linalg.norm(xyz - last_xyz) > 0.01:
                still_since = None
            elif complete == 1 and still_since is None:
                still_since = now
            last_xyz = xyz
        if complete == 1 and still_since is not None and now - still_since >= settle_s:
            break
    poses = [(t, xyz) for t, _, xyz in samples if xyz is not None]
    lines, previous = [], None
    for t, complete, _ in samples:
        if complete != previous:
            after = [xyz for tt, xyz in poses if tt >= t]
            moved = (float(np.linalg.norm(after[-1] - after[0])) if len(after) > 1 else 0.0)
            lines.append(f"t {t:.4f} s: MotionComp {complete}; the tool moves {moved:.2f} mm after it")
            previous = complete
    reads_s = len(samples) / max(samples[-1][0] - samples[0][0], 1e-6) if len(samples) > 1 else 0.0
    lines.insert(0, f"{len(samples)} MotionComp reads, {reads_s:.0f} per second")
    return samples, lines


def save(rows, name):
    folder = LOG_DIR / "probes"
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"{time.strftime('%Y%m%d-%H%M%S')}_{name}.csv"
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["t"] + [f"j{i}" for i in range(1, 7)] + ["x", "y", "z", "rx", "ry", "rz"])
        for t, joints, pose in rows:
            writer.writerow([f"{t:.4f}"] + [f"{v:.5f}" for v in joints] + [f"{v:.4f}" for v in pose])
    return path


def summary(rows, corners):
    """Sampling, and per corner: closest approach and the lowest speed within 5 mm of it."""
    t = np.array([r[0] for r in rows])
    xyz = np.array([r[2][:3] for r in rows])
    gaps = np.diff(t)
    speed = np.r_[np.nan, np.linalg.norm(np.diff(xyz, axis=0), axis=1) / np.maximum(gaps, 1e-6)]
    lines = [f"{len(t)} samples, median interval {np.median(gaps) * 1000:.1f} ms, max {gaps.max() * 1000:.1f} ms"
             if len(gaps) else f"{len(t)} samples"]
    for number, corner in enumerate(corners, 1):
        distance = np.linalg.norm(xyz - corner, axis=1)
        near = distance <= 5.0
        slowest = np.nanmin(speed[near]) if near.any() else math.nan
        lines.append(f"corner {number}: closest {distance.min():.3f} mm, lowest speed within 5 mm "
                     f"{slowest:.1f} mm/s")
    moving = speed[np.isfinite(speed) & (speed > 1.0)]
    if len(moving):
        lines.append(f"speed while moving: median {np.median(moving):.1f} mm/s, max {moving.max():.1f} mm/s")
    return lines


def ready_or_exit(client):
    status = client.motion_status()
    if not status.ready:
        sys.exit(f"Not ready: {status.reason}")


def chain(args):
    offsets = [[float(v) for v in part.split(",")] for part in args.moves.split(";") if part.strip()]
    if not 1 <= len(offsets) <= MAX_MOVES or any(len(o) != 3 for o in offsets):
        sys.exit(f"--moves: 1–{MAX_MOVES} offsets of three values (dx,dy,dz)")
    if any(np.linalg.norm(o) > MAX_OFFSET_MM for o in offsets):
        sys.exit(f"Each move is limited to {MAX_OFFSET_MM:g} mm")
    if not 1.0 <= args.speed <= MAX_SPEED_PERCENT:
        sys.exit(f"--speed: 1–{MAX_SPEED_PERCENT:g} %")
    client = connect()
    try:
        print(client.start_robs_slave())
        start = list(client.get_pose())
        targets, texts, position = [], [], list(start)
        for index, offset in enumerate(offsets):
            position = position[:]
            for axis in range(3):
                position[axis] += offset[axis]
            targets.append(np.array(position[:3]))
            prefix = args.pass_option if index < len(offsets) - 1 else "@0"
            texts.append(pose_text(position, prefix, args.suffix))
        print(f"Start {pose_text(start, '')}; speed {args.speed:g}%, acceleration "
              f"{'Auto' if args.accel is None else f'{args.accel:g}%'}")
        for text in texts:
            print(f"  Robot_Move comp {args.comp}: {text!r}, option {args.option!r}")
        if args.motors:
            print("--motors: motors on before the moves, off after them")
        if not args.go:
            print("Dry run: nothing sent. Add --go to move.")
            return
        if args.motors:
            print(client.set_motors(True))
        ready_or_exit(client)
        client.acceleration = args.accel
        client.test_prepare(args.speed)
        started, rows = time.perf_counter(), []
        try:
            for index, text in enumerate(texts):
                client.test_move(args.comp, text, args.option, queued=index > 0)
                pose, joints = client.get_pose(), client.get_joint_positions()
                rows.append((time.perf_counter() - started, joints[:6], pose[:6]))
            if args.motioncomp:
                _, lines = record_motioncomp(client, started)
                print("MotionComp changes (a 1 followed by motion over 0.1 mm before the last 1: the race):")
                for line in lines:
                    print("  " + line)
            record(client, lambda: not client.motion_status().moving, rows, started)
        except KeyboardInterrupt:
            client.halt()
            print("Stopped (MotionSkip).")
        except (MotionRejected, MotionUncertain) as exc:
            # A refused pass option (for example a fraction) ends the chain; moves already taken finish.
            print(f"REFUSED: {type(exc).__name__}: {exc}")
            if rows:
                record(client, lambda: not client.motion_status().moving, rows, started)
        finally:
            if args.motors:
                try:
                    print(client.set_motors(False))
                except Exception as exc:
                    print(f"Motors off failed: {exc}; turn them off on the pendant")
        if not rows:
            return
        path = save(rows, "chain")
        print(f"Saved {path}")
        for line in summary(rows, targets[:-1]):
            print(line)
        print(f"end: {np.linalg.norm(np.array(rows[-1][2][:3]) - targets[-1]):.3f} mm from the last target")
    finally:
        client.disconnect()


def rbs(args):
    values = [float(v) for v in args.t0.split(",") if v.strip()]
    if not values or len(values) > 9:
        sys.exit("--t0: the command number and up to 8 values")
    command = values + [0.0] * (9 - len(values)) + [-1.0]
    print(f"RobSlave T0 <- {command}")
    if not args.go:
        print("Dry run: nothing sent. Add --go to write it.")
        return
    client = connect()
    try:
        print(client.start_robs_slave())
        if client.motion_status().moving:
            sys.exit("The arm is moving; nothing sent")
        try:
            client._rbs_run(command, lambda: False)
            print("Taken by RobSlave (I0 not -1).")
        except Exception as exc:
            print(f"Refused or failed: {type(exc).__name__}: {exc}")
        status = client.motion_status()
        print(f"After: {status.reason}")
    finally:
        client.disconnect()


def info(_args):
    client = connect()
    try:
        print("Pose (@CURRENT_POSITION):", client.get_pose())
        print("Joints (@CURRENT_ANGLE):", client.get_joint_positions())
        for name in ("@EXTSPEED", "@EXTACCEL", "@EXTDECEL"):
            print(f"{name}:", client._robot_value(name))
        print("Status:", client.motion_status().reason)
    finally:
        client.disconnect()


def record_only(args):
    client = connect()
    try:
        started, end = time.perf_counter(), time.perf_counter() + args.seconds
        print(f"Recording for {args.seconds:g} s (Ctrl+C ends early)…")
        rows = []
        try:
            record(client, lambda: time.perf_counter() >= end, rows, started)
        except KeyboardInterrupt:
            pass
        path = save(rows, "record")
        print(f"Saved {path}")
        for line in summary(rows, []):
            print(line)
    finally:
        client.disconnect()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("info", help="read the pose, speeds and status (no motion)").set_defaults(run=info)
    c = commands.add_parser("chain", help="linear moves by offsets with a pass option (T10, T11)")
    c.add_argument("--moves", required=True, help='offsets in mm, e.g. "20,0,0;0,20,0"')
    c.add_argument("--pass", dest="pass_option", default="@P", help="pass option of all but the last move")
    c.add_argument("--suffix", default="", help="text after each P(...), e.g. \", S=50\"")
    c.add_argument("--option", default="NEXT", help="Robot_Move option text")
    c.add_argument("--comp", type=int, default=2, help="Robot_Move comp (2 = Move L)")
    c.add_argument("--speed", type=float, default=10.0, help="external speed %% (max 25)")
    c.add_argument("--accel", type=float, default=None, help="external acceleration %% (default Auto)")
    c.add_argument("--go", action="store_true", help="really move")
    c.add_argument("--motors", action="store_true", help="turn the motors on before the moves and off after")
    c.add_argument("--motioncomp", action="store_true", help="poll MotionComp fast while moving (11.2 #5)")
    c.set_defaults(run=chain)
    r = commands.add_parser("rbs", help="write one RobSlave command to T0 (T13)")
    r.add_argument("--t0", required=True, help='command number and values, e.g. "10086,1"')
    r.add_argument("--go", action="store_true", help="really write it")
    r.set_defaults(run=rbs)
    f = commands.add_parser("record", help="record feedback only")
    f.add_argument("--seconds", type=float, default=10.0)
    f.set_defaults(run=record_only)
    args = parser.parse_args(argv)
    setup_logging()
    args.run(args)
    return 0


if __name__ == "__main__":
    sys.exit(main())
